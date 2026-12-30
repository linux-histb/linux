// SPDX-License-Identifier: GPL-2.0-only
/* GK6323 memory transport stream input through IP port 0. */
#include <linux/circ_buf.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>

#include "histb-dmx-internal.h"

#define IP_BASE		0xc800
#define IP_DEPTH	0xc804
#define IP_READ		0xc808
#define IP_ADD		0xc810
#define IP_CONFIG	0xc820
#define IP_STOP		0xc834
#define IP_FLUSH	0xc840
#define IP_SYNC_LEN	0xc8c0
#define IP_BYPASS	0xcf20
#define IP_CLOCK	BIT(3)
#define IP_SYNC_ON	GENMASK(2, 0)
#define IP_SYNC_OFF	GENMASK(5, 4)
#define IP_MODE		GENMASK(9, 8)
#define IP_RING_SIZE	16
#define IP_BLOCK_SIZE	SZ_4K

struct histb_ip_desc {
	__le32 address;
	__le32 capacity;
	__le32 length;
	__le32 reserved;
};

int histb_dmx_ram_alloc(struct histb_dmx_input *input)
{
	struct device *dev = input->dmx->dev;
	struct histb_dmx_ram *ram;

	ram = devm_kzalloc(dev, sizeof(*ram), GFP_KERNEL);
	if (!ram)
		return -ENOMEM;

	ram->ring = dmam_alloc_coherent(dev, IP_RING_SIZE * sizeof(*ram->ring),
					&ram->dma, GFP_KERNEL);
	if (!ram->ring)
		return -ENOMEM;
	ram->data.cpu = dmam_alloc_coherent(dev, IP_RING_SIZE * IP_BLOCK_SIZE,
					    &ram->data.dma, GFP_KERNEL);
	if (!ram->data.cpu)
		return -ENOMEM;
	input->ram = ram;
	return 0;
}

void histb_dmx_ram_start(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;

	histb_dmx_update_bits(dmx, GK6323_DMX_POWER, IP_CLOCK, IP_CLOCK);
	histb_dmx_update_bits(dmx, IP_BYPASS, BIT(0), BIT(0));
	/* Lock on the first sync byte, including a single-packet replay. */
	histb_dmx_update_bits(dmx, IP_CONFIG, IP_MODE | IP_SYNC_OFF | IP_SYNC_ON,
			      FIELD_PREP(IP_SYNC_OFF, 1));
	histb_dmx_update_bits(dmx, IP_SYNC_LEN, GENMASK(15, 0),
			      204 << 8 | HISTB_TS_PACKET_SIZE);
	writel(IP_RING_SIZE, dmx->regs + IP_DEPTH);
	writel(lower_32_bits(input->ram->dma), dmx->regs + IP_BASE);
	input->ram->write = 0;
	input->ram->fill = 0;
	histb_dmx_route_input(input, HISTB_SWITCH_IP0);
	writel(0, dmx->regs + IP_STOP);
}

void histb_dmx_ram_stop(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;

	/* Stopping before flushing leaves packets for the next recording. */
	histb_dmx_route_input(input, 0);
	writel(1, dmx->regs + IP_FLUSH);
	readl(dmx->regs + IP_FLUSH);
	writel(1, dmx->regs + IP_STOP);
	histb_dmx_update_bits(dmx, GK6323_DMX_POWER, IP_CLOCK, 0);
}

static int histb_dmx_ram_push(struct histb_dmx_input *input,
			      const char __user *buf, size_t len)
{
	struct histb_dmx_ram *ram = input->ram;
	struct histb_ip_desc *desc = &ram->ring[ram->write];
	u32 offset = ram->write * IP_BLOCK_SIZE;
	void __iomem *base = input->dmx->regs;
	u32 size, ptr, n;

	/*
	 * IP_READ moves at descriptor fetch. CIRC_SPACE leaves the last
	 * fetched slot alone while DMA still owns its payload.
	 */
	if (readl_poll_timeout(base + IP_READ, ptr,
			       CIRC_SPACE(ram->write, ptr, IP_RING_SIZE),
			       10, 100000))
		return -ETIMEDOUT;

	/* Do not fill the ring with fragments before the port can sync. */
	n = min_t(size_t, len, IP_BLOCK_SIZE - ram->fill);
	size = rounddown(ram->fill + n, HISTB_TS_PACKET_SIZE);
	if (size)
		n = size - ram->fill;
	if (copy_from_user(ram->data.cpu + offset + ram->fill, buf, n))
		return -EFAULT;
	if (!size) {
		ram->fill += n;
		return n;
	}

	desc->address = cpu_to_le32(ram->data.dma + offset);
	desc->capacity = cpu_to_le32(size);
	desc->length = cpu_to_le32(size);
	desc->reserved = 0;
	dma_wmb();
	writel(1, base + IP_ADD);
	ram->write = (ram->write + 1) % IP_RING_SIZE;
	ram->fill = 0;
	return n;
}

int histb_dmx_ram_write(struct dmx_demux *dmx, const char __user *buf, size_t len)
{
	struct dvb_demux *dvb = dmx->priv;
	struct histb_dmx_input *input = dvb->priv;
	int written = 0;
	int ret;

	while (len) {
		if (mutex_lock_interruptible(&input->lock))
			return written ? written : -ERESTARTSYS;
		if (!histb_dmx_hw_ready(input->dmx) || input->queue_faulted)
			ret = histb_dmx_hw_error(input->dmx);
		else if (!input->running || dmx->frontend != &input->hw_frontend)
			ret = -EBUSY;
		else
			ret = histb_dmx_ram_push(input, buf, len);
		mutex_unlock(&input->lock);
		if (ret < 0)
			return written ? written : ret;
		buf += ret;
		len -= ret;
		written += ret;
	}
	return written;
}
