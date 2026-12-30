// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB demultiplexer hardware registers, IRQ masks, TS ports,
 * record path, and channel/OQ flush helpers.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>

#include "histb-dmx-internal.h"

void histb_dmx_update_bits(struct histb_dmx *dmx, u32 offset,
				  u32 mask, u32 value)
{
	unsigned long flags;
	u32 reg;

	spin_lock_irqsave(&dmx->reg_lock, flags);
	reg = readl(dmx->regs + offset);
	reg = (reg & ~mask) | (value & mask);
	writel(reg, dmx->regs + offset);
	spin_unlock_irqrestore(&dmx->reg_lock, flags);
}

void histb_dmx_set_pvr_irq_locked(struct histb_dmx *dmx, bool enable)
{
	writel(enable, dmx->regs + HISTB_ENA_PVR_INT);
	readl(dmx->regs + HISTB_ENA_PVR_INT);
}

static void histb_dmx_ack_oq_locked(struct histb_dmx *dmx, u32 bits)
{
	if (!bits)
		return;

	writel(bits, dmx->regs + HISTB_RAW_OQ_DESC0);
	readl(dmx->regs + HISTB_RAW_OQ_DESC0);
}

void histb_dmx_set_oq_irq_locked(struct histb_dmx *dmx, u32 mask, u32 value)
{
	u32 enabled;

	if (!mask)
		return;

	enabled = readl(dmx->regs + HISTB_ENA_OQ_DESC0);
	enabled = (enabled & ~mask) | (value & mask);
	writel(enabled, dmx->regs + HISTB_ENA_OQ_DESC0);
	readl(dmx->regs + HISTB_ENA_OQ_DESC0);
}

void histb_dmx_set_fq_irq_locked(struct histb_dmx *dmx, u32 mask, u32 value)
{
	u32 enabled;

	if (!mask)
		return;

	enabled = readl(dmx->regs + HISTB_ENA_FQ_CHANNEL0);
	enabled = (enabled & ~mask) | (value & mask);
	writel(enabled, dmx->regs + HISTB_ENA_FQ_CHANNEL0);
	readl(dmx->regs + HISTB_ENA_FQ_CHANNEL0);
}

bool histb_dmx_irq_owned_locked(struct histb_dmx *dmx)
{
	return (readl(dmx->regs + HISTB_PVR_INT_SCAN) &
		HISTB_PVR_INT_DATA_AVAILABLE) ||
	       (readl(dmx->regs + HISTB_INT_STA_ALL) & HISTB_INT_ALL) ||
	       (readl(dmx->regs + HISTB_INT_STA_TYPE) &
		HISTB_INT_TYPE_REGION0) ||
	       readl(dmx->regs + HISTB_INT_OQ_DESC0);
}

u32 histb_dmx_capture_fq_locked(struct histb_dmx *dmx)
{
	u32 enabled = readl(dmx->regs + HISTB_ENA_FQ_CHANNEL0);
	u32 status = readl(dmx->regs + HISTB_INT_FQ_CHANNEL0);
	u32 type = readl(dmx->regs + HISTB_TYPE_FQ_CHANNEL0);
	u32 fired = status & enabled;
	u32 pending = 0;
	unsigned int port;

	if (!fired)
		return 0;

	histb_dmx_set_fq_irq_locked(dmx, fired, 0);
	writel(fired, dmx->regs + HISTB_RAW_FQ_CHANNEL0);
	readl(dmx->regs + HISTB_RAW_FQ_CHANNEL0);
	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];
		u32 bit;

		if (!input->dmx)
			continue;
		bit = BIT(input->fq_id);
		if (!(fired & bit))
			continue;
		pending |= BIT(port);
		if (type & bit)
			dmx->fq_overflow_pending |= BIT(port);
	}
	dmx->fq_pending |= pending;

	return pending;
}

u32 histb_dmx_capture_oq_locked(struct histb_dmx *dmx,
				       bool preserve_active, u32 *orphan)
{
	u32 active;
	u32 fired;
	u32 raw;
	u32 status;

	status = readl(dmx->regs + HISTB_INT_OQ_DESC0);
	raw = readl(dmx->regs + HISTB_RAW_OQ_DESC0);
	fired = status | raw;
	if (!fired)
		return 0;

	histb_dmx_set_oq_irq_locked(dmx, fired, 0);
	active = fired & dmx->active_oqs;
	*orphan |= fired & ~dmx->active_oqs;
	histb_dmx_ack_oq_locked(dmx, preserve_active ? fired & ~active : fired);
	dmx->irq_pending |= active;

	return active;
}

void histb_dmx_set_irq_live(struct histb_dmx *dmx, bool live)
{
	unsigned long flags;

	spin_lock_irqsave(&dmx->reg_lock, flags);
	if (live) {
		writel(HISTB_INT_TYPE_REGION0,
		       dmx->regs + HISTB_ENA_INT_TYPE);
		readl(dmx->regs + HISTB_ENA_INT_TYPE);
		writel(HISTB_INT_ALL, dmx->regs + HISTB_ENA_INT_ALL);
		readl(dmx->regs + HISTB_ENA_INT_ALL);
		dmx->irq_live = true;
		histb_dmx_set_pvr_irq_locked(dmx, dmx->active_oqs != 0);
	} else {
		dmx->irq_live = false;
		histb_dmx_set_pvr_irq_locked(dmx, false);
		writel(0, dmx->regs + HISTB_ENA_INT_TYPE);
		readl(dmx->regs + HISTB_ENA_INT_TYPE);
		writel(0, dmx->regs + HISTB_ENA_INT_ALL);
		readl(dmx->regs + HISTB_ENA_INT_ALL);
	}
	spin_unlock_irqrestore(&dmx->reg_lock, flags);
}

void histb_dmx_mask_all_interrupts(struct histb_dmx *dmx)
{
	unsigned long flags;

	spin_lock_irqsave(&dmx->reg_lock, flags);
	dmx->irq_live = false;
	dmx->irq_pending = 0;
	dmx->fq_pending = 0;
	dmx->fq_overflow_pending = 0;
	dmx->active_oqs = 0;
	histb_dmx_set_pvr_irq_locked(dmx, false);
	writel(0, dmx->regs + HISTB_ENA_FQ_CHANNEL0);
	readl(dmx->regs + HISTB_ENA_FQ_CHANNEL0);
	writel(0, dmx->regs + HISTB_ENA_OQ_DESC0);
	readl(dmx->regs + HISTB_ENA_OQ_DESC0);
	writel(0, dmx->regs + HISTB_ENA_INT_TYPE);
	readl(dmx->regs + HISTB_ENA_INT_TYPE);
	writel(0, dmx->regs + HISTB_ENA_INT_ALL);
	readl(dmx->regs + HISTB_ENA_INT_ALL);
	spin_unlock_irqrestore(&dmx->reg_lock, flags);
}

/*
 * CV200's original demux setup has one global mode bit which is required
 * when more than one logical channel uses the same PID.  Keep this as a
 * separate, checked initialization transaction: silently omitting it makes
 * the first PID owner win and leaves later inputs empty.
 */
int histb_dmx_init_original(struct histb_dmx *dmx)
{
	unsigned int raw_dmx;
	u32 value;

	for (raw_dmx = 0; raw_dmx < dmx->soc->demuxes; raw_dmx++) {
		histb_dmx_update_bits(dmx, HISTB_DMX_GLB_CTRL3(raw_dmx),
				      HISTB_DMX_SPS_REF_REC_CHANNEL,
				      FIELD_PREP(HISTB_DMX_SPS_REF_REC_CHANNEL,
						 HISTB_DMX_SPS_REF_REC_INVALID));
		if (FIELD_GET(HISTB_DMX_SPS_REF_REC_CHANNEL,
			      readl(dmx->regs + HISTB_DMX_GLB_CTRL3(raw_dmx))) !=
		    HISTB_DMX_SPS_REF_REC_INVALID)
			return -EIO;
	}

	histb_dmx_update_bits(dmx, HISTB_DMX_MODE0,
			      HISTB_DMX_MODE0_PID_COPY,
			      HISTB_DMX_MODE0_PID_COPY);
	if (!(readl(dmx->regs + HISTB_DMX_MODE0) &
	      HISTB_DMX_MODE0_PID_COPY))
		return -EIO;

	value = readl(dmx->regs + HISTB_DMX_CLR_WAIT_TIME);
	value = (value & ~GENMASK(15, 0)) | HISTB_DMX_CLR_WAIT_DEFAULT;
	writel(value, dmx->regs + HISTB_DMX_CLR_WAIT_TIME);
	if ((readl(dmx->regs + HISTB_DMX_CLR_WAIT_TIME) & GENMASK(15, 0)) !=
	    HISTB_DMX_CLR_WAIT_DEFAULT)
		return -EIO;

	histb_dmx_update_bits(dmx, HISTB_SWITCH_FAKE_ENABLE,
			      HISTB_SWITCH_FAKE_ENABLE_BIT,
			      HISTB_SWITCH_FAKE_ENABLE_BIT);
	if (!(readl(dmx->regs + HISTB_SWITCH_FAKE_ENABLE) &
	      HISTB_SWITCH_FAKE_ENABLE_BIT))
		return -EIO;

	return 0;
}

void histb_dmx_set_oq_irq(struct histb_dmx_input *input, bool enable)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned long flags;
	u32 bit = BIT(input->oq_id);

	spin_lock_irqsave(&dmx->reg_lock, flags);
	histb_dmx_set_oq_irq_locked(dmx, bit, 0);
	if (enable) {
		histb_dmx_ack_oq_locked(dmx, bit);
		dmx->irq_pending &= ~bit;
		dmx->active_oqs |= bit;
		histb_dmx_set_oq_irq_locked(dmx, bit, bit);
	} else {
		dmx->irq_pending &= ~bit;
		dmx->active_oqs &= ~bit;
		histb_dmx_ack_oq_locked(dmx, bit);
	}
	histb_dmx_set_pvr_irq_locked(dmx,
				     dmx->irq_live && dmx->active_oqs);
	spin_unlock_irqrestore(&dmx->reg_lock, flags);
}

void histb_dmx_configure_port(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	u32 offset = HISTB_TS_INTERFACE(input->port);
	u32 clear_mask;
	u32 value;

	value = readl(dmx->regs + offset);
	value &= ~HISTB_TS_PORT_ENABLE;
	value |= HISTB_TS_SYNC_CLEAR;
	writel(value, dmx->regs + offset);
	usleep_range(2000, 2500);

	clear_mask = HISTB_TS_SYNCON_TH | HISTB_TS_SYNCOFF_TH |
		     HISTB_TS_SERIAL_2BIT | HISTB_TS_SERIAL_NOSYNC |
		     HISTB_TS_SERIAL_NOVALID |
		     HISTB_TS_NOSYNC_204 |
		     HISTB_TS_SYNC_MODE | HISTB_TS_SYNC_CLEAR |
		     HISTB_TS_SERIAL | HISTB_TS_DATA_LINE_0 |
		     HISTB_TS_PORT_ENABLE;
	if (input->legacy_ts_tuning)
		clear_mask |= HISTB_TS_FIFO_RATE | HISTB_TS_FIFO_MODE |
			      HISTB_TS_DUMMY_SYNC;
	value &= ~clear_mask;
	value |= FIELD_PREP(HISTB_TS_SYNCON_TH, 5) |
		 FIELD_PREP(HISTB_TS_SYNCOFF_TH, 1);
	if (input->legacy_ts_tuning)
		value |= FIELD_PREP(HISTB_TS_FIFO_RATE, 3) |
			 HISTB_TS_FIFO_MODE;

	switch (input->mode) {
	case HISTB_TS_PARALLEL_VALID:
		value |= FIELD_PREP(HISTB_TS_SYNC_MODE, 1);
		break;
	case HISTB_TS_PARALLEL_NOSYNC_188:
		value |= FIELD_PREP(HISTB_TS_SYNC_MODE, 2);
		break;
	case HISTB_TS_PARALLEL_NOSYNC_204:
		value |= FIELD_PREP(HISTB_TS_SYNC_MODE, 2) |
			 HISTB_TS_NOSYNC_204;
		break;
	case HISTB_TS_PARALLEL_NOSYNC_AUTO:
		value |= FIELD_PREP(HISTB_TS_SYNC_MODE, 3);
		break;
	case HISTB_TS_SERIAL_SYNC:
		value |= HISTB_TS_SERIAL;
		break;
	case HISTB_TS_SERIAL_NOSYNC_MODE:
		value |= HISTB_TS_SERIAL | HISTB_TS_SERIAL_NOSYNC;
		break;
	case HISTB_TS_SERIAL_NOSYNC_NOVALID_MODE:
		value |= HISTB_TS_SERIAL | HISTB_TS_SERIAL_NOSYNC |
			 HISTB_TS_SERIAL_NOVALID;
		break;
	}

	if (input->serial_data_line == 0)
		value |= HISTB_TS_DATA_LINE_0;

	writel(value, dmx->regs + offset);
	writel(value | HISTB_TS_PORT_ENABLE, dmx->regs + offset);
	dev_info(dmx->dev,
		 "TSI%u %s tuning: if=%08x\n", input->port,
		 input->legacy_ts_tuning ? "legacy" : "generic",
		 readl(dmx->regs + offset));
	writel(HISTB_TS_COUNTER_START,
	       dmx->regs + HISTB_TS_COUNT_CTRL(input->port));
	writel(HISTB_TS_COUNTER_START,
	       dmx->regs + HISTB_TS_ERROR_CTRL(input->port));
}

void histb_dmx_route_input(struct histb_dmx_input *input, u32 source)
{
	u32 offset;
	u32 shift;

	if (input->port < 4) {
		offset = HISTB_SWITCH_CFG0;
		shift = input->port * 8;
	} else {
		offset = HISTB_SWITCH_CFG1;
		shift = (input->port - 4) * 8;
	}

	histb_dmx_update_bits(input->dmx, offset,
			      GENMASK(shift + 7, shift), source << shift);
}

struct histb_ts_buffer *
histb_dmx_find_buffer(struct histb_dmx_input *input, u32 dma)
{
	unsigned int i;

	for (i = 0; i < input->block_count; i++)
		if (lower_32_bits(input->buffers[i].dma) == dma)
			return &input->buffers[i];

	return NULL;
}

void histb_dmx_set_record(struct histb_dmx_input *input, bool enable,
				 u32 record_type)
{
	struct histb_dmx *dmx = input->dmx;
	u32 shift = input->port * 4 + 1;
	u32 tscnt_shift = input->rec_id * 8;
	u32 value;

	if (!enable) {
		/* Match DmxUnsetRecBuf() before selecting record type NONE. */
		histb_dmx_update_bits(dmx, HISTB_DMX_GLB_CTRL2(input->port),
				      HISTB_DMX_REC_BUF |
				      HISTB_DMX_REC_BUF_ENABLE,
				      FIELD_PREP(HISTB_DMX_REC_BUF,
						 HISTB_DMX_REC_BUF_INVALID) |
				      HISTB_DMX_REC_BUF_ENABLE);
		histb_dmx_update_bits(dmx, HISTB_DMX_REC_SET(input->port),
				      BIT(input->rec_id), 0);
		histb_dmx_update_bits(dmx, HISTB_REC_BUF_SET(input->rec_id),
				      HISTB_REC_BUF_ID | HISTB_REC_BUF_VALID,
				      FIELD_PREP(HISTB_REC_BUF_ID,
						 HISTB_REC_BUF_INVALID));
		histb_dmx_update_bits(dmx, HISTB_DMX_CTRL_FUNC,
				      GENMASK(shift + 2, shift), 0);
		return;
	}

	histb_dmx_update_bits(dmx, HISTB_REC_TSCNT_CFG0,
			      GENMASK(tscnt_shift + 7, tscnt_shift),
			      (input->oq_id | BIT(7)) << tscnt_shift);
	histb_dmx_update_bits(dmx, HISTB_SCD_TSCNT_ENABLE,
			      BIT(input->rec_id), BIT(input->rec_id));
	histb_dmx_update_bits(dmx, HISTB_DMX_GLB_CTRL3(input->port),
			      HISTB_DMX_SPS_PAUSE_TS_TAIL,
			      HISTB_DMX_SPS_PAUSE_TS_TAIL);

	histb_dmx_update_bits(dmx, HISTB_DMX_CTRL_FUNC,
			      GENMASK(shift + 2, shift), record_type << shift);

	value = FIELD_PREP(HISTB_REC_BUF_ID, input->oq_id) |
		HISTB_REC_BUF_VALID;
	writel(value, dmx->regs + HISTB_REC_BUF_SET(input->rec_id));
	histb_dmx_update_bits(dmx, HISTB_DMX_REC_SET(input->port),
			      BIT(input->rec_id), BIT(input->rec_id));
	histb_dmx_update_bits(dmx, HISTB_DMX_GLB_CTRL2(input->port),
			      HISTB_DMX_REC_BUF | HISTB_DMX_REC_BUF_ENABLE,
			      FIELD_PREP(HISTB_DMX_REC_BUF,
					 input->oq_id) |
			      HISTB_DMX_REC_BUF_ENABLE);
}

void histb_dmx_sync_record_mode_locked(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	bool descramble = histb_dmx_uses_hardware_ca_locked(input);
	bool select_pid = histb_dmx_select_pid(input);
	unsigned int id;

	descramble &= select_pid;
	if (input->record_enabled &&
	    input->selected_pid_mode == select_pid &&
	    input->descrambled_record_mode == descramble)
		return;

	if (select_pid)
		histb_dmx_set_record(input, true,
				     descramble ?
				     HISTB_DMX_REC_TYPE_DESCRAM_TS :
				     HISTB_DMX_REC_TYPE_SCRAM_TS);

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		struct histb_dmx_channel *channel = &dmx->channels[id];

		if (channel->used && channel->input == input->port)
			histb_dmx_set_channel_record_locked(input, id,
							    select_pid);
	}

	if (!select_pid)
		histb_dmx_set_record(input, true, HISTB_DMX_REC_TYPE_ALL_TS);

	input->record_enabled = true;
	input->selected_pid_mode = select_pid;
	input->descrambled_record_mode = descramble;
}

void histb_dmx_init_descriptors(struct histb_dmx_input *input)
{
	unsigned int i;

	memset(input->fq_desc, 0,
	       sizeof(*input->fq_desc) * input->fq_depth);
	memset(input->oq_desc, 0,
	       sizeof(*input->oq_desc) * input->oq_depth);

	for (i = 0; i < input->block_count; i++) {
		input->fq_desc[i].start_addr =
			cpu_to_le32(lower_32_bits(input->buffers[i].dma));
		input->fq_desc[i].buf_len = cpu_to_le32(HISTB_TS_BLOCK_SIZE);
	}

	input->fq_write = input->fq_depth - 1;
	input->oq_read = 0;
	input->partial_addr = 0;
	input->partial_len = 0;
	dma_wmb();
}

/*
 * The CV200 path primes serial no-sync inputs with a short dummy-sync
 * pulse. Keep it a board DT option: the register is not part of the generic
 * DVB binding and must not be applied to unrelated HiSTB variants.
 */
void histb_dmx_set_dummy_sync(struct histb_dmx_input *input,
				     bool enable)
{
	struct histb_dmx *dmx = input->dmx;
	u32 offset = HISTB_TS_INTERFACE(input->port);

	if (!input->legacy_ts_tuning)
		return;

	if (enable) {
		writel(1, dmx->regs + HISTB_TS_DUMMY_FORCE(input->port));
		udelay(5);
		writel(0, dmx->regs + HISTB_TS_DUMMY_FORCE(input->port));
		udelay(5);
	}

	histb_dmx_update_bits(dmx, offset, HISTB_TS_DUMMY_SYNC,
			      enable ? HISTB_TS_DUMMY_SYNC : 0);
}

void histb_dmx_log_stream_state(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;

	dev_dbg(dmx->dev,
		"input %u stream state: if=%08x ts=%u err=%u afifo=%08x route=%08x dmx=%08x rec=%08x fq=%08x oq=%08x irq=%08x/%08x\n",
		 input->port,
		 readl(dmx->regs + HISTB_TS_INTERFACE(input->port)),
		 readl(dmx->regs + HISTB_TS_COUNT(input->port)),
		 readl(dmx->regs + HISTB_TS_ERROR_COUNT(input->port)),
		 readl(dmx->regs + HISTB_TS_AFIFO_STATUS(input->port)),
		 readl(dmx->regs + (input->port < 4 ? HISTB_SWITCH_CFG0 :
							  HISTB_SWITCH_CFG1)),
		 readl(dmx->regs + HISTB_DMX_CTRL_FUNC),
		 readl(dmx->regs + HISTB_DMX_GLB_CTRL2(input->port)),
		 readl(dmx->regs + HISTB_FQ_WORD2(input->fq_id)),
		 readl(dmx->regs + HISTB_OQ_WORD5(input->oq_id)),
		 readl(dmx->regs + HISTB_INT_OQ_DESC0),
		 readl(dmx->regs + HISTB_ENA_OQ_DESC0));
}

void
histb_dmx_log_channel_state_locked(struct histb_dmx_input *input, u16 pid)
{
	struct histb_dmx *dmx = input->dmx;
	struct histb_dmx_channel *channel;
	unsigned int id;

	channel = histb_dmx_find_channel_locked(input, pid);
	if (!channel)
		return;

	id = histb_dmx_channel_id(dmx, channel);
	dev_dbg(dmx->dev,
		"input %u channel %u pid %04x: ctrl=%08x en=%08x value=%08x recbuf=%08x hits=%u recset=%08x flag=%08x glb2=%08x glb3=%08x mode=%08x tscnt=%08x replace=%08x fqen=%08x oqen=%08x fq2=%08x oq5=%08x oq6=%08x\n",
		input->port, id, pid,
		readl(dmx->regs + HISTB_DMX_PID_CTRL(id)),
		readl(dmx->regs + HISTB_DMX_PID_EN(id)),
		readl(dmx->regs + HISTB_DMX_PID_VALUE(id)),
		readl(dmx->regs + HISTB_DMX_PID_REC_BUF(id)),
		readl(dmx->regs + HISTB_DMX_CHANNEL_TS_COUNT(id)),
		readl(dmx->regs + HISTB_REC_BUF_SET(input->rec_id)),
		readl(dmx->regs + HISTB_DMX_REC_SET(input->port)),
		readl(dmx->regs + HISTB_DMX_GLB_CTRL2(input->port)),
		readl(dmx->regs + HISTB_DMX_GLB_CTRL3(input->port)),
		readl(dmx->regs + HISTB_DMX_MODE0),
		readl(dmx->regs + HISTB_REC_TSCNT_CFG0),
		readl(dmx->regs + HISTB_SCD_TSCNT_ENABLE),
		readl(dmx->regs + HISTB_FQ_ENABLE0),
		readl(dmx->regs + HISTB_OQ_ENABLE0),
		readl(dmx->regs + HISTB_FQ_WORD2(input->fq_id)),
		readl(dmx->regs + HISTB_OQ_WORD5(input->oq_id)),
		readl(dmx->regs + HISTB_OQ_WORD6(input->oq_id)));
}

int histb_dmx_flush_channel(struct histb_dmx *dmx,
				   unsigned int channel_id)
{
	unsigned int attempt;
	u32 value;

	value = readl(dmx->regs + HISTB_DMX_GLB_FLUSH);
	value &= ~(HISTB_DMX_FLUSH_CHANNEL | HISTB_DMX_FLUSH_TYPE |
		   HISTB_DMX_FLUSH_COMMAND | HISTB_DMX_FLUSH_DONE);
	value |= FIELD_PREP(HISTB_DMX_FLUSH_CHANNEL, channel_id) |
		 FIELD_PREP(HISTB_DMX_FLUSH_TYPE,
			    HISTB_DMX_FLUSH_TYPE_RECORD) |
		 HISTB_DMX_FLUSH_COMMAND;
	writel(value, dmx->regs + HISTB_DMX_GLB_FLUSH);

	for (attempt = 0; attempt < HISTB_DMX_FLUSH_POLL_ATTEMPTS;
	     attempt++) {
		value = readl(dmx->regs + HISTB_DMX_GLB_FLUSH);
		if (value & HISTB_DMX_FLUSH_DONE)
			return 0;
	}

	return -ETIMEDOUT;
}

static int histb_dmx_clear_record_oq(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int attempt;
	int ret;
	u32 value;

	if (dmx->clear_engine_faulted)
		return -EIO;

	input->clear_commands++;
	value = readl(dmx->regs + HISTB_CLEAR_CHANNEL_COMMAND);
	if (value & HISTB_CLEAR_CHANNEL_START) {
		input->clear_pre_busy++;
		ret = readl_poll_timeout(dmx->regs + HISTB_CLEAR_CHANNEL_COMMAND,
					 value,
					 !(value & HISTB_CLEAR_CHANNEL_START),
					 1, HISTB_DMX_CLEAR_TIMEOUT_US);
		if (ret)
			goto engine_timeout;
	}

	/* RAW_CLEAR_CHANNEL is W1C; reject a stale completion before arming. */
	writel(HISTB_CLEAR_CHANNEL_DONE,
	       dmx->regs + HISTB_RAW_CLEAR_CHANNEL);
	if (readl(dmx->regs + HISTB_RAW_CLEAR_CHANNEL) &
	    HISTB_CLEAR_CHANNEL_DONE) {
		ret = -EIO;
		goto engine_fault;
	}

	value = readl(dmx->regs + HISTB_CLEAR_CHANNEL_COMMAND);
	value &= ~(HISTB_CLEAR_CHANNEL_ID | HISTB_CLEAR_CHANNEL_START |
		   HISTB_CLEAR_CHANNEL_TYPE);
	value |= FIELD_PREP(HISTB_CLEAR_CHANNEL_ID, input->oq_id) |
		 FIELD_PREP(HISTB_CLEAR_CHANNEL_TYPE,
			    HISTB_CLEAR_CHANNEL_RECORD) |
			 HISTB_CLEAR_CHANNEL_START;
	writel(value, dmx->regs + HISTB_CLEAR_CHANNEL_COMMAND);

	for (attempt = 0; attempt < HISTB_DMX_FLUSH_POLL_ATTEMPTS;
	     attempt++) {
		value = readl(dmx->regs + HISTB_RAW_CLEAR_CHANNEL);
		if (value & HISTB_CLEAR_CHANNEL_DONE)
			break;
	}
	if (attempt == HISTB_DMX_FLUSH_POLL_ATTEMPTS) {
		input->clear_slow_completions++;
		ret = readl_poll_timeout(dmx->regs + HISTB_RAW_CLEAR_CHANNEL,
					 value,
					 value & HISTB_CLEAR_CHANNEL_DONE,
					 1, HISTB_DMX_CLEAR_TIMEOUT_US);
		if (ret)
			goto engine_timeout;
	}

	writel(HISTB_CLEAR_CHANNEL_DONE,
	       dmx->regs + HISTB_RAW_CLEAR_CHANNEL);
	if (readl(dmx->regs + HISTB_RAW_CLEAR_CHANNEL) &
	    HISTB_CLEAR_CHANNEL_DONE) {
		ret = -EIO;
		goto engine_fault;
	}

	ret = readl_poll_timeout(dmx->regs + HISTB_CLEAR_CHANNEL_COMMAND,
				 value, !(value & HISTB_CLEAR_CHANNEL_START),
				 1, HISTB_DMX_CLEAR_TIMEOUT_US);
	if (ret)
		goto engine_timeout;

	return 0;

engine_timeout:
	input->clear_timeouts++;
	ret = -ETIMEDOUT;
engine_fault:
	dmx->clear_engine_faulted = true;
	return ret;
}

int histb_dmx_flush_record_path_locked(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int id;
	int ret;

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		struct histb_dmx_channel *channel = &dmx->channels[id];

		if (!channel->used || channel->input != input->port)
			continue;
		ret = histb_dmx_flush_channel(dmx, id);
		if (ret) {
			input->flush_failures++;
			dev_warn_ratelimited(dmx->dev,
					     "input %u channel %u record flush timed out\n",
					     input->port, id);
			return ret;
		}
	}

	ret = histb_dmx_clear_record_oq(input);
	if (!ret)
		return 0;
	input->flush_failures++;
	if (ret == -ETIMEDOUT)
		dev_warn_ratelimited(dmx->dev,
				     "input %u record OQ clear timed out\n",
				     input->port);
	else
		dev_err_ratelimited(dmx->dev,
				    "input %u record OQ completion state did not clear\n",
				    input->port);
	return ret;
}

