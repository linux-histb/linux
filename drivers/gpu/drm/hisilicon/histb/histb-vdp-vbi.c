// SPDX-License-Identifier: GPL-2.0-only
/* GK6323 SDATE sliced VBI output. The DRM connector owns the TV standard. */
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <drm/drm_drv.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_vblank.h>

#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include "histb-vdp-internal.h"

#define SDATE_TTX_LINES		0xce1c
#define SDATE_TTX_START		0xce20
#define SDATE_TTX_END		0xce24
#define SDATE_TTX_CTRL		0xce28
#define SDATE_TTX_READY		BIT(31)
#define SDATE_TTX_PAL		BIT(8)
#define SDATE_CC_LINES		0xce2c
#define SDATE_CC_DATA		0xce30
#define SDATE_WSS		0xce3c
#define SDATE_TTX_LINES_EXT	0xce50
#define SDATE_TTX_MASK		0xce80
#define SDATE_TTX_CLEAR		0xce84

#define TTX_STEP		176
#define TTX_LINES		32
#define TTX_BANK_SIZE		(TTX_STEP * TTX_LINES)

struct gk6323_vbi_frame {
	u32 cc_lines;
	u32 cc_data;
	u32 wss;
	u32 ttx_lines;
	u32 ttx_count;
};

enum gk6323_vbi_state {
	VBI_OFF,
	VBI_IDLE,
	VBI_QUEUED,
};

struct gk6323_vbi {
	struct v4l2_device media;
	struct video_device node;
	struct histb_vdp *vdp;
	struct mutex lock; /* Serializes writers, format changes and the TV standard. */
	struct v4l2_sliced_vbi_format format;
	v4l2_std_id standard;

	/* Writers take lock before irq_lock. Only the IRQ consumes a queued frame. */
	wait_queue_head_t wait;
	enum gk6323_vbi_state state;
	struct gk6323_vbi_frame pending;
	u8 *packets;
	dma_addr_t dma;
	unsigned int bank;
};

static void gk6323_vbi_format(struct v4l2_sliced_vbi_format *fmt, bool pal)
{
	u16 requested = fmt->service_set;
	unsigned int field, line;

	fmt->io_size = 0;
	fmt->service_set = 0;
	memset(fmt->reserved, 0, sizeof(fmt->reserved));
	for (field = 0; field < 2; field++) {
		for (line = 0; line < 24; line++) {
			u16 service = 0;

			if (!pal && line == 21)
				service = V4L2_SLICED_CAPTION_525;
			if (pal && line >= 7 && line <= 22)
				service = V4L2_SLICED_TELETEXT_B;
			if (pal && !field && line == 23)
				service = V4L2_SLICED_WSS_625;
			service &= requested ?: fmt->service_lines[field][line];
			fmt->service_lines[field][line] = service;
			fmt->service_set |= service;
			if (service)
				fmt->io_size += sizeof(struct v4l2_sliced_vbi_data);
		}
	}
}

/* The SDATE reader takes one little-endian word per 16-byte DMA beat. */
static int gk6323_vbi_pack(const struct v4l2_sliced_vbi_format *fmt,
			   const struct v4l2_sliced_vbi_data *data, size_t count,
			   struct gk6323_vbi_frame *frame, u8 *bank)
{
	unsigned int previous = 0;
	size_t i;

	for (i = 0; i < count; i++) {
		const struct v4l2_sliced_vbi_data *d = &data[i];
		unsigned int pos = d->field * 24 + d->line;
		u16 word = get_unaligned_le16(d->data);
		unsigned int j;
		u8 *packet;

		if (d->field > 1 || d->line >= 24 || pos <= previous ||
		    !fmt->service_lines[d->field][d->line] ||
		    (d->id && d->id != fmt->service_lines[d->field][d->line]))
			return -EINVAL;
		previous = pos;
		switch (d->id) {
		case V4L2_SLICED_CAPTION_525:
			frame->cc_lines |= d->field ? BIT(20) | 284 : BIT(21) | (21 << 10);
			frame->cc_data |= (u32)word << (d->field ? 0 : 16);
			break;
		case V4L2_SLICED_WSS_625:
			frame->wss = BIT(14) | (word & GENMASK(13, 0));
			break;
		case V4L2_SLICED_TELETEXT_B:
			frame->ttx_lines |= BIT((d->field ? 0 : 16) + d->line - 7);
			packet = bank + TTX_STEP * frame->ttx_count++;
			for (j = 0; j < 40; j += 4)
				memcpy(packet + 4 * j, d->data + j, 4);
			memcpy(packet + 160, d->data + 40, 2);
			break;
		}
	}
	return 0;
}

static int gk6323_vbi_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "histb-vdp");
	strscpy(cap->card, video_devdata(file)->name);
	return 0;
}

static int gk6323_vbi_cap(struct file *file, void *priv, struct v4l2_sliced_vbi_cap *cap)
{
	struct gk6323_vbi *vbi = video_drvdata(file);
	struct v4l2_sliced_vbi_format fmt = { .service_set = U16_MAX };

	if (cap->type != V4L2_BUF_TYPE_SLICED_VBI_OUTPUT)
		return -EINVAL;
	gk6323_vbi_format(&fmt, vbi->standard & V4L2_STD_625_50);
	memcpy(cap->service_lines, fmt.service_lines, sizeof(cap->service_lines));
	cap->service_set = fmt.service_set;
	return 0;
}

static int gk6323_vbi_get(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	f->fmt.sliced = vbi->format;
	return 0;
}

static int gk6323_vbi_try(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	gk6323_vbi_format(&f->fmt.sliced, vbi->standard & V4L2_STD_625_50);
	return 0;
}

static int gk6323_vbi_set(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	if (READ_ONCE(vbi->state) == VBI_QUEUED)
		return -EBUSY;
	gk6323_vbi_try(file, priv, f);
	vbi->format = f->fmt.sliced;
	return 0;
}

static int gk6323_vbi_get_std(struct file *file, void *priv, v4l2_std_id *standard)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	*standard = vbi->standard;
	return 0;
}

static int gk6323_vbi_set_std(struct file *file, void *priv, v4l2_std_id standard)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	return standard & vbi->standard ? 0 : -EINVAL;
}

static const struct v4l2_ioctl_ops gk6323_vbi_ioctls = {
	.vidioc_querycap = gk6323_vbi_querycap,
	.vidioc_g_sliced_vbi_cap = gk6323_vbi_cap,
	.vidioc_g_fmt_sliced_vbi_out = gk6323_vbi_get,
	.vidioc_try_fmt_sliced_vbi_out = gk6323_vbi_try,
	.vidioc_s_fmt_sliced_vbi_out = gk6323_vbi_set,
	.vidioc_g_std = gk6323_vbi_get_std,
	.vidioc_s_std = gk6323_vbi_set_std,
};

static __poll_t gk6323_vbi_poll(struct file *file, poll_table *wait)
{
	struct gk6323_vbi *vbi = video_drvdata(file);

	poll_wait(file, &vbi->wait, wait);
	switch (READ_ONCE(vbi->state)) {
	case VBI_OFF:
		return EPOLLERR;
	case VBI_IDLE:
		return EPOLLOUT | EPOLLWRNORM;
	default:
		return 0;
	}
}

static bool gk6323_vbi_queued(struct gk6323_vbi *vbi)
{
	/* Acquire the free DMA bank published at vblank. */
	return smp_load_acquire(&vbi->state) == VBI_QUEUED;
}

static ssize_t gk6323_vbi_write(struct file *file, const char __user *buf,
				size_t len, loff_t *off)
{
	struct gk6323_vbi *vbi = video_drvdata(file);
	struct gk6323_vbi_frame frame = { };
	struct v4l2_sliced_vbi_data *data __free(kfree) = NULL;
	int ret;

	if (!len)
		return 0;
	if (len % sizeof(*data) || len > (TTX_LINES + 1) * sizeof(*data))
		return -EINVAL;
	data = memdup_user(buf, len);
	if (IS_ERR(data))
		return PTR_ERR(data);

	guard(mutex)(&vbi->lock);
	if (READ_ONCE(vbi->state) == VBI_OFF)
		return -ENOLINK;
	if (len > vbi->format.io_size)
		return -EINVAL;
	if (gk6323_vbi_queued(vbi)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible_timeout(vbi->wait,
						       !gk6323_vbi_queued(vbi),
						       msecs_to_jiffies(120));
		if (ret <= 0)
			return ret ?: -ETIMEDOUT;
	}
	ret = gk6323_vbi_pack(&vbi->format, data, len / sizeof(*data), &frame,
			      vbi->packets + vbi->bank * TTX_BANK_SIZE);
	if (ret)
		return ret;
	scoped_guard(spinlock_irqsave, &vbi->vdp->irq_lock) {
		vbi->pending = frame;
		WRITE_ONCE(vbi->state, VBI_QUEUED);
	}
	return len;
}

static const struct v4l2_file_operations gk6323_vbi_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = v4l2_fh_release,
	.unlocked_ioctl = video_ioctl2,
	.write = gk6323_vbi_write,
	.poll = gk6323_vbi_poll,
};

static void gk6323_vbi_release(struct video_device *node)
{
	struct gk6323_vbi *vbi = video_get_drvdata(node);

	drm_dev_put(&vbi->vdp->drm);
}

static void gk6323_vbi_unregister(void *data)
{
	struct gk6323_vbi *vbi = data;

	video_unregister_device(&vbi->node);
	v4l2_device_unregister(&vbi->media);
}

int gk6323_vbi_init(struct histb_vdp *vdp)
{
	struct drm_device *drm = &vdp->drm;
	struct gk6323_vbi *vbi;
	struct video_device *node;
	int ret;

	if (!vdp->cvbs)
		return 0;
	vbi = drmm_kzalloc(drm, sizeof(*vbi), GFP_KERNEL);
	if (!vbi)
		return -ENOMEM;
	vbi->packets = dmam_alloc_coherent(drm->dev, 2 * TTX_BANK_SIZE, &vbi->dma, GFP_KERNEL);
	if (!vbi->packets)
		return -ENOMEM;
	if (!histb_vdp_dma_address_valid(vdp, vbi->dma, 2 * TTX_BANK_SIZE))
		return -ERANGE;
	mutex_init(&vbi->lock);
	init_waitqueue_head(&vbi->wait);
	vbi->vdp = vdp;
	vbi->standard = (vdp->cvbs->standards & V4L2_STD_PAL) ?: V4L2_STD_NTSC_M;
	node = &vbi->node;
	strscpy(node->name, "GK6323 SDATE");
	node->v4l2_dev = &vbi->media;
	node->fops = &gk6323_vbi_fops;
	node->ioctl_ops = &gk6323_vbi_ioctls;
	node->release = gk6323_vbi_release;
	node->lock = &vbi->lock;
	node->vfl_dir = VFL_DIR_TX;
	node->tvnorms = vdp->cvbs->standards;
	node->device_caps = V4L2_CAP_SLICED_VBI_OUTPUT | V4L2_CAP_READWRITE;
	video_set_drvdata(node, vbi);
	ret = v4l2_device_register(drm->dev, &vbi->media);
	if (ret)
		return ret;
	drm_dev_get(drm);
	ret = video_register_device(node, VFL_TYPE_VBI, -1);
	if (ret) {
		drm_dev_put(drm);
		v4l2_device_unregister(&vbi->media);
		return ret;
	}
	vdp->cvbs->vbi = vbi;
	return devm_add_action_or_reset(drm->dev, gk6323_vbi_unregister, vbi);
}

void gk6323_vbi_enable(struct histb_vdp *vdp)
{
	struct gk6323_vbi *vbi = vdp->cvbs->vbi;

	if (!vbi || drm_crtc_vblank_get(&vdp->pipe.crtc))
		return;

	guard(mutex)(&vbi->lock);
	vbi->standard = vbi->node.tvnorms &
			(vdp->display_height == 576 ? V4L2_STD_PAL : V4L2_STD_NTSC_M);
	vbi->format.service_set = U16_MAX;
	gk6323_vbi_format(&vbi->format, vbi->standard & V4L2_STD_625_50);
	writel(1, vdp->base + SDATE_TTX_MASK);
	writel(1, vdp->base + SDATE_TTX_CLEAR);
	writel(0, vdp->base + SDATE_TTX_LINES_EXT);
	scoped_guard(spinlock_irqsave, &vdp->irq_lock)
		WRITE_ONCE(vbi->state, VBI_IDLE);
	wake_up_interruptible(&vbi->wait);
}

void gk6323_vbi_disable(struct histb_vdp *vdp)
{
	struct gk6323_vbi *vbi = vdp->cvbs->vbi;

	if (!vbi)
		return;
	guard(mutex)(&vbi->lock);
	scoped_guard(spinlock_irqsave, &vdp->irq_lock) {
		if (vbi->state == VBI_OFF)
			return;
		WRITE_ONCE(vbi->state, VBI_OFF);
		vbi->pending = (struct gk6323_vbi_frame) { };
		writel(0, vdp->base + SDATE_TTX_LINES);
		writel(0, vdp->base + SDATE_CC_LINES);
		writel(0, vdp->base + SDATE_WSS);
	}
	drm_crtc_vblank_put(&vdp->pipe.crtc);
	wake_up_interruptible(&vbi->wait);
}

void gk6323_vbi_vblank(struct histb_vdp *vdp)
{
	struct gk6323_vbi *vbi = vdp->cvbs->vbi;
	struct gk6323_vbi_frame *f;
	void __iomem *base = vdp->base;
	u32 addr;

	lockdep_assert_held(&vdp->irq_lock);
	if (!vbi || vbi->state == VBI_OFF)
		return;

	f = &vbi->pending;
	if (vbi->state != VBI_QUEUED) {
		/* WSS persists. Never repeat a caption across a missed frame. */
		if (f->cc_lines) {
			writel(0, base + SDATE_CC_LINES);
			f->cc_lines = 0;
		}
		return;
	}
	if (f->ttx_count && (readl(base + SDATE_TTX_CTRL) & SDATE_TTX_READY))
		return;

	writel(f->cc_data, base + SDATE_CC_DATA);
	writel(f->cc_lines, base + SDATE_CC_LINES);
	writel(f->wss, base + SDATE_WSS);
	if (f->ttx_count) {
		addr = lower_32_bits(vbi->dma + vbi->bank * TTX_BANK_SIZE);
		writel(f->ttx_lines, base + SDATE_TTX_LINES);
		writel(addr, base + SDATE_TTX_START);
		writel(addr + (f->ttx_count - 1) * TTX_STEP, base + SDATE_TTX_END);
		writel(SDATE_TTX_READY | SDATE_TTX_PAL | TTX_STEP, base + SDATE_TTX_CTRL);
		vbi->bank ^= 1;
	}
	/* Publish the inactive bank before admitting the next writer. */
	smp_store_release(&vbi->state, VBI_IDLE);
	wake_up_interruptible(&vbi->wait);
}
