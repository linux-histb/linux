/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared VB2 DMA-contig buffer isolation helpers for physical-bypass HiSTB
 * media engines (JPGD, PNG, TDE).
 *
 * Pre-exports MMAP buffers under q->lock during .buf_init so vb2_dc_buf's
 * sgt_base cannot race concurrent VIDIOC_EXPBUF, discounts the internal
 * driver reference in memops->num_users to preserve V4L2_BUF_FLAG_MAPPED,
 * releases synchronously via __fput_sync() in .buf_cleanup so in-place
 * VIDIOC_REQBUFS(N) never doubles transient CMA usage, and allows engines
 * to hold or quarantine active physical DMA targets until hardware reset
 * confirms DMA is quiescent.
 */
#ifndef _HISTB_VB2_ISOLATED_H
#define _HISTB_VB2_ISOLATED_H

#include <linux/bug.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/fcntl.h>
#include <linux/file.h>
#include <linux/list.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <media/v4l2-dev.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

struct histb_vb2_isolated_buf {
	struct v4l2_m2m_buffer m2m;
	struct dma_buf *dbuf;
};

static inline struct histb_vb2_isolated_buf *
histb_vb2_to_isolated(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb),
			    struct histb_vb2_isolated_buf, m2m.vb);
}

static inline int histb_vb2_isolated_init(struct vb2_buffer *vb)
{
	struct histb_vb2_isolated_buf *buf;
	struct dma_buf *dbuf;

	if (vb->memory != VB2_MEMORY_MMAP)
		return 0;

	/*
	 * Export once under q->lock before userspace or workqueue jobs can see
	 * the buffer so vb2_dc_buf::sgt_base cannot race VIDIOC_EXPBUF.
	 */
	buf = histb_vb2_to_isolated(vb);
	dbuf = vb2_dma_contig_memops.get_dmabuf(vb, vb->planes[0].mem_priv,
						O_RDWR);
	if (IS_ERR(dbuf))
		return PTR_ERR(dbuf);
	if (!dbuf)
		return -ENOMEM;
	buf->dbuf = dbuf;
	return 0;
}

static inline void histb_vb2_isolated_cleanup(struct vb2_buffer *vb)
{
	struct histb_vb2_isolated_buf *buf = histb_vb2_to_isolated(vb);

	if (buf->dbuf) {
		/*
		 * Release synchronously so in-place VIDIOC_REQBUFS(N) drops
		 * the internal vb2_dc_buf ref before __vb2_free_mem() frees
		 * CMA; if an engine holds a quarantine ref, __fput_sync()
		 * only decrements f_ref and keeps the backing allocation pinned.
		 */
		__fput_sync(buf->dbuf->file);
		buf->dbuf = NULL;
	}
}

static inline int histb_vb2_isolated_hold(struct dma_buf **slot,
					  struct vb2_buffer *vb)
{
	struct histb_vb2_isolated_buf *buf = histb_vb2_to_isolated(vb);

	if (WARN_ON_ONCE(!buf->dbuf))
		return -EINVAL;
	get_dma_buf(buf->dbuf);
	*slot = buf->dbuf;
	return 0;
}

static inline void histb_vb2_isolated_retire(struct dma_buf **slot)
{
	if (*slot) {
		dma_buf_put(*slot);
		*slot = NULL;
	}
}

struct histb_vb2_pin {
	struct list_head list;
	struct dma_buf *dbuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	enum dma_data_direction dir;
};

/*
 * Pin before submission: neither allocation nor a second map is guaranteed
 * to succeed after a failed reset. A file reference alone cannot keep an
 * imported buffer stationary once VB2 drops its mapping.
 */
static inline struct histb_vb2_pin *
histb_dmabuf_pin(struct dma_buf *dbuf, struct device *dev, enum dma_data_direction dir)
{
	struct histb_vb2_pin *pin;
	int ret;

	if (!dbuf)
		return ERR_PTR(-EINVAL);
	pin = kzalloc(sizeof(*pin), GFP_KERNEL);
	if (!pin)
		return ERR_PTR(-ENOMEM);
	if (dev) {
		pin->dir = dir;
		pin->attach = dma_buf_attach(dbuf, dev);
		if (IS_ERR(pin->attach)) {
			ret = PTR_ERR(pin->attach);
			goto free_pin;
		}
		pin->sgt = dma_buf_map_attachment_unlocked(pin->attach, pin->dir);
		if (IS_ERR(pin->sgt)) {
			ret = PTR_ERR(pin->sgt);
			goto detach;
		}
		/* The attachment can outlive unbind if the last reset fails. */
		get_device(pin->attach->dev);
	}
	get_dma_buf(dbuf);
	pin->dbuf = dbuf;
	return pin;

detach:
	dma_buf_detach(dbuf, pin->attach);
free_pin:
	kfree(pin);
	return ERR_PTR(ret);
}

static inline void histb_dmabuf_unpin(struct histb_vb2_pin *pin)
{
	if (pin->attach) {
		struct device *dev = pin->attach->dev;

		dma_buf_unmap_attachment_unlocked(pin->attach, pin->sgt, pin->dir);
		dma_buf_detach(pin->dbuf, pin->attach);
		put_device(dev);
	}
	dma_buf_put(pin->dbuf);
	kfree(pin);
}

static inline int histb_vb2_isolated_pin(struct list_head *pins, struct vb2_buffer *vb)
{
	struct histb_vb2_isolated_buf *buf = histb_vb2_to_isolated(vb);
	bool imported = vb->memory == VB2_MEMORY_DMABUF;
	struct histb_vb2_pin *pin;

	if (imported)
		pin = histb_dmabuf_pin(vb->planes[0].dbuf, vb->vb2_queue->dev,
				       vb->vb2_queue->dma_dir);
	else
		pin = histb_dmabuf_pin(buf->dbuf, NULL, DMA_BIDIRECTIONAL);
	if (IS_ERR(pin))
		return PTR_ERR(pin);
	/* Physical bypass requires the same address as the VB2 mapping. */
	if (imported && sg_dma_address(pin->sgt->sgl) != vb2_dma_contig_plane_dma_addr(vb, 0)) {
		histb_dmabuf_unpin(pin);
		return -EINVAL;
	}
	list_add_tail(&pin->list, pins);
	return 0;
}

static inline void histb_vb2_isolated_unpin(struct list_head *pins)
{
	struct histb_vb2_pin *pin, *next;

	list_for_each_entry_safe(pin, next, pins, list) {
		list_del(&pin->list);
		histb_dmabuf_unpin(pin);
	}
}

/*
 * Publish only initialized M2M handles. Without vdev->lock, fh_lock protects
 * the queues only if v4l2_fh_del() precedes v4l2_m2m_ctx_release().
 */
static inline void histb_vb2_m2m_error_queues_if(struct video_device *vdev,
						 bool (*match)(struct vb2_queue *))
{
	struct v4l2_fh *fh;
	unsigned long flags;

	spin_lock_irqsave(&vdev->fh_lock, flags);
	list_for_each_entry(fh, &vdev->fh_list, list) {
		struct vb2_queue *src = v4l2_m2m_get_src_vq(fh->m2m_ctx);
		struct vb2_queue *dst = v4l2_m2m_get_dst_vq(fh->m2m_ctx);

		if (!match || match(src))
			vb2_queue_error(src);
		if (!match || match(dst))
			vb2_queue_error(dst);
	}
	spin_unlock_irqrestore(&vdev->fh_lock, flags);
}

#define histb_vb2_m2m_error_streaming_queues(vdev) \
	histb_vb2_m2m_error_queues_if((vdev), vb2_is_streaming)

static inline void histb_vb2_m2m_error_queues(struct video_device *vdev)
{
	lockdep_assert_held(vdev->lock);
	histb_vb2_m2m_error_queues_if(vdev, NULL);
}

static inline void histb_vb2_m2m_unregister(struct video_device *vdev)
{
	lockdep_assert_held(vdev->lock);
	video_unregister_device(vdev);
	histb_vb2_m2m_error_queues(vdev);
}

static unsigned int histb_vb2_isolated_num_users(void *buf_priv)
{
	unsigned int users = vb2_dma_contig_memops.num_users(buf_priv);

	/* Discount the driver's own .buf_init pre-exported dbuf reference. */
	return users > 1 ? users - 1 : users;
}

static inline void histb_vb2_isolated_memops_init(struct vb2_mem_ops *ops)
{
	*ops = vb2_dma_contig_memops;
	ops->num_users = histb_vb2_isolated_num_users;
}

#endif /* _HISTB_VB2_ISOLATED_H */
