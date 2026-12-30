/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VENC_MEM_H
#define HISTB_VENC_MEM_H

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-memops.h>

#include "histb-venc-internal.h"

/*
 * The reserved DMA pool belongs to the V4L2 device. Queue teardown, VMA
 * close and dma-buf release can happen in any order, including after unbind.
 * All three must share the final put, which dma-contig keeps private.
 */
struct histb_venc_plane {
	struct histb_venc_dev *venc;
	void *cpu;
	dma_addr_t dma;
	size_t size;
	refcount_t refs;
	struct vb2_vmarea_handler handler;
	void *import;
};

static void histb_venc_plane_put(void *priv)
{
	struct histb_venc_plane *plane = priv;

	if (!refcount_dec_and_test(&plane->refs))
		return;
	dma_free_coherent(plane->venc->dev, plane->size, plane->cpu, plane->dma);
	v4l2_device_put(&plane->venc->v4l2_dev);
	kfree(plane);
}

static void *histb_venc_plane_alloc(struct vb2_buffer *vb, struct device *dev,
				    unsigned long size)
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct histb_venc_plane *plane;

	size = PAGE_ALIGN(size);
	if (!size)
		return ERR_PTR(-EINVAL);

	plane = kzalloc(sizeof(*plane), GFP_KERNEL);
	if (!plane)
		return ERR_PTR(-ENOMEM);
	plane->cpu = dma_alloc_coherent(dev, size, &plane->dma, GFP_KERNEL);
	if (!plane->cpu) {
		kfree(plane);
		return ERR_PTR(-ENOMEM);
	}

	plane->venc = ctx->venc;
	v4l2_device_get(&plane->venc->v4l2_dev);
	plane->size = size;
	refcount_set(&plane->refs, 1);
	plane->handler.refcount = &plane->refs;
	plane->handler.put = histb_venc_plane_put;
	plane->handler.arg = plane;
	return plane;
}

static int histb_venc_plane_mmap(void *priv, struct vm_area_struct *vma)
{
	struct histb_venc_plane *plane = priv;
	int ret;

	/* VB2 clears its buffer selector, while dma-buf supplies a page offset. */
	ret = dma_mmap_coherent(plane->venc->dev, vma, plane->cpu, plane->dma, plane->size);
	if (ret)
		return ret;
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_private_data = &plane->handler;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_ops->open(vma);
	return 0;
}

static struct sg_table *histb_venc_export_map(struct dma_buf_attachment *attach,
					       enum dma_data_direction dir)
{
	struct histb_venc_plane *plane = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = dma_get_sgtable(plane->venc->dev, sgt, plane->cpu, plane->dma, plane->size);
	if (ret)
		goto free_sgt;
	ret = dma_map_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (!ret)
		return sgt;

	sg_free_table(sgt);
free_sgt:
	kfree(sgt);
	return ERR_PTR(ret);
}

static void histb_venc_export_unmap(struct dma_buf_attachment *attach,
				    struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

static int histb_venc_export_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	return histb_venc_plane_mmap(dbuf->priv, vma);
}

static int histb_venc_export_vmap(struct dma_buf *dbuf, struct iosys_map *map)
{
	struct histb_venc_plane *plane = dbuf->priv;

	iosys_map_set_vaddr(map, plane->cpu);
	return 0;
}

static void histb_venc_export_release(struct dma_buf *dbuf)
{
	histb_venc_plane_put(dbuf->priv);
}

static const struct dma_buf_ops histb_venc_export_ops = {
	.map_dma_buf = histb_venc_export_map,
	.unmap_dma_buf = histb_venc_export_unmap,
	.mmap = histb_venc_export_mmap,
	.vmap = histb_venc_export_vmap,
	.release = histb_venc_export_release,
};

static struct dma_buf *histb_venc_plane_export(struct vb2_buffer *vb, void *priv,
					       unsigned long flags)
{
	struct histb_venc_plane *plane = priv;
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct dma_buf *dbuf;

	info.ops = &histb_venc_export_ops;
	info.size = plane->size;
	info.flags = flags;
	info.priv = plane;
	dbuf = dma_buf_export(&info);
	if (!IS_ERR(dbuf))
		refcount_inc(&plane->refs);
	return dbuf;
}

/* Imported buffers remain owned and mapped by dma-contig. */
static void *histb_venc_import_attach(struct vb2_buffer *vb, struct device *dev,
				      struct dma_buf *dbuf, unsigned long size)
{
	struct histb_venc_plane *plane;
	void *import;

	plane = kzalloc(sizeof(*plane), GFP_KERNEL);
	if (!plane)
		return ERR_PTR(-ENOMEM);
	import = vb2_dma_contig_memops.attach_dmabuf(vb, dev, dbuf, size);
	if (IS_ERR(import)) {
		kfree(plane);
		return import;
	}
	plane->import = import;
	return plane;
}

static void histb_venc_import_detach(void *priv)
{
	struct histb_venc_plane *plane = priv;

	vb2_dma_contig_memops.detach_dmabuf(plane->import);
	kfree(plane);
}

static int histb_venc_map_contiguous(void *import)
{
	int ret = vb2_dma_contig_memops.map_dmabuf(import);

	return ret == -EFAULT ? -EINVAL : ret;
}

static int histb_venc_import_map(void *priv)
{
	struct histb_venc_plane *plane = priv;

	return histb_venc_map_contiguous(plane->import);
}

static void histb_venc_import_unmap(void *priv)
{
	struct histb_venc_plane *plane = priv;

	vb2_dma_contig_memops.unmap_dmabuf(plane->import);
}

/*
 * VB2 maps the first plane before it detects a shared dma-buf. At buf_init
 * both lengths (including data_offset) are known. If chroma extends further,
 * keep the mapping that dma-contig validated for the larger DMA prefix.
 */
static int histb_venc_buf_init(struct vb2_buffer *vb)
{
	struct histb_venc_plane *plane;
	struct vb2_plane *chroma;
	void *import;
	int ret;

	if (vb->memory != VB2_MEMORY_DMABUF || vb->num_planes != 2)
		return 0;

	chroma = &vb->planes[1];
	if (!chroma->dbuf_duplicated || chroma->length <= vb->planes[0].length)
		return 0;
	if (chroma->length > chroma->dbuf->size)
		return -EINVAL;

	plane = chroma->mem_priv;
	import = vb2_dma_contig_memops.attach_dmabuf(vb, vb->vb2_queue->dev,
						     chroma->dbuf, chroma->length);
	if (IS_ERR(import))
		return PTR_ERR(import);
	ret = histb_venc_map_contiguous(import);
	if (ret) {
		vb2_dma_contig_memops.detach_dmabuf(import);
		return ret;
	}

	histb_venc_import_unmap(plane);
	vb2_dma_contig_memops.detach_dmabuf(plane->import);
	plane->import = import;
	return 0;
}

static void histb_venc_plane_prepare(void *priv)
{
	struct histb_venc_plane *plane = priv;

	if (plane->import)
		vb2_dma_contig_memops.prepare(plane->import);
}

static void histb_venc_plane_finish(void *priv)
{
	struct histb_venc_plane *plane = priv;

	if (plane->import)
		vb2_dma_contig_memops.finish(plane->import);
}

static unsigned int histb_venc_plane_users(void *priv)
{
	struct histb_venc_plane *plane = priv;

	return plane->import ? vb2_dma_contig_memops.num_users(plane->import) :
			       refcount_read(&plane->refs);
}

static void *histb_venc_plane_cookie(struct vb2_buffer *vb, void *priv)
{
	struct histb_venc_plane *plane = priv;

	return plane->import ? vb2_dma_contig_memops.cookie(vb, plane->import) : &plane->dma;
}

static void *histb_venc_plane_vaddr(struct vb2_buffer *vb, void *priv)
{
	struct histb_venc_plane *plane = priv;

	return plane->import ? vb2_dma_contig_memops.vaddr(vb, plane->import) : plane->cpu;
}

static const struct vb2_mem_ops histb_venc_memops = {
	.alloc = histb_venc_plane_alloc,
	.put = histb_venc_plane_put,
	.get_dmabuf = histb_venc_plane_export,
	.mmap = histb_venc_plane_mmap,
	.prepare = histb_venc_plane_prepare,
	.finish = histb_venc_plane_finish,
	.attach_dmabuf = histb_venc_import_attach,
	.detach_dmabuf = histb_venc_import_detach,
	.map_dmabuf = histb_venc_import_map,
	.unmap_dmabuf = histb_venc_import_unmap,
	.num_users = histb_venc_plane_users,
	.cookie = histb_venc_plane_cookie,
	.vaddr = histb_venc_plane_vaddr,
};

#endif /* HISTB_VENC_MEM_H */
