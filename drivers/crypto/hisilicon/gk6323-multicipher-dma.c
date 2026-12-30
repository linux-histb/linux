// SPDX-License-Identifier: GPL-2.0-only
/* Memory copies through the GK6323 Multicipher SYMC channel. */

#include <linux/dmaengine.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "../../dma/virt-dma.h"
#include "gk6323-multicipher-internal.h"

struct mc_copy_desc {
	struct virt_dma_desc vd;
	dma_addr_t dst;
	dma_addr_t src;
	u32 len;
};

struct mc_copy {
	struct dma_device device;
	struct virt_dma_chan vc;
	struct work_struct work;
	struct mc_dev *mc;
	struct virt_dma_desc *active;
	dma_cookie_t failed;
};

static struct mc_copy *mc_to_copy(struct dma_chan *chan)
{
	return container_of(to_virt_chan(chan), struct mc_copy, vc);
}

static void mc_dma_free(struct virt_dma_desc *vd)
{
	dma_descriptor_unmap(&vd->tx);
	kfree(container_of(vd, struct mc_copy_desc, vd));
}

static struct dma_async_tx_descriptor *
mc_dma_prep(struct dma_chan *chan, dma_addr_t dst, dma_addr_t src, size_t len,
	    unsigned long flags)
{
	struct mc_copy *copy = mc_to_copy(chan);
	struct mc_copy_desc *desc;

	if (!len || len > SZ_2G || max(src, dst) > SZ_2G - len)
		return NULL;
	if (!READ_ONCE(copy->mc))
		return NULL;

	desc = kzalloc(sizeof(*desc), GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->dst = dst;
	desc->src = src;
	desc->len = len;

	return vchan_tx_prep(&copy->vc, &desc->vd, flags);
}

static void mc_dma_issue(struct dma_chan *chan)
{
	struct mc_copy *copy = mc_to_copy(chan);

	guard(spinlock_irqsave)(&copy->vc.lock);
	if (vchan_issue_pending(&copy->vc))
		schedule_work(&copy->work);
}

static void mc_dma_work(struct work_struct *work)
{
	struct mc_copy *copy = container_of(work, struct mc_copy, work);
	struct virt_dma_chan *vc = &copy->vc;
	struct mc_copy_desc *desc;
	struct virt_dma_desc *vd;
	u32 done = 0;
	int ret;

	scoped_guard(spinlock_irq, &vc->lock) {
		vd = vchan_next_desc(vc);
		if (!vd)
			return;
		list_del(&vd->node);
		copy->active = vd;
	}
	desc = container_of(vd, struct mc_copy_desc, vd);

	/* Bound each wait on the shared rings and yield between large chunks. */
	while (done < desc->len) {
		u32 n = min_t(u32, desc->len - done, SZ_1M);

		if (!READ_ONCE(copy->active))
			break;
		ret = mc_sym_copy(copy->mc, desc->dst + done, desc->src + done, n);
		if (ret)
			break;
		done += n;
	}
	dma_descriptor_unmap(&vd->tx);

	guard(spinlock_irq)(&vc->lock);
	if (copy->active) {
		if (done != desc->len) {
			copy->failed = vd->tx.cookie;
			vd->tx_result.result = DMA_TRANS_ABORTED;
			vd->tx_result.residue = desc->len - done;
		}
		copy->active = NULL;
		vchan_cookie_complete(vd);
	} else {
		vchan_terminate_vdesc(vd);
	}
	if (vchan_next_desc(vc))
		schedule_work(&copy->work);
}

static enum dma_status mc_dma_status(struct dma_chan *chan, dma_cookie_t cookie,
				     struct dma_tx_state *state)
{
	struct mc_copy *copy = mc_to_copy(chan);

	guard(spinlock_irqsave)(&copy->vc.lock);
	if (cookie == copy->failed)
		return DMA_ERROR;
	return dma_cookie_status(chan, cookie, state);
}

static int mc_dma_terminate(struct dma_chan *chan)
{
	struct mc_copy *copy = mc_to_copy(chan);
	LIST_HEAD(head);

	/* Only the worker may retire the descriptor still owned by hardware. */
	scoped_guard(spinlock_irqsave, &copy->vc.lock) {
		WRITE_ONCE(copy->active, NULL);
		vchan_get_all_descriptors(&copy->vc, &head);
	}
	vchan_dma_desc_free_list(&copy->vc, &head);
	return 0;
}

static void mc_dma_synchronize(struct dma_chan *chan)
{
	struct mc_copy *copy = mc_to_copy(chan);

	flush_work(&copy->work);
	vchan_synchronize(&copy->vc);
}

static void mc_dma_free_resources(struct dma_chan *chan)
{
	vchan_free_chan_resources(to_virt_chan(chan));
}

static void mc_dma_release(struct dma_device *device)
{
	kfree(container_of(device, struct mc_copy, device));
}

void mc_dma_quiesce(struct mc_dev *mc)
{
	disable_work_sync(&mc->copy->work);
}

void mc_dma_resume(struct mc_dev *mc)
{
	enable_and_queue_work(system_wq, &mc->copy->work);
}

void mc_dma_unregister(struct mc_dev *mc)
{
	struct mc_copy *copy = mc->copy;

	mc_dma_quiesce(mc);
	WRITE_ONCE(copy->mc, NULL);
	mc_dma_terminate(&copy->vc.chan);
	vchan_synchronize(&copy->vc);
	dma_async_device_unregister(&copy->device);
}

int mc_dma_register(struct mc_dev *mc)
{
	struct dma_device *device;
	struct mc_copy *copy;
	int ret;

	copy = kzalloc(sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	copy->mc = mc;
	INIT_WORK(&copy->work, mc_dma_work);
	device = &copy->device;
	device->dev = mc->dev;
	INIT_LIST_HEAD(&device->channels);
	dma_cap_set(DMA_MEMCPY, device->cap_mask);
	device->directions = BIT(DMA_MEM_TO_MEM);
	device->device_prep_dma_memcpy = mc_dma_prep;
	device->device_issue_pending = mc_dma_issue;
	device->device_tx_status = mc_dma_status;
	device->device_terminate_all = mc_dma_terminate;
	device->device_synchronize = mc_dma_synchronize;
	device->device_free_chan_resources = mc_dma_free_resources;
	device->device_release = mc_dma_release;

	copy->vc.desc_free = mc_dma_free;
	vchan_init(&copy->vc, device);

	ret = dma_async_device_register(device);
	if (ret) {
		kfree(copy);
		return ret;
	}
	mc->copy = copy;
	return 0;
}
