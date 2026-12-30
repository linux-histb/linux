// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB demultiplexer stream lifecycle, DVB feeds, ring draining,
 * and threaded IRQ handling.
 */
#include <linux/io.h>

#include "histb-dmx-internal.h"

static void histb_dmx_start_stream(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	u32 bit = BIT(input->oq_id);
	u32 value;

	histb_dmx_update_bits(dmx, HISTB_FQ_ENABLE0, BIT(input->fq_id), 0);
	histb_dmx_update_bits(dmx, HISTB_OQ_ENABLE0, bit, 0);
	histb_dmx_set_oq_irq(input, false);

	histb_dmx_init_descriptors(input);
	histb_dmx_sync_record_mode_locked(input);

	writel(HISTB_FQ_ALMOST_FULL << 24,
	       dmx->regs + HISTB_FQ_WORD0(input->fq_id));
	writel(0, dmx->regs + HISTB_FQ_WORD1(input->fq_id));
	writel(input->fq_depth << 16 | input->fq_write,
	       dmx->regs + HISTB_FQ_WORD2(input->fq_id));
	writel(lower_32_bits(input->fq_dma),
	       dmx->regs + HISTB_FQ_WORD3(input->fq_id));

	writel(0, dmx->regs + HISTB_OQ_WORD0(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD1(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD2(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD3(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD4(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD5(input->oq_id));
	value = HISTB_OQ_IRQ_THRESHOLD << 26 |
		input->oq_depth << 16 |
		HISTB_OQ_ALMOST_FULL << 8 | input->fq_id;
	writel(value, dmx->regs + HISTB_OQ_WORD6(input->oq_id));
	writel(lower_32_bits(input->oq_dma),
	       dmx->regs + HISTB_OQ_WORD7(input->oq_id));

	if (dmx->soc->oq_smmu_bypass_active_high) {
		/*
		 * On GK6323 (Ref802 DmxHalDisableOQMmu @ 0xc089d0f0), setting
		 * BIT(oq) in +0xcf30 bypasses/disables per-OQ SMMU translation
		 * for physical DMA; do not strobe +0xcf10 (DmxHalEnableOQMmu).
		 */
		histb_dmx_update_bits(dmx, HISTB_ENA_OQ_SMMU0, bit, bit);
	} else {
		histb_dmx_update_bits(dmx, HISTB_ENA_OQ_SMMU0, bit, 0);
		writel(bit, dmx->regs + HISTB_CLR_OQ_SMMU0);
	}
	writel(BIT(input->fq_id), dmx->regs + HISTB_RAW_FQ_CHANNEL0);
	histb_dmx_update_bits(dmx, HISTB_ENA_FQ_CHANNEL0,
			      BIT(input->fq_id), BIT(input->fq_id));
	/* Clear stale OQ state and arm it before hardware can produce data. */
	input->running = true;
	histb_dmx_set_oq_irq(input, true);
	histb_dmx_update_bits(dmx, HISTB_FQ_ENABLE0, BIT(input->fq_id),
			      BIT(input->fq_id));
	histb_dmx_update_bits(dmx, HISTB_OQ_ENABLE0, bit, bit);

	/*
	 * Enabling FQ/OQ reloads the PID table and resets PID_CTRL.CW_INDEX to
	 * 0 while keeping DESCRAMBLE set. Re-apply CA slot bindings for active
	 * channels on this input so multi-tuner hardware descrambling uses the
	 * intended key groups.
	 */
	if (input->descrambled_record_mode) {
		unsigned int id;

		for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
			struct histb_dmx_channel *ch = &dmx->channels[id];
			int idx, slot;

			if (!ch->used || ch->input != input->port)
				continue;
			idx = input->ca_pid_slot[ch->pid];
			slot = idx >= 0 ? input->ca_slot_hw[idx] : -1;
			if (slot >= 0)
				histb_dmx_set_channel_ca_locked(input, id, slot);
		}
	}

	if (input->ram) {
		histb_dmx_ram_start(input);
		schedule_delayed_work(&dmx->partial_work,
				      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
	} else {
		histb_dmx_set_dummy_sync(input, true);
	}
}

static void histb_dmx_fail_buffer(struct dvb_ringbuffer *ring, struct dvb_vb2_ctx *ctx)
{
	WRITE_ONCE(ring->error, -EIO);
	wake_up_interruptible(&ring->queue);
	/* The DVB streaming helper is private to dvb-core. */
	if (IS_ENABLED(CONFIG_DVB_MMAP) && vb2_is_streaming(&ctx->vb_q))
		vb2_queue_error(&ctx->vb_q);
}

static bool histb_dmx_filter_active(const struct dmxdev_filter *filter)
{
	return filter->state >= DMXDEV_STATE_GO;
}

bool histb_dmx_has_active_readers(struct histb_dmx_input *input)
{
	struct dmxdev *dmxdev = &input->dmxdev;
	unsigned int i;

	lockdep_assert_held(&input->lock);
	if (input->feed_count)
		return true;
	if (!input->dmxdev_registered)
		return false;

	/* A shared section filter can remain GO after its feed failed to restart. */
	guard(spinlock_irqsave)(&dmxdev->lock);
	if (READ_ONCE(dmxdev->dvr_buffer.data))
		return true;
	for (i = 0; i < dmxdev->filternum; i++)
		if (histb_dmx_filter_active(&dmxdev->filter[i]))
			return true;
	return false;
}

void histb_dmx_report_queue_error(struct histb_dmx_input *input)
{
	struct dmxdev *dmxdev = &input->dmxdev;
	enum histb_dmx_hw_state state = READ_ONCE(input->dmx->hw_state);
	unsigned long flags;
	unsigned int i;

	if (!input->dmxdev_registered)
		return;

	/* A blocked read or DQBUF can hold the filter and dmxdev mutexes. */
	spin_lock_irqsave(&dmxdev->lock, flags);
	if (state == HISTB_DMX_HW_REMOVED)
		WRITE_ONCE(dmxdev->exit, true);
	histb_dmx_fail_buffer(&dmxdev->dvr_buffer, &dmxdev->dvr_vb2_ctx);
	for (i = 0; i < dmxdev->filternum; i++) {
		struct dmxdev_filter *filter = &dmxdev->filter[i];

		if (filter->state == DMXDEV_STATE_FREE ||
		    (state == HISTB_DMX_HW_READY && !histb_dmx_filter_active(filter)))
			continue;
		histb_dmx_fail_buffer(&filter->buffer, &filter->vb2_ctx);
	}
	spin_unlock_irqrestore(&dmxdev->lock, flags);
}

static void histb_dmx_fault_queue(struct histb_dmx_input *input)
{
	input->queue_faulted = true;
	histb_dmx_report_queue_error(input);
}

static void histb_dmx_reset_queue_fault(struct histb_dmx_input *input)
{
	if (input->flush_faulted)
		return;

	input->queue_faulted = false;
	input->queue_recovery_attempts = 0;
}

static void histb_dmx_halt_stream(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	u32 bit = BIT(input->oq_id);

	if (input->ram)
		histb_dmx_ram_stop(input);
	else
		histb_dmx_log_stream_state(input);
	input->running = false;
	histb_dmx_set_oq_irq(input, false);
	if (!input->ram)
		histb_dmx_set_dummy_sync(input, false);
	histb_dmx_update_bits(dmx, HISTB_ENA_FQ_CHANNEL0,
			      BIT(input->fq_id), 0);
	writel(BIT(input->fq_id), dmx->regs + HISTB_RAW_FQ_CHANNEL0);
	histb_dmx_update_bits(dmx, HISTB_FQ_ENABLE0, BIT(input->fq_id), 0);
	histb_dmx_update_bits(dmx, HISTB_OQ_ENABLE0, bit, 0);
}

static int histb_dmx_clear_stream(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	u32 bit = BIT(input->oq_id);

	/* Match DmxFqStop() and DmxOqStop() before clearing record ownership. */
	histb_dmx_update_bits(dmx, HISTB_ENA_OQ_SMMU0, bit, bit);
	writel(0, dmx->regs + HISTB_FQ_WORD0(input->fq_id));
	writel(0, dmx->regs + HISTB_FQ_WORD1(input->fq_id));
	writel(0, dmx->regs + HISTB_FQ_WORD2(input->fq_id));
	writel(0, dmx->regs + HISTB_FQ_WORD3(input->fq_id));
	writel(0, dmx->regs + HISTB_OQ_INTERRUPT_COUNT(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD0(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD1(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD2(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD3(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD4(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD5(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD6(input->oq_id));
	writel(0, dmx->regs + HISTB_OQ_WORD7(input->oq_id));
	histb_dmx_set_record(input, false, 0);
	input->record_enabled = false;
	if (histb_dmx_flush_record_path_locked(input)) {
		input->flush_faulted = true;
		histb_dmx_fault_queue(input);
		return -EIO;
	}

	return 0;
}

int histb_dmx_stop_stream(struct histb_dmx_input *input)
{
	histb_dmx_halt_stream(input);
	return histb_dmx_clear_stream(input);
}

int histb_dmx_update_stream_mode_locked(struct histb_dmx_input *input)
{
	bool hardware_ca = histb_dmx_uses_hardware_ca_locked(input);
	bool select_pid = histb_dmx_select_pid(input);
	bool descramble = hardware_ca && select_pid;

	if (input->demux.dmx.frontend != &input->hw_frontend)
		return 0;
	if (hardware_ca && !select_pid)
		return -EBUSY;

	if (!input->running) {
		if (input->queue_faulted)
			return -EIO;
		histb_dmx_start_stream(input);
		return 0;
	}

	if (input->record_enabled &&
	    input->selected_pid_mode == select_pid &&
	    input->descrambled_record_mode == descramble)
		return 0;

	if (histb_dmx_stop_stream(input))
		return -EIO;
	histb_dmx_start_stream(input);

	return 0;
}

static int histb_dmx_bind_feed_locked(struct histb_dmx_input *input,
				      struct dvb_demux_feed *feed)
{
	struct histb_dmx *dmx = input->dmx;
	int ret;

	if (input->queue_faulted)
		return -EIO;

	if (feed->pid == DMX_MAX_PID) {
		if (histb_dmx_uses_hardware_ca_locked(input))
			return -EBUSY;
		input->all_pid_count++;
	} else if (input->software_feed_count) {
		if (input->ca_pid_slot[feed->pid] >= 0)
			return -ENOSPC;
		__set_bit(feed->index, input->software_feeds);
		input->software_feed_count++;
	} else if (input->hardware_pid_filtering) {
		if (input->all_pid_count && input->ca_pid_slot[feed->pid] >= 0)
			return -EBUSY;
		ret = histb_dmx_get_channel_locked(input, feed->pid);
		if (ret == -ENOSPC && !histb_dmx_uses_hardware_ca_locked(input) &&
		    input->ca_pid_slot[feed->pid] < 0) {
			__set_bit(feed->index, input->software_feeds);
			input->software_feed_count++;
			dev_warn_ratelimited(dmx->dev,
					     "input %u exhausted shared PID channels; using ALL_TS fallback\n",
					     input->port);
		} else if (ret) {
			return ret;
		}
	}

	/* ALL_TS-only inputs share the recording path without owning PID channels. */
	input->bound_feed_count++;
	return 0;
}

static int histb_dmx_unbind_feed_locked(struct histb_dmx_input *input,
					struct dvb_demux_feed *feed)
{
	input->bound_feed_count--;
	if (feed->pid == DMX_MAX_PID) {
		input->all_pid_count--;
	} else if (input->software_feed_count && test_bit(feed->index, input->software_feeds)) {
		__clear_bit(feed->index, input->software_feeds);
		input->software_feed_count--;
	} else if (input->hardware_pid_filtering) {
		if (histb_dmx_hw_ready(input->dmx))
			histb_dmx_log_channel_state_locked(input, feed->pid);
		return histb_dmx_put_channel_locked(input, feed->pid);
	}

	return 0;
}

/* The demux mutex keeps the same feed order during a partial bind rollback. */
static void histb_dmx_unbind_feeds_locked(struct histb_dmx_input *input)
{
	struct dvb_demux_feed *feed;

	list_for_each_entry(feed, &input->demux.feed_list, list_head) {
		if (!input->bound_feed_count)
			break;
		if (feed->state == DMX_STATE_GO)
			histb_dmx_unbind_feed_locked(input, feed);
	}
}

/* DVB keeps GO feeds across DVR open/close. Bind them as a single stream. */
static int histb_dmx_restart_feeds_locked(struct histb_dmx_input *input)
{
	struct dvb_demux_feed *feed;
	int ret;

	if (!input->feed_count || input->running ||
	    input->demux.dmx.frontend != &input->hw_frontend)
		return 0;
	if (!histb_dmx_hw_ready(input->dmx))
		return histb_dmx_hw_error(input->dmx);
	if (input->bound_feed_count)
		return histb_dmx_update_stream_mode_locked(input);

	list_for_each_entry(feed, &input->demux.feed_list, list_head) {
		if (feed->state != DMX_STATE_GO)
			continue;
		ret = histb_dmx_bind_feed_locked(input, feed);
		if (ret)
			goto unbind;
	}
	if (WARN_ON(input->bound_feed_count != input->feed_count)) {
		ret = -EIO;
		goto unbind;
	}
	ret = histb_dmx_update_stream_mode_locked(input);
	if (!ret)
		return 0;

unbind:
	histb_dmx_unbind_feeds_locked(input);
	return ret;
}

int histb_dmx_start_feed(struct dvb_demux_feed *feed)
{
	struct histb_dmx_input *input = feed->demux->priv;
	struct histb_dmx *dmx = input->dmx;
	int ret = 0;

	if (feed->type != DMX_TYPE_TS && feed->type != DMX_TYPE_SEC)
		return -EINVAL;

	mutex_lock(&input->lock);
	mutex_lock(&dmx->ca_lock);
	if (!histb_dmx_hw_ready(dmx)) {
		ret = histb_dmx_hw_error(dmx);
		goto unlock;
	}

	/* DVR close has no stop_feed callback when the last feed is already gone. */
	if (input->queue_faulted && !histb_dmx_has_active_readers(input))
		histb_dmx_reset_queue_fault(input);

	if (input->demux.dmx.frontend == &input->hw_frontend) {
		if (input->bound_feed_count != input->feed_count) {
			ret = histb_dmx_restart_feeds_locked(input);
			if (ret)
				goto unlock;
		}
		ret = histb_dmx_bind_feed_locked(input, feed);
		if (ret)
			goto unlock;
		ret = histb_dmx_update_stream_mode_locked(input);
		if (ret) {
			histb_dmx_unbind_feed_locked(input, feed);
			goto unlock;
		}
	}
	input->feed_count++;

unlock:
	mutex_unlock(&dmx->ca_lock);
	mutex_unlock(&input->lock);
	return ret;
}

int histb_dmx_stop_feed(struct dvb_demux_feed *feed)
{
	struct histb_dmx_input *input = feed->demux->priv;
	struct histb_dmx *dmx = input->dmx;
	int ret = 0;

	mutex_lock(&input->lock);
	mutex_lock(&dmx->ca_lock);
	if (feed->state != DMX_STATE_GO || WARN_ON(!input->feed_count)) {
		ret = -EINVAL;
		goto unlock;
	}

	/* DVB core releases the feed even when stop_feed returns an error. */
	input->feed_count--;
	if (input->demux.dmx.frontend == &input->hw_frontend && input->bound_feed_count) {
		/* Flush the final record path while its PID channels are live. */
		if (histb_dmx_hw_ready(dmx) && !input->feed_count && input->running)
			ret = histb_dmx_stop_stream(input);
		ret = histb_dmx_unbind_feed_locked(input, feed) ?: ret;
		if (histb_dmx_hw_ready(dmx) && input->running &&
		    histb_dmx_update_stream_mode_locked(input))
			ret = -EIO;
	}

unlock:
	if (!input->feed_count && (!input->queue_faulted || !histb_dmx_has_active_readers(input)))
		histb_dmx_reset_queue_fault(input);
	mutex_unlock(&dmx->ca_lock);
	mutex_unlock(&input->lock);
	return ret;
}

void histb_dmx_restart_streams(struct histb_dmx *dmx)
{
	unsigned int port;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->demux.mutex);
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		if (histb_dmx_restart_feeds_locked(input))
			histb_dmx_fault_queue(input);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
		mutex_unlock(&input->demux.mutex);
	}
}

static void histb_dmx_reset_parser(struct dvb_demux *dvb)
{
	struct dvb_demux_feed *feed;

	/* A packet or section must not span two different sources. */
	dvb->tsbufp = 0;
	list_for_each_entry(feed, &dvb->feed_list, list_head) {
		struct dmx_section_feed *sec = &feed->feed.sec;

		if (feed->state != DMX_STATE_GO || feed->type != DMX_TYPE_SEC)
			continue;
		feed->pusi_seen = false;
		sec->tsfeedp = 0;
		sec->secbufp = 0;
		sec->seclen = 0;
		sec->secbuf = sec->secbuf_base;
	}
}

static int histb_dmx_set_frontend(struct dmx_demux *demux, struct dmx_frontend *frontend)
{
	struct dvb_demux *dvb = demux->priv;
	struct histb_dmx_input *input = dvb->priv;
	struct histb_dmx *dmx = input->dmx;
	int ret = 0;

	/* Exclude DVR writes and feed changes, then fence both DMA drain paths. */
	mutex_lock(&dvb->mutex);
	mutex_lock(&input->lock);
	mutex_lock(&dmx->ca_lock);
	if (frontend && (demux->frontend || (frontend != &input->hw_frontend &&
					     frontend != &input->mem_frontend))) {
		ret = -EINVAL;
		goto unlock;
	}

	/* Opening a DVR writer on a memory-only adapter reselects the same source. */
	if (input->ram) {
		if (!frontend)
			input->ram->fill = 0;
		demux->frontend = frontend;
		goto unlock;
	}

	if (!frontend) {
		if (input->running && histb_dmx_hw_ready(dmx))
			ret = histb_dmx_stop_stream(input);
		histb_dmx_unbind_feeds_locked(input);
	} else if (frontend == &input->mem_frontend) {
		/* dmxdev saves only one original frontend across concurrent writers. */
		input->dmxdev.dvr_orig_fe = &input->hw_frontend;
		if (!input->memory_writers++)
			histb_dmx_reset_parser(dvb);
	} else if (input->memory_writers) {
		if (--input->memory_writers)
			frontend = &input->mem_frontend;
		else
			histb_dmx_reset_parser(dvb);
	}

	demux->frontend = frontend;
	if (frontend == &input->hw_frontend && input->feed_count) {
		ret = histb_dmx_restart_feeds_locked(input);
		/* dmxdev ignores connect errors when the DVR writer closes. */
		if (ret)
			histb_dmx_fault_queue(input);
	}

unlock:
	mutex_unlock(&dmx->ca_lock);
	mutex_unlock(&input->lock);
	mutex_unlock(&dvb->mutex);
	return ret;
}

int histb_dmx_connect_frontend(struct dmx_demux *demux, struct dmx_frontend *frontend)
{
	if (!frontend)
		return -EINVAL;
	return histb_dmx_set_frontend(demux, frontend);
}

int histb_dmx_disconnect_frontend(struct dmx_demux *demux)
{
	return histb_dmx_set_frontend(demux, NULL);
}

/*
 * HiPVRV200 leaves TS scrambling bits intact. DESCRAM_TS is input-wide,
 * but only PIDs bound to a key group have their payload descrambled.
 */
static void histb_dmx_clear_sc(const struct histb_dmx_input *input, u8 *p, u32 len)
{
	u32 i;

	for (i = 0; i + HISTB_TS_PACKET_SIZE <= len; i += HISTB_TS_PACKET_SIZE) {
		u8 *ts = p + i;
		u16 pid;

		if (ts[0] != 0x47 || !(ts[3] & 0xc0))
			continue;
		pid = ((ts[1] & 0x1f) << 8) | ts[2];
		if (input->ca_pid_slot[pid] >= 0)
			ts[3] &= ~0xc0;
	}
}

static void histb_dmx_deliver(struct histb_dmx_input *input,
			      struct histb_ts_buffer *buffer, u32 offset, u32 len)
{
	if (!len || (!input->ram && input->demux.dmx.frontend != &input->hw_frontend))
		return;
	input->bytes_done += len;
	if (input->descrambled_record_mode)
		histb_dmx_clear_sc(input, buffer->cpu + offset, len);
	dvb_dmx_swfilter_packets(&input->demux, buffer->cpu + offset,
				 len / HISTB_TS_PACKET_SIZE);
}

static void histb_dmx_recover_queue(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;

	mutex_lock(&dmx->ca_lock);
	if (!histb_dmx_hw_ready(dmx))
		goto unlock;

	input->queue_recovery_attempts++;
	if (!histb_dmx_stop_stream(input) &&
	    input->queue_recovery_attempts <= HISTB_QUEUE_RECOVERY_LIMIT) {
		input->queue_recoveries++;
		histb_dmx_start_stream(input);
	} else {
		input->queue_recovery_failures++;
		histb_dmx_fault_queue(input);
	}
unlock:
	mutex_unlock(&dmx->ca_lock);
}

static inline bool histb_dmx_read_oq_write(struct histb_dmx_input *input, u32 *write)
{
	struct histb_dmx *dmx = input->dmx;
	u32 value = readl(dmx->regs + HISTB_OQ_WORD5(input->oq_id));

	*write = FIELD_GET(HISTB_OQ_WRITE_PTR, value);
	if (*write < input->oq_depth)
		return true;

	input->invalid_desc++;
	dev_warn_ratelimited(dmx->dev, "input %u invalid OQ write pointer %u/%u\n",
			     input->port, *write, input->oq_depth);
	return false;
}

/*
 * BSP DMXOsiOQGetBbsAddrSize exposes the committed EOP prefix while the
 * producer still owns the current block. Never return it to FQ early.
 * Recheck the producer index so a block switch cannot mix address/length.
 */
static int histb_dmx_process_partial(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	struct histb_ts_buffer *buffer;
	u32 ctrl, addr, block_len, len, write;

	if (!input->selected_pid_mode && !input->ram)
		return 0;
	if (!histb_dmx_read_oq_write(input, &write))
		return -EIO;
	if (write != input->oq_read)
		return 0;
	ctrl = readl(dmx->regs + HISTB_OQ_WORD1(input->oq_id));
	addr = readl(dmx->regs + HISTB_OQ_WORD4(input->oq_id));
	block_len = readl(dmx->regs + HISTB_OQ_WORD3(input->oq_id)) >> 16;
	len = readl(dmx->regs + HISTB_OQ_WORD2(input->oq_id)) & 0xffff;
	if (!histb_dmx_read_oq_write(input, &write))
		return -EIO;
	if (write != input->oq_read || !(ctrl & HISTB_OQ_BUFFER_VALID) || !block_len ||
	    block_len > HISTB_TS_BLOCK_SIZE || len > block_len ||
	    len <= input->partial_len || len % HISTB_TS_PACKET_SIZE ||
	    (input->partial_len && addr != input->partial_addr))
		return 0;
	buffer = histb_dmx_find_buffer(input, addr);
	if (!buffer)
		return 0;
	dma_rmb();
	histb_dmx_deliver(input, buffer, input->partial_len, len - input->partial_len);
	input->partial_addr = addr;
	input->partial_len = len;
	input->partial_reads++;
	return 0;
}

static int histb_dmx_drain_oq_locked(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	u32 oq_write;
	unsigned int done = 0;

	if (!histb_dmx_read_oq_write(input, &oq_write))
		return -EIO;

	while (input->oq_read != oq_write && done++ < input->oq_depth) {
		struct histb_oq_desc *oq = &input->oq_desc[input->oq_read];
		struct histb_fq_desc *fq = &input->fq_desc[input->fq_write];
		struct histb_ts_buffer *buffer;
		u32 addr;
		u32 block_len;
		u32 data_len;

		dma_rmb();
		addr = le32_to_cpu(oq->start_addr);
		block_len = le32_to_cpu(oq->ca_ctrl_buf_len) & 0xffff;
		data_len = le32_to_cpu(oq->pvr_ctrl_data_len) & 0xffff;
		buffer = histb_dmx_find_buffer(input, addr);

		if (!buffer || block_len > HISTB_TS_BLOCK_SIZE ||
		    data_len > block_len ||
		    data_len % HISTB_TS_PACKET_SIZE ||
		    (input->partial_len &&
		     (addr != input->partial_addr || data_len < input->partial_len))) {
			input->invalid_desc++;
			if (data_len % HISTB_TS_PACKET_SIZE)
				input->misaligned_desc++;
			dev_warn_ratelimited(dmx->dev,
					     "input %u invalid descriptor %08x/%u/%u\n",
					     input->port, addr, block_len,
					     data_len);
			return -EIO;
		}

		histb_dmx_deliver(input, buffer, input->partial_len,
				  data_len - input->partial_len);
		input->partial_addr = 0;
		input->partial_len = 0;
		input->blocks_done++;
		input->oq_read++;
		if (input->oq_read == input->oq_depth)
			input->oq_read = 0;

		/* A halted producer owns no further blocks until reinitialization. */
		if (!input->running)
			continue;

		fq->start_addr = cpu_to_le32(addr);
		fq->buf_len = cpu_to_le32(HISTB_TS_BLOCK_SIZE);
		dma_wmb();

		input->fq_write++;
		if (input->fq_write == input->fq_depth)
			input->fq_write = 0;

		writel(input->oq_read << 16,
		       dmx->regs + HISTB_OQ_WORD5(input->oq_id));
		writel(input->fq_write,
		       dmx->regs + HISTB_FQ_WORD2(input->fq_id));
		if (!histb_dmx_read_oq_write(input, &oq_write))
			return -EIO;
	}
	return histb_dmx_process_partial(input);
}

int histb_dmx_drain_stream_locked(struct histb_dmx_input *input)
{
	int ret;

	lockdep_assert_held(&input->lock);
	lockdep_assert_held(&input->dmx->ca_lock);

	/* Keep the old PID map through the last committed EOP, including a partial block. */
	histb_dmx_halt_stream(input);
	ret = histb_dmx_drain_oq_locked(input);
	if (histb_dmx_clear_stream(input))
		return -EIO;
	if (ret)
		histb_dmx_fault_queue(input);
	return ret;
}

static bool histb_dmx_process_input(struct histb_dmx_input *input, bool poll)
{
	struct histb_dmx *dmx = input->dmx;
	bool again;

	mutex_lock(&input->lock);
	if (poll && (input->queue_faulted || READ_ONCE(dmx->hw_state) == HISTB_DMX_HW_FAULTED)) {
		mutex_lock(&dmx->ca_lock);
		if (!histb_dmx_hw_ready(dmx) || histb_dmx_has_active_readers(input))
			histb_dmx_report_queue_error(input);
		else
			histb_dmx_reset_queue_fault(input);
		mutex_unlock(&dmx->ca_lock);
		goto unlock;
	}
	if (!input->running || !histb_dmx_hw_ready(dmx) ||
	    (poll && !input->selected_pid_mode && !input->ram))
		goto unlock;

	if (!poll)
		input->irq_events++;
	if (histb_dmx_drain_oq_locked(input))
		histb_dmx_recover_queue(input);

unlock:
	again = !input->ram || input->running || input->queue_faulted ||
		READ_ONCE(dmx->hw_state) == HISTB_DMX_HW_FAULTED;
	mutex_unlock(&input->lock);
	return again;
}

void histb_dmx_partial_work(struct work_struct *work)
{
	struct histb_dmx *dmx = container_of(to_delayed_work(work),
					   struct histb_dmx, partial_work);
	bool again = false;
	unsigned int port;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++)
		if (dmx->inputs[port].dmx)
			again |= histb_dmx_process_input(&dmx->inputs[port], true);
	if (again)
		schedule_delayed_work(&dmx->partial_work,
				      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
}

static bool histb_dmx_capture_irqs_locked(struct histb_dmx *dmx, bool last, u32 *orphan)
{
	/* Leave newly asserted FQ status pending for a clean retrigger. */
	if (!last)
		histb_dmx_capture_fq_locked(dmx);
	histb_dmx_capture_oq_locked(dmx, last, orphan);

	return dmx->irq_pending || dmx->fq_pending;
}

irqreturn_t histb_dmx_irq(int irq, void *data)
{
	struct histb_dmx *dmx = data;
	unsigned long flags;
	u32 orphan = 0;
	bool wake_thread;

	spin_lock_irqsave(&dmx->reg_lock, flags);
	if (!dmx->irq_live || !histb_dmx_irq_owned_locked(dmx)) {
		spin_unlock_irqrestore(&dmx->reg_lock, flags);
		return IRQ_NONE;
	}

	histb_dmx_set_pvr_irq_locked(dmx, false);
	histb_dmx_capture_irqs_locked(dmx, false, &orphan);
	wake_thread = dmx->irq_live &&
		      (dmx->active_oqs || dmx->fq_pending);
	spin_unlock_irqrestore(&dmx->reg_lock, flags);

	if (orphan)
		dev_warn_ratelimited(dmx->dev,
				     "disabled and acknowledged inactive OQ IRQs %08x\n",
				     orphan);

	return wake_thread ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static void histb_dmx_fault_active_queues(struct histb_dmx *dmx, u32 active)
{
	unsigned int port;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!(active & BIT(port)))
			continue;
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		if (histb_dmx_hw_ready(dmx) && input->running &&
		    !histb_dmx_stop_stream(input))
			histb_dmx_fault_queue(input);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
	}
}

irqreturn_t histb_dmx_irq_thread(int irq, void *data)
{
	struct histb_dmx *dmx = data;
	unsigned int pass;

	for (pass = 0; pass < HISTB_IRQ_DRAIN_PASSES; pass++) {
		unsigned long flags;
		unsigned int port;
		bool last = pass == HISTB_IRQ_DRAIN_PASSES - 1;
		bool more;
		u32 stuck = 0;
		u32 deferred = 0;
		u32 fq_pending;
		u32 fq_overflow;
		u32 orphan = 0;
		u32 pending;
		u32 rearm;

		spin_lock_irqsave(&dmx->reg_lock, flags);
		pending = dmx->irq_pending;
		dmx->irq_pending = 0;
		fq_pending = dmx->fq_pending;
		dmx->fq_pending = 0;
		fq_overflow = dmx->fq_overflow_pending;
		dmx->fq_overflow_pending = 0;
		spin_unlock_irqrestore(&dmx->reg_lock, flags);

		for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
			if ((pending | fq_pending) & BIT(port)) {
				if (fq_pending & BIT(port)) {
					if (fq_overflow & BIT(port))
						dmx->inputs[port].fq_overflows++;
					else
						dmx->inputs[port].fq_almost_full++;
				}
				histb_dmx_process_input(&dmx->inputs[port], false);
			}
		}

		spin_lock_irqsave(&dmx->reg_lock, flags);
		more = histb_dmx_capture_irqs_locked(dmx, last, &orphan);
		rearm = pending & dmx->active_oqs & ~dmx->irq_pending;
		histb_dmx_set_oq_irq_locked(dmx, rearm, rearm);

		for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
			struct histb_dmx_input *input = &dmx->inputs[port];

			if (!(fq_pending & BIT(port)) || !input->running)
				continue;
			histb_dmx_set_fq_irq_locked(dmx, BIT(input->fq_id),
						    BIT(input->fq_id));
		}

		/* The summary can assert after either queue was sampled or rearmed. */
		if (!more && histb_dmx_irq_owned_locked(dmx)) {
			more = histb_dmx_capture_irqs_locked(dmx, last, &orphan);
			if (!more && !last && !(pending | fq_pending | orphan) &&
			    dmx->irq_live && dmx->active_oqs) {
				/* Give a late source one more pass before stopping DMA. */
				if (!pass)
					more = true;
				else
					stuck = dmx->active_oqs;
			}
		}

		if (last && more) {
			deferred = dmx->irq_pending & dmx->active_oqs;
			dmx->irq_pending = 0;
			if (dmx->irq_live && dmx->active_oqs) {
				histb_dmx_set_oq_irq_locked(dmx, deferred, deferred);
				histb_dmx_set_pvr_irq_locked(dmx, true);
			}
		} else if (!more && !stuck && dmx->irq_live && dmx->active_oqs) {
			histb_dmx_set_pvr_irq_locked(dmx, true);
		}
		spin_unlock_irqrestore(&dmx->reg_lock, flags);

		if (orphan)
			dev_warn_ratelimited(dmx->dev,
					     "disabled and acknowledged inactive OQ IRQs %08x\n",
					     orphan);
		if (stuck) {
			dev_err_ratelimited(dmx->dev,
					    "PVR interrupt without queue status, stopping OQs %08x\n",
					    stuck);
			histb_dmx_fault_active_queues(dmx, stuck);
		}
		if (last && more)
			dev_warn_ratelimited(dmx->dev,
					     "IRQ drain budget exhausted; rearmed OQs %08x\n",
					     deferred);

		if (!more || last)
			break;
	}

	return IRQ_HANDLED;
}

