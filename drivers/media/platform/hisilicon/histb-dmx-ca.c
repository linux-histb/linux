// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB demultiplexer PID channel table and CSA2 / ADVCA subsystem.
 */
#include <linux/arm-smccc.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/unaligned.h>

#include "histb-dmx-internal.h"

static bool ca_exclusive = true;
module_param(ca_exclusive, bool, 0644);
MODULE_PARM_DESC(ca_exclusive,
		 "Restrict CA device access to a single process (default: 1)");

struct histb_dmx_channel *
histb_dmx_find_channel_locked(struct histb_dmx_input *input, u16 pid)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int id;

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		struct histb_dmx_channel *channel = &dmx->channels[id];

		if (channel->used && channel->input == input->port &&
		    channel->pid == pid)
			return channel;
	}

	return NULL;
}

static void histb_dmx_write_cw_locked(struct histb_dmx *dmx,
				      unsigned int slot, unsigned int parity,
				      const u8 cw[8])
{
	unsigned int word;
	u32 ctrl;

	/*
	 * CV200 consumes the BSP's complete 16-byte key-register transaction.
	 * The DVB CSA2 ABI supplies eight bytes; zero the unused tail without
	 * reading past the userspace CW, including when clearing a key slot.
	 */
	for (word = 0; word < 4; word++) {
		ctrl = readl(dmx->regs + HISTB_DMX_CW_SET);
		ctrl &= ~(HISTB_DMX_CW_WORD | HISTB_DMX_CW_PARITY |
			  HISTB_DMX_CW_GROUP | HISTB_DMX_CW_TYPE |
			  HISTB_DMX_CW_IV);
		ctrl |= FIELD_PREP(HISTB_DMX_CW_WORD, word) |
			FIELD_PREP(HISTB_DMX_CW_GROUP, slot);
		if (parity)
			ctrl |= HISTB_DMX_CW_PARITY;

		writel(ctrl, dmx->regs + HISTB_DMX_CW_SET);
		writel(word < 2 ? get_unaligned_le32(cw + word * sizeof(u32)) : 0,
		       dmx->regs + HISTB_DMX_CW_DATA);
	}

	readl(dmx->regs + HISTB_DMX_CW_DATA);
}

static int histb_dmx_advca_status(unsigned long status)
{
	if (!status)
		return 0;
	/* DVBIP EL3 returns -EAGAIN while the secure window is unarmed. */
	if ((long)status == SMCCC_RET_NOT_SUPPORTED || (long)status == -EAGAIN ||
	    (long)status == -EOPNOTSUPP)
		return -EOPNOTSUPP;
	/* Older EL3 builds returned the zero-extended BUSY register on timeout. */
	if ((long)status == -ETIMEDOUT || (status <= U32_MAX && (status & BIT(31))))
		return -ETIMEDOUT;
	return -EIO;
}

static int histb_dmx_advca_load_sk(const u8 sk[16])
{
	struct arm_smccc_res res;

	arm_smccc_smc(HISTB_ADVCA_SIP, HISTB_ADVCA_CMD_SK, 0,
		      get_unaligned_le32(sk), get_unaligned_le32(sk + 4),
		      get_unaligned_le32(sk + 8), get_unaligned_le32(sk + 12),
		      0, &res);
	/* Older firmware returned success even when the secure flag did not latch. */
	return res.a0 || res.a1 != U32_MAX ? -EIO : 0;
}

static int histb_dmx_advca_clear_group(unsigned int slot)
{
	struct arm_smccc_res res;

	if (slot >= HISTB_DMX_CA_SLOTS)
		return -EINVAL;

	arm_smccc_smc(HISTB_ADVCA_SIP, HISTB_ADVCA_CMD_CLEAR, slot,
		      HISTB_ADVCA_CLEAR_MAGIC, 0, 0, 0, 0, &res);
	return histb_dmx_advca_status(res.a0);
}

static int histb_dmx_write_cw_enc_locked(unsigned int slot,
					 unsigned int parity, const u8 cw[8])
{
	struct arm_smccc_res res;

	if (slot >= HISTB_DMX_CA_SLOTS || parity > 1)
		return -EINVAL;

	arm_smccc_smc(HISTB_ADVCA_SIP, HISTB_ADVCA_CMD_CW,
		      slot * 2 + parity,
		      get_unaligned_le32(cw), get_unaligned_le32(cw + 4),
		      0, 0, 0, &res);
	return histb_dmx_advca_status(res.a0);
}

int histb_dmx_clear_cw_locked(struct histb_dmx *dmx, unsigned int slot)
{
	static const u8 zero_cw[8];
	int ret;

	/* Clear both plain key RAM and (when armed) secure ADVCA key RAM. */
	histb_dmx_write_cw_locked(dmx, slot, 0, zero_cw);
	histb_dmx_write_cw_locked(dmx, slot, 1, zero_cw);
	ret = histb_dmx_advca_clear_group(slot);
	if (ret < 0 && ret != -EOPNOTSUPP)
		return ret;

	/* The original normal CSA2 API defaults to OPEN (48-bit) entropy. */
	histb_dmx_update_bits(dmx, HISTB_DMX_CA_ENTROPY, BIT(slot), 0);
	return 0;
}

int histb_dmx_replay_cw_locked(struct histb_dmx *dmx,
			       struct histb_dmx_input *input,
			       unsigned int index, unsigned int slot)
{
	unsigned int parity;
	int ret;

	for (parity = 0; parity < 2; parity++) {
		const u8 *cw = input->ca_cw[index][parity];

		if (!input->ca_cw_valid[index][parity])
			continue;
		if (input->ca_cw_encrypted[index][parity]) {
			ret = histb_dmx_write_cw_enc_locked(slot, parity, cw);
			if (ret)
				return ret;
		} else {
			histb_dmx_write_cw_locked(dmx, slot, parity, cw);
		}
	}

	return 0;
}

static void histb_dmx_quarantine_ca_slot_locked(struct histb_dmx *dmx,
						unsigned int slot, int ret)
{
	__set_bit(slot, dmx->ca_slots_quarantined);
	dev_err_ratelimited(dmx->dev, "CA slot %u clear failed: %d, reserved until reset\n",
			    slot, ret);
}

static int histb_dmx_release_ca_slot_locked(struct histb_dmx_input *input,
					    unsigned int index)
{
	struct histb_dmx *dmx = input->dmx;
	int slot = input->ca_slot_hw[index];
	unsigned int pid;
	int ret;

	if (slot < 0)
		return 0;

	for (pid = 0; pid < DMX_MAX_PID; pid++)
		if (input->ca_pid_slot[pid] == index)
			return 0;

	input->ca_slot_hw[index] = -1;
	if (!histb_dmx_hw_ready(dmx)) {
		__set_bit(slot, dmx->ca_slots_quarantined);
		return 0;
	}
	ret = histb_dmx_clear_cw_locked(dmx, slot);
	if (ret)
		histb_dmx_quarantine_ca_slot_locked(dmx, slot, ret);
	else
		__clear_bit(slot, dmx->ca_slots);
	return ret;
}

static int histb_dmx_alloc_ca_slot_locked(struct histb_dmx_input *input,
					  unsigned int index)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int slot;
	int ret;

	if (!dmx->normal_csa2)
		return -EOPNOTSUPP;
	if (input->ca_slot_hw[index] >= 0)
		return input->ca_slot_hw[index];

	/*
	 * Prefer a 1:1 index -> hardware key-group mapping when free so
	 * callers can keep stable per-adapter key groups without pre-reserving
	 * slots in userspace; fall back to the first free slot on contention.
	 */
	if (!test_bit(index, dmx->ca_slots))
		slot = index;
	else
		slot = find_first_zero_bit(dmx->ca_slots, HISTB_DMX_CA_SLOTS);
	if (slot == HISTB_DMX_CA_SLOTS)
		return -ENOSPC;

	__set_bit(slot, dmx->ca_slots);
	ret = histb_dmx_clear_cw_locked(dmx, slot);
	if (ret) {
		histb_dmx_quarantine_ca_slot_locked(dmx, slot, ret);
		return ret;
	}
	input->ca_slot_hw[index] = slot;
	ret = histb_dmx_replay_cw_locked(dmx, input, index, slot);
	if (ret) {
		histb_dmx_release_ca_slot_locked(input, index);
		return ret;
	}

	return slot;
}

void histb_dmx_set_channel_ca_locked(struct histb_dmx_input *input,
					    unsigned int channel_id,
					    int slot)
{
	struct histb_dmx *dmx = input->dmx;
	u32 mask = HISTB_DMX_PID_CW_INDEX | HISTB_DMX_PID_DESCRAMBLE;
	u32 shift = (channel_id % 16) * 2;

	if (slot < 0) {
		histb_dmx_update_bits(dmx, HISTB_DMX_PID_CTRL(channel_id),
				      mask, 0);
		return;
	}

	/* CSA2 uses CW table zero on HiPVRV200. */
	histb_dmx_update_bits(dmx, HISTB_DMX_CHAN_CW_TAB(channel_id),
			      GENMASK(shift + 1, shift), 0);
	histb_dmx_update_bits(dmx, HISTB_DMX_PID_CTRL(channel_id), mask,
			      FIELD_PREP(HISTB_DMX_PID_CW_INDEX, slot) |
			      HISTB_DMX_PID_DESCRAMBLE);
}

void histb_dmx_set_channel_record_locked(struct histb_dmx_input *input,
						unsigned int channel_id,
						bool enable)
{
	histb_dmx_update_bits(input->dmx, HISTB_DMX_PID_EN(channel_id),
			      HISTB_DMX_PID_REC_DMX,
			      enable ? FIELD_PREP(HISTB_DMX_PID_REC_DMX,
						  input->port + 1) : 0);
}

void histb_dmx_program_channel_locked(struct histb_dmx_input *input,
					     unsigned int channel_id,
					     u16 pid)
{
	struct histb_dmx *dmx = input->dmx;
	int index = input->ca_pid_slot[pid];
	int slot = index >= 0 ? input->ca_slot_hw[index] : -1;
	u32 ctrl;

	ctrl = FIELD_PREP(HISTB_DMX_PID_DATA_TYPE, 1) |
	       FIELD_PREP(HISTB_DMX_PID_AF_MODE, 1) |
	       HISTB_DMX_PID_PUSI_DISABLE | HISTB_DMX_PID_CC_REPEAT |
	       HISTB_DMX_PID_TS_POST;

	writel(0, dmx->regs + HISTB_DMX_PID_EN(channel_id));
	writel(ctrl, dmx->regs + HISTB_DMX_PID_CTRL(channel_id));
	writel(FIELD_PREP(HISTB_DMX_PID_VALUE_MASK, pid),
	       dmx->regs + HISTB_DMX_PID_VALUE(channel_id));
	writel(FIELD_PREP(HISTB_DMX_PID_REC_OQ, input->oq_id),
	       dmx->regs + HISTB_DMX_PID_REC_BUF(channel_id));
	histb_dmx_set_channel_ca_locked(input, channel_id, slot);
	histb_dmx_set_channel_record_locked(input, channel_id,
					    histb_dmx_select_pid(input));
}

static void histb_dmx_clear_channel_locked(struct histb_dmx *dmx,
					   unsigned int channel_id)
{
	u32 shift = (channel_id % 16) * 2;

	writel(0, dmx->regs + HISTB_DMX_PID_EN(channel_id));
	writel(0, dmx->regs + HISTB_DMX_PID_CTRL(channel_id));
	writel(FIELD_PREP(HISTB_DMX_PID_VALUE_MASK, 0x1fff),
	       dmx->regs + HISTB_DMX_PID_VALUE(channel_id));
	writel(0, dmx->regs + HISTB_DMX_PID_REC_BUF(channel_id));
	histb_dmx_update_bits(dmx, HISTB_DMX_CHAN_CW_TAB(channel_id),
			      GENMASK(shift + 1, shift), 0);
}

int histb_dmx_get_channel_locked(struct histb_dmx_input *input, u16 pid)
{
	struct histb_dmx *dmx = input->dmx;
	struct histb_dmx_channel *channel;
	unsigned int id;

	channel = histb_dmx_find_channel_locked(input, pid);
	if (channel) {
		/* A failed flush quarantines the hardware channel until reset. */
		if (!channel->refs)
			return -EIO;
		channel->refs++;
		return 0;
	}

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++)
		if (!dmx->channels[id].used)
			break;
	if (id == HISTB_DMX_HW_CHANNELS)
		return -ENOSPC;

	channel = &dmx->channels[id];
	channel->used = true;
	channel->input = input->port;
	channel->pid = pid;
	channel->refs = 1;
	histb_dmx_program_channel_locked(input, id, pid);

	return 0;
}

int histb_dmx_put_channel_locked(struct histb_dmx_input *input, u16 pid)
{
	struct histb_dmx *dmx = input->dmx;
	struct histb_dmx_channel *channel;
	unsigned int id;

	channel = histb_dmx_find_channel_locked(input, pid);
	if (!channel || !channel->refs)
		return -ENOENT;

	if (channel->refs > 1) {
		channel->refs--;
		return 0;
	}

	if (!histb_dmx_hw_ready(dmx)) {
		channel->refs = 0;
		channel->used = false;
		return histb_dmx_hw_error(dmx);
	}

	if (input->flush_faulted) {
		channel->refs = 0;
		return -EIO;
	}

	id = histb_dmx_channel_id(dmx, channel);
	if (input->running) {
		int ret = histb_dmx_flush_channel(dmx, id);

		if (ret) {
			input->flush_failures++;
			input->queue_faulted = true;
			input->flush_faulted = true;
			channel->refs = 0;
			histb_dmx_stop_stream(input);
			histb_dmx_report_queue_error(input);
			dev_err_ratelimited(dmx->dev,
					    "input %u channel %u release flush failed: %d\n",
					    input->port, id, ret);
			return ret;
		}
	}

	channel->refs = 0;
	histb_dmx_clear_channel_locked(dmx, id);
	memset(channel, 0, sizeof(*channel));

	return 0;
}

bool
histb_dmx_uses_hardware_ca_locked(const struct histb_dmx_input *input)
{
	const struct histb_dmx *dmx = input->dmx;
	unsigned int id;

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		const struct histb_dmx_channel *channel = &dmx->channels[id];
		int index;

		if (!channel->used || channel->input != input->port)
			continue;

		index = input->ca_pid_slot[channel->pid];
		if (index >= 0 && input->ca_slot_hw[index] >= 0)
			return true;
	}

	return false;
}

static int histb_dmx_reset_ca_locked(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int index;
	unsigned int id;
	int ret = 0;

	if (histb_dmx_hw_ready(dmx)) {
		for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
			struct histb_dmx_channel *channel = &dmx->channels[id];

			if (channel->used && channel->input == input->port)
				histb_dmx_set_channel_ca_locked(input, id, -1);
		}
	}

	memset(input->ca_pid_slot, -1, sizeof(input->ca_pid_slot));
	memzero_explicit(input->ca_cw, sizeof(input->ca_cw));
	memset(input->ca_cw_valid, 0, sizeof(input->ca_cw_valid));
	memset(input->ca_cw_encrypted, 0, sizeof(input->ca_cw_encrypted));
	for (index = 0; index < HISTB_DMX_CA_SLOTS; index++) {
		int err = histb_dmx_release_ca_slot_locked(input, index);

		if (!ret)
			ret = err;
	}

	return ret;
}

static int histb_dmx_ca_set_pid_locked(struct histb_dmx_input *input,
				       const struct histb_ca_pid *ca_pid)
{
	struct histb_dmx *dmx = input->dmx;
	struct histb_dmx_channel *channel;
	bool running = input->running;
	int channel_id = -1;
	int old_index;
	int old_slot = -1;
	int slot = -1;
	int ret;

	if (ca_pid->pid >= DMX_MAX_PID || ca_pid->index < -1 ||
	    ca_pid->index >= HISTB_DMX_CA_SLOTS)
		return -EINVAL;
	if (ca_pid->index >= 0 &&
	    (input->all_pid_count || input->software_feed_count))
		return -ENOSPC;

	if (ca_pid->index >= 0) {
		slot = histb_dmx_alloc_ca_slot_locked(input, ca_pid->index);
		if (slot < 0)
			return slot;
	}

	old_index = input->ca_pid_slot[ca_pid->pid];
	if (old_index >= 0)
		old_slot = input->ca_slot_hw[old_index];
	channel = histb_dmx_find_channel_locked(input, ca_pid->pid);

	/* A key group can change without changing the input-wide record mode. */
	if (running && old_slot != slot && (channel || input->descrambled_record_mode)) {
		ret = histb_dmx_drain_stream_locked(input);
		if (ret)
			goto release_slot;
	}

	input->ca_pid_slot[ca_pid->pid] = ca_pid->index;
	if (channel) {
		channel_id = histb_dmx_channel_id(dmx, channel);
		histb_dmx_set_channel_ca_locked(input, channel_id, slot);
	}

	ret = running ? histb_dmx_update_stream_mode_locked(input) : 0;
	if (ret) {
		input->ca_pid_slot[ca_pid->pid] = old_index;
		if (channel_id >= 0)
			histb_dmx_set_channel_ca_locked(input, channel_id,
							old_slot);
		goto release_slot;
	}

	if (old_index >= 0 && old_index != ca_pid->index) {
		ret = histb_dmx_release_ca_slot_locked(input, old_index);
		if (ret)
			return ret;
	}

	/* Return the allocated hardware key-group slot when binding a PID. */
	return ca_pid->index >= 0 ? slot : 0;

release_slot:
	if (ca_pid->index >= 0 && ca_pid->index != old_index)
		histb_dmx_release_ca_slot_locked(input, ca_pid->index);
	return ret;
}

static int histb_dmx_ca_ioctl(struct file *file, unsigned int cmd, void *arg)
{
	struct dvb_device *dvbdev = file->private_data;
	struct histb_dmx_input *input = dvbdev->priv;
	struct histb_dmx *dmx = input->dmx;
	int ret = 0;

	if (READ_ONCE(dmx->hw_state) == HISTB_DMX_HW_REMOVED)
		return -ENODEV;

	switch (cmd) {
	case CA_RESET:
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		if (!histb_dmx_hw_ready(dmx)) {
			ret = histb_dmx_hw_error(dmx);
		} else {
			ret = histb_dmx_reset_ca_locked(input);
			if (input->running && histb_dmx_update_stream_mode_locked(input))
				ret = -EIO;
		}
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
		break;
	case CA_GET_CAP: {
		struct ca_caps *caps = arg;

		caps->slot_num = 0;
		caps->slot_type = CA_DESCR;
		caps->descr_num = dmx->normal_csa2 ? HISTB_DMX_CA_SLOTS : 0;
		caps->descr_type = dmx->normal_csa2 ? CA_ECD : 0;
		break;
	}
	case CA_GET_DESCR_INFO: {
		struct ca_descr_info *info = arg;

		info->num = dmx->normal_csa2 ? HISTB_DMX_CA_SLOTS : 0;
		info->type = dmx->normal_csa2 ? CA_ECD : 0;
		break;
	}
	case CA_SET_DESCR: {
		const struct ca_descr *descr = arg;
		int slot;

		if (descr->index >= HISTB_DMX_CA_SLOTS || descr->parity > 1)
			return -EINVAL;

		mutex_lock(&dmx->ca_lock);
		if (!histb_dmx_hw_ready(dmx)) {
			ret = histb_dmx_hw_error(dmx);
			goto unlock_descr;
		}
		slot = histb_dmx_alloc_ca_slot_locked(input, descr->index);
		if (slot < 0)
			ret = slot;
		else
			histb_dmx_write_cw_locked(dmx, slot, descr->parity,
						  descr->cw);
		if (!ret) {
			memcpy(input->ca_cw[descr->index][descr->parity],
			       descr->cw, sizeof(descr->cw));
			input->ca_cw_valid[descr->index][descr->parity] = true;
			input->ca_cw_encrypted[descr->index][descr->parity] = false;
		}
unlock_descr:
		mutex_unlock(&dmx->ca_lock);
		break;
	}
	case HISTB_CA_SET_DESCR_ENC: {
		const struct histb_ca_descr_enc *descr = arg;
		bool was_unallocated;
		int slot;

		if (descr->index >= HISTB_DMX_CA_SLOTS || descr->parity > 1)
			return -EINVAL;

		mutex_lock(&dmx->ca_lock);
		if (!histb_dmx_hw_ready(dmx)) {
			ret = histb_dmx_hw_error(dmx);
			goto unlock_descr_enc;
		}
		was_unallocated = input->ca_slot_hw[descr->index] < 0;
		slot = histb_dmx_alloc_ca_slot_locked(input, descr->index);
		if (slot < 0) {
			ret = slot;
			goto unlock_descr_enc;
		}
		if (descr->encrypted)
			ret = histb_dmx_write_cw_enc_locked(slot, descr->parity,
							    descr->cw);
		else
			histb_dmx_write_cw_locked(dmx, slot, descr->parity,
						  descr->cw);
		if (!ret) {
			memcpy(input->ca_cw[descr->index][descr->parity],
			       descr->cw, sizeof(descr->cw));
			input->ca_cw_valid[descr->index][descr->parity] = true;
			input->ca_cw_encrypted[descr->index][descr->parity] =
				!!descr->encrypted;
		} else if (was_unallocated) {
			histb_dmx_release_ca_slot_locked(input, descr->index);
		}
unlock_descr_enc:
		mutex_unlock(&dmx->ca_lock);
		break;
	}
	case HISTB_CA_SET_SK: {
		const struct histb_ca_sk *sk = arg;

		mutex_lock(&dmx->ca_lock);
		if (!histb_dmx_hw_ready(dmx)) {
			ret = histb_dmx_hw_error(dmx);
		} else {
			ret = histb_dmx_advca_load_sk(sk->sk);
			if (!ret && !dmx->sec_flag_logged) {
				dmx->sec_flag_logged = true;
				dev_info(dmx->dev,
					 "ADVCA key ladder armed (CW_SECURE_FLAG=0xffffffff)\n");
			}
		}
		mutex_unlock(&dmx->ca_lock);
		break;
	}
	case HISTB_CA_SET_PID:
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		ret = !histb_dmx_hw_ready(dmx) ? histb_dmx_hw_error(dmx) :
			histb_dmx_ca_set_pid_locked(input, arg);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
		break;
	case CA_GET_SLOT_INFO:
	case CA_GET_MSG:
	case CA_SEND_MSG:
		ret = -EOPNOTSUPP;
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

static unsigned int histb_dmx_ca_refs_locked(struct histb_dmx *dmx)
{
	unsigned int port;
	unsigned int total = 0;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++)
		if (dmx->inputs[port].dmx)
			total += dmx->inputs[port].ca_open_count;

	return total;
}

static int histb_dmx_ca_release(struct inode *inode, struct file *file)
{
	struct dvb_device *dvbdev = file->private_data;
	struct histb_dmx_input *input;
	struct histb_dmx *dmx;
	int ret;

	if (!dvbdev)
		return -ENODEV;

	input = dvbdev->priv;
	dmx = input->dmx;

	mutex_lock(&input->lock);
	mutex_lock(&dmx->ca_lock);
	if (WARN_ON(!input->ca_open_count))
		goto unlock;

	input->ca_open_count--;
	/* Drop stale PID/CW state after the final CA alias is closed. */
	if (!input->ca_open_count) {
		histb_dmx_reset_ca_locked(input);
		if (histb_dmx_hw_ready(dmx) && input->running)
			histb_dmx_update_stream_mode_locked(input);
	}
	if (!histb_dmx_ca_refs_locked(dmx)) {
		dmx->ca_owner = 0;
		dmx->ca_reject_logged = 0;
	}
unlock:
	mutex_unlock(&dmx->ca_lock);
	mutex_unlock(&input->lock);

	ret = dvb_generic_release(inode, file);
	histb_dmx_put_context(dmx);
	return ret;
}

static int histb_dmx_ca_open(struct inode *inode, struct file *file)
{
	struct dvb_device *dvbdev;
	struct histb_dmx_input *input;
	struct histb_dmx *dmx;
	pid_t tgid;
	int ret;

	dvbdev = file->private_data;
	if (!dvbdev)
		return -ENODEV;
	input = dvbdev->priv;
	dmx = input->dmx;
	tgid = task_tgid_nr(current);

	/*
	 * Check exclusivity before dvb_generic_open(): dvb_device_open() puts
	 * dvbdev on open failure, so rejecting early avoids any rollback put.
	 */
	mutex_lock(&dmx->ca_lock);
	if (!histb_dmx_hw_ready(dmx)) {
		ret = histb_dmx_hw_error(dmx);
	} else if (ca_exclusive && dmx->ca_owner && dmx->ca_owner != tgid) {
		if (dmx->ca_reject_logged != tgid) {
			dmx->ca_reject_logged = tgid;
			dev_info(dmx->dev,
				 "CA open rejected for pid %d (owned by pid %d)\n",
				 tgid, dmx->ca_owner);
		}
		ret = -EBUSY;
	} else {
		ret = dvb_generic_open(inode, file);
		if (!ret) {
			kref_get(&dmx->ref);
			if (ca_exclusive && !dmx->ca_owner)
				dmx->ca_owner = tgid;
			input->ca_open_count++;
		}
	}
	mutex_unlock(&dmx->ca_lock);

	return ret;
}

static const struct file_operations histb_dmx_ca_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = dvb_generic_ioctl,
	.open = histb_dmx_ca_open,
	.release = histb_dmx_ca_release,
	.llseek = noop_llseek,
};

const struct dvb_device histb_dmx_ca_device = {
	.users = 1,
	.readers = 1,
	.writers = 1,
	.fops = &histb_dmx_ca_fops,
	.kernel_ioctl = histb_dmx_ca_ioctl,
};

