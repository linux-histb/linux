/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __HISTB_HDMI_HDCP_H
#define __HISTB_HDMI_HDCP_H

#include <linux/types.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/display/drm_hdcp.h>

struct device;
struct drm_connector;
struct regmap;

/* setup_commit gives the connector the same hw_done as its new CRTC. */
static inline bool histb_hdmi_commit_pending(const struct drm_connector_state *state)
{
	return state->commit && !completion_done(&state->commit->hw_done);
}

/* CV200 imagev200 only. Callers serialize engine and DDC register access. */
struct histb_hdcp_io {
	struct device *dev;
	void *ctx;
	u8 (*read)(void *ctx, u32 reg);
	void (*write)(void *ctx, u32 reg, u8 value);
	struct regmap *peri;
	void __iomem *cipher;
	void __iomem *pram;
	void __iomem *avcttpt;
};

/* Internal state is private to each protocol implementation. */
struct histb_hdcp14;
struct histb_hdcp22;

struct histb_hdcp14 *histb_hdcp14_create(struct histb_hdcp_io *io);
int histb_hdcp14_start(struct histb_hdcp14 *hdcp);
/* 1: verified authentication, 0: still authenticating, negative: failed. */
int histb_hdcp14_poll(struct histb_hdcp14 *hdcp, struct drm_connector *connector);
void histb_hdcp14_stop(struct histb_hdcp14 *hdcp);

struct histb_hdcp22 *histb_hdcp22_create(struct histb_hdcp_io *io);
bool histb_hdcp22_checking(struct histb_hdcp22 *hdcp);
int histb_hdcp22_start(struct histb_hdcp22 *hdcp);
int histb_hdcp22_poll(struct histb_hdcp22 *hdcp, struct drm_connector *connector);
void histb_hdcp22_stop(struct histb_hdcp22 *hdcp);

static inline bool histb_hdcp_revoked(const u8 *list, unsigned int count,
				      const u8 *ids, unsigned int id_count)
{
	unsigned int i, j;

	for (i = 0; i < count; i++)
		for (j = 0; j < id_count; j++)
			if (!memcmp(list + i * DRM_HDCP_KSV_LEN,
				    ids + j * DRM_HDCP_KSV_LEN, DRM_HDCP_KSV_LEN))
				return true;
	return false;
}

/*
 * Walk the entire trusted firmware snapshot, including all later VRLs.
 * Authenticating DCP signatures remains the firmware provider's responsibility.
 */
static inline int histb_hdcp_check_revocation(const u8 *data, size_t size,
					      const u8 *ids, unsigned int id_count)
{
	const struct hdcp_srm_header *hdr = (const void *)data;
	unsigned int gen, signature;
	bool revoked = false, hdcp2;

	if (size < sizeof(*hdr) || hdr->reserved || !hdr->srm_gen_no)
		return -EINVAL;
	hdcp2 = hdr->srm_id == ((DRM_HDCP_2_SRM_ID << 4) | DRM_HDCP_2_INDICATOR);
	if (!hdcp2 && hdr->srm_id != DRM_HDCP_1_4_SRM_ID << 4)
		return -EINVAL;
	signature = hdcp2 ? DRM_HDCP_2_DCP_SIG_SIZE : DRM_HDCP_1_4_DCP_SIG_SIZE;
	data += sizeof(*hdr);
	size -= sizeof(*hdr);

	for (gen = 0; gen < hdr->srm_gen_no; gen++) {
		unsigned int prefix = gen ? 2 : 3;
		const u8 *vrl = data;
		size_t length, left;
		unsigned int count;

		if (size < prefix)
			return -EINVAL;
		length = gen ? get_unaligned_be16(data) : get_unaligned_be24(data);
		if (length > size || length < prefix + signature)
			return -EINVAL;
		data += length;
		size -= length;
		vrl += prefix;
		left = length - prefix - signature;

		if (hdcp2) {
			/* HDCP 2.x tables 5.1 and 5.2 use different count fields. */
			if (gen) {
				if (left < 2 || (vrl[0] & 0xfc))
					return -EINVAL;
				count = get_unaligned_be16(vrl);
				vrl += 2;
				left -= 2;
			} else {
				if (left < 4 || (get_unaligned_be32(vrl) & GENMASK(21, 0)))
					return -EINVAL;
				count = get_unaligned_be32(vrl) >> 22;
				vrl += 4;
				left -= 4;
			}
			if (left != count * DRM_HDCP_KSV_LEN)
				return -EINVAL;
			revoked |= histb_hdcp_revoked(vrl, count, ids, id_count);
			continue;
		}

		/* HDCP 1.4 allows zero or more length-prefixed lists. */
		while (left) {
			count = *vrl++;
			left--;
			if ((count & 0x80) || count * DRM_HDCP_KSV_LEN > left)
				return -EINVAL;
			revoked |= histb_hdcp_revoked(vrl, count, ids, id_count);
			vrl += count * DRM_HDCP_KSV_LEN;
			left -= count * DRM_HDCP_KSV_LEN;
		}
	}
	if (size)
		return -EINVAL;
	return revoked ? -EKEYREJECTED : 0;
}

static inline int histb_hdcp_validate_srm(const u8 *data, size_t size)
{
	return histb_hdcp_check_revocation(data, size, NULL, 0);
}

/*
 * Return true when crtc_state->connectors_changed reflects a real non-writeback
 * connector/routing change rather than a one-shot WBC_DHD0 attach/detach on an
 * already-active CRTC (which histb_vdp_atomic_check() clears after mode_fixup).
 */
static inline bool
histb_hdmi_non_wb_connectors_changed(struct drm_crtc_state *crtc_state,
				     struct drm_connector_state *conn_state)
{
	struct drm_atomic_state *state = conn_state->state;
	struct drm_crtc_state *old_crtc;
	struct drm_connector *conn;
	struct drm_connector_state *old_cs, *new_cs;
	u32 delta;
	int i;

	if (!crtc_state->connectors_changed)
		return false;
	if (!state || !conn_state->crtc)
		return true;
	old_crtc = drm_atomic_get_old_crtc_state(state, conn_state->crtc);
	if (!old_crtc || !old_crtc->active || !crtc_state->active)
		return true;
	delta = old_crtc->connector_mask ^ crtc_state->connector_mask;
	if (!delta)
		return true;
	for_each_oldnew_connector_in_state(state, conn, old_cs, new_cs, i) {
		if (delta & drm_connector_mask(conn)) {
			if (conn->connector_type != DRM_MODE_CONNECTOR_WRITEBACK)
				return true;
			delta &= ~drm_connector_mask(conn);
		} else if (conn == conn_state->connector &&
			   (old_cs->crtc != new_cs->crtc ||
			    old_cs->best_encoder != new_cs->best_encoder ||
			    old_cs->link_status != new_cs->link_status ||
			    old_cs->max_requested_bpc != new_cs->max_requested_bpc ||
			    old_cs->color_format != new_cs->color_format ||
			    old_cs->hdmi.broadcast_rgb !=
				new_cs->hdmi.broadcast_rgb)) {
			return true;
		}
	}
	return delta != 0;
}

/*
 * Reconcile DRM Content Protection and bridge packet-RAM modeset requirements.
 * Per DRM UAPI, userspace cannot write ENABLED and reaffirms active HDCP by
 * writing DESIRED; preserve ENABLED without a modeset unless another property
 * or non-writeback CRTC modeset forces link/HDCP re-authentication.
 */
static inline void
histb_hdmi_check_modeset_state(struct drm_crtc_state *crtc_state,
			       struct drm_connector_state *old_state,
			       struct drm_connector_state *conn_state,
			       bool has_content_type, bool *cp_demoted)
{
	bool packet_changed, other_modeset, cp_type_changed;

	if (!old_state)
		return;

	packet_changed =
		!drm_connector_atomic_hdr_metadata_equal(old_state, conn_state) ||
		old_state->colorspace != conn_state->colorspace ||
		old_state->hdmi.output_format != conn_state->hdmi.output_format ||
		old_state->hdmi.output_bpc != conn_state->hdmi.output_bpc;
	other_modeset = crtc_state->mode_changed ||
			crtc_state->active_changed ||
			histb_hdmi_non_wb_connectors_changed(crtc_state,
							     conn_state) ||
			packet_changed;
	cp_type_changed = has_content_type &&
		old_state->hdcp_content_type != conn_state->hdcp_content_type &&
		conn_state->content_protection !=
			DRM_MODE_CONTENT_PROTECTION_UNDESIRED;

	if (!other_modeset && !cp_type_changed &&
	    old_state->content_protection == DRM_MODE_CONTENT_PROTECTION_ENABLED &&
	    conn_state->content_protection == DRM_MODE_CONTENT_PROTECTION_DESIRED) {
		conn_state->content_protection =
			DRM_MODE_CONTENT_PROTECTION_ENABLED;
		return;
	}

	if ((other_modeset || cp_type_changed ||
	     old_state->content_protection ==
		DRM_MODE_CONTENT_PROTECTION_UNDESIRED) &&
	    conn_state->content_protection == DRM_MODE_CONTENT_PROTECTION_ENABLED) {
		*cp_demoted = old_state->content_protection == DRM_MODE_CONTENT_PROTECTION_ENABLED;
		conn_state->content_protection =
			DRM_MODE_CONTENT_PROTECTION_DESIRED;
	}

	if (packet_changed || cp_type_changed ||
	    old_state->content_protection != conn_state->content_protection)
		crtc_state->mode_changed = true;
}

#endif
