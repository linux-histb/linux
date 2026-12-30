/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_HDMI_HDR_H
#define HISTB_HDMI_HDR_H

#include <linux/hdmi.h>

#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_property.h>

/* Return the validated EDID length, including any HF-EEODB extensions. */
static inline size_t histb_hdmi_edid_bt2020(const struct drm_edid *drm_edid,
					    bool *rgb, bool *ycc)
{
	const struct edid *raw = drm_edid_raw(drm_edid);
	const u8 *edid, *cta;
	size_t block, extensions, pos, end, length;

	*rgb = false;
	*ycc = false;
	if (!raw)
		return 0;
	edid = (const u8 *)raw;
	extensions = raw->extensions;
	for (block = 1; block <= extensions; block++) {
		cta = edid + block * EDID_LENGTH;
		if (cta[0] != 0x02 || cta[1] < 3)
			continue;
		end = cta[2] ? cta[2] : 127;
		if (end < 4 || end > 127)
			continue;
		/* DRM validates the HF-EEODB override against the allocation size. */
		if (block == 1 && cta[2] >= 7 && (cta[4] >> 5) == 7 &&
		    (cta[4] & 0x1f) >= 2 && cta[5] == 0x78 && cta[6] &&
		    drm_edid_valid(drm_edid))
			extensions = cta[6];
		for (pos = 4; pos < end; pos += length + 1) {
			length = cta[pos] & 0x1f;
			if (pos + length + 1 > end)
				break;
			/* CTA extended tag 5: BT.2020 RGB bit 7, NCL YCC bit 6. */
			if ((cta[pos] >> 5) == 7 && length >= 3 &&
			    cta[pos + 1] == 5) {
				if (cta[pos + 2] & BIT(7))
					*rgb = true;
				if (cta[pos + 2] & BIT(6))
					*ycc = true;
			}
		}
	}

	return (extensions + 1) * EDID_LENGTH;
}

static inline int histb_hdmi_check_metadata(const struct drm_connector_state *conn_state)
{
	const struct hdr_output_metadata *metadata;
	const struct hdr_metadata_infoframe *type1;
	const struct hdr_static_metadata *sink =
		&conn_state->connector->display_info.hdr_sink_metadata.hdmi_type1;
	unsigned int i;

	if (conn_state->hdr_output_metadata) {
		if (conn_state->hdr_output_metadata->length != sizeof(*metadata))
			return -EINVAL;
		metadata = conn_state->hdr_output_metadata->data;
		type1 = &metadata->hdmi_metadata_type1;
		if (metadata->metadata_type || type1->metadata_type ||
		    (type1->eotf != HDMI_EOTF_SMPTE_ST2084 &&
		     type1->eotf != HDMI_EOTF_BT_2100_HLG) ||
		    !(sink->eotf & BIT(type1->eotf)) ||
		    !(sink->metadata_type & BIT(0)) ||
		    !conn_state->connector->display_info.is_hdmi ||
		    (conn_state->colorspace != DRM_MODE_COLORIMETRY_BT2020_RGB &&
		     conn_state->colorspace != DRM_MODE_COLORIMETRY_BT2020_YCC))
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(type1->display_primaries); i++)
			if (type1->display_primaries[i].x > 50000 ||
			    type1->display_primaries[i].y > 50000)
				return -EINVAL;
		if (type1->white_point.x > 50000 || type1->white_point.y > 50000 ||
		    (type1->max_display_mastering_luminance &&
		     type1->min_display_mastering_luminance >
		     (u32)type1->max_display_mastering_luminance * 10000) ||
		    (type1->max_cll && type1->max_fall > type1->max_cll))
			return -EINVAL;
	} else if (conn_state->colorspace != DRM_MODE_COLORIMETRY_DEFAULT) {
		/* No wide-gamut SDR conversion exists in this VDP/TX route. */
		return -EINVAL;
	}

	return 0;
}

static inline bool histb_hdmi_hdr_format_valid(const struct drm_connector_state *state,
					       bool bt2020_rgb, bool bt2020_ycc)
{
	bool rgb = state->hdmi.output_format == HDMI_COLORSPACE_RGB;

	return !state->hdr_output_metadata ||
	       (state->hdmi.output_bpc >= 10 &&
		rgb == (state->colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB) &&
		(rgb ? bt2020_rgb : bt2020_ycc));
}

#endif
