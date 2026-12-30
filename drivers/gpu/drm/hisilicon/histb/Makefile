# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_DRM_HISI_HISTB) += histb-vdp.o
histb-vdp-y := histb-vdp-drv.o histb-vdp-timing.o histb-vdp-plane.o histb-vdp-gfx.o \
	       histb-vdp-video.o histb-vdp-output.o histb-vdp-zme.o \
	       histb-vdp-hdr.o histb-vdp-tonemap.o histb-vdp-pq-wbc.o
histb-vdp-$(CONFIG_VIDEO_DEV) += histb-vdp-vbi.o
