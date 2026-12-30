# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_VIDEO_HISTB_MEDIA_SMMU) += histb-media-smmu.o
obj-$(CONFIG_VIDEO_HISTB_VPSS) += histb-vpss.o
histb-vpss-y := histb-vpss-core.o histb-vpss-cv200.o histb-vpss-tables.o \
		histb-vpss-gk6323.o histb-vpss-gk6323-pq.o \
		histb-vpss-gk6323-lchdr.o histb-vpss-mcdi.o histb-vpss-m2m.o
obj-$(CONFIG_VIDEO_HISTB_VDEC_PARSER) += histb-vdec-parser.o
histb-vdec-parser-y := histb-vdec-mpeg1.o histb-vdec-mpeg4.o histb-vdec-vc1.o \
		       histb-vdec-vp6.o
obj-$(CONFIG_VIDEO_HISTB_VDEC) += histb-vdec.o
histb-vdec-y := histb-vdec-core.o histb-vdec-tables.o histb-vdec-v5r6.o \
		histb-vdec-avs2.o histb-vdec-mvc.o histb-vdec-mvc-ingress.o \
		histb-vdec-rv.o
obj-$(CONFIG_VIDEO_GK6323_VDEC) += gk-vdec/
obj-$(CONFIG_VIDEO_GK6323_TDE) += gk-tde.o
gk-tde-y := gk-tde-core.o gk-tde-2d.o gk-tde-clut.o gk-tde-hwc.o gk-tde-v4l2.o
obj-$(CONFIG_VIDEO_HISTB_VENC) += histb-venc.o
histb-venc-y := histb-venc-core.o histb-venc-cv200.o histb-venc-v4l2.o \
		histb-venc-rc.o histb-venc-stream.o histb-venc-v500.o \
		histb-venc-v500-syntax.o histb-venc-avbr-policy.o histb-venc-bframe.o
obj-$(CONFIG_VIDEO_HISTB_JPGD) += histb-jpgd.o
obj-$(CONFIG_VIDEO_HISTB_JPGE) += histb-jpge.o
obj-$(CONFIG_VIDEO_HISTB_PNG) += histb-png.o
histb-png-y := histb-png-core.o histb-png-v4l2.o
obj-$(CONFIG_DVB_HISTB_DMX) += histb-dmx.o
histb-dmx-y := histb-dmx-core.o histb-dmx-hw.o histb-dmx-stream.o histb-dmx-ca.o \
	       histb-dmx-ram.o
