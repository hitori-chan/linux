/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Video Decoder driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on rkvdec driver by Collabora, Ltd.
 * Copyright (C) 2019 Collabora, Ltd.
 * Based on rkvdec driver by Google LLC. (Tomasz Figa <tfiga@chromium.org>)
 * Based on s5p-mfc driver by Samsung Electronics Co., Ltd.
 * Copyright (C) 2011 Samsung Electronics Co., Ltd.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>

#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "avd.h"

static bool avd_image_fmt_match(enum avd_image_fmt fmt1,
				enum avd_image_fmt fmt2)
{
	return fmt1 == fmt2 || fmt2 == AVD_IMG_FMT_ANY ||
	       fmt1 == AVD_IMG_FMT_ANY;
}

static bool avd_image_fmt_changed(struct avd_ctx *ctx,
				  enum avd_image_fmt image_fmt)
{
	if (image_fmt == AVD_IMG_FMT_ANY)
		return false;

	return ctx->image_fmt != image_fmt;
}

/*
 * Whether the capture buffers are of the stream's format, which set their size
 * and their reference copies': none that get_image_fmt() gives none for, nor
 * 10-bit 4:2:2, which has no format (P010 is 4:2:0). ANY, as S_FMT leaves it,
 * is sized as 8-bit 4:2:0.
 */
bool avd_image_fmt_fits(const struct avd_ctx *ctx, enum avd_image_fmt fmt)
{
	if (fmt == AVD_IMG_FMT_ANY || fmt == AVD_IMG_FMT_422_10BIT)
		return false;
	if (ctx->image_fmt == AVD_IMG_FMT_ANY)
		return fmt == AVD_IMG_FMT_420_8BIT;

	return fmt == ctx->image_fmt;
}

/*
 * Whether a picture can go into the Interchange buffers (always, into linear
 * ones). Their layout is that of their format's tile grid, the decoder writes
 * the picture's, and the display controller reads the framebuffer's: a picture
 * on another grid would be read with the wrong layout (1080 rows in 1088 is
 * the same grid). A monochrome one is refused: the decoder is not known to
 * write its chroma (not verified on this decoder).
 */
bool avd_ix_picture_fits(const struct avd_ctx *ctx, u32 width, u32 height,
			 bool mono)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;

	if (!avd_fmt_is_ix(pix->pixelformat))
		return true;

	return !mono &&
	       DIV_ROUND_UP(width, AVD_IX_TILE) ==
		       DIV_ROUND_UP(pix->width, AVD_IX_TILE) &&
	       DIV_ROUND_UP(height, AVD_IX_TILE) ==
		       DIV_ROUND_UP(pix->height, AVD_IX_TILE);
}

static u32 avd_enum_decoded_fmt(struct avd_ctx *ctx, int index,
				enum avd_image_fmt image_fmt)
{
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	int fmt_idx = -1;
	unsigned int i;

	if (WARN_ON(!desc))
		return 0;

	for (i = 0; i < desc->num_decoded_fmts; i++) {
		if (!avd_image_fmt_match(desc->decoded_fmts[i].image_fmt,
					 image_fmt))
			continue;
		fmt_idx++;
		if (index == fmt_idx)
			return desc->decoded_fmts[i].fourcc;
	}

	return 0;
}

static bool avd_is_valid_fmt(struct avd_ctx *ctx, u32 fourcc,
			     enum avd_image_fmt image_fmt)
{
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	unsigned int i;

	for (i = 0; i < desc->num_decoded_fmts; i++) {
		if (avd_image_fmt_match(desc->decoded_fmts[i].image_fmt,
					image_fmt) &&
		    desc->decoded_fmts[i].fourcc == fourcc)
			return true;
	}

	return false;
}

/*
 * A capture buffer: the linear picture, then the compressed image the decoder
 * keeps for a reference (comp), then what the codec keeps at the end. An
 * Interchange buffer has no linear picture (bytesperline 0): the compressed
 * image is the picture, from offset 0, in the display controller's layout
 * (drm/apple's apple_get_ix_layout(): each plane's data, then its metadata).
 */
static void avd_fill_decoded_pixfmt(struct avd_ctx *ctx,
				    struct v4l2_pix_format_mplane *pix_mp,
				    struct avd_comp *comp)
{
	struct v4l2_pix_format_mplane tail;

	if (avd_fmt_is_ix(pix_mp->pixelformat)) {
		memset(pix_mp->plane_fmt, 0, sizeof(pix_mp->plane_fmt));
		pix_mp->num_planes = 1;
		comp->start_offset = 0;
		fill_comp(comp, AVD_IMG_FMT_420_8BIT, pix_mp->width,
			  pix_mp->height);
		pix_mp->plane_fmt[0].sizeimage = comp->size;
	} else {
		v4l2_fill_pixfmt_mp(pix_mp, pix_mp->pixelformat, pix_mp->width,
				    pix_mp->height);
		comp->start_offset = pix_mp->plane_fmt[0].sizeimage;
		fill_comp(comp, ctx->image_fmt, pix_mp->width, pix_mp->height);
		pix_mp->plane_fmt[0].sizeimage += comp->size;
	}
	/* what the codecs keep at the end starts on the hardware's alignment (avd_plane_end) */
	pix_mp->plane_fmt[0].sizeimage = ALIGN(pix_mp->plane_fmt[0].sizeimage, AVD_ALIGN);
	if (!ctx->coded_fmt_desc->ops->adjust_decoded_fmt)
		return;

	/*
	 * The codecs place that for the coded size, which an Interchange
	 * picture may be narrower than (avd_fill_capture_fmt()).
	 */
	tail = *pix_mp;
	tail.width = max(tail.width, ctx->coded_fmt.fmt.pix_mp.width);
	tail.height = max(tail.height, ctx->coded_fmt.fmt.pix_mp.height);
	ctx->coded_fmt_desc->ops->adjust_decoded_fmt(ctx, &tail);
	pix_mp->plane_fmt[0].sizeimage = tail.plane_fmt[0].sizeimage;
}

static void avd_reset_fmt(struct avd_ctx *ctx, struct v4l2_format *f,
			  u32 fourcc)
{
	memset(f, 0, sizeof(*f));
	f->fmt.pix_mp.pixelformat = fourcc;
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

void avd_reset_decoded_fmt(struct avd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->decoded_fmt;
	u32 fourcc;

	fourcc = avd_enum_decoded_fmt(ctx, 0, ctx->image_fmt);
	avd_reset_fmt(ctx, f, fourcc);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	f->fmt.pix_mp.width = ctx->coded_fmt.fmt.pix_mp.width;
	f->fmt.pix_mp.height = ctx->coded_fmt.fmt.pix_mp.height;
	avd_fill_decoded_pixfmt(ctx, &f->fmt.pix_mp, &ctx->comp);
}

static int avd_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct avd_ctx *ctx =
		container_of(ctrl->handler, struct avd_ctx, ctrl_hdl);
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;

	if (desc->ops->try_ctrl)
		return desc->ops->try_ctrl(ctx, ctrl);

	return 0;
}

static int avd_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct avd_ctx *ctx =
		container_of(ctrl->handler, struct avd_ctx, ctrl_hdl);
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	enum avd_image_fmt image_fmt;
	struct vb2_queue *vq;

	/* Check if this change requires a capture format reset */
	if (!desc->ops->get_image_fmt)
		return 0;

	image_fmt = desc->ops->get_image_fmt(ctx, ctrl);
	if (avd_image_fmt_changed(ctx, image_fmt)) {
		vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		/*
		 * Buffers made before any depth was set are 8-bit 4:2:0's by
		 * their size. By their format too, or the stream is refused:
		 * S_FMT takes any of the codec's formats before the stream's
		 * controls, and the client would read an 8-bit picture as what
		 * it asked for. Once taken, the stream's format is the
		 * context's, as without buffers: a later S_FMT keeps to it.
		 */
		if (vb2_is_busy(vq)) {
			if (!avd_image_fmt_fits(ctx, image_fmt) ||
			    !avd_is_valid_fmt(ctx,
					      ctx->decoded_fmt.fmt.pix_mp.pixelformat,
					      image_fmt))
				return -EBUSY;
			ctx->image_fmt = image_fmt;
			return 0;
		}

		/*
		 * A format chosen before the stream's controls (S_FMT first:
		 * Interchange) was sized as 8-bit 4:2:0, and stays where the
		 * stream is that.
		 */
		if (ctx->image_fmt == AVD_IMG_FMT_ANY &&
		    avd_image_fmt_fits(ctx, image_fmt) &&
		    avd_is_valid_fmt(ctx, ctx->decoded_fmt.fmt.pix_mp.pixelformat,
				     image_fmt)) {
			ctx->image_fmt = image_fmt;
			return 0;
		}
		ctx->image_fmt = image_fmt;
		avd_reset_decoded_fmt(ctx);
	}

	return 0;
}

const struct v4l2_ctrl_ops avd_ctrl_ops = {
	.try_ctrl = avd_try_ctrl,
	.s_ctrl = avd_s_ctrl,
};

static const struct avd_ctrl_desc avd_hevc_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.cfg.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
		.cfg.type = V4L2_CTRL_TYPE_HEVC_SLICE_PARAMS,
		.cfg.dims = { 600 },
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_PPS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.cfg.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.cfg.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.cfg.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.cfg.min = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.cfg.def = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.cfg.max = V4L2_STATELESS_HEVC_START_CODE_NONE,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS,
		.cfg.dims = { 256 },
		.cfg.max = 0xffffffff,
		.cfg.step = 1,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.cfg.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.cfg.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.cfg.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.cfg.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
	},
};

static const struct avd_ctrls avd_hevc_ctrls = {
	.ctrls = avd_hevc_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_hevc_ctrl_descs),
};

static const struct avd_decoded_fmt_desc avd_hevc_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		/* TODO: missing P210 */
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
};

static const struct avd_ctrl_desc avd_h264_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_PPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SCALING_MATRIX,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_PRED_WEIGHTS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SLICE_PARAMS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.cfg.min = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.cfg.max = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.cfg.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_START_CODE,
		.cfg.min = V4L2_STATELESS_H264_START_CODE_NONE,
		.cfg.max = V4L2_STATELESS_H264_START_CODE_NONE,
		.cfg.def = V4L2_STATELESS_H264_START_CODE_NONE,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE,
		.cfg.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422_INTRA,
		.cfg.menu_skip_mask =
			BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED) |
			BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_PREDICTIVE),
		.cfg.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.cfg.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.cfg.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
	},
};

static const struct avd_ctrls avd_h264_ctrls = {
	.ctrls = avd_h264_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_h264_ctrl_descs),
};

static const struct avd_decoded_fmt_desc avd_h264_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		/* TODO: missing P210 */
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
};

static const struct avd_ctrl_desc avd_vp9_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_VP9_FRAME,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_VP9_COMPRESSED_HDR,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
		.cfg.max = V4L2_MPEG_VIDEO_VP9_PROFILE_3,
		.cfg.def = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	},
};

static const struct avd_ctrls avd_vp9_ctrls = {
	.ctrls = avd_vp9_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_vp9_ctrl_descs),
};

static const struct avd_decoded_fmt_desc avd_vp9_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
};

static const struct avd_decoded_fmt_desc avd_av1_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		/* TODO: missing P210 */
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
};

static const struct avd_ctrl_desc avd_av1_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
		.cfg.dims = { V4L2_AV1_MAX_TILE_COUNT },
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_FRAME,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
	},
};

static const struct avd_ctrls avd_av1_ctrls = {
	.ctrls = avd_av1_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_av1_ctrl_descs),
};

static const struct avd_coded_fmt_desc avd_coded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_HEVC_SLICE,
		.frmsize = {
			.min_width = 64,
			.max_width = 16384,
			.step_width = 64,
			.min_height = 64,
			.max_height = 16384,
			.step_height = 16,
		},
		.ctrls = &avd_hevc_ctrls,
		.ops = &avd_hevc_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_hevc_decoded_fmts),
		.subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF,
		.decoded_fmts = avd_hevc_decoded_fmts,
		.capability = AVD_CAPABILITY_HEVC,
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.frmsize = {
			.min_width = 64,
			.max_width = 4096,
			.step_width = 64,
			.min_height = 64,
			.max_height = 4096,
			.step_height = 16,
		},
		.ctrls = &avd_h264_ctrls,
		.ops = &avd_h264_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_h264_decoded_fmts),
		.decoded_fmts = avd_h264_decoded_fmts,
		.subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF,
		.capability = AVD_CAPABILITY_H264,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP9_FRAME,
		.frmsize = {
			.min_width = 64,
			.max_width = 4096,
			.step_width = 64,
			.min_height = 64,
			.max_height = 4096,
			.step_height = 16,
		},
		.ctrls = &avd_vp9_ctrls,
		.ops = &avd_vp9_fmt_ops,
		.resizes = true,
		.num_decoded_fmts = ARRAY_SIZE(avd_vp9_decoded_fmts),
		.decoded_fmts = avd_vp9_decoded_fmts,
		.capability = AVD_CAPABILITY_VP9,
	},
	{
		.fourcc = V4L2_PIX_FMT_AV1_FRAME,
		.frmsize = {
			.min_width = 64,
			.max_width = 16384,
			.step_width = 64,
			.min_height = 64,
			.max_height = 16384,
			.step_height = 16,
		},
		.ctrls = &avd_av1_ctrls,
		.ops = &avd_av1_fmt_ops,
		.resizes = true,
		.num_decoded_fmts = ARRAY_SIZE(avd_av1_decoded_fmts),
		.decoded_fmts = avd_av1_decoded_fmts,
		.capability = AVD_CAPABILITY_AV1,
	},
};

static bool avd_is_capable(struct avd_ctx *ctx, unsigned int capability)
{
	return (ctx->dev->capabilities & capability) == capability;
}

static const struct avd_coded_fmt_desc *
avd_enum_coded_fmt_desc(struct avd_ctx *ctx, int index)
{
	int fmt_idx = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (!avd_is_capable(ctx, avd_coded_fmts[i].capability))
			continue;
		fmt_idx++;
		if (index == fmt_idx)
			return &avd_coded_fmts[i];
	}

	return NULL;
}

static const struct avd_coded_fmt_desc *
avd_find_coded_fmt_desc(struct avd_ctx *ctx, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability) &&
		    avd_coded_fmts[i].fourcc == fourcc)
			return &avd_coded_fmts[i];
	}

	return NULL;
}

void avd_reset_coded_fmt(struct avd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->coded_fmt;

	ctx->coded_fmt_desc = avd_enum_coded_fmt_desc(ctx, 0);
	avd_reset_fmt(ctx, f, ctx->coded_fmt_desc->fourcc);

	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.width = ctx->coded_fmt_desc->frmsize.min_width;
	f->fmt.pix_mp.height = ctx->coded_fmt_desc->frmsize.min_height;

	f->fmt.pix_mp.num_planes = 1;
	if (!f->fmt.pix_mp.plane_fmt[0].sizeimage)
		f->fmt.pix_mp.plane_fmt[0].sizeimage =
			f->fmt.pix_mp.width * f->fmt.pix_mp.height;
}

static int avd_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	if (fsize->index != 0)
		return -EINVAL;

	desc = avd_find_coded_fmt_desc(ctx, fsize->pixel_format);
	if (!desc)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width = 1;
	fsize->stepwise.max_width = desc->frmsize.max_width;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = 1;
	fsize->stepwise.max_height = desc->frmsize.max_height;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int avd_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	struct avd_dev *avd = video_drvdata(file);
	struct video_device *vdev = video_devdata(file);

	strscpy(cap->driver, avd->dev->driver->name, sizeof(cap->driver));
	strscpy(cap->card, vdev->name, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 avd->dev->driver->name);
	return 0;
}

/* TRY_FMT changes no state: the buffers' layout, comp, is the caller's. */
static int avd_fill_capture_fmt(struct file *file, struct v4l2_format *f,
				struct avd_comp *comp)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *coded_desc;

	/*
	 * The codec context should point to a coded format desc, if the format
	 * on the coded end has not been set yet, it should point to the
	 * default value.
	 */
	coded_desc = ctx->coded_fmt_desc;
	if (WARN_ON(!coded_desc)) {
		dev_err(ctx->dev->dev, "no coded desc!");
		return -EINVAL;
	}

	if (!avd_is_valid_fmt(ctx, pix_mp->pixelformat, ctx->image_fmt))
		pix_mp->pixelformat =
			avd_enum_decoded_fmt(ctx, 0, ctx->image_fmt);

	/* Always apply the frmsize constraint of the coded end. */
	if (avd_fmt_is_ix(pix_mp->pixelformat)) {
		/*
		 * An Interchange buffer is laid out on the picture's tile
		 * columns (avd_ix_picture_fits()). The coded width steps by
		 * 64, so it stands for pictures up to 63 pixels narrower: this
		 * one steps by the tile, down to the first column such a
		 * picture ends in (854 wide, coded 896: 864).
		 */
		struct v4l2_frmsize_stepwise ix = coded_desc->frmsize;
		u32 coded_w = ctx->coded_fmt.fmt.pix_mp.width;
		u32 coded_step = coded_desc->frmsize.step_width;

		ix.step_width = AVD_IX_TILE;
		if (coded_w > ix.min_width)
			ix.min_width = max(ix.min_width,
					   ALIGN(coded_w - coded_step + 1,
						 AVD_IX_TILE));
		pix_mp->width = max(pix_mp->width, ix.min_width);
		pix_mp->height = max(pix_mp->height,
				     ctx->coded_fmt.fmt.pix_mp.height);
		v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
					       &ix);
	} else {
		pix_mp->width = max(pix_mp->width,
				    ctx->coded_fmt.fmt.pix_mp.width);
		pix_mp->height = max(pix_mp->height,
				     ctx->coded_fmt.fmt.pix_mp.height);
		v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
					       &coded_desc->frmsize);
	}

	avd_fill_decoded_pixfmt(ctx, pix_mp, comp);
	pix_mp->field = V4L2_FIELD_NONE;

	return 0;
}

static int avd_try_capture_fmt(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct avd_comp comp = {};

	return avd_fill_capture_fmt(file, f, &comp);
}

static int avd_try_output_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	desc = avd_find_coded_fmt_desc(ctx, pix_mp->pixelformat);
	if (!desc) {
		desc = avd_enum_coded_fmt_desc(ctx, 0);
		pix_mp->pixelformat = desc->fourcc;
	}

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
				       &desc->frmsize);

	pix_mp->field = V4L2_FIELD_NONE;
	/* All coded formats are considered single planar for now. */
	pix_mp->num_planes = 1;

	if (!pix_mp->plane_fmt[0].sizeimage)
		pix_mp->plane_fmt[0].sizeimage =
			pix_mp->width * f->fmt.pix_mp.height;

	return 0;
}

/* Longer than the watchdog gives a frame, which then ends in an error. */
#define AVD_WAIT_MS	3000

/*
 * For an ioctl, a wait for its context's frames. vdev_lock, which it has and
 * every client's ioctls take, is let go meanwhile: what that guards is to be
 * looked at again. An error for a process killed, or past the end.
 */
#define avd_wait_frames(ctx, end, cond)					\
({									\
	struct mutex *__lock = &(ctx)->dev->vdev_lock;			\
	long __left = max((long)((end) - jiffies), 0L);			\
									\
	mutex_unlock(__lock);						\
	__left = wait_event_killable_timeout((ctx)->fh.m2m_ctx->finished, \
					     cond, __left);		\
	mutex_lock(__lock);						\
	__left > 0 ? 0 : __left ? (int)__left : -EBUSY;			\
})

/* Frames in the hardware, or that go there by themselves. */
static bool avd_frames_left(struct avd_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	return READ_ONCE(ctx->running) ||
	       (v4l2_m2m_num_src_bufs_ready(m2m_ctx) &&
		v4l2_m2m_num_dst_bufs_ready(m2m_ctx) &&
		vb2_is_streaming(&m2m_ctx->out_q_ctx.q) &&
		vb2_is_streaming(&m2m_ctx->cap_q_ctx.q));
}

/*
 * Returns with run_lock held, for S_FMT. A stream that may change its size
 * first has its frames end: the client knows of none left to wait for when the
 * last was one not shown (GStreamer), and EBUSY would end its stream.
 */
static int avd_lock_formats(struct avd_ctx *ctx)
{
	unsigned long end = jiffies + msecs_to_jiffies(AVD_WAIT_MS);
	struct mutex *run_lock = &ctx->dev->run_lock;
	int ret;

	mutex_lock(run_lock);
	while (ctx->coded_fmt_desc->resizes && avd_frames_left(ctx)) {
		mutex_unlock(run_lock);
		ret = avd_wait_frames(ctx, end, !avd_frames_left(ctx));
		if (ret)
			return ret;
		mutex_lock(run_lock);
	}

	return 0;
}

/*
 * Whether the formats may change under the buffers there are: a VP9 or AV1
 * stream's size may at an inter frame, whose references are the capture
 * buffers of the old size, each with its layout (struct avd_decoded_buffer).
 * Not with a frame that waits for a capture buffer: it was queued for the old
 * formats. A capture buffer too small for the new ones fails its frame
 * (avd_run_preamble()).
 */
static bool avd_can_resize(struct avd_ctx *ctx)
{
	return ctx->coded_fmt_desc->resizes &&
	       !v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx);
}

static int avd_s_capture_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq;
	int ret;

	ret = avd_lock_formats(ctx);
	if (ret)
		return ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
			     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(vq) && !avd_can_resize(ctx))
		ret = -EBUSY;
	else
		ret = avd_fill_capture_fmt(file, f, &ctx->comp);
	if (!ret)
		ctx->decoded_fmt = *f;

	mutex_unlock(&ctx->dev->run_lock);
	return ret;
}

/* Under run_lock. */
static int avd_set_output_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	const struct avd_coded_fmt_desc *desc;
	struct v4l2_format *cap_fmt;
	struct vb2_queue *peer_vq, *vq;
	bool resize;
	int ret;

	/*
	 * In order to support dynamic resolution change, the decoder admits
	 * a resolution change, as long as the pixelformat remains.
	 */
	vq = v4l2_m2m_get_vq(m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (vb2_is_busy(vq) && f->fmt.pix_mp.pixelformat !=
				       ctx->coded_fmt.fmt.pix_mp.pixelformat)
		return -EBUSY;

	/*
	 * It resets the CAPTURE queue's format: not while streaming, nor with
	 * buffers there, unless the codec takes that.
	 */
	peer_vq = v4l2_m2m_get_vq(m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	resize = vb2_is_streaming(vq) || vb2_is_busy(peer_vq);
	if (resize && (f->fmt.pix_mp.pixelformat !=
			       ctx->coded_fmt.fmt.pix_mp.pixelformat ||
		       !avd_can_resize(ctx)))
		return -EBUSY;

	ret = avd_try_output_fmt(file, priv, f);
	if (ret)
		return ret;

	desc = avd_find_coded_fmt_desc(ctx, f->fmt.pix_mp.pixelformat);
	if (!desc)
		return -EINVAL;
	ctx->coded_fmt_desc = desc;
	ctx->coded_fmt = *f;

	/*
	 * Current decoded format might have become invalid with newly
	 * selected codec, so reset it to default just to be safe and
	 * keep internal driver state sane. User is mandated to set
	 * the decoded format again after we return, so we don't need
	 * anything smarter.
	 *
	 * Note that this will propagates any size changes to the decoded format.
	 */
	if (!resize)
		ctx->image_fmt = AVD_IMG_FMT_ANY;
	avd_reset_decoded_fmt(ctx);

	/* Propagate colorspace information to capture. */
	cap_fmt = &ctx->decoded_fmt;
	cap_fmt->fmt.pix_mp.colorspace = f->fmt.pix_mp.colorspace;
	cap_fmt->fmt.pix_mp.xfer_func = f->fmt.pix_mp.xfer_func;
	cap_fmt->fmt.pix_mp.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	cap_fmt->fmt.pix_mp.quantization = f->fmt.pix_mp.quantization;

	/* The codec's queue features, not those of the one set before it */
	vq->subsystem_flags &= ~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
	vq->subsystem_flags |= desc->subsystem_flags;

	return 0;
}

static int avd_s_output_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = avd_lock_formats(ctx);
	if (ret)
		return ret;

	ret = avd_set_output_fmt(file, priv, f);
	mutex_unlock(&ctx->dev->run_lock);
	return ret;
}

static int avd_g_output_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);

	*f = ctx->coded_fmt;
	return 0;
}

static int avd_g_capture_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);

	*f = ctx->decoded_fmt;
	return 0;
}

static int avd_enum_output_fmt(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	desc = avd_enum_coded_fmt_desc(ctx, f->index);
	if (!desc)
		return -EINVAL;

	f->pixelformat = desc->fourcc;
	return 0;
}

static int avd_enum_capture_fmt(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	u32 fourcc;

	fourcc = avd_enum_decoded_fmt(ctx, f->index, ctx->image_fmt);
	if (!fourcc)
		return -EINVAL;

	f->pixelformat = fourcc;
	return 0;
}

/* Whether the running frame has one of the capture buffers. */
static bool avd_range_read(struct avd_ctx *ctx,
			   const struct v4l2_remove_buffers *d)
{
	struct vb2_queue *vq = &ctx->fh.m2m_ctx->cap_q_ctx.q;
	struct vb2_buffer *vb;
	u32 i;

	if (!ctx->running)
		return false;

	for (i = 0; i < d->count && i < vq->max_num_buffers; i++) {
		vb = vb2_get_buffer(vq, d->index + i);
		if (vb && vb2_to_avd_decoded_buf(vb)->run_id == ctx->run_id)
			return true;
	}

	return false;
}

/*
 * A stream that changed its size drops the buffers of the old one: not while
 * the hardware reads one of them as a reference, and with no frame made
 * meanwhile, which could find one.
 */
static int avd_remove_bufs(struct file *file, void *priv,
			   struct v4l2_remove_buffers *d)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	unsigned long end = jiffies + msecs_to_jiffies(AVD_WAIT_MS);
	struct mutex *run_lock = &ctx->dev->run_lock;
	u32 run;
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(d->type))
		return v4l2_m2m_ioctl_remove_bufs(file, priv, d);

	mutex_lock(run_lock);
	while (avd_range_read(ctx, d)) {
		run = ctx->run_id;
		mutex_unlock(run_lock);
		ret = avd_wait_frames(ctx, end,
				      !READ_ONCE(ctx->running) ||
				      READ_ONCE(ctx->run_id) != run);
		if (ret)
			return ret;
		mutex_lock(run_lock);
	}

	/* an open job has its references' addresses already */
	if (d->count && ctx->job.segments) {
		ret = -EBUSY;
	} else {
		ctx->removing = true;
		ret = v4l2_m2m_ioctl_remove_bufs(file, priv, d);
		ctx->removing = false;
	}

	mutex_unlock(run_lock);
	return ret;
}

const struct v4l2_ioctl_ops avd_ioctl_ops = {
	.vidioc_querycap = avd_querycap,
	.vidioc_enum_framesizes = avd_enum_framesizes,

	.vidioc_try_fmt_vid_cap_mplane = avd_try_capture_fmt,
	.vidioc_try_fmt_vid_out_mplane = avd_try_output_fmt,
	.vidioc_s_fmt_vid_out_mplane = avd_s_output_fmt,
	.vidioc_s_fmt_vid_cap_mplane = avd_s_capture_fmt,
	.vidioc_g_fmt_vid_out_mplane = avd_g_output_fmt,
	.vidioc_g_fmt_vid_cap_mplane = avd_g_capture_fmt,
	.vidioc_enum_fmt_vid_out = avd_enum_output_fmt,
	.vidioc_enum_fmt_vid_cap = avd_enum_capture_fmt,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs = avd_remove_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
};

static int avd_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_format *f;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		f = &ctx->coded_fmt;
	else
		f = &ctx->decoded_fmt;

	if (*num_planes) {
		if (*num_planes != f->fmt.pix_mp.num_planes)
			return -EINVAL;

		for (i = 0; i < f->fmt.pix_mp.num_planes; i++) {
			if (sizes[i] < f->fmt.pix_mp.plane_fmt[i].sizeimage)
				return -EINVAL;
		}
	} else {
		*num_planes = f->fmt.pix_mp.num_planes;
		for (i = 0; i < f->fmt.pix_mp.num_planes; i++)
			sizes[i] = f->fmt.pix_mp.plane_fmt[i].sizeimage;
	}

	return 0;
}

static int avd_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_format *f;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		f = &ctx->coded_fmt;
	else
		f = &ctx->decoded_fmt;

	for (i = 0; i < f->fmt.pix_mp.num_planes; ++i) {
		u32 sizeimage = f->fmt.pix_mp.plane_fmt[i].sizeimage;

		if (vb2_plane_size(vb, i) < sizeimage)
			return -EINVAL;
	}

	/*
	 * Buffer's bytesused must be written by driver for CAPTURE buffers.
	 * (for OUTPUT buffers, if userspace passes 0 bytesused, v4l2-core sets
	 * it to buffer length).
	 */
	if (V4L2_TYPE_IS_CAPTURE(vq->type))
		vb2_set_plane_payload(vb, 0,
				      f->fmt.pix_mp.plane_fmt[0].sizeimage);

	return 0;
}

/* Returns with run_lock held, the hardware not reading the buffer. */
static void avd_lock_unread(struct avd_ctx *ctx, struct avd_decoded_buffer *buf)
{
	struct mutex *run_lock = &ctx->dev->run_lock;

	mutex_lock(run_lock);
	while (ctx->running && buf->run_id == ctx->run_id) {
		mutex_unlock(run_lock);
		wait_event(ctx->fh.m2m_ctx->finished,
			   !READ_ONCE(ctx->running) ||
			   READ_ONCE(ctx->run_id) != buf->run_id);
		mutex_lock(run_lock);
	}
}

/*
 * Write back what the CPU wrote into a NON_COHERENT buffer of the queue's own:
 * vb2 does so at the next QBUF only, and the display reads the memory before.
 * A page at a time: the memory is contiguous for the device alone.
 */
static void avd_buf_clean(struct vb2_buffer *vb, u32 offset, u32 size)
{
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0) + offset;
	dma_addr_t end = addr + size;

	while (addr < end) {
		size_t len = min_t(size_t, end - addr,
				   PAGE_SIZE - offset_in_page(addr));

		dma_sync_single_for_device(vb->vb2_queue->dev, addr, len,
					   DMA_BIDIRECTIONAL);
		addr += len;
	}
}

/*
 * A capture buffer goes back to the client, its queue's lock held. The decoder
 * writes no chroma for a monochrome picture (seen of AV1's: what the buffer
 * held stays; H.264's and HEVC's come out as a new buffer's zeros), which is
 * green: neutral instead. At each picture and not once a buffer: one with
 * chroma may be decoded into it in between.
 *
 * The mapping is cached for NON_COHERENT memory, an imported buffer's by its
 * exporter's choice (another decoder instance's, for our VA-API driver): the
 * lines go to the memory before the client has the buffer.
 */
static void avd_buf_finish(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct avd_decoded_buffer *buf;
	struct dma_buf *dbuf = NULL;
	void *plane;

	if (!V4L2_TYPE_IS_CAPTURE(vb->type) || vb->state != VB2_BUF_STATE_DONE)
		return;

	buf = vb2_to_avd_decoded_buf(vb);
	if (!buf->mono_size)
		return;

	if (vb->memory == VB2_MEMORY_DMABUF)
		dbuf = vb->planes[0].dbuf;

	plane = vb2_plane_vaddr(vb, 0);
	if (!plane || (dbuf && dma_buf_begin_cpu_access(dbuf, DMA_TO_DEVICE))) {
		dev_warn_once(ctx->dev->dev,
			      "a monochrome picture's chroma is not mapped\n");
		return;
	}

	if (buf->mono_wide)
		memset16(plane + buf->mono_offset, 0x8000, buf->mono_size / 2);
	else
		memset(plane + buf->mono_offset, 0x80, buf->mono_size);

	if (dbuf)
		dma_buf_end_cpu_access(dbuf, DMA_TO_DEVICE);
	else if (vb->vb2_queue->non_coherent_mem)
		avd_buf_clean(vb, buf->mono_offset, buf->mono_size);
}

/*
 * The buffer's memory goes, or another DMA-BUF takes its place.
 *
 * The second (QBUF, PREPARE_BUF) may come while the hardware reads the old one
 * as the running frame's reference: that frame ends first, as at a STREAMOFF,
 * and a later one finds the buffer no more. In the first case the queue is not
 * streaming, the buffer is a new one, or REMOVE_BUFS has run_lock: no frame has
 * it, and run_lock is not taken under vb2's mmap_lock.
 */
static void avd_buf_cleanup(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct avd_decoded_buffer *buf;
	bool live;

	if (!V4L2_TYPE_IS_CAPTURE(vb->type))
		return;

	buf = vb2_to_avd_decoded_buf(vb);
	live = buf->run_id && vb2_is_streaming(vb->vb2_queue) && !ctx->removing;
	if (live) {
		avd_lock_unread(ctx, buf);
		/* nor does an open job name it */
		if (buf->run_id == ctx->run_id)
			avd_drop_job(ctx);
	}

	vb->copied_timestamp = 0;
	avd_buf_free(ctx->dev, &buf->av1_cdfs);
	avd_shared_buf_put(buf->av1_seg);
	buf->av1_seg = NULL;

	if (live)
		mutex_unlock(&ctx->dev->run_lock);
}

static void avd_buf_queue(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int avd_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static void avd_buf_request_complete(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_hdl);
}

static void avd_queue_cleanup(struct vb2_queue *vq, u32 state)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);

	while (true) {
		struct vb2_v4l2_buffer *vbuf;

		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (!vbuf)
			break;

		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
					   &ctx->ctrl_hdl);
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int avd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);
	const struct avd_coded_fmt_desc *desc;
	int ret;

	if (V4L2_TYPE_IS_CAPTURE(q->type))
		return 0;

	desc = ctx->coded_fmt_desc;
	if (WARN_ON(!desc))
		return -EINVAL;

	if (desc->ops->start) {
		ret = desc->ops->start(ctx);
		if (ret) {
			avd_queue_cleanup(q, VB2_BUF_STATE_QUEUED);
			return ret;
		}
	}

	return 0;
}

static void avd_stop_streaming(struct vb2_queue *q)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;

		if (WARN_ON(!desc))
			return;

		if (desc->ops->stop)
			desc->ops->stop(ctx);
	} else {
		/* its header names the picture and references, free to go now */
		avd_drop_job(ctx);
	}

	avd_queue_cleanup(q, VB2_BUF_STATE_ERROR);
	/* the frames an S_FMT of another thread waits for */
	wake_up(&ctx->fh.m2m_ctx->finished);
}

const struct vb2_ops avd_queue_ops = {
	.queue_setup = avd_queue_setup,
	.buf_prepare = avd_buf_prepare,
	.buf_finish = avd_buf_finish,
	.buf_cleanup = avd_buf_cleanup,
	.buf_queue = avd_buf_queue,
	.buf_out_validate = avd_buf_out_validate,
	.buf_request_complete = avd_buf_request_complete,
	.start_streaming = avd_start_streaming,
	.stop_streaming = avd_stop_streaming,
};

void avd_job_finish_no_pm(struct avd_ctx *ctx, enum vb2_buffer_state result)
{
	if (ctx->coded_fmt_desc->ops->done) {
		struct vb2_v4l2_buffer *src_buf, *dst_buf;

		src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
		dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		ctx->coded_fmt_desc->ops->done(ctx, src_buf, dst_buf, result);
	}

	/* the last use of the context, but for the queues, whose end wakes */
	WRITE_ONCE(ctx->running, false);
	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx,
					 result);
}

void avd_job_finish(struct avd_ctx *ctx, enum vb2_buffer_state result)
{
	struct avd_dev *avd = ctx->dev;

	avd->busy_ns += ktime_to_ns(ktime_sub(ktime_get(), avd->run_start));
	pm_runtime_put_autosuspend(avd->dev);
	avd_job_finish_no_pm(ctx, result);
}

/*
 * The job's buffers and, through the request, its controls. The error is of a
 * control the driver refused (a new depth with CAPTURE's buffers made): it and
 * those after it keep the last frame's values, so the frame must not decode.
 */
int avd_run_preamble(struct avd_ctx *ctx, struct avd_run *run)
{
	struct media_request *src_req;
	struct avd_decoded_buffer *dst;
	int ret = 0;

	memset(run, 0, sizeof(*run));

	run->bufs.src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	run->bufs.dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	run->coded_in =
		vb2_dma_contig_plane_dma_addr(&run->bufs.src->vb2_buf, 0);
	run->y_out = vb2_dma_contig_plane_dma_addr(&run->bufs.dst->vb2_buf, 0);
	run->uv_out = run->y_out +
		      ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].bytesperline *
			      ctx->decoded_fmt.fmt.pix_mp.height;

	run->comp_out = run->y_out + ctx->comp.start_offset;
	/*
	 * DECOMP has the decoder write the linear picture too. An Interchange
	 * picture is the compressed image alone: the linear addresses and
	 * pitches go unused (not verified here: reported byte-exact on a
	 * decoder that binds as t8122's, as this one does).
	 */
	ctx->decomp = !avd_fmt_is_ix(ctx->decoded_fmt.fmt.pix_mp.pixelformat);

	dst = vb2_to_avd_decoded_buf(&run->bufs.dst->vb2_buf);
	dst->run_id = ctx->run_id;
	dst->mono_size = 0;

	/* Apply request(s) controls if needed. */
	src_req = run->bufs.src->vb2_buf.req_obj.req;
	if (src_req)
		ret = v4l2_ctrl_request_setup(src_req, &ctx->ctrl_hdl);

	v4l2_m2m_buf_copy_metadata(run->bufs.src, run->bufs.dst);

	/* queued before the formats grew (avd_can_resize()) */
	if (vb2_plane_size(&run->bufs.dst->vb2_buf, 0) <
	    ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].sizeimage)
		return ret ?: -EINVAL;

	memcpy(&dst->comp, &ctx->comp, sizeof(ctx->comp));
	dst->addr = run->y_out;
	dst->end = avd_plane_end(&run->bufs.dst->vb2_buf);
	return ret;
}

/*
 * The run's picture is monochrome: its chroma, 4:2:0's in the linear picture
 * (avd_ix_picture_fits() takes none into an Interchange buffer), is the
 * driver's to write once it is decoded (avd_buf_finish()).
 */
void avd_run_mono(struct avd_ctx *ctx, struct avd_run *run)
{
	struct avd_decoded_buffer *dst =
		vb2_to_avd_decoded_buf(&run->bufs.dst->vb2_buf);

	dst->mono_offset = run->uv_out - run->y_out;
	dst->mono_size = dst->mono_offset / 2;
	dst->mono_wide = ctx->decoded_fmt.fmt.pix_mp.pixelformat ==
			 V4L2_PIX_FMT_P010;
}

void avd_run_postamble(struct avd_ctx *ctx, struct avd_run *run)
{
	struct media_request *src_req = run->bufs.src->vb2_buf.req_obj.req;

	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_hdl);
}

static int avd_add_ctrls(struct avd_ctx *ctx, const struct avd_ctrls *ctrls)
{
	unsigned int i;

	for (i = 0; i < ctrls->num_ctrls; i++) {
		const struct v4l2_ctrl_config *cfg = &ctrls->ctrls[i].cfg;

		v4l2_ctrl_new_custom(&ctx->ctrl_hdl, cfg, ctx);
		if (ctx->ctrl_hdl.error)
			return ctx->ctrl_hdl.error;
	}

	return 0;
}

int avd_init_ctrls(struct avd_ctx *ctx)
{
	unsigned int i, nctrls = 0;
	int ret;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++)
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability))
			nctrls += avd_coded_fmts[i].ctrls->num_ctrls;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, nctrls);

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability)) {
			ret = avd_add_ctrls(ctx, avd_coded_fmts[i].ctrls);
			if (ret)
				goto err_free_handler;
		}
	}

	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	if (ret)
		goto err_free_handler;

	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;
	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	return ret;
}
