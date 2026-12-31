// SPDX-License-Identifier: GPL-2.0-only
/*
 * Based on Rockship RGA driver
 * Copyright (C) 2025-2026 Pengutronix e.K.
 * Author: Sven Püschel <s.pueschel@pengutronix.de>
 *
 * Copyright (C) 2026 The Asahi Linux Contributors
 * Copyright (C) 2026 Sofus Forstreuter <sofus.c@icloud.com>
 */

#include <linux/videodev2.h>
#include <linux/pm_runtime.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/printk.h>

#include <media/v4l2-common.h>

#include "msr-hw.h"
#include "msr.h"
#include "piodma.h"

enum msr_scaling_dir {
	MSR_VERTICAL,
	MSR_HORIZONTAL
};

static const struct msr_clip defclip = {
	.pre = {
		.max = { 0x7fffffff, 0x7fffffff, 0x7fffffff },
		.min = { 0x80000001, 0x80000001, 0x80000001 },
	},
	.post = {
		.max = { 0x7fffffff, 0x7fffffff, 0x7fffffff },
		.min = { 0x80000001, 0x80000001, 0x80000001 },
	}
};

static void msr_write(struct msr_ctx *ctx, size_t off, const void *src,
		      size_t count)
{
	if (ctx->msr->piodma) {
		int ret = piodma_add_packet(ctx->msr->piodma, off, src, count);
		if (ret) {
			dev_err(ctx->msr->dev, "piodma_add_packet: %d\n", ret);
		}
	} else {
		void __iomem *dst = ctx->msr->base + off;

#ifdef CONFIG_ARM64
		__iowrite32_copy(dst, src, count);
#else
		memcpy_toio(dst, src, count * 4);
#endif
	}
}

#define msr_writel(ctx, val, off) do { \
	u32 tmp = val; msr_write(ctx, off, &tmp, 1); \
} while (false)
#define msr_writeq(ctx, val, off) do { \
	u64 tmp = val; msr_write(ctx, off, &tmp, 2); \
} while (false)

#define DIV_FIXED(v, d, frac)	(((u64)(v) << (frac)) / (d))

/*
 * The picture is turned before it is scaled: the scalers run along the
 * destination's sides, and at a quarter turn the lines that the vertical one
 * takes are the source's columns.
 */
static u32 msr_scaled_side(const struct msr_ctx *ctx, enum msr_scaling_dir dir,
			   bool turned)
{
	if ((dir == MSR_VERTICAL) != turned)
		return ctx->src.run.h;

	return ctx->src.run.w;
}

/*
 * 10 bits packed three to a 32-bit word, in two planes: macOS's 'p420' and
 * the like, and the compressed ones it stores as these.
 */
static bool msr_fmt_packed(const struct msr_fmt *fmt)
{
	return fmt->storage[0] == MSR_STORAGE_1C10B32 ||
	       fmt->storage[0] == MSR_STORAGE_AX_1C10B32;
}

/*
 * What a scaler takes: macOS refuses a request whose destination's side is
 * more than max_upscale times the source's along it, or less than its
 * max_hdownscale'th (the vertical scaler: max_vdownscale'th; the horizontal
 * one into a packed destination: max_hdownscale_packed'th), and writes no
 * ratio outside that.
 */
static bool msr_scaling_in_range(const struct msr_ctx *ctx,
				 enum msr_scaling_dir dir, bool turned)
{
	const struct msr_hw *hw = ctx->msr->hw;
	u32 srcdim = msr_scaled_side(ctx, dir, turned);
	u32 dstdim = dir == MSR_VERTICAL ? ctx->dst.run.h : ctx->dst.run.w;
	u32 down;

	if (dir == MSR_VERTICAL)
		down = hw->max_vdownscale;
	else if (msr_fmt_packed(ctx->dst.fmt))
		down = hw->max_hdownscale_packed;
	else
		down = hw->max_hdownscale;

	return dstdim <= srcdim * hw->max_upscale && dstdim * down >= srcdim;
}

/*
 * Where a scaler starts in its source, for the target's samples to lie over
 * the middle of the window: half a step less half a sample, which is a sample
 * or more from three times down. The block's start is 1 bit and 22, the top
 * one its sign: 1 or more is read as 2 less, and the picture comes out two
 * samples early. macOS writes a fraction there, -1.0 at the least, and has
 * the whole samples in the window's offset. So the window gives up *skip
 * samples where the scaler starts and the start is what is left; no sample
 * outside the window is read.
 *
 * The window moves by whole chroma samples: the chroma is on the luma's grid
 * before the scalers, from the window's first chroma sample. So where the
 * whole part is odd on a subsampled side (a ratio of 3 up to 5 and of 7 up to
 * 8) the window begins a sample further in and the start is below 0. Below
 * -0.5 (3 up to 4, 7 up to 8) the first target sample alone asks for the
 * sample before the window, and the block gives it the window's first: one
 * source sample late, on that one line or column.
 */
static s32 msr_scale_start(u32 srcdim, u32 dstdim, u32 step, u32 *skip)
{
	s32 start = (DIV_FIXED(srcdim, dstdim, MSR_SCALE_FRAC) -
			(1 << MSR_SCALE_FRAC)) / 2;
	u32 whole = start > 0 ? start >> MSR_SCALE_FRAC : 0;

	*skip = round_up(whole, step);
	/* a window too small for it keeps a step of itself */
	while (*skip && srcdim < *skip + step)
		*skip -= step;

	return clamp(start - (s32)(*skip << MSR_SCALE_FRAC),
		     -(1 << MSR_SCALE_FRAC), (1 << MSR_SCALE_FRAC) - 1);
}

/*
 * The block turns the source clockwise, then reads the turned picture's rows
 * (FLIP_Y) or columns (FLIP_X) backwards, then scales: a scaler's first sample
 * is at the far end of the source's side where the turn or the flip, and not
 * both, has that side back to front.
 */
static bool msr_scaled_back(u32 transform, enum msr_scaling_dir dir)
{
	u32 turns = FIELD_GET(MSR_TRANSFORM_TURNS, transform);

	if (dir == MSR_VERTICAL)
		return !(transform & MSR_TRANSFORM_FLIP_Y) != !(turns & 2);

	return !(transform & MSR_TRANSFORM_FLIP_X) != (turns == 0 || turns == 3);
}

/* What the source's window gives up to the two scalers' starts. */
static void msr_skip_source(struct msr_ctx *ctx, u32 transform)
{
	struct msr_frame *src = &ctx->src;
	bool turned = transform & 1;
	/* the scalers that have the source's height and its width */
	enum msr_scaling_dir down = turned ? MSR_HORIZONTAL : MSR_VERTICAL;
	enum msr_scaling_dir along = turned ? MSR_VERTICAL : MSR_HORIZONTAL;

	msr_scale_start(src->run.h, turned ? ctx->dst.run.w : ctx->dst.run.h,
			src->info->vdiv, &src->run.skip_h);
	msr_scale_start(src->run.w, turned ? ctx->dst.run.h : ctx->dst.run.w,
			src->info->hdiv, &src->run.skip_w);
	src->run.top = msr_scaled_back(transform, down) ? 0 : src->run.skip_h;
	src->run.left = msr_scaled_back(transform, along) ? 0 : src->run.skip_w;
}

static void configure_scaling(struct msr_ctx *ctx, enum msr_scaling_dir dir,
			      bool turned)
{
	size_t base = (dir == MSR_VERTICAL ? 0x1000 : 0x2000);
	bool rows = (dir == MSR_VERTICAL) != turned;
	u32 srcdim, dstdim, skip = 0, config = 0;
	u32 ratio[3][2];
	s32 start = 0;

	srcdim = msr_scaled_side(ctx, dir, turned);
	dstdim = dir == MSR_VERTICAL ? ctx->dst.run.h : ctx->dst.run.w;

	if (srcdim == dstdim)
		goto configure;
	else
		config = MSR_SCALE_EN;

	/*
	 * DDA start offsets: the three planes are scaled as one. macOS's start
	 * for the second, the luma's by the source's subsampling, goes with
	 * its chroma scaled on its own plane; here it would move the chroma
	 * against the luma.
	 */
	start = msr_scale_start(srcdim, dstdim, rows ? ctx->src.info->vdiv :
				ctx->src.info->hdiv, &skip);

	ratio[0][0] = DIV_FIXED(srcdim, dstdim, MSR_SCALE_FRAC);
	ratio[0][1] = DIV_FIXED(dstdim, srcdim, MSR_SCALE_FRAC);

	ratio[1][0] = DIV_FIXED(srcdim, dstdim, MSR_SCALE_FRAC);
	ratio[1][1] = DIV_FIXED(dstdim, srcdim, MSR_SCALE_FRAC);

	ratio[2][0] = DIV_FIXED(srcdim, dstdim, MSR_SCALE_FRAC);
	ratio[2][1] = DIV_FIXED(dstdim, srcdim, MSR_SCALE_FRAC);

	msr_writel(ctx, start & MSR_SCALE_START, base  + 0x04);
	msr_writel(ctx, start & MSR_SCALE_START_C, base  + 0x08);
	msr_writel(ctx, ratio[0][0] & MSR_SCALE_RATIO, base + 0x0c);
	msr_writel(ctx, ratio[1][0] & MSR_SCALE_RATIO, base + 0x10);
	msr_writel(ctx, ratio[0][1] & MSR_SCALE_RATIO, base + 0x14);
	msr_writel(ctx, ratio[1][1] & MSR_SCALE_RATIO, base + 0x18);
	msr_writel(ctx, start & MSR_SCALE_START, base  + 0x1c);
	msr_writel(ctx, ratio[2][0] & MSR_SCALE_RATIO, base + 0x20);
	msr_writel(ctx, ratio[2][1] & MSR_SCALE_RATIO, base + 0x24);

	if (dir == MSR_VERTICAL) {
		msr_write(ctx, base + 0x400, vfilter.block0,
			  sizeof(vfilter.block0) / 4);
		msr_write(ctx, base + 0xc00, vfilter.block1,
			  sizeof(vfilter.block1) / 4);
	} else {
		msr_write(ctx, base + 0x400, hfilter.block0,
			  sizeof(hfilter.block0) / 4);
		msr_write(ctx, base + 0xc00, hfilter.block1,
			  sizeof(hfilter.block1) / 4);
	}

configure:
	msr_writel(ctx, config, base);
	msr_dbg(2, ctx->msr, "SCALE: %c mode %8x start %d after %u\n",
		dir == MSR_VERTICAL ? 'V' : 'H', config, start, skip);
}

static void configure_fmt(struct msr_ctx *ctx, struct msr_vb_buffer *vb,
			  struct msr_frame *frm)
{
	const struct msr_fmt *fmt = frm->fmt;
	u32 left = frm->crop.left + frm->run.left;
	u32 top = frm->crop.top + frm->run.top;
	size_t reg = 0;
	int i;

	reg = IS_SRC(frm) ? 0x180 : 0x280;
	msr_writel(ctx, MSR_DMA_ALPHA(fmt->alpha) |
		   MSR_DMA_SUBSAMPLING(fmt->subsampling), reg);

	for (i = 0; i < MSR_MAX_PLANES; i++) {
		msr_writel(ctx, MSR_DMA_STORAGE(fmt->storage[i]) |
				MSR_DMA_MOD(fmt->mod[i]),
			   reg + 4 + (i * 4));
	}

	/* XXX: can src have 4 planes? */
	reg = IS_SRC(frm) ? 0x198 : 0x290;
	for (i = 0; i < MSR_MAX_PLANES; i++) {
		msr_writeq(ctx, vb->dma_addrs[i], reg + i * 8);
		msr_dbg(2, ctx->msr, "%s[%d] dma:  %12llx\n",
			FRM_STR(frm), i, vb->dma_addrs[i]);
	}

	reg = IS_SRC(frm) ? 0x1b8 : 0x2a8;
	for (i = 0; i < MSR_MAX_PLANES; i++) {
		msr_writeq(ctx, vb->dma_meta_addrs[i], reg + i * 8);
		msr_dbg(2, ctx->msr, "%s[%d] meta: %12llx\n",
			FRM_STR(frm), i, vb->dma_meta_addrs[i]);
	}

	reg = IS_SRC(frm) ? 0x1d8 : 0x2c0;
	for (i = 0; i < MSR_MAX_PLANES; i++)
		msr_writel(ctx, vb->stride[i], reg + i * 4);

	/* per plane offsets */
	reg = IS_SRC(frm) ? 0x1e8 : 0x2cc;
	msr_writel(ctx, top << 16 | left, reg);
	msr_writel(ctx, top / frm->info->vdiv << 16 |
			left / frm->info->hdiv, reg + 4);
	msr_writel(ctx, top << 16 | left, reg + 8);

	/* component order, so hw can normalize */
	reg = IS_SRC(frm) ? 0x1f8 : 0x2d8;
	msr_writel(ctx, MSR_FMT_COMP0(fmt->comp_order[0]) |
			MSR_FMT_COMP1(fmt->comp_order[1]) |
			MSR_FMT_COMP2(fmt->comp_order[2]) |
			MSR_FMT_COMP3(fmt->comp_order[3]), reg);

	msr_writel(ctx, frm->run.w - frm->run.skip_w, reg + 4);
	msr_writel(ctx, frm->run.h - frm->run.skip_h, reg + 8);

	/* plane sizes */
	reg = IS_SRC(frm) ? 0x234 : 0x308;
	msr_writel(ctx, frm->pix.width, reg);
	msr_writel(ctx, frm->pix.width / frm->info->hdiv, reg + 4);
	msr_writel(ctx, frm->pix.width, reg + 8);

	reg = IS_SRC(frm) ? 0x244 : 0x314;
	msr_writel(ctx, frm->pix.height, reg);
	msr_writel(ctx, frm->pix.height / frm->info->vdiv, reg + 4);
	msr_writel(ctx, frm->pix.height, reg + 8);
}

static void configure_matrix(struct msr_ctx *ctx, enum msr_mat loc,
			     const struct msr_matrix *mat,
			     const struct msr_clip *clip)
{
	static const struct mat_info {
		u32 mat;
		u32 clip;
	} matrix_info[] = {
		/* enable << 31 in frac_bits, Q8.10 */
		[MAT_PRE_SCALER] =	{ .mat = 0x0824, .clip = 0x0000 },
		/* Q16.10 */
		[MAT_PRE_CM] =		{ .mat = 0x3804, .clip = 0xa98c },
		/* Q16.16 */
		[MAT_POST_DEGAMMA] =	{ .mat = 0x505c, .clip = 0xa9bc },
		/* Q22.10 */
		[MAT_POST_CM] =		{ .mat = 0xa94c, .clip = 0xaaac },
	};
	const struct mat_info *info = &matrix_info[loc];

	msr_write(ctx, info->mat, mat, sizeof(*mat) / 4);
	if (!info->clip)
		return;
	msr_write(ctx, info->clip, clip, sizeof(*clip) / 4);
}

static void configure_convert_revert(struct msr_ctx *ctx,
				     struct msr_frame *frm)
{
	const struct msr_fmt *fmt = frm->fmt;
	size_t base = 0x13800 + (IS_SRC(frm) ? 0 : 0x400);

	msr_writel(ctx, 1, base + 0);
	msr_writel(ctx, 0, base + 4);

	if (IS_SRC(frm)) {
		msr_writel(ctx, 0, base + 8);
		msr_writel(ctx, 0, base + 12);
	}

	msr_writel(ctx, fmt->comp_bits[0], base + 16);
	msr_writel(ctx, fmt->comp_bits[1], base + 20);
	msr_writel(ctx, fmt->comp_bits[2], base + 24);
	msr_writel(ctx, fmt->comp_bits[3], base + 28);
}

static void configure_chroma_sampling(struct msr_ctx *ctx)
{
	size_t reg = 0x800;
	const struct msr_fmt *src = ctx->src.fmt;
	const struct msr_fmt *dst = ctx->dst.fmt;
	bool enabled;
	u8 frac = 12;

	/* chroma upsampling */
	enabled = !!src->subsampling;
	msr_writel(ctx, frac | enabled, reg);

	/* input chroma siting */
	msr_writel(ctx, 0, reg + 4);
	msr_writel(ctx, DIV_FIXED(1, 2, frac), reg + 8);
	msr_writel(ctx, DIV_FIXED(1, 2, frac), reg + 12);
	msr_writel(ctx, 0, reg + 16);

	msr_writel(ctx, 0, reg + 20);
	msr_writel(ctx, DIV_FIXED(1, 2, frac), reg + 24);
	msr_writel(ctx, DIV_FIXED(1, 2, frac), reg + 28);
	msr_writel(ctx, 0, reg + 32);

	/* chroma downsampling */
	msr_writel(ctx, dst->subsampling |
			MSR_CHR_SITING_H(CHROMA_SITING_CENTER) |
			MSR_CHR_SITING_V(CHROMA_SITING_CENTER),
		   reg + 0x100);
}

static void configure_ase(struct msr_ctx *ctx)
{
	/* why does it deserve its on power domain?? */

	/* ASE enhancement */
	msr_writel(ctx, 0, 0x16800);

	/* ASE 3x1 transform */
	msr_writel(ctx, 0x0, 0x16080);
	msr_writel(ctx, 0xb710367, 0x16084);
	msr_writel(ctx, 0x128,  0x16088);

	/* ASE interpolation */
	msr_writel(ctx, 0x15, 0x16600);

	/* ASE angle detect */
	msr_writel(ctx, 0x2000500, 0x16504);
	msr_writel(ctx, 0x3200, 0x16508);
	msr_writel(ctx, 0x8, 0x16534);
	msr_writel(ctx, 0x851400, 0x1651c);
	msr_writel(ctx, 0x250500, 0x16568);
	msr_writel(ctx, 0x496513, 0x16588);

	/* ASE config */
	msr_writel(ctx, 0x0, 0x16000);
}

static bool csc_needed(struct msr_frame *src, struct msr_frame *dst)
{
	if (src->pix.colorspace != dst->pix.colorspace)
		return true;
	if (src->pix.xfer_func != dst->pix.xfer_func)
		return true;
	if (src->yuv != dst->yuv)
		return true;
	if (!(src->yuv && dst->yuv))
		return false;

	if (src->pix.ycbcr_enc != dst->pix.ycbcr_enc)
		return true;
	if (src->pix.quantization != dst->pix.quantization)
		return true;

	return false;
}

static const struct msr_matrix *get_ycbcr_enc_matrix(struct msr_frame *frm)
{
	enum v4l2_ycbcr_encoding enc = frm->pix.ycbcr_enc;
	bool full = frm->pix.quantization == V4L2_QUANTIZATION_FULL_RANGE;

	if (enc == V4L2_YCBCR_ENC_DEFAULT)
		enc = V4L2_MAP_YCBCR_ENC_DEFAULT(frm->pix.colorspace);

	return IS_SRC(frm) ?
		ycbcr_dec_tlb[enc][full] :
		ycbcr_enc_tlb[enc][full];
}

static void configure_colors(struct msr_ctx *ctx)
{
	struct msr_dev *msr = ctx->msr;
	struct msr_frame *dst = &ctx->dst, *src = &ctx->src;
	const u32 *de_gamma = NULL, *en_gamma = NULL;
	const struct msr_matrix *csc_m = NULL;
	const struct msr_matrix *ycbcr_enc;
	u32 config = 0;

	if (!csc_needed(src, dst))
		goto configure;
	else
		config = MSR_CM_EN;

	if (src->yuv) {
		ycbcr_enc = get_ycbcr_enc_matrix(src);
		if (ycbcr_enc) {
			configure_matrix(ctx, MAT_PRE_CM, ycbcr_enc, &defclip);
			config |= MSR_CMM_PRE;
		}
	}

	if (dst->yuv) {
		ycbcr_enc = get_ycbcr_enc_matrix(dst);
		if (ycbcr_enc) {
			configure_matrix(ctx, MAT_POST_CM, ycbcr_enc, &defclip);
			config |= MSR_CMM_POST;
		}
	}

	if (src->pix.colorspace == dst->pix.colorspace &&
	    src->pix.xfer_func == dst->pix.xfer_func)
		goto configure;

	de_gamma = degamma_tlb[src->pix.xfer_func];
	if (de_gamma) {
		config |= MSR_CM_DEGAMMA;
		for (int c = 0; c < MSR_MAX_PLANES; c++)
			msr_write(ctx, 0x20e00 + c * MSR_DEGAMMA_TLB_LEN *
				  sizeof(u32), de_gamma, MSR_DEGAMMA_TLB_LEN);
	}

	en_gamma = engamma_tlb[dst->pix.xfer_func];
	if (en_gamma) {
		config |= MSR_CM_ENGAMMA;
		for (int c = 0; c < MSR_MAX_PLANES; c++)
			msr_write(ctx, 0x8834 + c * MSR_ENGAMMA_TLB_LEN *
				  sizeof(u32), en_gamma, MSR_ENGAMMA_TLB_LEN);
	}

	csc_m = csc_tlb[src->pix.colorspace][dst->pix.colorspace];
	if (csc_m) {
		struct msr_clip csc_clip = {
			.pre = {
				.max = { 0xffffffff, 0xffffffff, 0xffffffff },
				.min = { 0xffffffff, 0xffffffff, 0xffffffff },
			},
			.post = {
				.max = { 0x7fffffff, 0x7fffffff, 0x7fffffff },
				.min = { 0x80000001, 0x80000001, 0x80000001 },
			}
		};

		config |= MSR_CMM_POST_DEGAMMA |
			MSR_CM_CSC_CLIP_MIN0 |
			MSR_CM_CSC_CLIP_MIN1 |
			MSR_CM_CSC_CLIP_MIN2;

		configure_matrix(ctx, MAT_POST_DEGAMMA, csc_m, &csc_clip);
	}


configure:
	msr_writel(ctx, config, 0x3800);
	msr_dbg(2, msr, "CM: config %8x\n", config);
}

static void configure_background_fill(struct msr_ctx *ctx)
{
	int i;
	u32 config = 0;

	if (!ctx->fill_color)
		goto configure;

	/* TODO: only correct for rgb formats (fill_color is RGB24) */
	for (i = 0; i < MSR_COMPONENTS - 1; i++)
		msr_writel(ctx, /* red, green, blue */
			   (ctx->fill_color & GENMASK(i * 8 + 7, i * 8)) <<
				(16 - ctx->dst.fmt->comp_bits[i]),
			   0x3038 + i * 4);

	for (int i = 0; i < MSR_MAX_PLANES; i++) {
		/* keep src pixels from (0,0) to ... */
		msr_writel(ctx, ctx->dst.pix.width, 0x3044 + i * 4);
		msr_writel(ctx, ctx->dst.pix.height, 0x3048 + i * 4);
	}

	config |= MSR_BG_EN;

configure:
	msr_writel(ctx, config, 0x3034);
}

/*
 * V4L2's controls as the transform word. V4L2 names no order for a turn and a
 * flip set together; the drivers whose order can be read (i.MX's image
 * converter, Rockchip's RGA) and VA-API turn clockwise first and then flip the
 * turned picture, HFLIP its columns and VFLIP its rows, and so does this
 * block's word. A picture lies in one of eight ways and macOS writes one word
 * for each (0, 8, 4, 2, 1, 3, 9, 5): both flips are half a turn, and one flip
 * with half a turn or three quarters is the other flip with none or one
 * quarter.
 */
static u32 msr_transform(u32 rotate, bool hflip, bool vflip)
{
	u32 turns = rotate / 90;

	if (hflip && vflip) {
		turns ^= 2;
		hflip = vflip = false;
	}
	if ((turns & 2) && (hflip || vflip)) {
		turns ^= 2;
		swap(hflip, vflip);
	}

	return FIELD_PREP(MSR_TRANSFORM_TURNS, turns) |
	       (vflip ? MSR_TRANSFORM_FLIP_Y : 0) |
	       (hflip ? MSR_TRANSFORM_FLIP_X : 0);
}

static void fill_run(struct msr_frame *frm)
{
	frm->run.w = frm->crop.width ? frm->crop.width : frm->pix.width;
	frm->run.h = frm->crop.height ? frm->crop.height : frm->pix.height;
	frm->run.skip_w = 0;
	frm->run.skip_h = 0;
	frm->run.left = 0;
	frm->run.top = 0;
}

static int msr_hw_start(struct msr_ctx *ctx,
			struct msr_vb_buffer *src, struct msr_vb_buffer *dst)
{
	struct msr_dev *msr = ctx->msr;
	const struct msr_fmt *dstf = ctx->dst.fmt, *srcf = ctx->src.fmt;
	unsigned long flags;
	u32 transform;

	/* One job's turn is one value: the word's and the scalers' alike. */
	spin_lock_irqsave(&msr->ctrl_lock, flags);
	transform = msr_transform(ctx->rotate, ctx->hflip, ctx->vflip);
	spin_unlock_irqrestore(&msr->ctrl_lock, flags);

	fill_run(&ctx->dst);
	fill_run(&ctx->src);

	/*
	 * The turn and the two windows are set one call at a time, also
	 * between the jobs of queues that stream: only here are they one set.
	 */
	if (!msr_scaling_in_range(ctx, MSR_VERTICAL, transform & 1) ||
	    !msr_scaling_in_range(ctx, MSR_HORIZONTAL, transform & 1)) {
		msr_dbg(1, msr, "%ux%u to %ux%u%s: outside the scalers' range\n",
			ctx->src.run.w, ctx->src.run.h, ctx->dst.run.w,
			ctx->dst.run.h, transform & 1 ? ", turned" : "");
		return -ERANGE;
	}

	msr_skip_source(ctx, transform);

	/* reset */
	writel(1, msr->base + 0x4);
	writel(0, msr->base + 0x4);

	if (ctx->msr->piodma)
		piodma_start_packet(ctx->msr->piodma);

	msr_writel(ctx, 0xffffffff, 0x18); /* enable irq */

	/* transform config */
	msr_writel(ctx, transform, 0x380);

	configure_fmt(ctx, src, &ctx->src);
	configure_fmt(ctx, dst, &ctx->dst);

	/* pixel averaging 1 and 2 does the same? */
	msr_writel(ctx, 0, 0xe4);

	configure_chroma_sampling(ctx);

	configure_scaling(ctx, MSR_VERTICAL, transform & 1);
	configure_scaling(ctx, MSR_HORIZONTAL, transform & 1);

	configure_ase(ctx);

	/* disable pseudo linear scaling */
	msr_writel(ctx, 0, 0x480);

	/* disabled reshape */
	msr_writel(ctx, 0, 0xe8);

	configure_colors(ctx);

	configure_background_fill(ctx);

	/*
	 * A destination that stores a fourth component gets it written opaque
	 * unless the source brings alpha. Not only alpha: with YCbCr in and
	 * the write off, an X format's job never finishes (t6031: NV12, NV16
	 * and NV24 to XB24 and RX30 ran to the 500 ms timeout, to AB24 and
	 * AR24 they did not), and X is opaque on M3's display planes.
	 */
	msr_writel(ctx, MSR_ALPHA_WRITE_EN(dstf->comp_bits[3] && !srcf->alpha) |
			MSR_ALPHA_WRITE(0xffff), 0x8c);

	/* disable dither */
	msr_writel(ctx, 0, 0xa00);

	/* convert/revert map */
	configure_convert_revert(ctx, &ctx->src);
	configure_convert_revert(ctx, &ctx->dst);

	/* (don't) program histogram */
	msr_writel(ctx, 0x0, 0x3000);
	msr_writel(ctx, 0x0, 0x124);

	msr_dbg(2, msr, "tagging: %d\n", ctx->csequence);
	msr_writel(ctx, ctx->csequence, 0x110);

	msr_writel(ctx, MSR_TIMEOUT_MILLIS(500), 0x98);
	/* mode/start */
	msr_writel(ctx, 1, 0x80);

	if (ctx->msr->piodma)
		piodma_submit_packet(ctx->msr->piodma);

	return 0;
}

#define MSR_IRQ_DBG(v, ev)	(((v) & MSR_IRQ_##ev) ? #ev " " : "")

static bool msr_handle_irq(struct msr_dev *msr)
{
	u32 i = readl(msr->base + 0x1c);
	u32 unk = i & ~(MSR_IRQ_DONE | MSR_IRQ_DBGSTS_ERR | MSR_IRQ_READ_ERR |
			MSR_IRQ_WRITE_ERR | MSR_IRQ_DECOMP_ERR |
			MSR_IRQ_CTX_SWITCH | MSR_IRQ_AXI_ERR);

	writel(0, msr->base + 0x18); /* disable irq */
	msr_dbg(2, msr, "IRQ: GLBL_IRQSTS: %8x CTRL_DBGSTS: %8x\n",
		i, readl(msr->base + 0x9c));
	msr_dbg(2, msr, "DBG: %s%s%s%s%s%s%s\n",
		MSR_IRQ_DBG(i, DONE), MSR_IRQ_DBG(i, DBGSTS_ERR),
		MSR_IRQ_DBG(i, READ_ERR), MSR_IRQ_DBG(i, WRITE_ERR),
		MSR_IRQ_DBG(i, DECOMP_ERR), MSR_IRQ_DBG(i, CTX_SWITCH),
		MSR_IRQ_DBG(i, AXI_ERR));
	if (unk)
		dev_err(msr->dev, "IRQ: UNKNOWN: %x\n", unk);
	msr_dbg(2, msr, "TRANSFORM_TAG: %d\n", readl_relaxed(msr->base + 0x110));
	msr_dbg(2, msr, "FRAME_COUNT: %d\n", readl_relaxed(msr->base + 0x20));
	msr_dbg(2, msr, "RUNNING: %d\n", readl_relaxed(msr->base + 0xc));

	return i & MSR_IRQ_DONE;
}

static void msr_get_version(struct msr_dev *msr)
{
	msr->version = readl(msr->base);
}

#define COMP_ORDER(c0, c1, c2, c3)	\
	{COMP_##c0, COMP_##c1, COMP_##c2, COMP_##c3}
#define YCbCr_ORDER COMP_ORDER(R, G, B, A)

static struct msr_fmt formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {8, 8, 8},
		.storage = {
			MSR_STORAGE_1C8B8,
			MSR_STORAGE_2C8B16
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.subsampling = SUBSAMPLING_422,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {8, 8, 8},
		.storage = {
			MSR_STORAGE_1C8B8,
			MSR_STORAGE_2C8B16
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_NV24,
		.subsampling = SUBSAMPLING_444,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {8, 8, 8},
		.storage = {
			MSR_STORAGE_1C8B8,
			MSR_STORAGE_2C8B16
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {10, 10, 10},
		.storage = {
			MSR_STORAGE_1C10B16,
			MSR_STORAGE_2C10B32
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_P210,
		.subsampling = SUBSAMPLING_422,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {10, 10, 10},
		.storage = {
			MSR_STORAGE_1C10B16,
			MSR_STORAGE_2C10B32
		},
	},
#ifdef V4L2_PIX_FMT_P410
	{
		.fourcc = V4L2_PIX_FMT_P410,
		.subsampling = SUBSAMPLING_444,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {10, 10, 10},
		.storage = {
			MSR_STORAGE_1C10B16,
			MSR_STORAGE_2C10B32
		},
	},
#endif
	{
		.fourcc = V4L2_PIX_FMT_P012,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {12, 12, 12},
		.storage = {
			MSR_STORAGE_1C12B16,
			MSR_STORAGE_2C12B32
		},
	},
#ifdef V4L2_PIX_FMT_P016
	{
		.fourcc = V4L2_PIX_FMT_P016,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {16, 16, 16},
		.storage = {
			MSR_STORAGE_1C16B16,
			MSR_STORAGE_2C16B32
		},
	},
#endif
#ifdef V4L2_PIX_FMT_P030
	{
		.fourcc = V4L2_PIX_FMT_P030,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits = {10, 10, 10},
		.storage = {
			MSR_STORAGE_1C10B32,
			MSR_STORAGE_2C10B64
		},
	},
#endif
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits  = {8, 8, 8},
		.storage = {
			MSR_STORAGE_AX_1C8B8,
			MSR_STORAGE_2C8B16
		},
		.mod = {MSR_MOD_AX, MSR_MOD_AX},
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX03,
		.subsampling = SUBSAMPLING_420,
		.comp_order = YCbCr_ORDER,
		.comp_bits  = {10, 10, 10},
		.storage = {
			MSR_STORAGE_AX_1C10B32,
			MSR_STORAGE_2C10B64
		},
		.mod = {MSR_MOD_AX, MSR_MOD_AX},
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBX32,
		.comp_order = COMP_ORDER(R, G, B, A),
		.comp_bits = {8, 8, 8, 8},
		.storage = {MSR_STORAGE_4C8B32},
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA32,
		.alpha = true,
		.comp_order = COMP_ORDER(R, G, B, A),
		.comp_bits = {8, 8, 8, 8},
		.storage = {MSR_STORAGE_4C8B32},
	},
	{
		.fourcc = V4L2_PIX_FMT_ABGR32,
		.alpha = true,
		.comp_order = COMP_ORDER(B, G, R, A),
		.comp_bits = {8, 8, 8, 8},
		.storage = {MSR_STORAGE_4C8B32},
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBX1010102,
		.comp_order = COMP_ORDER(R, G, B, A),
		.comp_bits  = {10, 10, 10, 2},
		.storage = {MSR_STORAGE_4C2101010B32},
	},
	{
		.fourcc = V4L2_PIX_FMT_RGBA1010102,
		.alpha = true,
		.comp_order = COMP_ORDER(R, G, B, A),
		.comp_bits  = {10, 10, 10, 2},
		.storage = {MSR_STORAGE_4C2101010B32},
	},
	{
		.fourcc = V4L2_PIX_FMT_ARGB2101010,
		.alpha = true,
		.comp_order = COMP_ORDER(B, G, R, A),
		.comp_bits  = {10, 10, 10, 2},
		.storage = {MSR_STORAGE_4C2101010B32},
	},
};

static int msr_enum_format(struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(formats))
		return -EINVAL;

	f->pixelformat = formats[f->index].fourcc;
	return 0;
}

static void *msr_map_format(struct msr_ctx *ctx,
			    const struct v4l2_pix_format_mplane *format)
{
	unsigned int i;

	if (!format)
		return &formats[0];

	for (i = 0; i < ARRAY_SIZE(formats); i++) {
		if (formats[i].fourcc == format->pixelformat)
			return &formats[i];
	}

	return NULL;
}

const struct msr_hw msr_hw = {
	.min_width = 1,
	.min_height = 1,
	.max_width = 1 << 16,
	.max_height = 1 << 16,
	/*
	 * macOS's table has these four for every scaler from MSR8 to MSR22,
	 * which the chips here are among.
	 */
	.max_upscale = 8,
	.max_hdownscale = 8,
	.max_hdownscale_packed = 4,
	.max_vdownscale = 4,
	.stride_alignment = 16,
	.start = msr_hw_start,
	.handle_irq = msr_handle_irq,
	.get_version = msr_get_version,
	.enum_format = msr_enum_format,
	.map_format = msr_map_format,
};
