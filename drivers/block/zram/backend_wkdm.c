// SPDX-License-Identifier: GPL-2.0-only
/*
 * The page compressor of Apple's CPUs: two instructions, EL2 and EL1 only,
 * that take and give whole 16 KiB pages in the WKdm format (a dictionary of
 * recent 32-bit words). Both name the source in the first register, which
 * returns the result, and the destination in the second.
 */

#define pr_fmt(fmt) "wkdm: " fmt

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <asm/cputype.h>
#include <asm/virt.h>

#include "backend_wkdm.h"

/* Source and destination are aligned to it, the output is a multiple of it */
#define WKDM_LINE		64

#define WKDM_RES_LINES		GENMASK_ULL(7, 0)	/* less one */
#define WKDM_RES_STATUS		GENMASK_ULL(14, 12)	/* 0: done, 2, 3: does not fit */

static_assert(PAGE_SIZE == SZ_16K);

static u64 wkdm_compress_page(const void *src, void *dst)
{
	register u64 x0 asm("x0") = (u64)src;
	register u64 x1 asm("x1") = (u64)dst;

	asm volatile(".inst 0x00200820" : "+r" (x0) : "r" (x1) : "memory");
	return x0;
}

static u64 wkdm_decompress_page(const void *src, void *dst)
{
	register u64 x0 asm("x0") = (u64)src;
	register u64 x1 asm("x1") = (u64)dst;

	asm volatile(".inst 0x00200c20" : "+r" (x0) : "r" (x1) : "memory");
	return x0;
}

/* Not in a guest, whose host may not let it have them */
static bool wkdm_supported(void)
{
	static const struct midr_range cpus[] = {
		MIDR_ALL_VERSIONS(MIDR_APPLE_M3_SAWTOOTH_MAX),
		MIDR_ALL_VERSIONS(MIDR_APPLE_M3_EVEREST_MAX),
		{}
	};

	return is_kernel_in_hyp_mode() && is_midr_in_range_list(cpus);
}

static void wkdm_release_params(struct zcomp_params *params)
{
}

static int wkdm_setup_params(struct zcomp_params *params)
{
	if (params->dict_sz) {
		pr_err("dictionary is not supported\n");
		return -EOPNOTSUPP;
	}
	if (params->level != ZCOMP_PARAM_NOT_SET) {
		pr_err("compression level is not supported\n");
		return -EOPNOTSUPP;
	}
	return 0;
}

static void wkdm_destroy(struct zcomp_ctx *ctx)
{
	kfree(ctx->context);
}

static int wkdm_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	/* An aligned copy of what is decompressed */
	ctx->context = kmalloc(PAGE_SIZE, GFP_KERNEL);
	return ctx->context ? 0 : -ENOMEM;
}

static int wkdm_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			 struct zcomp_req *req)
{
	u64 res = wkdm_compress_page(req->src, req->dst);

	/* What does not fit is of a page's length: zram stores the page */
	if (FIELD_GET(WKDM_RES_STATUS, res))
		req->dst_len = PAGE_SIZE;
	else
		req->dst_len = (FIELD_GET(WKDM_RES_LINES, res) + 1) * WKDM_LINE;
	return 0;
}

static int wkdm_decompress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			   struct zcomp_req *req)
{
	const void *src = req->src;

	/* zsmalloc's objects begin after their handle, 8 bytes off a line */
	if (!IS_ALIGNED((unsigned long)src, WKDM_LINE))
		src = memcpy(ctx->context, src, req->src_len);

	if (FIELD_GET(WKDM_RES_STATUS, wkdm_decompress_page(src, req->dst)))
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_wkdm = {
	.compress	= wkdm_compress,
	.decompress	= wkdm_decompress,
	.create_ctx	= wkdm_create,
	.destroy_ctx	= wkdm_destroy,
	.setup_params	= wkdm_setup_params,
	.release_params	= wkdm_release_params,
	.supported	= wkdm_supported,
	.name		= "wkdm",
};
