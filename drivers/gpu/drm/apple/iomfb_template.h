// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

/*
 * This file is intended to be included multiple times with IOMFB_VER
 * defined to declare DCP firmware version dependent structs.
 */

#ifdef DCP_FW_VER

#include <drm/drm_crtc.h>

#include <linux/types.h>

#include "iomfb.h"
#include "iomfb_plane.h"
#include "plane.h"
#include "version_utils.h"

struct DCP_FW_NAME(dcp_swap) {
	u64 unk_pres_ts1;
	u64 unk_pres_ts2;

	u64 unk_10;
	u64 unk_18;
	u64 ts64_unk;
	u64 unk_28;
	u64 unk_pres_ts3;
	u64 unk_38;

	u64 flags1;
	u64 flags2;
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
	u8 unk_v14_7[0x48];
#endif
	u32 swap_id;

	u32 surf_ids[SWAP_SURFACES];
	struct dcp_rect src_rect[SWAP_SURFACES];
	u32 surf_flags[SWAP_SURFACES];
	u32 surf_unk[SWAP_SURFACES];
	struct dcp_rect dst_rect[SWAP_SURFACES];
	u32 swap_enabled;
	u32 swap_completed;

	u32 bg_color;
	u8 unk_110[0x24];
	/* 14.7: A407 +0x17c, the DCP's swap +0x32c: 0 normal, 8 idle-cache buffer */
	u32 swap_type;
	u8 unk_138[0x8];
	u32 active_region_en[SWAP_SURFACES];
	struct dcp_rect active_regions[SWAP_SURFACES];
	u8 unk_190[0x138];
	u32 unk_2c8;
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	u8 unk_2cc[0x14];
#else
	u8 unk_2cc[0x24];
	/*
	 * A407 +0x338: unk_pres_ts1 is a delay, which DCP adds to its own clock
	 * (rda t603xdcp_1483 IOMobileFramebuffer__swap_submit_dcp 0x1346A4)
	 */
	u8 pres_relative;
	u8 unk_339[0x16];
	/*
	 * A407 +0x34f: a fast update (head of line). The DCP writes the one
	 * layer's position, size and address at the next frame, without the
	 * swap pipeline, and completes it with D581 (rda t603xdcp_1483
	 * 0x134724, UnifiedPipeline__swap_begin_gated 0x194a2c, sub_1E6570)
	 */
	u8 head_of_line;
	u8 unk_350[0x4];
#endif
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	u32 unk_2e0;
#else
	u32 bl_update;
#endif
#if DCP_FW_VER < DCP_FW_VERSION(13, 2, 0)
	u16 unk_2e2;
#elif DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	u8 unk_2e2[3];
#else
	u8 unk_2e2;
	/* A407 +0x359: edr_factor is valid */
	u8 edr_update;
	u8 unk_2e4;
#endif
#if DCP_FW_VER < DCP_FW_VERSION(14, 7 ,0)
	u64 bl_unk;
	u32 bl_value; // min value is 0x10000000
	u8  bl_power; // constant 0x40 for on
#else
	u8 unk_2e5;
	/*
	 * A407 +0x35C, a double: the brightness in nits, with an EDR factor the
	 * peak (the backlight table's entries are its bits 24-55, 0x40 above).
	 */
	u64 brightness;
#endif
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	u8 unk_2f3[0x2d];
#else
	u8 unk_2f3[0x10];
	/*
	 * A407 +0x374, a double: the EDR factor F = 1 / H for a headroom H over
	 * the SDR level, which DCP puts at the brightness times F; it scales
	 * each layer by F / (unk_num / unk_denom), 0 / 0 as 1 (rda t603xdcp_1483
	 * 0x18A2D4). 0 gives no light.
	 */
	u64 edr_factor;
	u8 unk_2fb[0x15];
#endif
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u8 unk_320[0x13f];
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
	u8 unk_14_7_2[0x30];
#endif
	u32 unk_flags;
	u32 unk_flags2;
#endif
} __packed;

/* Information describing a surface */
struct DCP_FW_NAME(dcp_surface) {
	struct dcp_surface base;
#if DCP_FW_VER < DCP_FW_VERSION(13, 2, 0)
	u8 padding[7];
#else
	u8 padding[47];
#endif
} __packed;

/* Prototypes */

/*
 * 14.7 has a sixth secondary surface: macOS 14.8.3's
 * IOMobileFramebufferAP::swap_submit_dcp builds the 0x1b58-byte A407 request
 * with six surfaces at 0xdf8, six addresses at 0x1b00 and six null flags
 * after the four primary ones.
 */
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
#define DCP_SWAP_SURFACES2 6
#else
#define DCP_SWAP_SURFACES2 5
#endif

struct DCP_FW_NAME(dcp_swap_start_req) {
	u32 swap_id;
#if DCP_FW_VER < DCP_FW_VERSION(14, 0, 0)
	struct dcp_iouserclient client;
	u8 swap_id_null;
	u8 client_null;
	u8 padding[2];
#else
	u64 unkAddr;
	u8 swap_id_null;
	u8 padding[3];
#endif
} __packed;

struct DCP_FW_NAME(dcp_swap_start_resp) {
	u32 swap_id;
#if DCP_FW_VER < DCP_FW_VERSION(14, 0, 0)
	struct dcp_iouserclient client;
#endif
	u32 ret;
} __packed;

struct DCP_FW_NAME(dcp_swap_submit_req) {
	struct DCP_FW_NAME(dcp_swap) swap;
	struct DCP_FW_NAME(dcp_surface) surf[SWAP_SURFACES];
	u64 surf_iova[SWAP_SURFACES];
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u64 unk_u64_a[SWAP_SURFACES];
	struct DCP_FW_NAME(dcp_surface) surf2[DCP_SWAP_SURFACES2];
	u64 surf2_iova[DCP_SWAP_SURFACES2];
#endif
	u8 unkbool;
	u64 unkdouble;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u64 unkU64;
	u8 unkbool2;
#endif
	u32 clear; // or maybe switch to default fb?
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u32 unkU32Ptr;
#endif
	u8 swap_null;
	u8 surf_null[SWAP_SURFACES];
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u8 surf2_null[DCP_SWAP_SURFACES2];
#endif
	u8 unkoutbool_null;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u8 unkU32Ptr_null;
	u8 unkU32out_null;
#endif
#if DCP_FW_VER < DCP_FW_VERSION(14, 0, 0)
	u8 padding[1];
#endif
} __packed;

#undef DCP_SWAP_SURFACES2

struct DCP_FW_NAME(dcp_swap_submit_resp) {
	u8 unkoutbool;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u32 unkU32out;
#endif
	u32 ret;
	u8 padding[3];
} __packed;

struct DCP_FW_NAME(dc_swap_complete_resp) {
	u32 swap_id;
	u8 unkbool;
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
	struct dcp_swap_complete_data data;
	u8 swap_info[0x6ab];
#else
	u64 swap_data;
#if DCP_FW_VER < DCP_FW_VERSION(13, 2, 0)
	u8 swap_info[0x6c4];
#else
	u8 swap_info[0x6c5];
#endif
#endif
	u32 unkint;
	u8 swap_info_null;
} __packed;

struct DCP_FW_NAME(dcp_map_reg_req) {
	char obj[4];
	u32 index;
	u32 flags;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u8 unk_u64_null;
#endif
	u8 addr_null;
	u8 length_null;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u8 padding[1];
#else
	u8 padding[2];
#endif
} __packed;

struct DCP_FW_NAME(dcp_map_reg_resp) {
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u64 dva;
#endif
	u64 addr;
	u64 length;
	u32 ret;
} __packed;


struct apple_dcp;

int DCP_FW_NAME(iomfb_modeset)(struct apple_dcp *dcp,
			       struct drm_crtc_state *crtc_state);
void DCP_FW_NAME(iomfb_flush)(struct apple_dcp *dcp, struct drm_crtc *crtc, struct drm_atomic_commit *commit);
void DCP_FW_NAME(iomfb_poweron)(struct apple_dcp *dcp);
void DCP_FW_NAME(iomfb_poweroff)(struct apple_dcp *dcp);
void DCP_FW_NAME(iomfb_sleep)(struct apple_dcp *dcp);
void DCP_FW_NAME(iomfb_start)(struct apple_dcp *dcp);
void DCP_FW_NAME(iomfb_shutdown)(struct apple_dcp *dcp);

#endif
