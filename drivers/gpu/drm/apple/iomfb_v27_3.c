// SPDX-License-Identifier: GPL-2.0-only

/*
 * The DCP's interface on macOS 27.3's firmware (26C60, RTKit 3514.60.8):
 * 27.2's with one method inserted, A521 pbl_fence_notify, so 27.2's
 * A521-A542 are A522-A543 (A000-A520 and A550/A551 keep their tags), and a
 * swap record 0x150 bytes longer, so A457 grows to 0x1e80 bytes (rda
 * IOMFB-DCP_273rc, every rpc call's tag and sizes against IOMFB-DCP_272).
 * The callbacks keep 27.2's tags and sizes (iomfb_v27_callbacks.h), the
 * set_block types and lengths too (t603xdcp_273rc sub_1BAB54's callers).
 */

/* Include all per-version headers before defining DCP_FW ourself. */
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "iomfb_v14_7.h"
#include "iomfb_v27_2.h"
#include "iomfb_v27_3.h"
#include "version_utils.h"

static const struct dcp_method_entry dcp_methods[dcpep_num_methods] = {
	IOMFB_METHOD("A000", dcpep_late_init_signal),
	IOMFB_METHOD("A027", dcpep_setup_video_limits),
	IOMFB_METHOD("A135", dcpep_init_ca_pmu),
	IOMFB_METHOD("A136", iomfbep_a131_pmu_service_matched),
	IOMFB_METHOD("A137", iomfbep_a132_backlight_service_matched),
	IOMFB_METHOD("A390", dcpep_set_create_dfb),
	IOMFB_METHOD("A391", iomfbep_a358_vi_set_temperature_hint),
	IOMFB_METHOD("A451", dcpep_start_signal),
	IOMFB_METHOD("A456", dcpep_swap_start),
	IOMFB_METHOD("A457", dcpep_swap_submit),
	IOMFB_METHOD("A461", dcpep_set_display_device),
	IOMFB_METHOD("A462", dcpep_is_main_display),
	IOMFB_METHOD("A463", dcpep_set_digital_out_mode),
	IOMFB_METHOD("A473", iomfbep_set_matrix),
	IOMFB_METHOD("A477", iomfbep_get_color_remap_mode),
	IOMFB_METHOD("A491", dcpep_set_block_dcp),
	IOMFB_METHOD("A500", dcpep_set_parameter_dcp),
	IOMFB_METHOD("A504", dcpep_create_default_fb),
	IOMFB_METHOD("A508", dcpep_enable_disable_video_power_savings),
	IOMFB_METHOD("A516", dcpep_first_client_open),
	IOMFB_METHOD("A517", iomfbep_last_client_close),
	IOMFB_METHOD("A526", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A529", dcpep_flush_supports_power),
	IOMFB_METHOD("A530", iomfbep_abort_swaps_dcp),
	IOMFB_METHOD("A535", dcpep_set_power_state),
	IOMFB_METHOD("A550", dcpep_link_shutdown_signal),
};

#define DCP_FW v27_3_0
#define DCP_FW_VER DCP_FW_VERSION(27, 3, 0)

#include "iomfb_template.c"

/*
 * The firmware's A457 handler copies 0x1e80 bytes (rda t603xdcp_273rc
 * sub_1D663C); the other methods' sizes are 27.2's (IOMFB-DCP_273rc)
 */
static_assert(sizeof(struct dcp_swap_v27_3_0) == 0x830);
static_assert(sizeof(struct dcp_swap_submit_req_v27_3_0) == 0x1e80);
static_assert(sizeof(struct dcp_swap_submit_resp_v27_3_0) == 0xc);
static_assert(sizeof(struct dcp_swap_start_req_v27_3_0) == 0x10);
static_assert(sizeof(struct dcp_swap_start_resp_v27_3_0) == 0x8);
static_assert(sizeof(struct dcp_set_power_state_req_v27_3_0) == 0x10);
static_assert(offsetof(struct dcp_set_power_state_req_v27_3_0, unkint_null) == 0xc);
static_assert(sizeof(struct dcp_set_power_state_resp) == 0x8);
static_assert(sizeof(struct dcp_surface_v27_3_0) == 0x22c);
static_assert(sizeof(struct dcp_link_shutdown_signal_req) == 4);

/*
 * The swap record's fields the driver sets: 27.2's [0x98, 0x2a8) at +0x40,
 * [0x2cc, 0x544) at +0x60 (rda t603xdcp_273rc sub_1C891C against
 * t603xdcp_272 sub_1C7670, and IOMobileFramebuffer's swap_submit_with_tags)
 */
static_assert(offsetof(struct dcp_swap_v27_3_0, flags2) == 0x48);
static_assert(offsetof(struct dcp_swap_v27_3_0, swap_id) == 0xd8);
static_assert(offsetof(struct dcp_swap_v27_3_0, swap_type) == 0x1bc);
static_assert(offsetof(struct dcp_swap_v27_3_0, pres_relative) == 0x398);
static_assert(offsetof(struct dcp_swap_v27_3_0, bl_update) == 0x3b4);
static_assert(offsetof(struct dcp_swap_v27_3_0, bl_limit_update) == 0x3b9);
static_assert(offsetof(struct dcp_swap_v27_3_0, edr_update) == 0x3ba);
static_assert(offsetof(struct dcp_swap_v27_3_0, edr_headroom_update) == 0x3bc);
static_assert(offsetof(struct dcp_swap_v27_3_0, brightness) == 0x3be);
static_assert(offsetof(struct dcp_swap_v27_3_0, bl_limit) == 0x3d6);
static_assert(offsetof(struct dcp_swap_v27_3_0, edr_factor) == 0x3de);
static_assert(offsetof(struct dcp_swap_v27_3_0, edr_headroom) == 0x446);
static_assert(offsetof(struct dcp_swap_v27_3_0, lux_update) == 0x472);
static_assert(offsetof(struct dcp_swap_v27_3_0, ce_update) == 0x47a);
static_assert(offsetof(struct dcp_swap_v27_3_0, ce_strength) == 0x47e);
static_assert(offsetof(struct dcp_swap_v27_3_0, gcp_update) == 0x482);
static_assert(offsetof(struct dcp_swap_v27_3_0, gcp_strength) == 0x48a);

/* A457 after the record moves by 0x150 (rda t603xdcp_273rc sub_1D663C) */
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf) == 0x830);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf_iova) == 0x10e0);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf2) == 0x1120);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf2_iova) == 0x1e28);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, unkbool) == 0x1e58);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, clear) == 0x1e6a);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, swap_null) == 0x1e72);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf_null) == 0x1e73);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, surf2_null) == 0x1e77);
static_assert(offsetof(struct dcp_swap_submit_req_v27_3_0, unkoutbool_null) == 0x1e7d);

#include "iomfb_v27_callbacks.h"

#undef DCP_FW_VER
#undef DCP_FW
