// SPDX-License-Identifier: GPL-2.0-only
/* Copyright The Asahi Linux Contributors */

/*
 * The DCP's interface on macOS 27.2's firmware. Its methods are renumbered,
 * as macOS 27.2's kexts send them (IOMobileFramebufferAP::*_0); the swap
 * record, the swap submit and completion, the RT bandwidth reply, the
 * buffer callbacks and setPowerState change their layout (iomfb_template.h).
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
	IOMFB_METHOD("A525", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A528", dcpep_flush_supports_power),
	IOMFB_METHOD("A529", iomfbep_abort_swaps_dcp),
	IOMFB_METHOD("A534", dcpep_set_power_state),
	IOMFB_METHOD("A550", dcpep_link_shutdown_signal),
};

#define DCP_FW v27_2_0
#define DCP_FW_VER DCP_FW_VERSION(27, 2, 0)

#include "iomfb_template.c"

/* The firmware's A457 and A534 handlers check these (rda t603xdcp_272 sub_1D4FC8, sub_1CF264) */
static_assert(sizeof(struct dcp_swap_v27_2_0) == 0x6e0);
static_assert(sizeof(struct dcp_swap_submit_req_v27_2_0) == 0x1d30);
static_assert(sizeof(struct dcp_swap_submit_resp_v27_2_0) == 0xc);
static_assert(sizeof(struct dcp_swap_start_req_v27_2_0) == 0x10);
static_assert(sizeof(struct dcp_swap_start_resp_v27_2_0) == 0x8);
static_assert(sizeof(struct dcp_set_power_state_req_v27_2_0) == 0x10);
static_assert(offsetof(struct dcp_set_power_state_req_v27_2_0, unkint_null) == 0xc);
static_assert(sizeof(struct dcp_set_power_state_resp) == 0x8);
static_assert(sizeof(struct dcp_surface_v27_2_0) == 0x22c);
static_assert(sizeof(struct dcp_link_shutdown_signal_req) == 4);

/* The swap record's fields the driver sets (rda t603xdcp_272 sub_1C7670, sub_225884) */
static_assert(offsetof(struct dcp_swap_v27_2_0, swap_type) == 0x17c);
static_assert(offsetof(struct dcp_swap_v27_2_0, pres_relative) == 0x338);
static_assert(offsetof(struct dcp_swap_v27_2_0, bl_update) == 0x354);
static_assert(offsetof(struct dcp_swap_v27_2_0, bl_limit_update) == 0x359);
static_assert(offsetof(struct dcp_swap_v27_2_0, edr_update) == 0x35a);
static_assert(offsetof(struct dcp_swap_v27_2_0, edr_headroom_update) == 0x35c);
static_assert(offsetof(struct dcp_swap_v27_2_0, brightness) == 0x35e);
static_assert(offsetof(struct dcp_swap_v27_2_0, bl_limit) == 0x376);
static_assert(offsetof(struct dcp_swap_v27_2_0, edr_factor) == 0x37e);
static_assert(offsetof(struct dcp_swap_v27_2_0, edr_headroom) == 0x3e6);
static_assert(offsetof(struct dcp_swap_v27_2_0, lux_update) == 0x412);
static_assert(offsetof(struct dcp_swap_v27_2_0, ce_strength) == 0x41e);
static_assert(offsetof(struct dcp_swap_v27_2_0, gcp_update) == 0x422);
static_assert(offsetof(struct dcp_swap_v27_2_0, gcp_strength) == 0x42a);

/* A457 after the record moves by 0x1d8 (rda t603xdcp_272 sub_1D4FC8) */
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf) == 0x6e0);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf_iova) == 0xf90);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf2) == 0xfd0);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf2_iova) == 0x1cd8);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, unkbool) == 0x1d08);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, clear) == 0x1d1a);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, swap_null) == 0x1d22);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf_null) == 0x1d23);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, surf2_null) == 0x1d27);
static_assert(offsetof(struct dcp_swap_submit_req_v27_2_0, unkoutbool_null) == 0x1d2d);

#include "iomfb_v27_callbacks.h"

#undef DCP_FW_VER
#undef DCP_FW
