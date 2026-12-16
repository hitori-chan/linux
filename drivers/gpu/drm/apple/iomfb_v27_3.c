// SPDX-License-Identifier: GPL-2.0-only

/*
 * The DCP's interface on macOS 27.3's firmware (26C60, RTKit 3514.60.8):
 * 27.2's with one method inserted, A521 pbl_fence_notify, so 27.2's
 * A521-A542 are A522-A543 (A000-A520 and A550/A551 keep their tags), and a
 * swap record 0x150 bytes longer, so A457 grows to 0x1e80 bytes (rda
 * IOMFB-DCP_273rc, every rpc call's tag and sizes against IOMFB-DCP_272).
 * The callbacks keep 27.2's tags and sizes (below), the
 * set_block types and lengths too (t603xdcp_273rc sub_1BAB54's callers).
 */

/* Include all per-version headers before defining DCP_FW ourself. */
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "iomfb_v14_7.h"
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

/*
 * The callbacks, with 27.2's tags and sizes (rda t603xdcp_272, t603xdcp_273rc:
 * the 85 IOMobileFramebuffer and 56 UnifiedPipeline callbacks), and their start.
 */

/* The callbacks' sizes, as the firmware sends them (rda t603xdcp_272 sub_189398's callers) */
static_assert(sizeof(struct DCP_FW_NAME(dc_swap_complete_resp)) == 0x730);
/* SwapCompleteData +0x21, the idle cache's flag */
static_assert(offsetof(struct DCP_FW_NAME(dc_swap_complete_resp), swap_info) + 0x19 == 0x26);
static_assert(sizeof(struct DCP_FW_NAME(dcp_swap_info_req)) == 0xe4);
static_assert(sizeof(struct DCP_FW_NAME(dcp_swap_info)) == 0xe0);
static_assert(sizeof(struct DCP_FW_NAME(dcp_rt_bandwidth)) == 0x2c);
static_assert(offsetof(struct DCP_FW_NAME(dcp_rt_bandwidth), scratch_offset) == 0x14);
static_assert(offsetof(struct DCP_FW_NAME(dcp_rt_bandwidth), mbox_len) == 0x1c);
static_assert(offsetof(struct DCP_FW_NAME(dcp_rt_bandwidth), ret) == 0x28);
static_assert(sizeof(struct dcp_map_buf_req) == 0xc);
static_assert(sizeof(struct DCP_FW_NAME(dcp_map_buf_resp)) == 0x10);
static_assert(offsetof(struct DCP_FW_NAME(dcp_map_buf_resp), dva) == 0x4);
static_assert(sizeof(struct DCP_FW_NAME(dcp_unmap_buf_resp)) == 0x18);
static_assert(offsetof(struct DCP_FW_NAME(dcp_unmap_buf_resp), dva) == 0xc);
static_assert(sizeof(struct dcp_allocate_buffer_req) == 0x14);
static_assert(sizeof(struct DCP_FW_NAME(dcp_allocate_buffer_resp)) == 0x14);
static_assert(sizeof(struct DCP_FW_NAME(dcp_map_reg_req)) == 0x10);
static_assert(sizeof(struct DCP_FW_NAME(dcp_map_reg_resp)) == 0x1c);
/* D113, as publish_bins sends it (rda t603xdcp_272 sub_227810) */
static_assert(sizeof(struct dcp_core_analytics_req) == 0x1044);
static_assert(offsetof(struct dcp_core_analytics_req, dict) == 0x40);
static_assert(offsetof(struct dcp_core_analytics_req, dict_null) == 0x1040);
static_assert(sizeof(struct dcp_core_analytics_resp) == 0x1004);
static_assert(offsetof(struct dcp_core_analytics_resp, status) == 0x1000);

/*
 * The callbacks by 27.2's (and 27.3's) tags: 14.7's 107-129 are one less, 574-577 one or
 * two less, 578-581 one more and 582-598 four or five more. D589 is new,
 * swap_complete is D594. An unknown one is acked zeroed (dcpep_handle_cb):
 * of the tags the firmware sends, only D113's reply is parsed, and a zeroed
 * one panics it.
 */
static const iomfb_cb_handler cb_handlers[IOMFB_MAX_CB] = {
	[0] = trampoline_true, /* did_boot_signal */
	[1] = trampoline_true, /* did_power_on_signal */
	[2] = trampoline_nop, /* will_power_off_signal */
	[3] = trampoline_rt_bandwidth,
	[4] = trampoline_nop, /* UPPipeAP_H13P::mcc_report_replay(bool, u32) */
	[6] = trampoline_nop, /* set_frame_sync_props */
	[100] = iomfbep_cb_match_pmu_service,
	[101] = trampoline_zero, /* get_display_default_stride */
	[102] = trampoline_nop, /* set_number_property */
	[103] = trampoline_nop, /* trigger_user_cal_loader */
	[104] = trampoline_nop, /* set_boolean_property */
	[106] = trampoline_nop, /* remove_property */
	[107] = trampoline_true, /* create_provider_service */
	[108] = trampoline_true, /* create_product_service */
	[109] = trampoline_true, /* create_pmu_service */
	[110] = trampoline_true, /* create_iomfb_service */
	[111] = trampoline_create_backlight_service,
	[112] = trampoline_true, /* create_nvram_service */
	[113] = dcpep_cb_core_analytics_send_event,
	[114] = trampoline_get_tiling_state,
	[115] = trampoline_false, /* set_tiling_state */
	[116] = trampoline_set_idle_caching_state,
	[120] = dcpep_cb_boot_1, /* start_hardware_boot */
	[121] = trampoline_false, /* is_dark_boot */
	[122] = trampoline_false, /* is_waking_from_hibernate */
	[124] = trampoline_read_edt_data,
	[126] = trampoline_prop_start,
	[127] = trampoline_prop_chunk,
	[128] = trampoline_prop_end,
	[130] = trampoline_nop, /* update_ext_pipe_count */
	/* the mode export's platform limits, a counter in macOS */
	[132] = trampoline_nop, /* apply_suppress */
	/* an Apple display's vendor and product: never the panel */
	[133] = trampoline_zero, /* vi_is_displayX1 */
	[201] = trampoline_map_piodma,
	[202] = trampoline_unmap_piodma,
	[204] = trampoline_get_ideal_screen_space,
	[206] = iomfbep_cb_match_pmu_service_2,
	[207] = iomfbep_cb_match_backlight_service,
	[208] = trampoline_nop, /* update_backlight_factor_prop */
	[209] = trampoline_get_time,
	[300] = trampoline_pr_publish,
	[401] = trampoline_get_uint_prop,
	[404] = trampoline_nop, /* sr_set_uint_prop */
	[406] = trampoline_set_fx_prop,
	[408] = trampoline_get_frequency,
	[411] = trampoline_map_reg,
	[413] = trampoline_true, /* sr_set_property_dict */
	[414] = trampoline_sr_set_property_int,
	[415] = trampoline_true, /* sr_set_property_bool */
	[451] = trampoline_allocate_buffer,
	/* MemDescRelay::prepare and complete: the buffers are coherent */
	[452] = trampoline_zero,
	[453] = trampoline_zero,
	[454] = trampoline_release_mem_desc,
	[552] = trampoline_true, /* set_property_dict_0 */
	[561] = trampoline_true, /* set_property_dict */
	[563] = trampoline_true, /* set_property_int */
	[565] = trampoline_true, /* set_property_bool */
	[567] = trampoline_true, /* set_property_str */
	[572] = trampoline_zero, /* power_up_dart */
	[575] = trampoline_hotplug,
	[576] = trampoline_nop, /* powerstate_notify */
	[579] = trampoline_true, /* idle_fence_create(IdleCachingState): must be true */
	[580] = trampoline_nop, /* idle_fence_complete */
	[581] = trampoline_idle_surface_release,
	[582] = trampoline_nop, /* swap_complete_head_of_line */
	[586] = trampoline_true, /* create_default_fb_surface */
	[588] = trampoline_nop, /* swap_notify_gated */
	[589] = trampoline_swap_info_notify,
	[593] = trampoline_nop, /* update_ap_hdcp_encryption_status */
	[594] = trampoline_swap_complete,
	[596] = trampoline_swap_complete_intent_gated,
	[597] = trampoline_abort_swap_ap_gated,
	[598] = trampoline_enable_backlight_message_ap_gated,
	[599] = trampoline_nop, /* IOMobileFramebufferAP::setSystemConsoleMode */
	[601] = trampoline_false, /* IOMobileFramebufferAP::isDFBAllocated */
	[602] = trampoline_false, /* IOMobileFramebufferAP::preserveContents */
	[603] = trampoline_nop, /* find_swap_function_gated */
};

void DCP_FW_NAME(iomfb_start)(struct apple_dcp *dcp)
{
	dcp->cb_handlers = cb_handlers;

	dcp_start_signal(dcp, false, dcp_started, NULL);
}


#undef DCP_FW_VER
#undef DCP_FW
