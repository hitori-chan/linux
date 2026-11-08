// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright 2021 Alyssa Rosenzweig
 * Copyright The Asahi Linux Contributors
 */

#include <linux/align.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hdmi.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "parser.h"
#include "trace.h"
#include "version_utils.h"

/* Register defines used in bandwidth setup structure */
#define REG_DOORBELL_BIT(idx) (2 + (idx))

extern bool force_vrr;

struct dcp_wait_cookie {
	struct kref refcount;
	struct completion done;
};

static void release_wait_cookie(struct kref *ref)
{
	struct dcp_wait_cookie *cookie;
	cookie = container_of(ref, struct dcp_wait_cookie, refcount);

        kfree(cookie);
}

DCP_THUNK_OUT(iomfb_a131_pmu_service_matched, iomfbep_a131_pmu_service_matched, u32);
DCP_THUNK_OUT(iomfb_a132_backlight_service_matched, iomfbep_a132_backlight_service_matched, u32);
DCP_THUNK_OUT(iomfb_a358_vi_set_temperature_hint, iomfbep_a358_vi_set_temperature_hint, u32);

IOMFB_THUNK_INOUT(set_matrix);
IOMFB_THUNK_INOUT(get_color_remap_mode);
IOMFB_THUNK_INOUT(last_client_close);
IOMFB_THUNK_INOUT(abort_swaps_dcp);

DCP_THUNK_INOUT(dcp_swap_submit, dcpep_swap_submit,
		struct DCP_FW_NAME(dcp_swap_submit_req),
		struct DCP_FW_NAME(dcp_swap_submit_resp));

DCP_THUNK_INOUT(dcp_swap_start, dcpep_swap_start, struct DCP_FW_NAME(dcp_swap_start_req),
		struct DCP_FW_NAME(dcp_swap_start_resp));

DCP_THUNK_INOUT(dcp_set_power_state, dcpep_set_power_state,
		struct DCP_FW_NAME(dcp_set_power_state_req),
		struct dcp_set_power_state_resp);

DCP_THUNK_INOUT(dcp_set_digital_out_mode, dcpep_set_digital_out_mode,
		struct dcp_set_digital_out_mode_req, u32);

DCP_THUNK_INOUT(dcp_set_display_device, dcpep_set_display_device, u32, u32);
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
DCP_THUNK_INOUT(dcp_set_block_dcp, dcpep_set_block_dcp,
		struct dcp_set_block_dcp_req, u32);
#endif

DCP_THUNK_OUT(dcp_set_display_refresh_properties,
	      dcpep_set_display_refresh_properties, u32);

#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
DCP_THUNK_INOUT(dcp_late_init_signal, dcpep_late_init_signal, u32, u32);
#else
DCP_THUNK_OUT(dcp_late_init_signal, dcpep_late_init_signal, u32);
#endif
DCP_THUNK_IN(dcp_flush_supports_power, dcpep_flush_supports_power, u32);
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
#endif
DCP_THUNK_OUT(dcp_create_default_fb, dcpep_create_default_fb, u32);
DCP_THUNK_OUT(dcp_start_signal, dcpep_start_signal, u32);
DCP_THUNK_VOID(dcp_setup_video_limits, dcpep_setup_video_limits);
DCP_THUNK_VOID(dcp_set_create_dfb, dcpep_set_create_dfb);
DCP_THUNK_VOID(dcp_first_client_open, dcpep_first_client_open);

DCP_THUNK_INOUT(dcp_set_parameter_dcp, dcpep_set_parameter_dcp,
		struct dcp_set_parameter_dcp, u32);

DCP_THUNK_INOUT(dcp_enable_disable_video_power_savings,
		dcpep_enable_disable_video_power_savings, u32, int);

DCP_THUNK_OUT(dcp_is_main_display, dcpep_is_main_display, u32);

/* DCP callback handlers */
static void dcpep_cb_nop(struct apple_dcp *dcp)
{
	/* No operation */
}

static u8 dcpep_cb_true(struct apple_dcp *dcp)
{
	return true;
}

static u8 dcpep_cb_false(struct apple_dcp *dcp)
{
	return false;
}

static u32 dcpep_cb_zero(struct apple_dcp *dcp)
{
	return 0;
}

/*
 * UPPipe2::get_ideal_screen_space: macOS answers from /product's
 * artwork-display-gamut, "P3" 2, "AdobeRGB" 3, else 1 (IOMobileGraphicsFamily
 * IOMFB::get_ideal_screen_space, 27.3 kernelcache 0xfffffe000aebfa68). A zero
 * answer has the DCP log "Could not determine ideal screen space; assuming
 * sRGB". This Mac's ADT says "P3", the DT apple,color-gamut "display-p3".
 */
static u32 dcpep_cb_get_ideal_screen_space(struct apple_dcp *dcp)
{
}

static void dcpep_cb_swap_complete(struct apple_dcp *dcp,
				   struct DCP_FW_NAME(dc_swap_complete_resp) *resp)
{
	ktime_t now = ktime_get();
	trace_iomfb_swap_complete(dcp, resp->swap_id);
	dcp->last_swap_id = resp->swap_id;

	dcp_drm_crtc_page_flip(dcp, now);
	if (dcp->crc_enabled) {
		u32 crc32 = 0;
		drm_crtc_add_crc_entry(&dcp->crtc->base, true, resp->swap_id, &crc32);
	}
}

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
/*
 * D113 on 27.2 (D114 on 14.7, which 14.8.3's firmware never sends)
 * CoreAnalyticsSendEvent. 27.2's IOMFB::PiodmaTelemetryHandler::publish_bins
 * counts its 1 s timer's ticks outside one power state (not identified: the
 * display off and the DCP idle both fit two boots' logs) and, at 3600, sends
 * one event a non-empty bin of
 * program_swap's PIODMA register counts
 * ("com.apple.iomfb.pa.piodma_only_regs_count": "regs", "regs_count"; rda
 * t603xdcp_273 sub_2299B4, sub_2B8BE8). It takes the reply's dictionary back
 * and panics the DCP ("OSDictionary deserialization failed") unless it
 * starts with 'd' and parses: a zeroed ack crashes it every hour.
 *
 * macOS copies the payload to the reply, sends the event, sets the status
 * and serializes the dictionary back (K27 AppleMobileDispT603C-DCP
 * UnifiedPipeline_RemoteCalls::D113_callback__ 0xfffffe0009b35a0c); the
 * firmware merges what comes back into its own. Linux has no CoreAnalytics:
 * the payload goes back as it came, with success. A null payload, which the
 * firmware never sends, gets an empty dictionary.
 */
static bool dcpep_cb_core_analytics_send_event(struct apple_dcp *dcp, int tag,
					       void *out, void *in)
{
	struct dcp_core_analytics_req *req = in;
	struct dcp_core_analytics_resp *resp = out;

	trace_iomfb_callback(dcp, tag, __func__);
	dev_dbg(dcp->dev, "core analytics event %.*s\n",
		(int)sizeof(req->event), req->event);

	if (req->dict_null & 1) {
		memset(resp->dict, 0, sizeof(resp->dict));
		resp->dict[0] = DCP_LINK_DICT_TAG;
	} else {
		memcpy(resp->dict, req->dict, sizeof(resp->dict));
	}
	resp->status = 0;

	return true;
}
#endif

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
/*
 * D589 swap_info_notify: macOS hands the record to its clients read-only and
 * sends it back as it came, unless the request flags it null (K27
 * IOMobileFramebuffer_RemoteCalls::D589_callback__).
 */
static struct DCP_FW_NAME(dcp_swap_info)
dcpep_cb_swap_info_notify(struct apple_dcp *dcp,
			  struct DCP_FW_NAME(dcp_swap_info_req) *req)
{
	if (req->info_null & 1)
		return (struct DCP_FW_NAME(dcp_swap_info)){};
	return req->info;
}
#endif

/* special */
static void complete_vi_set_temperature_hint(struct apple_dcp *dcp, void *out, void *cookie)
{
	// ack D100 cb_match_pmu_service
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_pmu_service(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);
	iomfb_a358_vi_set_temperature_hint(dcp, false,
					   complete_vi_set_temperature_hint,
					   NULL);

	// return false for deferred ACK
	return false;
}

static void complete_pmu_service_matched(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];

	*succ = true;

	// ack D206 cb_match_pmu_service_2
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_pmu_service_2(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);

	iomfb_a131_pmu_service_matched(dcp, false, complete_pmu_service_matched,
				       out);

	// return false for deferred ACK
	return false;
}

static void complete_backlight_service_matched(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];

	*succ = true;

	// ack D206 cb_match_backlight_service
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_backlight_service(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);

	if (!dcp_has_panel(dcp)) {
		u8 *succ = out;
		*succ = true;
		return true;
	}

	iomfb_a132_backlight_service_matched(dcp, false, complete_backlight_service_matched, out);

	// return false for deferred ACK
	return false;
}

static void iomfb_cb_pr_publish(struct apple_dcp *dcp, struct iomfb_property *prop)
{
	switch (prop->id) {
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	case IOMFB_PROPERTY_NITS_V13_3:
#elif DCP_FW_VER < DCP_FW_VERSION(27, 2, 0)
	case IOMFB_PROPERTY_NITS_V14_7:
#else
	case IOMFB_PROPERTY_NITS_V27_2:
#endif
	{
		if (dcp_has_panel(dcp)) {
			dcp->brightness.nits = prop->value / dcp->brightness.scale;
			/* notify backlight device of the initial brightness */
			if (!dcp->brightness.bl_dev && dcp->brightness.maximum > 0)
				schedule_work(&dcp->bl_register_wq);
			trace_iomfb_brightness(dcp, prop->value);
		}
		break;
	}
	default:
		dev_dbg(dcp->dev, "pr_publish: id: %d = %u\n", prop->id, prop->value);
	}
}

static struct dcp_get_uint_prop_resp
dcpep_cb_get_uint_prop(struct apple_dcp *dcp, struct dcp_get_uint_prop_req *req)
{
	struct dcp_get_uint_prop_resp resp = (struct dcp_get_uint_prop_resp){
	    .value = 0
	};

	if (dcp->panel.has_mini_led &&
	    memcmp(req->obj, "SUMP", sizeof(req->obj)) == 0) { /* "PMUS */
	    if (strncmp(req->key, "Temperature", sizeof(req->key)) == 0) {
		/*
		 * TODO: value from j314c, find out if it is temperature in
		 *       centigrade C and which temperature sensor reports it
		 */
		resp.value = 3029;
		resp.ret = true;
	    }
	}

	return resp;
}

static u8 iomfbep_cb_sr_set_property_int(struct apple_dcp *dcp,
					 struct iomfb_sr_set_property_int_req *req)
{
	if (memcmp(req->obj, "FMOI", sizeof(req->obj)) == 0) { /* "IOMF */
		if (strncmp(req->key, "Brightness_Scale", sizeof(req->key)) == 0) {
			if (!req->value_null)
				dcp->brightness.scale = req->value;
		}
	}

	return 1;
}

static void iomfbep_cb_set_fx_prop(struct apple_dcp *dcp, struct iomfb_set_fx_prop_req *req)
{
    // TODO: trace this, see if there properties which needs to used later
}

/*
 * Callback to map a buffer allocated with allocate_buf for PIODMA usage.
 * PIODMA is separate from the main DCP and uses own IOVA space on a dedicated
 * stream of the display DART, rather than the expected DCP DART.
 */
static struct DCP_FW_NAME(dcp_map_buf_resp) dcpep_cb_map_piodma(struct apple_dcp *dcp,
						   struct dcp_map_buf_req *req)
{
	struct dcp_mem_descriptor *memdesc;
	struct sg_table *map;
	ssize_t ret;

	if (req->buffer >= ARRAY_SIZE(dcp->memdesc))
		goto reject;

	memdesc = &dcp->memdesc[req->buffer];
	map = &memdesc->map;

	if (!map->sgl)
		goto reject;

	/* use the piodma iommu domain to map against the right IOMMU */
	ret = iommu_map_sgtable(dcp->iommu_dom, memdesc->dva, map,
				IOMMU_READ | IOMMU_WRITE);

	/* HACK: expect size to be 16K aligned since the iommu API only maps
	 *       full pages
	 */
	if (ret < 0 || ret != ALIGN(memdesc->size, SZ_16K)) {
		dev_err(dcp->dev, "iommu_map_sgtable() returned %zd instead of expected buffer size of %zu\n", ret, memdesc->size);
		goto reject;
	}

	return (struct DCP_FW_NAME(dcp_map_buf_resp)){ .dva = memdesc->dva };

reject:
	dev_err(dcp->dev, "denying map of invalid buffer %llx for piodma\n",
		req->buffer);
	return (struct DCP_FW_NAME(dcp_map_buf_resp)){ .ret = EINVAL };
}

static void dcpep_cb_unmap_piodma(struct apple_dcp *dcp,
				  struct DCP_FW_NAME(dcp_unmap_buf_resp) *resp)
{
	struct dcp_mem_descriptor *memdesc;

	if (resp->buffer >= ARRAY_SIZE(dcp->memdesc)) {
		dev_warn(dcp->dev, "unmap request for out of range buffer %llu\n",
			 resp->buffer);
		return;
	}

	memdesc = &dcp->memdesc[resp->buffer];

	if (!memdesc->buf) {
		dev_warn(dcp->dev,
			 "unmap for non-mapped buffer %llu iova:0x%08llx\n",
			 resp->buffer, resp->dva);
		return;
	}

	if (memdesc->dva != resp->dva) {
		dev_warn(dcp->dev, "unmap buffer %llu address mismatch "
			 "memdesc.dva:%llx dva:%llx\n", resp->buffer,
			 memdesc->dva, resp->dva);
		return;
	}

	/* use the piodma iommu domain to unmap from the right IOMMU */
	/* HACK: expect size to be 16K aligned since the iommu API only maps
	 *       full pages
	 */
	iommu_unmap(dcp->iommu_dom, memdesc->dva, ALIGN(memdesc->size, SZ_16K));
}

/*
 * Allocate an IOVA contiguous buffer mapped to the DCP. The buffer need not be
 * physically contiguous, however we should save the sgtable in case the
 * buffer needs to be later mapped for PIODMA.
 */
static struct DCP_FW_NAME(dcp_allocate_buffer_resp)
dcpep_cb_allocate_buffer(struct apple_dcp *dcp,
			 struct dcp_allocate_buffer_req *req)
{
	struct DCP_FW_NAME(dcp_allocate_buffer_resp) resp = { 0 };
	struct dcp_mem_descriptor *memdesc;
	size_t size;
	u32 id;

	resp.dva_size = ALIGN(req->size, 4096);
	resp.mem_desc_id =
		find_first_zero_bit(dcp->memdesc_map, DCP_MAX_MAPPINGS);

	if (resp.mem_desc_id >= DCP_MAX_MAPPINGS) {
		dev_warn(dcp->dev, "DCP overflowed mapping table, ignoring\n");
		resp.dva_size = 0;
		resp.mem_desc_id = 0;
		return resp;
	}
	id = resp.mem_desc_id;
	set_bit(id, dcp->memdesc_map);

	memdesc = &dcp->memdesc[id];

	memdesc->size = resp.dva_size;
	/* HACK: align size to 16K since the iommu API only maps full pages */
	size = ALIGN(resp.dva_size, SZ_16K);
	memdesc->buf = dma_alloc_coherent(dcp->dev, size,
					  &memdesc->dva, GFP_KERNEL);

	dma_get_sgtable(dcp->dev, &memdesc->map, memdesc->buf, memdesc->dva,
			size);
	resp.dva = memdesc->dva;

	return resp;
}

static u8 dcpep_cb_release_mem_desc(struct apple_dcp *dcp, u32 *mem_desc_id)
{
	struct dcp_mem_descriptor *memdesc;
	size_t size;
	u32 id = *mem_desc_id;

	if (id >= DCP_MAX_MAPPINGS) {
		dev_warn(dcp->dev,
			 "unmap request for out of range mem_desc_id %u", id);
		return 0;
	}

	if (!test_and_clear_bit(id, dcp->memdesc_map)) {
		dev_warn(dcp->dev, "unmap request for unused mem_desc_id %u\n",
			 id);
		return 0;
	}

	memdesc = &dcp->memdesc[id];
	size = ALIGN(memdesc->size, SZ_16K);
	if (memdesc->buf) {
		dma_free_coherent(dcp->dev, size, memdesc->buf, memdesc->dva);
		memdesc->buf = NULL;
		memset(&memdesc->map, 0, sizeof(memdesc->map));
	} else {
		memdesc->reg = 0;
	}

	memdesc->size = 0;

	return 1;
}

/* Validate that the specified region is a display register */
static bool is_disp_register(struct apple_dcp *dcp, u64 start, u64 end)
{
	int i;

	for (i = 0; i < dcp->nr_disp_registers; ++i) {
		struct resource *r = dcp->disp_registers[i];

		if ((start >= r->start) && (end <= r->end))
			return true;
	}

	return false;
}

/*
 * Map contiguous physical memory into the DCP's address space. The firmware
 * uses this to map the display registers we advertise in
 * sr_map_device_memory_with_index, so we bounds check against that to guard
 * safe against malicious coprocessors.
 */
static struct dcp_map_physical_resp
dcpep_cb_map_physical(struct apple_dcp *dcp, struct dcp_map_physical_req *req)
{
	int size = ALIGN(req->size, 4096);
	dma_addr_t dva;
	u32 id;

	if (!is_disp_register(dcp, req->paddr, req->paddr + size - 1)) {
		dev_err(dcp->dev, "refusing to map phys address %llx size %llx\n",
			req->paddr, req->size);
		return (struct dcp_map_physical_resp){};
	}

	id = find_first_zero_bit(dcp->memdesc_map, DCP_MAX_MAPPINGS);
	set_bit(id, dcp->memdesc_map);
	dcp->memdesc[id].size = size;
	dcp->memdesc[id].reg = req->paddr;

	dva = dma_map_resource(dcp->dev, req->paddr, size, DMA_BIDIRECTIONAL, 0);
	WARN_ON(dva == DMA_MAPPING_ERROR);

	return (struct dcp_map_physical_resp){
		.dva_size = size,
		.mem_desc_id = id,
		.dva = dva,
	};
}

static u64 dcpep_cb_get_frequency(struct apple_dcp *dcp)
{
	return clk_get_rate(dcp->clk);
}

static struct DCP_FW_NAME(dcp_map_reg_resp) dcpep_cb_map_reg(struct apple_dcp *dcp,
						struct DCP_FW_NAME(dcp_map_reg_req) *req)
{
	if (req->index >= dcp->nr_disp_registers) {
		dev_err(dcp->dev, "attempted to read invalid reg index %u\n",
			 req->index);

		return (struct DCP_FW_NAME(dcp_map_reg_resp)){ .ret = 1 };
	} else {
		struct resource *rsrc = dcp->disp_registers[req->index];
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
		dma_addr_t dva = rsrc->start;

		/*
		 * As macOS (IOMFB::ServiceRelay::mapDeviceMemoryWithIndex): only
		 * a request with bit 31 set is mapped through the DCP's DART;
		 * otherwise the DCP reaches the register by its physical
		 * address, below the DART's window. The RT bandwidth slot is
		 * such a request (flags 0x100), and the PMP refuses the DCP's
		 * store to it through the DART.
		 */
		if (req->flags & BIT(31)) {
			dva = dma_map_resource(dcp->dev, rsrc->start, resource_size(rsrc),
					       DMA_BIDIRECTIONAL, 0);
			WARN_ON(dva == DMA_MAPPING_ERROR);
		}
#endif

		return (struct DCP_FW_NAME(dcp_map_reg_resp)){
			.addr = rsrc->start,
			.length = resource_size(rsrc),
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
			.dva = dva,
#endif
		};
	}
}

static struct dcp_read_edt_data_resp
dcpep_cb_read_edt_data(struct apple_dcp *dcp, struct dcp_read_edt_data_req *req)
{
	return (struct dcp_read_edt_data_resp){
		.value[0] = req->value[0],
		.ret = 0,
	};
}

static void iomfbep_cb_enable_backlight_message_ap_gated(struct apple_dcp *dcp,
							 u8 *enabled)
{
	/*
	 * update backlight brightness on next swap, on non mini-LED displays
	 * DCP seems to set an invalid iDAC value after coming out of DPMS.
	 * syslog: "[BrightnessLCD.cpp:743][AFK]nitsToDBV: iDAC out of range"
	 */
	dcp->brightness.update = true;
	schedule_work(&dcp->bl_update_wq);
}

/* Chunked data transfer for property dictionaries */
static u8 dcpep_cb_prop_start(struct apple_dcp *dcp, u32 *length)
{
	if (dcp->chunks.data != NULL) {
		dev_warn(dcp->dev, "ignoring spurious transfer start\n");
		return false;
	}

	dcp->chunks.length = *length;
	dcp->chunks.data = devm_kzalloc(dcp->dev, *length, GFP_KERNEL);

	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "failed to allocate chunks\n");
		return false;
	}

	return true;
}

static u8 dcpep_cb_prop_chunk(struct apple_dcp *dcp,
			      struct dcp_set_dcpav_prop_chunk_req *req)
{
	u32 offset, length;

	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "ignoring spurious chunk\n");
		return false;
	}

	/*
	 * The request is in memory the DCP writes: offset and length are read
	 * once, the length held to the request's own buffer and the sum taken
	 * in 64 bits, where it cannot wrap past the check.
	 */
	offset = READ_ONCE(req->offset);
	length = READ_ONCE(req->length);
	if (length > sizeof(req->data) ||
	    (u64)offset + length > dcp->chunks.length) {
		dev_warn(dcp->dev, "ignoring overflowing chunk\n");
		return false;
	}

	memcpy(dcp->chunks.data + offset, req->data, length);
	return true;
}

static bool dcpep_process_chunks(struct apple_dcp *dcp,
				 struct dcp_set_dcpav_prop_end_req *req)
{
	// struct apple_connector *connector = dcp->connector;
	struct dcp_parse_ctx ctx;
	int ret; //, i;

	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "ignoring spurious end\n");
		return false;
	}

	/* used just as opaque pointer for tracing */
	ctx.dcp = dcp;

	ret = parse(dcp->chunks.data, dcp->chunks.length, &ctx);

	if (ret) {
		dev_warn(dcp->dev, "bad header on dcpav props\n");
		return false;
	}

	if (!strcmp(req->key, "TimingElements")) {
		dcp->modes = enumerate_modes(&ctx, &dcp->nr_modes,
					     dcp->width_mm, dcp->height_mm,
					     dcp->notch_height);

		if (IS_ERR(dcp->modes)) {
			dev_warn(dcp->dev, "failed to parse modes\n");
			dcp->modes = NULL;
			dcp->nr_modes = 0;
			return false;
		}
		if (dcp->nr_modes == 0)
			dev_warn(dcp->dev, "TimingElements without valid modes!\n");
	} else if (!strcmp(req->key, "DisplayAttributes")) {
		ret = parse_display_attributes(&ctx, &dcp->width_mm,
					&dcp->height_mm);

		if (ret) {
			dev_warn(dcp->dev, "failed to parse display attribs\n");
			return false;
		}

		dcp_set_dimensions(dcp);
	}

	// if (connector) {
	// 	for (i = 0; i < dcp->nr_modes; i++) {
	// 		if (dcp->modes[i].vrr) {
	// 			drm_connector_set_vrr_capable_property(&connector->base, true);
	// 			break;
	// 		}
	// 	}
	// }

	return true;
}

static u8 dcpep_cb_prop_end(struct apple_dcp *dcp,
			    struct dcp_set_dcpav_prop_end_req *req)
{
	u8 resp = dcpep_process_chunks(dcp, req);

	/* move chunked data to connector to provide it via debugfs */
	dcp_connector_update_dict(dcp->connector, req->key, &dcp->chunks);
	dcp->chunks.data = NULL;
	dcp->chunks.length = 0;

	return resp;
}

/* Boot sequence */
static void boot_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];
	dev_dbg(dcp->dev, "boot done\n");

	*succ = true;
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static void boot_5(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_set_display_refresh_properties(dcp, false, boot_done, NULL);
}

static void boot_4(struct apple_dcp *dcp, void *out, void *cookie)
{
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u32 v_true = 1;
	dcp_late_init_signal(dcp, false, &v_true, boot_5, NULL);
#else
	dcp_late_init_signal(dcp, false, boot_5, NULL);
#endif
}

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
static void boot_3(struct apple_dcp *dcp, void *out, void *cookie)
{
	u32 v_true = true;

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	dcp_flush_supports_power(dcp, false, &v_true, boot_4, NULL);
#else
	dcp_flush_supports_power(dcp, false, &v_true, boot_4, NULL);
#endif
}

static void boot_2(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_setup_video_limits(dcp, false, boot_3, NULL);
}

static void boot_1_5(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_create_default_fb(dcp, false, boot_2, NULL);
}

/* Use special function signature to defer the ACK */
static bool dcpep_cb_boot_1(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);
	dcp_set_create_dfb(dcp, false, boot_1_5, NULL);
	return false;
}

static struct dcp_allocate_bandwidth_resp dcpep_cb_allocate_bandwidth(struct apple_dcp *dcp,
						struct dcp_allocate_bandwidth_req *req)
{
	return (struct dcp_allocate_bandwidth_resp){
		.unk1 = req->unk1,
		.unk2 = req->unk2,
		.ret = 1,
	};
}

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
/*
 * 27.2 takes the scratch's offset in its register as well as its address. The
 * mailbox's length picks the mechanism, as on 14.8.3: 4 is the legacy one, the
 * scratch at register index 5 and a doorbell at index 6; any other the scratch
 * alone at index 4 (rda t603xdcp_273 sub_2AB424), where the DCP's node has it.
 * macOS sends the mailbox's length, 8 without a doorbell (K27
 * UPPipeAP_H13P::rt_bandwidth_setup_ap).
 */
static struct DCP_FW_NAME(dcp_rt_bandwidth) dcpep_cb_rt_bandwidth(struct apple_dcp *dcp)
{
	struct DCP_FW_NAME(dcp_rt_bandwidth) rt_bw = { .mbox_len = 8 };

	if (dcp->disp_bw_scratch_index) {
		u32 offset = dcp->disp_bw_scratch_offset;
		u32 index = dcp->disp_bw_scratch_index;

		rt_bw.reg_scratch = dcp->disp_registers[index]->start + offset;
		rt_bw.scratch_offset = offset;
	}

	if (dcp->disp_bw_doorbell_index) {
		u32 index = dcp->disp_bw_doorbell_index;

		rt_bw.reg_doorbell = dcp->disp_registers[index]->start;
		rt_bw.doorbell_bit = REG_DOORBELL_BIT(dcp->index);
		rt_bw.mbox_len = 4;
	}

	return rt_bw;
}
#else
static struct DCP_FW_NAME(dcp_rt_bandwidth) dcpep_cb_rt_bandwidth(struct apple_dcp *dcp)
{
	struct DCP_FW_NAME(dcp_rt_bandwidth) rt_bw = (struct DCP_FW_NAME(dcp_rt_bandwidth)){
			.reg_scratch = 0,
			.reg_doorbell = 0,
			.doorbell_bit = 0,
	};

	if (dcp->disp_bw_scratch_index) {
		u32 offset = dcp->disp_bw_scratch_offset;
		u32 index = dcp->disp_bw_scratch_index;
		rt_bw.reg_scratch = dcp->disp_registers[index]->start + offset;
	}

	if (dcp->disp_bw_doorbell_index) {
		u32 index = dcp->disp_bw_doorbell_index;
		rt_bw.reg_doorbell = dcp->disp_registers[index]->start;
		rt_bw.doorbell_bit = REG_DOORBELL_BIT(dcp->index);
		/*
		 * This is most certainly not padding. t8103-dcp crashes without
		 * setting this immediately during modeset on 12.3 and 13.5
		 * firmware.
		 */
		rt_bw.padding[3] = 0x4;
	}

	return rt_bw;
}
#endif

static struct dcp_set_frame_sync_props_resp
dcpep_cb_set_frame_sync_props(struct apple_dcp *dcp,
			      struct dcp_set_frame_sync_props_req *req)
{
	return (struct dcp_set_frame_sync_props_resp){};
}

/* Callback to get the current time as milliseconds since the UNIX epoch */
static u64 dcpep_cb_get_time(struct apple_dcp *dcp)
{
	return ktime_to_ms(ktime_get_real());
}

struct dcp_swap_cookie {
	struct kref refcount;
	struct completion done;
	u32 swap_id;
};

static void release_swap_cookie(struct kref *ref)
{
	struct dcp_swap_cookie *cookie;
	cookie = container_of(ref, struct dcp_swap_cookie, refcount);

        kfree(cookie);
}

static void dcp_swap_cleared(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_submit_resp) *resp = data;

	if (cookie) {
		struct dcp_swap_cookie *info = cookie;
		complete(&info->done);
		kref_put(&info->refcount, release_swap_cookie);
	}

	if (resp->ret) {
		dev_err(dcp->dev, "swap_clear failed! status %u\n", resp->ret);
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}

	while (!list_empty(&dcp->swapped_out_fbs)) {
		struct dcp_fb_reference *entry;
		entry = list_first_entry(&dcp->swapped_out_fbs,
					 struct dcp_fb_reference, head);
		if (entry->swap_id == dcp->last_swap_id)
			break;
		if (entry->fb)
			drm_framebuffer_put(entry->fb);
		list_del(&entry->head);
		kfree(entry);
	}
}

static void dcp_swap_clear_started(struct apple_dcp *dcp, void *data,
				   void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_resp) *resp = data;
	DCP_FW_UNION(dcp->swap).swap.swap_id = resp->swap_id;

	if (cookie) {
		struct dcp_swap_cookie *info = cookie;
		info->swap_id = resp->swap_id;
	}

	dcp_swap_submit(dcp, false, &DCP_FW_UNION(dcp->swap), dcp_swap_cleared, cookie);
}

static void dcp_on_final(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

static void dcp_on_set_power_state(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct DCP_FW_NAME(dcp_set_power_state_req) req = {
		.unklong = 1,
	};

	dcp_set_power_state(dcp, false, &req, dcp_on_final, cookie);
}

static void dcp_on_display_device(struct apple_dcp *dcp, void *cookie)
{
	u32 handle = dcp->main_display ? 0 : 2;

	dcp_set_display_device(dcp, false, &handle, dcp_on_set_power_state,
			       cookie);
}

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
/*
 * The panel's PRC blocks go before the display powers on: the M3 reads the
 * durations table at its power-up (UPPipeDCP_H13P::program_M3_SW_regs).
 */
static void dcp_on_prc_block(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_block_dcp_req *req;
	u32 status = *(u32 *)out;

	/* a refusal ends the sends, but for 27.2's panel data blocks */
	if (status)
		dcp_prc_abort(dcp, status);
	req = dcp_prc_next(dcp);
	if (req) {
		dcp_set_block_dcp(dcp, false, req, dcp_on_prc_block, cookie);
		return;
	}
	dcp_on_display_device(dcp, cookie);
}
#endif

void DCP_FW_NAME(iomfb_poweron)(struct apple_dcp *dcp)
{
	struct dcp_wait_cookie *cookie;
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	struct dcp_set_block_dcp_req *req;
#endif
	int ret;
	dev_info(dcp->dev, "dcp_poweron() starting\n");

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;

	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	/* NULL also when the last block's reply never came */
	req = dcp_prc_pending(dcp) ? dcp_prc_next(dcp) : NULL;
	if (req)
		dcp_set_block_dcp(dcp, false, req, dcp_on_prc_block, cookie);
	else
#endif
		dcp_on_display_device(dcp, cookie);
	ret = wait_for_completion_timeout(&cookie->done, msecs_to_jiffies(10000));

	if (ret == 0) {
		dev_warn(dcp->dev, "wait for power timed out, connector will be broken\n");
	} else if (ret > 0) {
		int msecs = jiffies_to_msecs(ret);
		if (msecs > 6000)
			dev_info(dcp->dev, "dcp_set_power_state_req returned, %d ms remaining\n", msecs);
		else
			dev_warn(dcp->dev, "dcp_set_power_state_req returned, %d ms remaining\n", msecs);
	} else {
		drm_connector_set_link_status_property(&dcp->connector->base,
						       DRM_MODE_LINK_STATUS_BAD);
		dev_warn(dcp->dev, "wait for completion error: %d\n", ret);
	}

	kref_put(&cookie->refcount, release_wait_cookie);;

	/* Force a brightness update after poweron, to restore the brightness */
	dcp->brightness.update = true;
}

static void complete_set_powerstate(struct apple_dcp *dcp, void *out,
				    void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

static void last_client_closed_poff(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct DCP_FW_NAME(dcp_set_power_state_req) power_req = {
		.unklong = 0,
	};
	dcp_set_power_state(dcp, false, &power_req, complete_set_powerstate,
			    cookie);
}

static void aborted_swaps_dcp_poff(struct apple_dcp *dcp, void *out, void *cookie)
{
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
	/* iomfb_last_client_close times out on 14.7 */
	last_client_closed_poff(dcp, NULL, cookie);
#else
	struct iomfb_last_client_close_req last_client_req = {};
	iomfb_last_client_close(dcp, false, &last_client_req,
				last_client_closed_poff, cookie);
#endif
}

void DCP_FW_NAME(iomfb_poweroff)(struct apple_dcp *dcp)
{
	int ret, swap_id;
	struct iomfb_abort_swaps_dcp_req abort_req = {
		.client = {
			.flag2 = 1,
		},
	};
	struct dcp_swap_cookie *cookie;
	struct dcp_wait_cookie *poff_cookie;
	struct DCP_FW_NAME(dcp_swap_start_req) swap_req = { 0 };
	struct DCP_FW_NAME(dcp_swap_submit_req) *swap = &DCP_FW_UNION(dcp->swap);

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;
	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	// clear surfaces
	memset(swap, 0, sizeof(*swap));

	swap->swap.swap_enabled =
		swap->swap.swap_completed = IOMFB_SET_BACKGROUND | 0xF;
	swap->swap.bg_color = 0xFF000000;

	/*
	 * Turn off the backlight. This matters because the DCP's idea of
	 * backlight brightness gets desynced after a power change, and it
	 * needs to be told it's going to turn off so it will consider the
	 * subsequent update on poweron an actual change and restore the
	 * brightness.
	 */
	if (dcp_has_panel(dcp)) {
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
		swap->swap.bl_unk = 1;
#else
		swap->swap.bl_update = 1;
#endif
#if DCP_FW_VER < DCP_FW_VERSION(27, 2, 0)
		swap->swap.bl_value = 0;
		swap->swap.bl_power = 0;
#else
		swap->swap.brightness = 0;
#endif
	}

	/* Null all surfaces */
	for (int l = 0; l < SWAP_SURFACES; l++)
		swap->surf_null[l] = true;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	for (int l = 0; l < (5 + (DCP_FW_VER >= DCP_FW_VERSION(14, 0, 0))); l++)
		swap->surf2_null[l] = true;
	swap->unkU32Ptr_null = true;
	swap->unkU32out_null = true;
#endif

	dcp_swap_start(dcp, false, &swap_req, dcp_swap_clear_started, cookie);

	/*
	 * As long as the abort below gets: a DCP that napped answers late. A
	 * timeout is not a crash, which RTKit reports: dcp->crashed would refuse
	 * every commit until a reboot.
	 */
	ret = wait_for_completion_timeout(&cookie->done,
					  msecs_to_jiffies(1000));
	swap_id = cookie->swap_id;
	kref_put(&cookie->refcount, release_swap_cookie);
	if (ret == 0) {
		dev_warn(dcp->dev, "power-off clear swap timeout %u ms\n", 1000);
		return;
	}

	dev_dbg(dcp->dev, "%s: clear swap submitted: %u\n", __func__, swap_id);

	poff_cookie = kzalloc(sizeof(*poff_cookie), GFP_KERNEL);
	if (!poff_cookie)
		return;
	init_completion(&poff_cookie->done);
	kref_init(&poff_cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&poff_cookie->refcount);

	iomfb_abort_swaps_dcp(dcp, false, &abort_req,
				aborted_swaps_dcp_poff, poff_cookie);
	ret = wait_for_completion_timeout(&poff_cookie->done,
					  msecs_to_jiffies(1000));

	if (ret == 0)
		dev_warn(dcp->dev, "setPowerState(0) timeout %u ms\n", 1000);
	else if (ret > 0)
		dev_dbg(dcp->dev,
			"setPowerState(0) finished with %d ms to spare",
			jiffies_to_msecs(ret));

	kref_put(&poff_cookie->refcount, release_wait_cookie);

	dev_info(dcp->dev, "dcp_poweroff() done\n");
}

static void last_client_closed_sleep(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct DCP_FW_NAME(dcp_set_power_state_req) power_req = {
		.unklong = 0,
	};
	dcp_set_power_state(dcp, false, &power_req, complete_set_powerstate, cookie);
}

static void aborted_swaps_dcp_sleep(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct iomfb_last_client_close_req req = { 0 };
	iomfb_last_client_close(dcp, false, &req, last_client_closed_sleep, cookie);
}

void DCP_FW_NAME(iomfb_sleep)(struct apple_dcp *dcp)
{
	int ret;
	struct iomfb_abort_swaps_dcp_req req = {
		.client = {
			.flag2 = 1,
		},
	};

	struct dcp_wait_cookie *cookie;

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;
	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	iomfb_abort_swaps_dcp(dcp, false, &req, aborted_swaps_dcp_sleep,
				cookie);
	ret = wait_for_completion_timeout(&cookie->done,
					  msecs_to_jiffies(1000));

	if (ret == 0)
		dev_warn(dcp->dev, "setDCPPower(0) timeout %u ms\n", 1000);

	kref_put(&cookie->refcount, release_wait_cookie);
	dev_info(dcp->dev, "dcp_sleep() done\n");
}

static void dcpep_cb_hotplug(struct apple_dcp *dcp, u64 *connected)
{
	struct apple_connector *connector = dcp->connector;

	/* DCP issues hotplug_gated callbacks after SetPowerState() calls on
	 * devices with display (macbooks, imacs). This must not result in
	 * connector state changes on DRM side. Some applications won't enable
	 * a CRTC with a connector in disconnected state. Weston after DPMS off
	 * is one example. dcp_is_main_display() returns true on devices with
	 * integrated display. Ignore the hotplug_gated() callbacks there.
	 */
	if (dcp->main_display)
		return;

	if (dcp->during_modeset) {
		dev_info(dcp->dev,
			 "cb_hotplug() ignored during modeset connected:%llu\n",
			 *connected);
		return;
	}

	dev_info(dcp->dev, "cb_hotplug() connected:%llu, valid_mode:%d\n",
		 *connected, dcp->valid_mode);

	/* Hotplug invalidates mode. DRM doesn't always handle this. */
	if (!(*connected)) {
		dcp->valid_mode = false;
		/* after unplug swap will not complete until the next
		 * set_digital_out_mode */
		schedule_work(&dcp->vblank_wq);
	}

	if (connector && connector->connected != !!(*connected)) {
		connector->connected = !!(*connected);
		dcp->valid_mode = false;
		schedule_work(&connector->hotplug_wq);
	}
}

static void
dcpep_cb_swap_complete_intent_gated(struct apple_dcp *dcp,
				    struct dcp_swap_complete_intent_gated *info)
{
	trace_iomfb_swap_complete_intent_gated(dcp, info->swap_id,
		info->width, info->height);
}

static void
dcpep_cb_abort_swap_ap_gated(struct apple_dcp *dcp, u32 *swap_id)
{
	trace_iomfb_abort_swap_ap_gated(dcp, *swap_id);
}

static struct dcpep_get_tiling_state_resp
dcpep_cb_get_tiling_state(struct apple_dcp *dcp,
			  struct dcpep_get_tiling_state_req *req)
{
	return (struct dcpep_get_tiling_state_resp){
		.value = 0,
		.ret = 1,
	};
}

static u8 dcpep_cb_create_backlight_service(struct apple_dcp *dcp)
{
	return dcp_has_panel(dcp);
}

TRAMPOLINE_VOID(trampoline_nop, dcpep_cb_nop);
TRAMPOLINE_OUT(trampoline_true, dcpep_cb_true, u8);
TRAMPOLINE_OUT(trampoline_false, dcpep_cb_false, u8);
TRAMPOLINE_OUT(trampoline_zero, dcpep_cb_zero, u32);
TRAMPOLINE_OUT(trampoline_get_ideal_screen_space, dcpep_cb_get_ideal_screen_space, u32);
TRAMPOLINE_IN(trampoline_swap_complete, dcpep_cb_swap_complete,
	      struct DCP_FW_NAME(dc_swap_complete_resp));
TRAMPOLINE_INOUT(trampoline_get_uint_prop, dcpep_cb_get_uint_prop,
		 struct dcp_get_uint_prop_req, struct dcp_get_uint_prop_resp);
TRAMPOLINE_IN(trampoline_set_fx_prop, iomfbep_cb_set_fx_prop,
	      struct iomfb_set_fx_prop_req)
TRAMPOLINE_INOUT(trampoline_map_piodma, dcpep_cb_map_piodma,
		 struct dcp_map_buf_req, struct DCP_FW_NAME(dcp_map_buf_resp));
TRAMPOLINE_IN(trampoline_unmap_piodma, dcpep_cb_unmap_piodma,
	      struct DCP_FW_NAME(dcp_unmap_buf_resp));
TRAMPOLINE_INOUT(trampoline_sr_set_property_int, iomfbep_cb_sr_set_property_int,
		 struct iomfb_sr_set_property_int_req, u8);
TRAMPOLINE_INOUT(trampoline_allocate_buffer, dcpep_cb_allocate_buffer,
		 struct dcp_allocate_buffer_req,
		 struct DCP_FW_NAME(dcp_allocate_buffer_resp));
TRAMPOLINE_INOUT(trampoline_map_physical, dcpep_cb_map_physical,
		 struct dcp_map_physical_req, struct dcp_map_physical_resp);
TRAMPOLINE_INOUT(trampoline_release_mem_desc, dcpep_cb_release_mem_desc, u32,
		 u8);
TRAMPOLINE_INOUT(trampoline_map_reg, dcpep_cb_map_reg,
		 struct DCP_FW_NAME(dcp_map_reg_req),
		 struct DCP_FW_NAME(dcp_map_reg_resp));
TRAMPOLINE_INOUT(trampoline_read_edt_data, dcpep_cb_read_edt_data,
		 struct dcp_read_edt_data_req, struct dcp_read_edt_data_resp);
TRAMPOLINE_INOUT(trampoline_prop_start, dcpep_cb_prop_start, u32, u8);
TRAMPOLINE_INOUT(trampoline_prop_chunk, dcpep_cb_prop_chunk,
		 struct dcp_set_dcpav_prop_chunk_req, u8);
TRAMPOLINE_INOUT(trampoline_prop_end, dcpep_cb_prop_end,
		 struct dcp_set_dcpav_prop_end_req, u8);
TRAMPOLINE_INOUT(trampoline_allocate_bandwidth, dcpep_cb_allocate_bandwidth,
	       struct dcp_allocate_bandwidth_req, struct dcp_allocate_bandwidth_resp);
TRAMPOLINE_OUT(trampoline_rt_bandwidth, dcpep_cb_rt_bandwidth,
	       struct DCP_FW_NAME(dcp_rt_bandwidth));
TRAMPOLINE_INOUT(trampoline_set_frame_sync_props, dcpep_cb_set_frame_sync_props,
	       struct dcp_set_frame_sync_props_req,
	       struct dcp_set_frame_sync_props_resp);
TRAMPOLINE_OUT(trampoline_get_frequency, dcpep_cb_get_frequency, u64);
TRAMPOLINE_OUT(trampoline_get_time, dcpep_cb_get_time, u64);
TRAMPOLINE_IN(trampoline_hotplug, dcpep_cb_hotplug, u64);
TRAMPOLINE_IN(trampoline_swap_complete_intent_gated,
	      dcpep_cb_swap_complete_intent_gated,
	      struct dcp_swap_complete_intent_gated);
TRAMPOLINE_IN(trampoline_abort_swap_ap_gated, dcpep_cb_abort_swap_ap_gated, u32);
TRAMPOLINE_IN(trampoline_enable_backlight_message_ap_gated,
	      iomfbep_cb_enable_backlight_message_ap_gated, u8);
TRAMPOLINE_IN(trampoline_pr_publish, iomfb_cb_pr_publish,
	      struct iomfb_property);
TRAMPOLINE_INOUT(trampoline_get_tiling_state, dcpep_cb_get_tiling_state,
		 struct dcpep_get_tiling_state_req, struct dcpep_get_tiling_state_resp);
TRAMPOLINE_OUT(trampoline_create_backlight_service, dcpep_cb_create_backlight_service, u8);
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
TRAMPOLINE_INOUT(trampoline_swap_info_notify, dcpep_cb_swap_info_notify,
		 struct DCP_FW_NAME(dcp_swap_info_req),
		 struct DCP_FW_NAME(dcp_swap_info));
#endif

/*
 * Callback for swap requests. If a swap failed, we'll never get a swap
 * complete event so we need to fake a vblank event early to avoid a hang.
 */

static void dcp_swapped(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_submit_resp) *resp = data;

	if (resp->ret) {
		dev_err(dcp->dev, "swap failed! status %u\n", resp->ret);
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}
	dcp->swap_start = ktime_get();

	while (!list_empty(&dcp->swapped_out_fbs)) {
		struct dcp_fb_reference *entry;
		entry = list_first_entry(&dcp->swapped_out_fbs,
					 struct dcp_fb_reference, head);
		if (entry->swap_id == dcp->last_swap_id)
			break;
		if (entry->fb)
			drm_framebuffer_put(entry->fb);
		list_del(&entry->head);
		kfree(entry);
	}
}

static void dcp_swap_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_resp) *resp = data;

	DCP_FW_UNION(dcp->swap).swap.swap_id = resp->swap_id;

	trace_iomfb_swap_submit(dcp, resp->swap_id);
	dcp_swap_submit(dcp, false, &DCP_FW_UNION(dcp->swap), dcp_swapped, NULL);
}

/* Helpers to modeset and swap, used to flush */
static void do_swap(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_req) start_req = { 0 };

	/* TODO: investigate if the checks can be avoided with more thourough
	 *       atomic commit checks before the swap.
	 */
	if (dcp->connector && dcp->connector->connected && dcp->valid_mode)
		dcp_swap_start(dcp, false, &start_req, dcp_swap_started, NULL);
	else
		dcp_drm_crtc_vblank(dcp->crtc);
}

static void complete_set_digital_out_mode(struct apple_dcp *dcp, void *data,
					  void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

/* Changes to Adaptive Sync require a trip through set_digital_out_mode */
static void dcp_on_set_adaptive_sync(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_set_digital_out_mode(dcp, false, &dcp->mode,
				 complete_set_digital_out_mode, cookie);
}

static void dcp_set_adaptive_sync(struct apple_dcp *dcp, u32 rate, void *cookie)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_ADAPTIVE_SYNC,
		.value = {
			rate,              /* minRR */
			0,                 /* mediaTargetRate */
			0,                 /* Fractional Rate (?) */
			0,                 /* unused */
		},
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
		.count = 3,
#else
		.count = 1,
#endif
	};

	dcp_set_parameter_dcp(dcp, false, &param, dcp_on_set_adaptive_sync, cookie);
}

int DCP_FW_NAME(iomfb_modeset)(struct apple_dcp *dcp,
			       struct drm_crtc_state *crtc_state)
{
	struct dcp_display_mode *mode;
	struct dcp_wait_cookie *cookie;
	struct dcp_color_mode *cmode = NULL;
	int ret;

	mode = lookup_mode(dcp, &crtc_state->mode);
	if (!mode) {
		dev_err(dcp->dev, "no match for " DRM_MODE_FMT "\n",
			DRM_MODE_ARG(&crtc_state->mode));
		return -EIO;
	}

	dev_info(dcp->dev,
		 "set_digital_out_mode(color:%d timing:%d) " DRM_MODE_FMT "\n",
		 mode->color_mode_id, mode->timing_mode_id,
		 DRM_MODE_ARG(&crtc_state->mode));
	if (mode->color_mode_id == mode->sdr_rgb.id)
		cmode = &mode->sdr_rgb;
	else if (mode->color_mode_id == mode->sdr_444.id)
		cmode = &mode->sdr_444;
	else if (mode->color_mode_id == mode->sdr.id)
		cmode = &mode->sdr;
	else if (mode->color_mode_id == mode->best.id)
		cmode = &mode->best;
	if (cmode)
		dev_info(dcp->dev,
			"set_digital_out_mode() color mode depth:%hhu format:%u "
			"colorimetry:%u eotf:%u range:%u vrr:%u\n", cmode->depth,
			cmode->format, cmode->colorimetry, cmode->eotf,
			cmode->range, mode->vrr);

	dcp->mode = (struct dcp_set_digital_out_mode_req){
		.color_mode_id = mode->color_mode_id,
		.timing_mode_id = mode->timing_mode_id
	};

	/* Use DCP swap timestamps on MacBook Pros with VRR */
	dcp->use_timestamps = mode->vrr && dcp->main_display;

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie) {
		return -ENOMEM;
	}

	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	dcp->during_modeset = true;

	if (mode->vrr) {
		dcp_set_adaptive_sync(dcp, force_vrr ? mode->min_vrr : 0, cookie);
	} else {
		dcp_set_digital_out_mode(dcp, false, &dcp->mode,
					 complete_set_digital_out_mode, cookie);
	}

	/*
	 * The DCP firmware has an internal timeout of ~8 seconds for
	 * modesets. Add an extra 500ms to safe side that the modeset
	 * call has returned.
	 */
	ret = wait_for_completion_timeout(&cookie->done,
					  msecs_to_jiffies(8500));

	kref_put(&cookie->refcount, release_wait_cookie);
	dcp->during_modeset = false;
	dev_info(dcp->dev, "set_digital_out_mode finished:%d\n", ret);

	if (ret == 0) {
		dev_info(dcp->dev, "set_digital_out_mode timed out\n");
		return -EIO;
	} else if (ret < 0) {
		dev_info(dcp->dev,
			 "waiting on set_digital_out_mode failed:%d\n", ret);
		return -EIO;

	} else if (ret > 0) {
		dev_dbg(dcp->dev,
			"set_digital_out_mode finished with %d to spare\n",
			jiffies_to_msecs(ret));
	}
	dcp->valid_mode = true;
	dcp->vrr_enabled = mode->vrr && force_vrr;

	return 0;
}

/*
 * The compositor's HDR mode, HDR_OUTPUT_METADATA with the PQ EOTF: DCP
 * takes the internal panel's RGB surfaces as BT.2020 PQ.
 */
static bool dcp_hdr_pq(struct apple_dcp *dcp)
{
	const struct drm_connector_state *state;
	const struct hdr_output_metadata *md;

	if (dcp->connector_type != DRM_MODE_CONNECTOR_eDP || !dcp->connector)
		return false;

	state = dcp->connector->base.state;
	if (!state || !state->hdr_output_metadata)
		return false;

	md = state->hdr_output_metadata->data;
	return md->metadata_type == HDMI_STATIC_METADATA_TYPE1 &&
	       md->hdmi_metadata_type1.eotf == HDMI_EOTF_SMPTE_ST2084;
}

/* The panel's compositor asks for BT.2020 primaries without PQ */
static bool dcp_bt2020_sdr(struct apple_dcp *dcp)
{
	const struct drm_connector_state *state;

	if (dcp->connector_type != DRM_MODE_CONNECTOR_eDP || !dcp->connector)
		return false;

	state = dcp->connector->base.state;
	return state && state->colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB;
}

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
/* The panel's peak in nits: the ADT's LmaxProduct, DCP's max_system_brightness */
#define DCP_EDR_PEAK 1600
/* The largest EDR factor, 16.16: the ADT's EDRPotentialHeadroom */
#define DCP_EDR_MAX (16 << 16)

/*
 * The headroom H over the SDR level in the compositor's HDR mode, 16.16 (1.0:
 * none), for brightness B (16.16 nits). DCP takes an EDR factor of 1 / H with
 * the brightness at the peak, B times H, as macOS sends them in one swap
 * (27.0.1 QuartzCore swap_display_edr_factor, swap_brightness), and puts the
 * SDR level at the brightness times the factor (rda t603xdcp_1483 0x1D08B0).
 * H is CoreBrightness 27.2's: 1 until content asks for headroom, then the
 * panel's peak over B, between 1 and the potential headroom (CBEDR
 * availableHeadroom, cappedHeadroomFromUncapped, sanityCheck; the request is
 * the potential headroom, as for macOS 27.2.1's HDR10 pattern). Content asks
 * by a MaxCLL above hdr_sdr_white, DRM's one sign of it (the fork's Hyprland
 * sends the largest light level shown). CoreBrightness's ramp, secondsPerStop
 * per stop, is not taken. SDR content stays at B whatever H is.
 */
static u32 dcp_edr_headroom(struct apple_dcp *dcp, u32 b)
{
	const struct hdr_output_metadata *md =
		dcp->connector->base.state->hdr_output_metadata->data;

	if (!hdr_sdr_white || md->hdmi_metadata_type1.max_cll <= hdr_sdr_white ||
	    b < 0x10000)
		return 0x10000;
	return clamp_t(u64, div_u64((u64)DCP_EDR_PEAK << 32, b), 0x10000,
		       DCP_EDR_MAX);
}

/* an IEEE 754 single's bits as a double's, subnormals as zero */
static u64 dcp_float_to_double(u32 f)
{
	u64 sign = (u64)(f >> 31) << 63;
	u32 e = (f >> 23) & 0xff;
	u64 m = f & GENMASK(22, 0);

	if (!e)
		return sign;
	if (e == 0xff)
		return sign | GENMASK_ULL(62, 52) | m << 29;
	return sign | (u64)(e - 127 + 1023) << 52 | m << 29;
}

/* log2(x), x > 0, in Q32: its top bit, then the fraction by squaring */
static s64 dcp_log2_q32(u64 x)
{
	int n = fls64(x) - 1, i;
	u64 m = n > 31 ? x >> (n - 31) : x << (31 - n);
	s64 r = (s64)n << 32;

	for (i = 1; i <= 32; i++) {
		m = (m * m) >> 31;
		if (m >> 32) {
			m >>= 1;
			r += 1LL << (32 - i);
		}
	}
	return r;
}

/* 2^y for y in Q32 within [-32, 32), in Q32: 2^frac as e^(frac ln 2) in Q62 */
static u64 dcp_exp2_q32(s64 y)
{
	const u64 ln2 = 0x2c5c85fdf473de6bULL;
	int k = (int)(y >> 32), i;
	u64 t = mul_u64_u64_shr((u64)(u32)y << 30, ln2, 62);
	u64 term = 1ULL << 62, sum = term;

	for (i = 1; i < 16 && term; i++) {
		term = div_u64(mul_u64_u64_shr(term, t, 62), i);
		sum += term;
	}
	sum >>= 30;
	return k >= 0 ? sum << k : sum >> -k;
}

/* a positive Q32 value as a float's bits, rounded to nearest */
static u32 dcp_q32_to_float(u64 s)
{
	int n = fls64(s) - 1, e = n - 32 + 127;
	u64 m = s << (63 - n);
	u64 r = (m >> 40) + ((m >> 39) & 1);

	if (r >> 24) {
		r >>= 1;
		e++;
	}
	return (u32)e << 23 | ((u32)r & GENMASK(22, 0));
}

/*
 * CoreBrightness 27.3's gamma contrast preservation strength
 * (-[CBGammaContrastPreservationPolicy strengthForNits:andLux:], rda
 * CoreBrightness_273 0x1BEAA8D2C) with its built-in parameters
 * (-[CBGammaContrastPreservationParams initWithProvider:], 0x1BEA6D424: Kb
 * 1.1504, ASb 1.25, Kl 0.98, reference white 203 nits, nits within [0.1,
 * 10000], ambient within [0.5, 150000] lux, gamma within [0.25, 1.75],
 * factors 1 and 0.6) and no light, as macOS 27.2.1's log had it (lux 0):
 * v = (B / 203)^(log2 Kb log2 ASb) (0.5 / pi / 5)^(log2 Kl), the strength
 * 1 - f (1 - v), f 1 for v up to 1, else 0.6. B, the SDR brightness in 16.16
 * nits; the strength as a float's bits, as macOS's powf gives within an ulp
 * (13.664 nits: 0.927633; macOS's 0.927632 at 13.66 printed).
 */
static u32 dcp_gcp_strength(u32 b)
{
	const u64 one = 1ULL << 32;
	s64 x, y;
	u64 v, s;

	b = clamp_t(u32, b, 6554, 10000U << 16);
	/* log2(B / 203): log2(203) is 0x7AA537465 in Q32 */
	x = dcp_log2_q32(b) - (16LL << 32) - 0x7aa537465LL;
	/* log2 Kb log2 ASb 0.065073 and log2 Kl log2(0.5 / pi / 5) 0.144957 */
	y = (s64)mul_s64_u64_shr(x, 0x10a8a21f, 32) + 0x251be6ef;
	v = dcp_exp2_q32(y);
	if (v <= one)
		s = v;
	else
		s = one + mul_u64_u64_shr(v - one, 0x99999a00, 32);
	return dcp_q32_to_float(clamp_t(u64, s, one / 4, one * 7 / 4));
}

/* The backlight table's brightness, a double's bits, and as 16.16 nits */
static u64 dcp_brightness_bits(struct apple_dcp *dcp)
{
	return (0x40ULL << 56) | ((u64)dcp->brightness.dac << 24);
}

static u32 dcp_double_to_q16(u64 bits)
{
	int e = (int)((bits >> 52) & 0x7ff) - 1023;
	u64 m = (bits & GENMASK_ULL(51, 0)) | BIT_ULL(52);

	if (e < -16 || e > 15)
		return 0;
	return m >> (52 - 16 - e);
}

/* A positive 16.16 value as a double's bits */
static u64 dcp_q16_to_double(u32 v)
{
	int msb;

	if (!v)
		return 0;
	msb = fls(v) - 1;
	return ((u64)(msb - 16 + 1023) << 52) |
	       (((u64)v << (52 - msb)) & GENMASK_ULL(51, 0));
}
#endif

/*
 * DCP timestamps are expressed in system timer ticks. Approximate
 * this by converting from ktime nanoseconds to 24 MHz ticks.
 */
static u64 ns_to_mach(u64 ns)
{
	return ns * 3 / 125;
}

void DCP_FW_NAME(iomfb_flush)(struct apple_dcp *dcp, struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct drm_plane *plane;
	struct drm_plane_state *new_state, *old_state;
	struct drm_crtc_state *crtc_state;
	struct DCP_FW_NAME(dcp_swap_submit_req) *req = &DCP_FW_UNION(dcp->swap);
	int plane_idx, l;
	int has_surface = 0;
	bool hdr = dcp_hdr_pq(dcp);
	bool bt2020 = !hdr && dcp_bt2020_sdr(dcp);
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	/* B, the SDR brightness (16.16 nits), and H in HDR mode (0 in SDR) */
	u32 b = 0, h = 0;
#endif

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	if (hdr && dcp_has_panel(dcp) && dcp->brightness.dac) {
		b = dcp_double_to_q16(dcp_brightness_bits(dcp));
		h = dcp_edr_headroom(dcp, b);
	}
#endif

	/* Reset all surfaces to defaults */
	memset(req, 0, sizeof(*req));
	for (l = 0; l < SWAP_SURFACES; l++)
		req->surf_null[l] = true;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	for (int l = 0; l < (5 + (DCP_FW_VER >= DCP_FW_VERSION(14, 0, 0))); l++)
		req->surf2_null[l] = true;
	req->unkU32Ptr_null = true;
	req->unkU32out_null = true;
#endif

	/*
	 * Clear all surfaces on startup. The boot framebuffer in surface 0
	 * sticks around.
	 */
	if (!dcp->surfaces_cleared) {
		req->swap.swap_enabled = IOMFB_SET_BACKGROUND | 0x7;
		req->swap.bg_color = 0xFF000000;
		dcp->surfaces_cleared = true;
	}

	for_each_oldnew_plane_in_state(commit, plane, old_state, new_state, plane_idx) {
		struct apple_plane_state *apple_state = to_apple_plane_state(new_state);
		struct apple_plane *apl_plane = to_apple_plane(plane);

		/* skip planes not for this crtc */
		if (old_state->crtc != crtc && new_state->crtc != crtc)
			continue;

		l = apl_plane->iomfb_surf;
		req->swap.swap_enabled |= BIT(l);

		if (old_state->fb && new_state->fb != old_state->fb) {
			/*
			 * Race condition between a framebuffer unbind getting
			 * swapped out and GEM unreferencing a framebuffer. If
			 * we lose the race, the display gets IOVA faults and
			 * the DCP crashes. We need to extend the lifetime of
			 * the drm_framebuffer (and hence the GEM object) until
			 * after we get a swap complete for the swap unbinding
			 * it.
			 */
			struct dcp_fb_reference *entry =
				kzalloc(sizeof(*entry), GFP_KERNEL);
			if (entry) {
				entry->fb = old_state->fb;
				entry->swap_id = dcp->last_swap_id;
				list_add_tail(&entry->head,
					      &dcp->swapped_out_fbs);
			}
			drm_framebuffer_get(old_state->fb);
		}

		if (!new_state->fb || !new_state->visible) {
			continue;
		}
		req->surf_null[l] = false;
		has_surface = 1;

		req->swap.src_rect[l] = apple_state->src_rect;
		req->swap.dst_rect[l] = apple_state->dst_rect;

		req->swap.surf_ids[apl_plane->iomfb_surf] = plane->base.id;

		if (dcp->notch_height > 0)
			req->swap.dst_rect[l].y += dcp->notch_height;

		req->surf_iova[l] = apple_state->iova;
		req->surf[l].base = apple_state->surf;

		/* Use sRGB colorspace only for internal panels, with
		 * panel_srgb: DCP converts the surface to the panel's gamut.
		 * External displays are expected to have EDID and user space
		 * can use the contained colorimetry information to provide
		 * native colors.
		 */
		if (hdr && !new_state->fb->format->is_yuv) {
			req->surf[l].base.colorspace = DCP_COLORSPACE_BT2020;
			req->surf[l].base.xfer_func = DCP_XFER_FUNC_PQ;
		} else if (bt2020 && !new_state->fb->format->is_yuv) {
			/* DCP converts BT.2020 to the panel's gamut, as for PQ */
			req->surf[l].base.colorspace = DCP_COLORSPACE_BT2020;
			req->surf[l].base.xfer_func = DCP_XFER_FUNC_SRGB;
		} else if (dcp->connector_type == DRM_MODE_CONNECTOR_eDP && panel_srgb &&
		    !new_state->fb->format->is_yuv &&
		    req->surf[l].base.colorspace == DCP_COLORSPACE_P3)
			req->surf[l].base.colorspace = DCP_COLORSPACE_SRGB;

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
		/*
		 * A PQ layer's EDR pair r = num / den, hdr_sdr_white / 100.
		 * The DCP takes PQ in units of 100 nits (x100 after the EOTF
		 * for transfer 0x10, rda t603xdcp_273 sub_1F886C) and scales
		 * the layer by the swap's F = 1 / H over r in its matrix
		 * (sub_1CCD74, sub_1F3DD8): PQ P nits shows at P B / (100 r),
		 * up to B H. So the compositor's SDR white lands at the
		 * brightness B and its highlights up to H times it. Other
		 * layers keep 0 / 0, r 1, so SDR white is at B. QuartzCore
		 * writes r as an IOSurface attachment, the factor in Q20 over
		 * 2^20 (CA::Render::iosurface_set_edr_factor).
		 */
		if (h && hdr_sdr_white &&
		    req->surf[l].base.xfer_func == DCP_XFER_FUNC_PQ) {
			req->surf[l].base.unk_num =
				div_u64((u64)hdr_sdr_white << 16, 100);
			req->surf[l].base.unk_denom = 0x10000;
		}
#endif
	}

	if (!has_surface && !crtc_state->color_mgmt_changed) {
		if (crtc_state->enable && crtc_state->active &&
		    !crtc_state->planes_changed) {
			schedule_work(&dcp->vblank_wq);
			return;
		}

		/* Set black background */
		req->swap.swap_enabled |= IOMFB_SET_BACKGROUND;
		req->swap.bg_color = 0xFF000000;
		req->clear = 1;
	}

	if (has_surface && (dcp->use_timestamps || crtc_state->vrr_enabled || force_vrr)) {
		/*
		 * TODO: ascertain with certainty what these timestamps
		 * are. They are something to do with presentation timing,
		 * but that is all we know for sure. These values seem to
		 * work well with VRR.
		 */
		req->swap.unk_pres_ts1 = ns_to_mach(ktime_get_ns());
		req->swap.unk_pres_ts2 = ns_to_mach(ktime_to_ns(dcp->swap_start));
		req->swap.unk_pres_ts3 = req->swap.unk_pres_ts1;
	}

	/* These fields should be set together */
	req->swap.swap_completed = req->swap.swap_enabled;

#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
	/*
	 * The EDR factor 1 / H when H changes, with the brightness in the same
	 * swap; on leaving HDR 1.0, as DCP takes a factor of 0 as no light
	 * (#355: the backlight at its minimum).
	 */
	if (dcp_has_panel(dcp) && h != dcp->brightness.edr) {
		req->swap.edr_update = 1;
		req->swap.edr_factor =
			dcp_q16_to_double(h ? div_u64(1ULL << 32, h) : 0x10000);
		dcp->brightness.edr = h;
		dcp->brightness.update = true;
	}
	/*
	 * The headroom in use, H with HDR content and 1.0 without, as 27.2's
	 * QuartzCore sends it (swap_display_headroom_used); the DCP turns its
	 * PCC2D's 0x14C708 on when it is not 1.0 (rda t603xdcp_273 sub_29A7B8).
	 */
	if (dcp_has_panel(dcp)) {
		u32 used = h ? h : 0x10000;

		if (used != dcp->brightness.edr_used) {
			req->swap.edr_headroom_update = 1;
			req->swap.edr_headroom = dcp_q16_to_double(used);
			dcp->brightness.edr_used = used;
		}
	}
	/*
	 * The gamma contrast preservation (GCP) strength by CoreBrightness's
	 * formula at the SDR brightness, and the contrast enhancer's -1, on
	 * change, as QuartzCore 27.2's swap_brightness sends them
	 * (iomfb_swap_set_contrast_preservation_f,
	 * IOMobileFrameBufferSwapSetContrastEnhancerStrength): 0.927632 and -1
	 * in macOS 27.2.1's log at 13.66 nits and no light.
	 */
	if (dcp_has_panel(dcp) && dcp->brightness.dac) {
		u32 gcp = dcp_gcp_strength(dcp_double_to_q16(
			dcp_brightness_bits(dcp)));

		if (gcp != dcp->brightness.gcp) {
			req->swap.gcp_update = 1;
			req->swap.gcp_strength = dcp_float_to_double(gcp);
			dcp->brightness.gcp = gcp;
		}
	}
	if (dcp_has_panel(dcp) && !dcp->brightness.ce) {
		req->swap.ce_update = 1;
		req->swap.ce_strength = cpu_to_le32(0xbf800000);
		dcp->brightness.ce = true;
	}
#endif

	/* update brightness if changed */
	if (dcp_has_panel(dcp) && dcp->brightness.update) {
#if DCP_FW_VER >= DCP_FW_VERSION(27, 2, 0)
		/* with headroom, the peak: the SDR brightness times H */
		req->swap.bl_update = 1;
		req->swap.brightness = h > 0x10000 ?
			dcp_q16_to_double((u32)(((u64)b * h) >> 16)) :
			dcp_brightness_bits(dcp);
#else
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
		req->swap.bl_update = 1;
#else
		req->swap.bl_unk = 1;
#endif
		req->swap.bl_value = dcp->brightness.dac;
		req->swap.bl_power = 0x40;
#endif
		dcp->brightness.update = false;
	}

	if (crtc_state->color_mgmt_changed) {
		struct iomfb_set_matrix_req mat = {
			.location = 9,
		};

		if (crtc_state->ctm) {
			struct drm_color_ctm *ctm = (struct drm_color_ctm *)crtc_state->ctm->data;
			int i;

			/*
			 * DRM's matrix is S31.32 in sign-magnitude, DCP's is
			 * S31.32 in two's complement (its matrix code negates
			 * with a plain minus): a copy turns a negative zero,
			 * which a compositor writes for a tiny negative
			 * coefficient, into -2^31 and any other negative into
			 * garbage.
			 */
			for (i = 0; i < ARRAY_SIZE(mat.matrix); i++) {
				u64 v = ctm->matrix[i];
				u64 mag = v & ~BIT_ULL(63);

				mat.matrix[i] = (v & BIT_ULL(63)) ? -mag : mag;
			}
		} else {
			mat.matrix[0] = mat.matrix[4] = mat.matrix[8] = 1LLU << 32;
		}

		iomfb_set_matrix(dcp, false, &mat, do_swap, NULL);
	} else
		do_swap(dcp, NULL, NULL);
}

static void res_is_main_display(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct apple_connector *connector;
	int result = *(int *)out;
	dev_info(dcp->dev, "DCP is_main_display: %d\n", result);

	dcp->main_display = result != 0;

	connector = dcp->connector;
	if (connector) {
		connector->connected = dcp->nr_modes > 0;
		schedule_work(&connector->hotplug_wq);
	}

	dcp->active = true;
	complete(&dcp->start_done);
}

static void init_3(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_is_main_display(dcp, false, res_is_main_display, NULL);
}

static void init_2(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_first_client_open(dcp, false, init_3, NULL);
}

static void init_1(struct apple_dcp *dcp, void *out, void *cookie)
{
	u32 val = 0;
	dcp_enable_disable_video_power_savings(dcp, false, &val, init_2, NULL);
}

static void dcp_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_get_color_remap_mode_req color_remap =
		(struct iomfb_get_color_remap_mode_req){
			.mode = 6,
		};

	dev_info(dcp->dev, "DCP booted\n");

	iomfb_get_color_remap_mode(dcp, false, &color_remap, init_1, cookie);
}

void DCP_FW_NAME(iomfb_shutdown)(struct apple_dcp *dcp)
{
	struct DCP_FW_NAME(dcp_set_power_state_req) req = {
		/* defaults are ok */
	};

	dcp_set_power_state(dcp, false, &req, NULL, NULL);
}
