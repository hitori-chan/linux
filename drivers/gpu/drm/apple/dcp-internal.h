// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#ifndef __APPLE_DCP_INTERNAL_H__
#define __APPLE_DCP_INTERNAL_H__

#include <linux/backlight.h>
#include <linux/device.h>
#include <linux/ioport.h>
#include <linux/mutex.h>
#include <linux/mux/consumer.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/soc/apple/frame-spare.h>
#include <linux/usb/typec_mux.h>

#include "dptxep.h"
#include "iomfb.h"
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "iomfb_v14_7.h"
#include "iomfb_v27_3.h"
#include "epic/dpavservep.h"
#include "version_utils.h"

#define DCP_MAX_PLANES 4

struct apple_dcp;
struct apple_dcp_afkep;

struct dcpav_service_epic;

enum {
	SYSTEM_ENDPOINT = 0x20,
	TEST_ENDPOINT = 0x21,
	DCP_EXPERT_ENDPOINT = 0x22,
	DISP0_ENDPOINT = 0x23,
	DPAVSERV_ENDPOINT = 0x28,
	AV_ENDPOINT = 0x29,
	DPTX_ENDPOINT = 0x2a,
	HDCP_ENDPOINT = 0x2b,
	REMOTE_ALLOC_ENDPOINT = 0x2d,
	IOMFB_ENDPOINT = 0x37,
};

/* Temporary backing for a chunked transfer via setDCPAVPropStart/Chunk/End */
struct dcp_chunks {
	size_t length;
	void *data;
};

#define DCP_MAX_MAPPINGS (128) /* should be enough */
#define MAX_DISP_REGISTERS (7)

struct dcp_mem_descriptor {
	size_t size;
	void *buf;
	dma_addr_t dva;
	struct sg_table map;
	u64 reg;
	/* the display subsystem's device while mapped on its stream */
	struct device *disp;
};

/* Limit on call stack depth (arbitrary). Some nesting is required */
#define DCP_MAX_CALL_DEPTH 8

typedef void (*dcp_callback_t)(struct apple_dcp *, void *, void *);

struct dcp_channel {
	dcp_callback_t callbacks[DCP_MAX_CALL_DEPTH];
	void *cookies[DCP_MAX_CALL_DEPTH];
	void *output[DCP_MAX_CALL_DEPTH];
	u16 end[DCP_MAX_CALL_DEPTH];

	/* Current depth of the call stack. Less than DCP_MAX_CALL_DEPTH */
	u8 depth;
	/* Already warned about busy channel */
	bool warned_busy;
};

struct dcp_fb_reference {
	struct list_head head;
	struct drm_framebuffer *fb;
	u32 swap_id;
};

#define MAX_NOTCH_HEIGHT 160

struct dcp_brightness {
	struct backlight_device *bl_dev;
	u32 maximum;
	u32 dac;
	int nits;
	int scale;
	bool update;
	/* the headroom H last sent, 16.16 (its EDR factor is 1 / H); 0: SDR */
	u32 edr;
	/* the headroom in use last sent, 16.16; 0: none sent */
	u32 edr_used;
	/* the GCP strength last sent, a float's bits; 0: none */
	u32 gcp;
	/* the contrast enhancer's strength sent */
	bool ce;
	/* panel_power_savings: 0, or 1 to 4 for macOS's dim under the user's value */
	u8 power_savings;
};

struct audiosrv_data;

/** laptop/AiO integrated panel parameters from DT */
struct dcp_panel {
	/// panel width in millimeter
	int width_mm;
	/// panel height in millimeter
	int height_mm;
	/// panel has a mini-LED backlight
	bool has_mini_led;
	/// panel calibrated to Display P3 (apple,color-gamut)
	bool display_p3;
};

struct apple_dcp_hw_data {
	u32 num_dptx_ports;
	/* sleeps, its domains off, while its panel is off (runtime PM) */
	bool sleeps;
};

/* TODO: move IOMFB members to its own struct */
struct drm_gem_dma_object;
struct dcp_prc;

/* spare.c: the pictures' cadence and the time they left */
struct dcp_spare {
	/* the last picture's refresh, 0 for none */
	ktime_t at;
	/* refreshes from picture to picture, and how many kept it since when */
	u32 cadence;
	u32 frames;
	ktime_t since;
	/* APPLE_FRAME_SPARE_SOME is given */
	bool up;
	/* after a late frame: not again before, and how long that was */
	ktime_t again;
	u32 hold_ms;
	/* a brightness step since the last picture, and the pictures on the cadence since one was excused */
	bool step;
	u32 kept;
};

struct apple_dcp {
	struct device *dev;
	struct platform_device *piodma;
	struct iommu_domain *iommu_dom;
	struct apple_rtkit *rtk;
	struct apple_crtc *crtc;
	struct apple_connector *connector;

	struct apple_dcp_hw_data hw;

	/* firmware version and compatible firmware version */
	enum dcp_firmware_version fw_compat;

	/* Coprocessor control register */
	void __iomem *coproc_reg;

	/* DCP has crashed */
	bool crashed;

	DECLARE_BITMAP(iomfb_surfaces, DCP_MAX_PLANES);

	/************* IOMFB **************************************************
	 * everything below is mostly used inside IOMFB but it could make     *
	 * sense to keep some of the members in apple_dcp.                    *
	 **********************************************************************/

	/* clock rate request by dcp in */
	struct clk *clk;

	/* DCP shared memory */
	void *shmem;

	/* Display registers mappable to the DCP */
	struct resource *disp_registers[MAX_DISP_REGISTERS];
	unsigned int nr_disp_registers;

	struct resource disp_bw_scratch_res;
	struct resource disp_bw_doorbell_res;
	u32 disp_bw_scratch_index;
	u32 disp_bw_scratch_offset;
	u32 disp_bw_doorbell_index;
	u32 disp_bw_doorbell_offset;

	u32 index;

	/* Bitmap of memory descriptors used for mappings made by the DCP */
	DECLARE_BITMAP(memdesc_map, DCP_MAX_MAPPINGS);

	/* Indexed table of memory descriptors */
	struct dcp_mem_descriptor memdesc[DCP_MAX_MAPPINGS];

	struct dcp_channel ch_cmd, ch_oobcmd;
	struct dcp_channel ch_cb, ch_oobcb, ch_async, ch_oobasync;

	/* iomfb EP callback handlers */
	const iomfb_cb_handler *cb_handlers;

	/* Active chunked transfer. There can only be one at a time. */
	struct dcp_chunks chunks;

	/* Queued swap. Owned by the DCP to avoid per-swap memory allocation */
	union {
		struct dcp_swap_submit_req_v12_3 v12_3;
		struct dcp_swap_submit_req_v13_3 v13_3;
		struct dcp_swap_submit_req_v14_7_0 v14_7_0;
		struct dcp_swap_submit_req_v27_3_0 v27_3_0;
	} swap;

	/* swap id of the last completed swap */
	u32 last_swap_id;
	ktime_t swap_start;
	/*
	 * What a completion's time is ahead of its vblank's, in ns
	 * (dcp_flip_lead()), where the last swap's mode has its pictures timed to
	 * the frame grid; 0 where the DCP chooses the frame. One word, written
	 * whole at each swap's flush and read at its completion (dcp_flip_time()).
	 */
	u32 flip_lead;
	/* when the last swap's completion came: the panel's frame grid */
	ktime_t last_present;
	/* present_grid 2: a slow stream ran recently, every swap takes the hold margin */
	ktime_t present_hold_until;
	struct dcp_spare spare;
	/*
	 * VRR_ENABLED (dcp_pace()): the last completion and how long the frame
	 * before it was held; whether the last swap brought a new picture. Of the
	 * pictures: the last one's swap, its start on the panel and the last two
	 * times from start to start; for the last three the time from swap to
	 * swap and from start to swap (how many of them are known), how much
	 * either varies, the mean of the first, whether the client keeps a clock
	 * of its own, the pictures since anything last told, and how many of them
	 * are trusted before it is tried again.
	 */
	ktime_t pace_last;
	ktime_t pace_swap;
	ktime_t pace_shown;
	s64 pace_held;
	s64 pace_gap[2];
	s64 pace_own[3];
	s64 pace_flip[3];
	s64 pace_own_var;
	s64 pace_flip_var;
	s64 pace_mean;
	u16 pace_still;
	u16 pace_trust;
	u8 pace_known;
	bool pace_picture;
	bool pace_clock;

	/* Current display mode */
	bool during_modeset;
	bool valid_mode;
	bool use_timestamps;
	bool vrr_enabled;
	struct dcp_set_digital_out_mode_req mode;

	/* completion for active turning true */
	struct completion start_done;

	/* Is the DCP booted? */
	bool active;

	/* eDP display without DP-HDMI conversion */
	bool main_display;

	/* clear all surfaces on init */
	bool surfaces_cleared;

	/* enable CRC calculation */
	bool crc_enabled;

	/*
	 * Modes valid for the connected display, replaced under modes_lock at
	 * each TimingElements. Never held across a call to the firmware.
	 */
	struct mutex modes_lock;
	struct dcp_display_mode *modes;
	unsigned int nr_modes;

	/* Attributes of the connector */
	int connector_type;

	/* Attributes of the connected display */
	int width_mm, height_mm;

	unsigned notch_height;

	/* Workqueue for sending vblank events when a dcp swap is not possible */
	struct work_struct vblank_wq;

	/* List of referenced drm_framebuffers which can be unreferenced
	 * on the next successfully completed swap.
	 */
	struct list_head swapped_out_fbs;

	struct dcp_brightness brightness;

	/* the internal panel's PRC calibration, sent at power-on (adcl.c) */
	struct dcp_prc *prc;

	/* The ICC blocks, which the DCP keeps until it restarts */
	struct {
		/*
		 * a layer's block key (iomfb_template.c) by row and layer: its
		 * curves at locations 0 and 1, then its matrices; 0: none sent
		 */
		u32 sent[4][DCP_MAX_PLANES];
		u32 want[4][DCP_MAX_PLANES];
		/* the DCP refused a curve: no other block is sent */
		bool failed;
		/* the DCP refused a matrix: no other matrix is sent */
		bool mat_failed;
		/* the fixed blocks sent, by bit; one refused: no other */
		u32 fixed_sent;
		bool fixed_failed;
		struct dcp_set_block_dcp_req *req;
	} icc;

	/* Workqueue for updating the initial brightness */
	struct work_struct bl_register_wq;
	struct mutex bl_register_mutex;
	/* Workqueue for updating the brightness */
	struct work_struct bl_update_wq;

	/* integrated panel if present */
	struct dcp_panel panel;

	struct apple_dcp_afkep *systemep;
	struct completion systemep_done;

	struct apple_dcp_afkep *ibootep;
	struct apple_dcp_afkep *dcpavservep;
	struct dcpavserv dcpavserv;

	struct apple_dcp_afkep *avep;
	struct audiosrv_data *audiosrv;

	struct apple_dcp_afkep *dptxep;

	struct dptx_port dptxport[2];

	/* debugfs entries */
	struct dentry *ep_debugfs[0x20];

	/* the RTKit keep-awake reference dropped (nap_after_s, debugfs keep_awake) */
	bool awake_released;
	struct mutex awake_lock;
	struct delayed_work nap_work;

	/*
	 * Runtime PM (hw.sleeps): asleep from the RTKit's 0x201 to its wake;
	 * the panel's reference, held from the boot and while the CRTC is on;
	 * asleep at the system suspend, whose resume takes the same path; the
	 * display pipe's DART, held while awake; the ASC wrapper's idle status,
	 * read before the CPU's stop.
	 */
	bool rpm;
	bool asleep;
	/* a sleep failed: not tried again until the next boot */
	bool sleep_failed;
	/*
	 * The domain went off since the sleep: only its power cycle restarts
	 * the parked CPU, so a wake before it is tried again (dcp_pm_get).
	 */
	struct notifier_block pd_nb;
	bool domain_off;
	bool pm_crtc_held;
	bool sys_asleep;
	/* the last CRTC change turned the display pipe off; false from the boot */
	bool pipe_off;
	struct device *pipe_dart;
	void __iomem *asc_idle;

	/* these fields are output port specific */
	struct phy *phy;
	struct mux_control *xbar;
	struct typec_mux *typec_mux;

	struct gpio_desc *hdmi_hpd;
	struct gpio_desc *hdmi_pwren;
	struct gpio_desc *dp2hdmi_pwren;

	struct mutex hpd_mutex;

	u32 dptx_phy;
	u32 dptx_die;
	int hdmi_hpd_irq;
};

void dcp_drm_crtc_page_flip(struct apple_dcp *dcp, ktime_t now);
u32 dcp_flip_lead(struct drm_crtc *crtc, u32 margin_us);

int dcp_backlight_register(struct apple_dcp *dcp);
int dcp_backlight_update(struct apple_dcp *dcp);
extern const struct attribute_group dcp_panel_power_group;
bool dcp_has_panel(struct apple_dcp *dcp);
int dcp_keep_awake(struct apple_dcp *dcp, bool hold);

extern bool panel_srgb;
extern bool yuv_bt1886;
extern unsigned int present_grid;
extern int present_lead_us;
extern unsigned int present_margin_us;

void dcp_spare_other(void);
void dcp_spare_none(struct apple_dcp *dcp);
void dcp_spare_step(struct apple_dcp *dcp);
void dcp_spare_frame(struct apple_dcp *dcp, ktime_t now, ktime_t at, s64 period);
extern unsigned int present_hold_margin_us;
extern unsigned int hdr_sdr_white;
/* The panel's peak in nits: the ADT's LmaxProduct, DCP's max_system_brightness */
#define DCP_EDR_PEAK 1600

struct dcp_set_block_dcp_req;
bool dcp_prc_pending(struct apple_dcp *dcp);
struct dcp_set_block_dcp_req *dcp_prc_next(struct apple_dcp *dcp);
void dcp_prc_abort(struct apple_dcp *dcp, u32 status);
void dcp_prc_free(struct apple_dcp *dcp);

#define DCP_AUDIO_MAX_CHANS 15

#endif /* __APPLE_DCP_INTERNAL_H__ */
