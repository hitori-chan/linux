// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (C) The Asahi Linux Contributors */

#include <drm/drm_atomic.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_modeset_lock.h>

#include <linux/backlight.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include "linux/jiffies.h"

#include "dcp.h"
#include "dcp-internal.h"

static int dcp_get_brightness(struct backlight_device *bd)
{
	struct apple_dcp *dcp = bl_get_data(bd);

	return dcp->brightness.nits;
}

/*
 * A dac is bits 24 to 55 of a double whose top byte is 0x40 (the swap's
 * brightness, dcp_brightness_bits()): a 4-bit exponent e over a 28-bit
 * mantissa m, 2^(1 + e) * (1 + m / 2^28) nits. Dac 0 is 2 nits, the panel's
 * floor.
 */
#define DAC_MANT_BITS	28
#define DAC_MANT_MASK	GENMASK(DAC_MANT_BITS - 1, 0)

/* The dac of @nits */
static u32 nits_dac(u32 nits)
{
	u32 e;

	if (nits <= 2)
		return 0;

	e = ilog2(nits);
	return ((e - 1) << DAC_MANT_BITS) |
	       (((u64)nits << (DAC_MANT_BITS - e)) & DAC_MANT_MASK);
}

/* The dac of @dac's nits times @num / @den (at most 1), at least 2 nits */
static u32 dac_scale(u32 dac, u32 num, u32 den)
{
	u32 e = dac >> DAC_MANT_BITS;
	u64 m = (dac & DAC_MANT_MASK) | BIT(DAC_MANT_BITS);

	m = div_u64(m * num, den);
	while (m < BIT(DAC_MANT_BITS)) {
		if (!e)
			return 0;
		m <<= 1;
		e--;
	}

	return (e << DAC_MANT_BITS) | (m & DAC_MANT_MASK);
}

/*
 * macOS's dim on battery and in Low Power on AC: the SDR nits times 0.7,
 * clamped to the panel's minimum (CoreBrightness 27.2,
 * -[CBDisplayModuleSKL handlePowerDecreaseWithReason:] 0x1be20a838).
 */
#define DIM_NUM		7
#define DIM_DEN		10

/* The dac for the backlight's @brightness, under the panel power savings */
static u32 dcp_brightness_dac(struct apple_dcp *dcp, int brightness)
{
	u32 dac = nits_dac(brightness);

	if (READ_ONCE(dcp->brightness.power_savings))
		dac = dac_scale(dac, DIM_NUM, DIM_DEN);

	return dac;
}

static int drm_crtc_set_brightness(struct apple_dcp *dcp)
{
	struct drm_atomic_commit *commit;
	struct drm_crtc_state *crtc_state;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc *crtc = &dcp->crtc->base;
	int ret;

	commit = drm_atomic_commit_alloc(crtc->dev);
	if (!commit)
		return -ENOMEM;

	drm_modeset_acquire_init(&ctx, DRM_MODESET_ACQUIRE_INTERRUPTIBLE);
	commit->acquire_ctx = &ctx;
retry:
	ret = drm_modeset_lock(&crtc->mutex, &ctx);
	if (ret)
		goto out;

	if (!dcp->brightness.update)
		goto out;

	crtc_state = drm_atomic_get_crtc_state(commit, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto out;
	}

	crtc_state->color_mgmt_changed |= true;

	ret = drm_atomic_commit(commit);
out:
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(commit);
		ret = drm_modeset_backoff(&ctx);
		if (!ret)
			goto retry;
	}

	drm_atomic_commit_put(commit);
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);

	return ret;
}

int dcp_backlight_update(struct apple_dcp *dcp)
{
	/*
	 * Do not actively try to change brightness if no mode is set.
	 * TODO: should this be reflected the in backlight's power property?
	 *       defer this hopefully until it becomes irrelevant due to proper
	 *       drm integrated backlight handling
	 */
	if (!dcp->valid_mode)
		return 0;

	/* Wait 1 vblank cycle in the hope an atomic swap has already updated
	 * the brightness */
	msleep((1001 + 23) / 24); // 42ms for 23.976 fps

	return drm_crtc_set_brightness(dcp);
}

static int dcp_set_brightness(struct backlight_device *bd)
{
	struct apple_dcp *dcp = bl_get_data(bd);
	int brightness = backlight_get_brightness(bd);
	int ret;

	ret = drm_modeset_lock_single_interruptible(&dcp->crtc->base.mutex);
	if (ret)
		return ret;

	dcp->brightness.dac = dcp_brightness_dac(dcp, brightness);
	dcp->brightness.update = true;

	drm_modeset_unlock(&dcp->crtc->base.mutex);

	return dcp_backlight_update(dcp);
}

static const struct backlight_ops dcp_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.get_brightness = dcp_get_brightness,
	.update_status = dcp_set_brightness,
};

int dcp_backlight_register(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct backlight_device *bl_dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_PLATFORM,
		.brightness = dcp->brightness.nits,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};
	props.max_brightness = dcp->brightness.maximum;

	bl_dev = devm_backlight_device_register(dev, "apple-panel-bl", dev, dcp,
						&dcp_backlight_ops, &props);
	if (IS_ERR(bl_dev))
		return PTR_ERR(bl_dev);

	dcp->brightness.bl_dev = bl_dev;
	dcp->brightness.dac = dcp_brightness_dac(dcp, dcp->brightness.nits);

	return 0;
}

/**
 * DOC: panel power savings
 *
 * The internal panel's connector takes amdgpu's panel power savings ABI (the
 * DOC of that name in amdgpu_dm_backlight.c), in a group named after this
 * driver, e.g.::
 *
 *   # echo 1 > /sys/class/drm/card2-eDP-1/apple/panel_power_savings
 *
 * 0 leaves the panel at the backlight's brightness. 1 to 4 dim it as macOS
 * does on battery and in Low Power on AC: its SDR luminance times 0.7, down to
 * the panel's 2 nits. macOS has that one level, so 1 to 4 dim alike. The
 * backlight's brightness stays the user's value; its actual_brightness, the
 * nits DCP reports, shows the dimmed level.
 */
static ssize_t panel_power_savings_show(struct device *device,
					struct device_attribute *attr, char *buf)
{
	struct drm_connector *connector = dev_get_drvdata(device);
	struct apple_dcp *dcp =
		platform_get_drvdata(to_apple_connector(connector)->dcp);

	return sysfs_emit(buf, "%u\n", READ_ONCE(dcp->brightness.power_savings));
}

static ssize_t panel_power_savings_store(struct device *device,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct drm_connector *connector = dev_get_drvdata(device);
	struct apple_dcp *dcp =
		platform_get_drvdata(to_apple_connector(connector)->dcp);
	struct backlight_device *bd;
	u8 val, was;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;
	if (val > 4)
		return -EINVAL;

	/* a backlight registered meanwhile computes its dac with the new level */
	mutex_lock(&dcp->bl_register_mutex);
	was = READ_ONCE(dcp->brightness.power_savings);
	WRITE_ONCE(dcp->brightness.power_savings, val);
	bd = dcp->brightness.bl_dev;
	mutex_unlock(&dcp->bl_register_mutex);

	/* the user's brightness again, through dcp_set_brightness() */
	if (bd && !val != !was) {
		ret = backlight_update_status(bd);
		if (ret)
			return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(panel_power_savings);

static struct attribute *dcp_panel_power_attrs[] = {
	&dev_attr_panel_power_savings.attr,
	NULL
};

/* named after the DRM driver, as amdgpu's is amdgpu */
const struct attribute_group dcp_panel_power_group = {
	.name = "apple",
	.attrs = dcp_panel_power_attrs,
};
