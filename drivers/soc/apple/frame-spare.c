// SPDX-License-Identifier: GPL-2.0-only
/*
 * What the display driver says of the internal panel's frames
 * (drivers/gpu/drm/apple/spare.c), kept where the GPU driver
 * (drivers/gpu/drm/asahi) reads it: either may be a module or missing.
 */
#include <linux/atomic.h>
#include <linux/export.h>
#include <linux/ktime.h>
#include <linux/soc/apple/frame-spare.h>

static ktime_t spare_until;
static ktime_t late_until;
static atomic_t shown;

/*
 * SOME and LATE hold for ms, LATE before SOME. NONE ends SOME alone, and LATE
 * for 0 ms both. One caller at a time: the panel's commits.
 */
void apple_frame_spare_tell(enum apple_frame_spare word, u32 ms)
{
	ktime_t until = ktime_add_ms(ktime_get(), ms);

	if (word == APPLE_FRAME_SPARE_LATE)
		WRITE_ONCE(late_until, until);
	WRITE_ONCE(spare_until, word == APPLE_FRAME_SPARE_SOME ? until : 0);
}
EXPORT_SYMBOL_GPL(apple_frame_spare_tell);

enum apple_frame_spare apple_frame_spare(void)
{
	ktime_t now = ktime_get();

	if (ktime_before(now, READ_ONCE(late_until)))
		return APPLE_FRAME_SPARE_LATE;
	if (ktime_before(now, READ_ONCE(spare_until)))
		return APPLE_FRAME_SPARE_SOME;
	return APPLE_FRAME_SPARE_NONE;
}
EXPORT_SYMBOL_GPL(apple_frame_spare);

/* A new picture on any display, not a cursor's step */
void apple_frame_shown(void)
{
	atomic_inc(&shown);
}
EXPORT_SYMBOL_GPL(apple_frame_shown);

/* How many there have been; it wraps */
u32 apple_frames_shown(void)
{
	return atomic_read(&shown);
}
EXPORT_SYMBOL_GPL(apple_frames_shown);
