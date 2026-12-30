// SPDX-License-Identifier: GPL-2.0-only
/*
 * What the display driver says of the internal panel's frames
 * (drivers/gpu/drm/apple/spare.c), kept where the GPU driver
 * (drivers/gpu/drm/asahi) reads it: either may be a module or missing.
 */
#include <linux/export.h>
#include <linux/ktime.h>
#include <linux/seqlock.h>
#include <linux/soc/apple/frame-spare.h>

static ktime_t spare_until;
static ktime_t late_until;
static DEFINE_SEQLOCK(shown_lock);
static u32 shown_panel;
static u32 shown_others;
static u64 shown_at;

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

/*
 * A new picture, not a cursor's step, swapped now: one that a GPU may have
 * drawn on the internal panel, or another display's or a decoder's
 */
void apple_frame_shown(bool panel)
{
	u64 now = ktime_get_ns();

	write_seqlock(&shown_lock);
	if (panel) {
		shown_panel++;
		shown_at = now;
	} else {
		shown_others++;
	}
	write_sequnlock(&shown_lock);
}
EXPORT_SYMBOL_GPL(apple_frame_shown);

/* The panel's (it wraps), when the last one was, and the others */
u32 apple_frames_panel(u64 *at, u32 *others)
{
	unsigned int seq;
	u32 count;

	do {
		seq = read_seqbegin(&shown_lock);
		count = shown_panel;
		*others = shown_others;
		*at = shown_at;
	} while (read_seqretry(&shown_lock, seq));
	return count;
}
EXPORT_SYMBOL_GPL(apple_frames_panel);

/* How many there have been in all; it wraps */
u32 apple_frames_shown(void)
{
	u32 count, others;
	u64 at;

	count = apple_frames_panel(&at, &others);
	return count + others;
}
EXPORT_SYMBOL_GPL(apple_frames_shown);
