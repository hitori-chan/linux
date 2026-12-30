// SPDX-License-Identifier: GPL-2.0-only
/*
 * Whether the internal panel's frames come with time to spare, for the GPU's
 * clock (drivers/gpu/drm/asahi).
 *
 * A compositor swaps once the frame's fence has signalled, so a frame that was
 * ready before the last flip comes right after that flip, and one that starts
 * at the flip comes late in the refresh. The first can take a slower GPU and
 * keeps its refresh. The second cannot: each miss makes it wait a refresh, the
 * GPU's idle time grows, and a clock that follows it goes down for good.
 *
 * Only a flip that brings a new picture counts (not a cursor's). A frame's
 * refresh is the first grid point that present_margin_us leaves it, or with
 * VRR_ENABLED the start that dcp_pace() gives it (dcp_present_delay()), and its
 * cadence the refreshes from picture to picture.
 */
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/soc/apple/frame-spare.h>

#include "dcp-internal.h"

/* Before the first SOME: this long on the cadence, this many frames */
#define SPARE_AFTER_MS	2000
#define SPARE_FRAMES	100
/* The least time to spare then, as a part of the frame's interval */
#define SPARE_PART	5
/* The slowest cadence, in refreshes: a slow stream leaves the GPU idle anyway */
#define SPARE_CADENCE	2
/* A word holds this long after its frame: no flips, no word */
#define SPARE_WORD_MS	250
/* A gap this long is a pause, not a late frame */
#define SPARE_PAUSE_MS	250
/* After a late frame: LATE for this long, SOME again after 4 s, 8 s, ... 64 s */
#define SPARE_LATE_MS	4000
#define SPARE_HOLD_MS	4000
#define SPARE_HOLD_MAX_MS 64000
/* This long after a hold: the next late frame costs the first hold only */
#define SPARE_GOOD_MS	60000

/* The last picture of another display: whose frames the GPU's are is not known */
static ktime_t other_at;

static void spare_restart(struct dcp_spare *s, ktime_t now, u32 cadence)
{
	s->cadence = cadence;
	s->frames = 0;
	s->since = now;
}

/* A new picture on another display */
void dcp_spare_other(void)
{
	WRITE_ONCE(other_at, ktime_get());
}

/* force_vrr, or another display's VRR: the frames have no grid to miss */
void dcp_spare_none(struct apple_dcp *dcp)
{
	dcp->spare.up = false;
	dcp->spare.at = 0;
	apple_frame_spare_tell(APPLE_FRAME_SPARE_LATE, 0);
}

/*
 * A brightness step on the internal panel, a swap of its own: it takes the
 * refresh of the picture behind it, which is then late by no fault of the
 * GPU's. (A cursor's swap is no excuse: a compositor sends one where the
 * picture did not come.)
 */
void dcp_spare_step(struct apple_dcp *dcp)
{
	dcp->spare.step = true;
}

/* A new picture on the internal panel, swapped at now for the refresh at at */
void dcp_spare_frame(struct apple_dcp *dcp, ktime_t now, ktime_t at, s64 period)
{
	struct dcp_spare *s = &dcp->spare;
	s64 gap = ktime_to_ns(ktime_sub(at, s->at));
	bool pause = !s->at || gap < 0 || gap > SPARE_PAUSE_MS * NSEC_PER_MSEC;
	u32 n = pause ? 0 : div64_s64(gap + period / 2, period);
	s64 left = ktime_to_ns(ktime_sub(at, now)) - (s64)present_margin_us * NSEC_PER_USEC;

	/* A second picture for the same refresh takes the first one's place */
	if (!pause && !n)
		return;
	s->at = at;
	/* Once in SPARE_FRAMES pictures, so a fall under a dimming panel is seen */
	if (s->step && n == s->cadence + 1 && s->kept >= SPARE_FRAMES) {
		n = s->cadence;
		s->kept = 0;
	}
	s->step = false;
	s->kept = n == s->cadence ? s->kept + 1 : 0;

	if (pause) {
		s->up = false;
		spare_restart(s, now, 0);
		apple_frame_spare_tell(APPLE_FRAME_SPARE_NONE, 0);
		return;
	}
	if (n != s->cadence) {
		if (s->up && n > s->cadence) {
			if (s->hold_ms && ktime_ms_delta(now, s->again) < SPARE_GOOD_MS)
				s->hold_ms = min_t(u32, 2 * s->hold_ms, SPARE_HOLD_MAX_MS);
			else
				s->hold_ms = SPARE_HOLD_MS;
			s->again = ktime_add_ms(now, s->hold_ms);
			apple_frame_spare_tell(APPLE_FRAME_SPARE_LATE, SPARE_LATE_MS);
		} else {
			apple_frame_spare_tell(APPLE_FRAME_SPARE_NONE, 0);
		}
		s->up = false;
		spare_restart(s, now, n);
		return;
	}
	if (ktime_ms_delta(now, READ_ONCE(other_at)) < SPARE_AFTER_MS) {
		s->up = false;
		spare_restart(s, now, n);
		apple_frame_spare_tell(APPLE_FRAME_SPARE_NONE, 0);
		return;
	}
	if (s->up) {
		apple_frame_spare_tell(APPLE_FRAME_SPARE_SOME, SPARE_WORD_MS);
		return;
	}
	if (n > SPARE_CADENCE || left < div_s64(n * period, SPARE_PART)) {
		spare_restart(s, now, n);
		return;
	}
	if (++s->frames < SPARE_FRAMES || ktime_ms_delta(now, s->since) < SPARE_AFTER_MS ||
	    ktime_before(now, s->again))
		return;
	s->up = true;
	apple_frame_spare_tell(APPLE_FRAME_SPARE_SOME, SPARE_WORD_MS);
}
