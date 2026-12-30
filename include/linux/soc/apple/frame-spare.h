/* SPDX-License-Identifier: GPL-2.0-only */
/* Whether the internal panel's frames come with time to spare: the display driver tells, the GPU driver asks */
#ifndef _LINUX_SOC_APPLE_FRAME_SPARE_H
#define _LINUX_SOC_APPLE_FRAME_SPARE_H

#include <linux/types.h>

enum apple_frame_spare {
	/* No cadence, no time to spare, or not known */
	APPLE_FRAME_SPARE_NONE,
	/* Every frame of the last seconds was ready well ahead of its refresh */
	APPLE_FRAME_SPARE_SOME,
	/* A frame missed its refresh after APPLE_FRAME_SPARE_SOME */
	APPLE_FRAME_SPARE_LATE,
};

void apple_frame_spare_tell(enum apple_frame_spare word, u32 ms);
enum apple_frame_spare apple_frame_spare(void);
void apple_frame_shown(bool panel);
u32 apple_frames_shown(void);
u32 apple_frames_panel(u64 *at, u32 *others);

#endif
