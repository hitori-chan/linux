// SPDX-License-Identifier: GPL-2.0

#ifndef __ASM_APPLE_CPUFEATURES_H
#define __ASM_APPLE_CPUFEATURES_H

#include <linux/bits.h>
#include <asm/sysreg.h>

#define AIDR_APPLE_TSO_SHIFT	9
#define AIDR_APPLE_TSO		BIT(9)

#define ACTLR_APPLE_TSO_SHIFT	1
#define ACTLR_APPLE_TSO		BIT(1)

/*
 * The mild DSB: with these set as XNU sets them, a plain DSB no longer waits
 * for the prefetcher, and Apple's own SDSB does what a plain DSB did.
 */
#define AIDR_APPLE_MDSB		BIT(25)
#define ACTLR_APPLE_MDSB	BIT(12)
#define ACTLR_APPLE_MDSB_CLEAR	(GENMASK(11, 9) | BIT(0))
#define ACTLR_APPLE_MDSB_MASK	(ACTLR_APPLE_MDSB | ACTLR_APPLE_MDSB_CLEAR)
#define SYS_APPLE_ACFG_EL1	sys_reg(3, 4, 15, 12, 0)
#define ACFG_APPLE_MDSB		BIT(1)
#define SYS_APPLE_AHCR_EL2	sys_reg(3, 4, 15, 12, 1)
#define AHCR_APPLE_MDSB		GENMASK(4, 1)

#ifndef __ASSEMBLER__
#include <linux/jump_label.h>

/* Plain DSBs are, or are about to be, mild on some CPU. */
DECLARE_STATIC_KEY_FALSE(apple_mild_dsb);
/* Set with the first and never cleared: the strong barrier is right in both modes. */
DECLARE_STATIC_KEY_FALSE(apple_strong_dsb);

/* SDSB ISH: completes what a mild DSB ISH leaves running. */
static __always_inline void apple_strong_dsb_ish(void)
{
	if (static_branch_unlikely(&apple_strong_dsb))
		asm volatile(".inst 0x00201462" : : : "memory");
}

/* The current task's ACTLR_EL1 without the DSB mode in force, and its write with it. */
u64 apple_actlr_read(void);
void apple_actlr_refresh(void);
#endif

#endif
