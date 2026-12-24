/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Suspend to RAM on Apple's T6034, for the drivers that take part
 *
 * drivers/soc/apple/s2ram/ has the order of the whole sleep: a driver stops its
 * own block in its sleep callbacks and says so here, since the boot CPU's last
 * step takes the power of all of them.
 */
#ifndef _LINUX_SOC_APPLE_S2RAM_H_
#define _LINUX_SOC_APPLE_S2RAM_H_

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/suspend.h>
#include <linux/types.h>

struct device;

/*
 * The system sleep under way is a suspend to RAM, from before the first
 * device's suspend until after the last one's resume. No other Apple SoC
 * offers one.
 */
static inline bool apple_s2ram_entering(void)
{
	return pm_suspend_target_state == PM_SUSPEND_MEM;
}

/*
 * The SoC lost its power in the last sleep, every block of it: from the wake
 * until the next sleep begins. Not after an entry that was given up.
 */
static inline bool apple_s2ram_slept(void)
{
	return pm_resume_via_firmware();
}

#ifdef CONFIG_APPLE_S2RAM

/*
 * drivers/irqchip/irq-apple-aic.c, for the boot CPU with interrupts off: its
 * state saved, every line masked, and all of it back after a loss of power,
 * before any syscore op resumes. apple_aic_sleep_init() makes room for it.
 */
int __init apple_aic_sleep_init(void);
void apple_aic_save(void);
void apple_aic_restore(void);
void apple_aic_mask_all(void);

/*
 * drivers/pmdomain/apple/pmgr-pwrstate.c: a device's power states off and on
 * again beneath genpd, for a CPU parked for a sleep that was then given up
 */
int apple_pmgr_ps_cycle(struct device *dev);

/*
 * drivers/soc/apple/pd-cycle.c: a call at the end of a system sleep, with every
 * device resumed, and there @dev's power domains off and on again
 */
struct apple_sleep_end;

struct apple_sleep_end *apple_sleep_end_register(struct device *dev,
						 void (*back)(void *data),
						 void (*lost)(void *data), void *data);
void apple_sleep_end_unregister(struct apple_sleep_end *e);
void apple_sleep_end_due(struct apple_sleep_end *e);
int apple_pd_cycle(struct device *dev, bool (*off)(void));

#else

static inline int apple_pmgr_ps_cycle(struct device *dev)
{
	return -ENODEV;
}

#endif

#endif /* _LINUX_SOC_APPLE_S2RAM_H_ */
