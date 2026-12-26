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
#include <linux/limits.h>
#include <linux/suspend.h>
#include <linux/types.h>

struct apple_rtkit;
struct apple_sleep_end;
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

/*
 * drivers/mfd/macsmc.c, with interrupts off: @poll reads the SMC's mailbox
 * before anything goes down, for an event that ends the entry; @ap_sleeps tells
 * the SMC that the AP sleeps, after which nothing may end it.
 */
struct apple_s2ram_smc_ops {
	void (*poll)(void *smc);
	int (*ap_sleeps)(void *smc);
};

/* Blocks whose drivers stop them before the last step takes their power */
enum apple_s2ram_block {
	APPLE_S2RAM_ANS,
	APPLE_S2RAM_DCP,
	APPLE_S2RAM_GPU,
	APPLE_S2RAM_PCIE,
	APPLE_S2RAM_NR_BLOCKS
};

#ifdef CONFIG_APPLE_S2RAM

/*
 * Said in each entry by the late suspend at the latest: @block is stopped and
 * its power may go. An entry with one that was not said is given up.
 */
void apple_s2ram_stopped(enum apple_s2ram_block block);

/*
 * No suspend to RAM can work until a restart, by what a driver knows of its
 * block: "mem" is s2idle from the next try on, unless user space chooses "deep"
 * again
 */
void apple_s2ram_fall_back(void);

/*
 * drivers/soc/apple/sep/, in the late suspend of each entry: @sleep puts the SEP
 * to sleep, with every other device suspended, and may sleep itself. Only a loss
 * of power wakes the SEP again, so it is the last that a driver does for the
 * entry, and an entry that ends before it leaves the SEP awake.
 */
void apple_s2ram_sep_last(int (*sleep)(void *sep), void *sep);

/* the operations of an SMC ready for the last step, or NULL */
void apple_s2ram_set_smc(const struct apple_s2ram_smc_ops *ops, void *smc);
/* an event that ends the entry, or the sleep; the first is kept for the log */
void apple_s2ram_event(u32 event);
/* the VDD_CIO rail's request, pmVC, by the USB blocks' power words */
u32 apple_s2ram_vdd_cio(void);

/*
 * Blocks that a sleep took and that are not back, not to be touched: the PMP's
 * (its table, DART and ASC), from the wake until its driver has it back, or
 * until a reboot; PCIe's, from the last step until pcie-apple's resume
 */
bool apple_s2ram_pmp_lost(void);
bool apple_s2ram_pcie_lost(void);

/* the time since the wake's reset vector, UINT_MAX without a sleep that lost the power */
unsigned int apple_s2ram_awake_ms(void);

/*
 * pcie-apple: the ports' power words, noted in its noirq suspend. In its noirq
 * resume the root complex's words on, with the clock generator stopped; once
 * that runs, the PHY's word; the words under auto-gating as they were; and the
 * ports no longer lost.
 */
void apple_s2ram_pcie_note(void);
int apple_s2ram_pcie_power(void);
int apple_s2ram_pcie_phy_sw(void);
void apple_s2ram_pcie_auto(void);
void apple_s2ram_pcie_back(void);

/*
 * drm/asahi: AFR and GFX read on after a sleep; GFX under auto-gating again;
 * GFX reads off, for apple_pd_cycle()
 */
bool apple_s2ram_gfx_on(void);
void apple_s2ram_gfx_auto(void);
bool apple_s2ram_gfx_off(void);

/*
 * The PMP's driver. Its late suspend leaves the PMP running for the last step,
 * which withdraws the requests first, as only a running PMP answers that, and
 * then sleeps it over @rtk. At the wake its SRAM written back, before its CPU
 * runs, and its firmware up: the PMP no longer lost.
 */
void apple_s2ram_pmp_handover(struct apple_rtkit *rtk);
int apple_s2ram_pmp_restore(void);
void apple_s2ram_pmp_back(void);

/*
 * drivers/pmdomain/apple/pmp-report.c, after a sleep that lost the power: the
 * requests of all that is in use, before the PMP's CPU runs, and its answer to
 * them. The DCP's driver asks for the display before it wakes the DCP, drm/asahi
 * whether GFX's request is answered.
 */
void apple_pmp_report_ask(void);
int apple_pmp_report_online(void);
void apple_pmp_report_disp(void);
bool apple_pmp_report_gfx(void);

/* drivers/iommu/apple-dart.c: @master's locked DART, before its own resume */
int apple_dart_sleep_back(struct device *master);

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
struct apple_sleep_end *apple_sleep_end_register(struct device *dev,
						 void (*back)(void *data),
						 void (*lost)(void *data), void *data);
void apple_sleep_end_unregister(struct apple_sleep_end *e);
void apple_sleep_end_due(struct apple_sleep_end *e);
int apple_pd_cycle(struct device *dev, bool (*off)(void));

#else

static inline void apple_s2ram_stopped(enum apple_s2ram_block block) {}
static inline void apple_s2ram_fall_back(void) {}
static inline void apple_s2ram_sep_last(int (*sleep)(void *sep), void *sep) {}

static inline void apple_s2ram_set_smc(const struct apple_s2ram_smc_ops *ops, void *smc) {}
static inline void apple_s2ram_event(u32 event) {}

static inline u32 apple_s2ram_vdd_cio(void)
{
	return 0;
}

static inline bool apple_s2ram_pmp_lost(void)
{
	return false;
}

static inline bool apple_s2ram_pcie_lost(void)
{
	return false;
}

static inline unsigned int apple_s2ram_awake_ms(void)
{
	return UINT_MAX;
}

static inline void apple_s2ram_pcie_note(void) {}

static inline int apple_s2ram_pcie_power(void)
{
	return -ENODEV;
}

static inline int apple_s2ram_pcie_phy_sw(void)
{
	return -ENODEV;
}

static inline void apple_s2ram_pcie_auto(void) {}
static inline void apple_s2ram_pcie_back(void) {}

static inline bool apple_s2ram_gfx_on(void)
{
	return false;
}

static inline void apple_s2ram_gfx_auto(void) {}

static inline bool apple_s2ram_gfx_off(void)
{
	return false;
}

static inline void apple_s2ram_pmp_handover(struct apple_rtkit *rtk) {}

static inline int apple_s2ram_pmp_restore(void)
{
	return -ENODEV;
}

static inline void apple_s2ram_pmp_back(void) {}
static inline void apple_pmp_report_ask(void) {}

static inline int apple_pmp_report_online(void)
{
	return -ENODEV;
}

static inline void apple_pmp_report_disp(void) {}

static inline bool apple_pmp_report_gfx(void)
{
	return false;
}

static inline int apple_dart_sleep_back(struct device *master)
{
	return -ENODEV;
}

static inline int apple_pmgr_ps_cycle(struct device *dev)
{
	return -ENODEV;
}

static inline struct apple_sleep_end *
apple_sleep_end_register(struct device *dev, void (*back)(void *data),
			 void (*lost)(void *data), void *data)
{
	return NULL;
}

static inline void apple_sleep_end_unregister(struct apple_sleep_end *e) {}
static inline void apple_sleep_end_due(struct apple_sleep_end *e) {}

static inline int apple_pd_cycle(struct device *dev, bool (*off)(void))
{
	return -ENODEV;
}

#endif

#endif /* _LINUX_SOC_APPLE_S2RAM_H_ */
