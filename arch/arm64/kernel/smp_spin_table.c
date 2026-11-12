// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spin Table SMP initialisation
 *
 * Copyright (C) 2013 ARM Ltd.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/smp.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>

#include <asm/cacheflush.h>
#include <asm/cpu_ops.h>
#include <asm/cputype.h>
#include <asm/io.h>
#include <asm/kexec.h>
#include <asm/mmu_context.h>
#include <asm/smp_plat.h>
#include <asm/suspend.h>
#include <asm/sysreg.h>

extern void secondary_holding_pen(void);
volatile unsigned long __section(".mmuoff.data.read")
secondary_holding_pen_release = INVALID_HWID;

static phys_addr_t cpu_release_addr[NR_CPUS];

/*
 * Write secondary_holding_pen_release in a way that is guaranteed to be
 * visible to all observers, irrespective of whether they're taking part
 * in coherency or not.  This is necessary for the hotplug code to work
 * reliably.
 */
static void write_pen_release(u64 val)
{
	void *start = (void *)&secondary_holding_pen_release;
	unsigned long size = sizeof(secondary_holding_pen_release);

	secondary_holding_pen_release = val;
	dcache_clean_inval_poc((unsigned long)start, (unsigned long)start + size);
}


#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_KEXEC_CORE)
/*
 * CPU hotplug on Apple Silicon, where the spin table cannot take a core down and nothing restarts
 * one: the PMGR's start pulse only releases a core from its first reset, and does nothing to one
 * that has run (t6034, m1n1's proxy, 2026-11-12). So an offline core is parked here: it sleeps in
 * a power-down WFI no IRQ ends, as XNU's arm64_prepare_for_sleep() leaves a core it takes offline,
 * but with FIQ left to wake it. A fast IPI ends the WFI and the core goes on after it with its
 * general registers lost and its system registers kept (measured), so what m1n1 set up at boot
 * holds. Brought back, it restarts the kernel's secondary entry from the holding pen with the MMU
 * off, as a core m1n1 releases.
 *
 * The core's bit in the PMGR's stopped-cores mask, which macOS sets for a core it takes offline
 * (ApplePMGR::configMiscCores()), stays clear: with it set and SIQ_CFG off, the first IPI to a
 * parked core reset the machine.
 */

#define SYS_IMP_APL_SIQ_CFG_EL1		sys_reg(3, 4, 15, 10, 4)
#define SIQ_CFG_OFF			3	/* no IRQ is routed to the core */
#define SYS_IMP_APL_CYC_OVRD		sys_reg(3, 5, 15, 5, 0)
#define CYC_OVRD_WFI_MODE		GENMASK_ULL(25, 24)
#define CYC_OVRD_WFI_MODE_DOWN		3
#define CYC_OVRD_IRQ_MODE		GENMASK_ULL(23, 22)
#define CYC_OVRD_IRQ_MODE_OFF		2
#define SYS_IMP_APL_IPI_RR_GLOBAL_EL1	sys_reg(3, 5, 15, 0, 1)
#define IPI_RR_CPU			GENMASK(7, 0)
#define IPI_RR_CLUSTER			GENMASK(23, 16)
#define SYS_IMP_APL_IPI_SR_EL1		sys_reg(3, 5, 15, 1, 1)
#define IPI_SR_PENDING			BIT(0)

/* Written by XNU's arm64_prepare_for_sleep() before a core's last WFI of a system sleep; unnamed */
#define SYS_IMP_APL_S3_5_C15_C6_2	sys_reg(3, 5, 15, 6, 2)
#define C6_2_SLEEP			(BIT_ULL(0) | BIT_ULL(63))
#define CYC_OVRD_SLEEP			(FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN) | BIT_ULL(0))

static bool apple_parks;
static cpumask_t apple_cpus_parked, apple_cpus_revive;
static int smp_spin_table_cpu_prepare(unsigned int cpu);

/*
 * Suspend to RAM, experimental (docs/hardware/SLEEP.md#toward-a-suspend-to-ram). Off unless
 * "apple_s2ram=FLAGS" is given and m1n1 gave the boot CPU a release address, where its reset
 * path jumps to the address left. One flag a step, so that a sitting tries them in turn:
 *   1  mem_sleep offers "deep": the boot CPU sets macOS's two registers and waits in WFI
 *   2  the secondaries park the same way for it
 *   4  and set their bits in the PMGR's stopped mask, as macOS's cores do before a sleep
 *   8  after a resume through m1n1 they come back by the PMGR's start pulse, not the IPI
 *  16  with 2, in XNU's order (ml_arm_sleep): the secondaries park as for a CPU offline, and the
 *      boot CPU's last step sends them into their sleep WFI just before its own
 *  32  the boot CPU leaves its own two registers alone: its WFI only waits, so an entry that
 *      hangs with the secondaries' votes alone is told apart from the hardware's sleep
 *  64  start the PMGR's S2R timer in the boot CPU's last step, as macOS's quiesce does
 * 128  the CPU clusters' targets to 0 just before the boot CPU's own registers (quiesce row 8)
 * 256  the display's domains and DISP_INT down there too, once the DCP's CPU is stopped
 * 512  the PMP slept in its late suspend (SetIOPPower 0x201), as macOS's PMP driver does before slpa
 * 1024 the AOP told the AP sleeps (SetAPPower 0x201) in its late suspend, 0x20 at the wake
 * 2048 macOS's AP wake mask and every AIC line masked in the boot CPU's last step, both restored after
 * 4096 the memory cache off in the boot CPU's last step, its ways waited for, as macOS's Quiesce 89000; on after
 * 8192 the SEP slept in its late suspend (SLEEP type 2, its PS waited to 0), the ROM's resume in its early resume
 * 4 and 8 need m1n1's "apple,cpu-start" and "apple,cpu-start-bit" in the CPU nodes.
 */
#define S2RAM_ENTER	BIT(0)
#define S2RAM_SEC_DEEP	BIT(1)
#define S2RAM_SEC_MASK	BIT(2)
#define S2RAM_SEC_PULSE	BIT(3)
#define S2RAM_SEC_LATE	BIT(4)
#define S2RAM_BOOT_AWAKE	BIT(5)
#define S2RAM_S2RT	BIT(6)	/* start the PMGR's S2R timer before the cores, as macOS's quiesce does */
#define S2RAM_CLU_OFF	BIT(7)	/* the CPU clusters' targets to 0 before the boot core's last step (quiesce row 8) */
#define S2RAM_DISP_OFF	BIT(8)	/* the display's domains and cluster down there, the DCP stopped by its driver */
#define S2RAM_WAKE_MASK	BIT(11)	/* macOS's AP wake mask and AIC's lines masked there (s2r-blockers.md) */
#define S2RAM_SLC_OFF	BIT(12)	/* the memory cache off there, its ways waited for (spec/agx-g15c/slc.md) */

static unsigned int apple_s2ram;
core_param(apple_s2ram, apple_s2ram, uint, 0644);
static bool apple_s2ram_entering, apple_s2ram_late_go;
static cpumask_t apple_cpus_in_reset, apple_cpus_late_deep;
static void __iomem *apple_cpu_start;
static u32 apple_cpu_start_bit[NR_CPUS];

/* The WFI ends with x0 to x30 lost; the stack pointer is kept */
asm(
	".pushsection .text, \"ax\"\n"
	".type apple_cpu_park_wfi, @function\n"
	"apple_cpu_park_wfi:\n"
		"stp x29, x30, [sp, #-112]!\n"
		"stp x19, x20, [sp, #16]\n"
		"stp x21, x22, [sp, #32]\n"
		"stp x23, x24, [sp, #48]\n"
		"stp x25, x26, [sp, #64]\n"
		"stp x27, x28, [sp, #80]\n"
		"str x18, [sp, #96]\n"
		"dsb sy\n"
		"wfi\n"
		"ldr x18, [sp, #96]\n"
		"ldp x27, x28, [sp, #80]\n"
		"ldp x25, x26, [sp, #64]\n"
		"ldp x23, x24, [sp, #48]\n"
		"ldp x21, x22, [sp, #32]\n"
		"ldp x19, x20, [sp, #16]\n"
		"ldp x29, x30, [sp], #112\n"
		"ret\n"
	".size apple_cpu_park_wfi, . - apple_cpu_park_wfi\n"
	".popsection\n"
);
void apple_cpu_park_wfi(void);

/*
 * The boot CPU's WFI for a suspend to RAM: as the park's, and returns 1 when x9's sentinel was
 * lost across it, which says the core went down and resumed after the WFI rather than at reset.
 */
asm(
	".pushsection .text, \"ax\"\n"
	".type apple_cpu_sleep_wfi, @function\n"
	"apple_cpu_sleep_wfi:\n"
		"stp x29, x30, [sp, #-112]!\n"
		"stp x19, x20, [sp, #16]\n"
		"stp x21, x22, [sp, #32]\n"
		"stp x23, x24, [sp, #48]\n"
		"stp x25, x26, [sp, #64]\n"
		"stp x27, x28, [sp, #80]\n"
		"str x18, [sp, #96]\n"
		"movz x9, #0x5a5a\n"
		"movk x9, #0xa5a5, lsl #16\n"
		"dsb sy\n"
		"wfi\n"
		"ldr x18, [sp, #96]\n"
		"ldp x27, x28, [sp, #80]\n"
		"ldp x25, x26, [sp, #64]\n"
		"ldp x23, x24, [sp, #48]\n"
		"ldp x21, x22, [sp, #32]\n"
		"ldp x19, x20, [sp, #16]\n"
		"ldp x29, x30, [sp], #112\n"
		"movz x10, #0x5a5a\n"
		"movk x10, #0xa5a5, lsl #16\n"
		"cmp x9, x10\n"
		"cset x0, ne\n"
		"ret\n"
	".size apple_cpu_sleep_wfi, . - apple_cpu_sleep_wfi\n"
	".popsection\n"
);
unsigned long apple_cpu_sleep_wfi(void);

static void apple_cpu_init(void)
{
	/* Only where it has run */
	apple_parks = of_machine_is_compatible("apple,t6034") ||
		      of_machine_is_compatible("apple,t6031");
}

/* The boot CPU has no release address and stays */
static bool smp_spin_table_cpu_can_disable(unsigned int cpu)
{
	return apple_parks && cpu_release_addr[cpu];
}

static int smp_spin_table_cpu_disable(unsigned int cpu)
{
	return smp_spin_table_cpu_can_disable(cpu) ? 0 : -EOPNOTSUPP;
}

static void __noreturn smp_spin_table_cpu_die(unsigned int cpu)
{
	typeof(cpu_soft_restart) *restart;
	u64 siq = read_sysreg_s(SYS_IMP_APL_SIQ_CFG_EL1);
	u64 cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);
	bool deep = apple_s2ram_entering && (apple_s2ram & S2RAM_SEC_DEEP);
	bool late = deep && (apple_s2ram & S2RAM_SEC_LATE);
	u64 c6 = 0;

	if (deep && !late) {
		/* As macOS's cores go down for a system sleep; none is expected back here */
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
		c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
	} else {
		write_sysreg_s(siq | SIQ_CFG_OFF, SYS_IMP_APL_SIQ_CFG_EL1);
		write_sysreg_s((cyc & ~(CYC_OVRD_IRQ_MODE | CYC_OVRD_WFI_MODE)) |
			       FIELD_PREP(CYC_OVRD_IRQ_MODE, CYC_OVRD_IRQ_MODE_OFF) |
			       FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN),
			       SYS_IMP_APL_CYC_OVRD);
	}
	isb();

	do {
		cpumask_set_cpu(cpu, &apple_cpus_parked);
		apple_cpu_park_wfi();
		/* Interrupts are masked: nothing else takes the IPI that ended the WFI */
		write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
		isb();
		/* XNU's order: the boot CPU's last step sends this core into its sleep WFI */
		if (late && READ_ONCE(apple_s2ram_late_go) &&
		    !cpumask_test_cpu(cpu, &apple_cpus_late_deep)) {
			if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
				writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
			c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
			write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
			write_sysreg_s(read_sysreg_s(SYS_IMP_APL_CYC_OVRD) | CYC_OVRD_SLEEP,
				       SYS_IMP_APL_CYC_OVRD);
			isb();
			cpumask_set_cpu(cpu, &apple_cpus_late_deep);
		}
	} while (!cpumask_test_cpu(cpu, &apple_cpus_revive));

	/* Still here after a sleep that did not power the core down */
	if (deep && (!late || cpumask_test_and_clear_cpu(cpu, &apple_cpus_late_deep))) {
		write_sysreg_s(c6, SYS_IMP_APL_S3_5_C15_C6_2);
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start + 0x4);
	}
	write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
	write_sysreg_s(siq, SYS_IMP_APL_SIQ_CFG_EL1);
	isb();
	cpumask_clear_cpu(cpu, &apple_cpus_revive);
	cpumask_clear_cpu(cpu, &apple_cpus_parked);

	cpu_install_idmap();
	restart = (void *)__pa_symbol(cpu_soft_restart);
	restart(0, __pa_symbol(secondary_holding_pen), 0, 0, 0);
	BUG();
}

static int smp_spin_table_cpu_kill(unsigned int cpu)
{
	int i;

	for (i = 0; i < 100; i++) {
		if (cpumask_test_cpu(cpu, &apple_cpus_parked))
			return 0;
		usleep_range(1000, 2000);
	}

	pr_err("CPU %d did not park\n", cpu);

	return -ETIMEDOUT;
}

/* A fast IPI to a parked core, which ends its WFI */
static void apple_cpu_ipi(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	write_sysreg_s(FIELD_PREP(IPI_RR_CPU, MPIDR_AFFINITY_LEVEL(mpidr, 0)) |
		       FIELD_PREP(IPI_RR_CLUSTER, MPIDR_AFFINITY_LEVEL(mpidr, 1)),
		       SYS_IMP_APL_IPI_RR_GLOBAL_EL1);
	isb();
}

/* Wake a parked core; the pen's release follows as at boot */
static void apple_cpu_revive(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	if (!cpumask_test_cpu(cpu, &apple_cpus_parked))
		return;

	/*
	 * Back from a power-down the core is in reset, as before its first start: m1n1's
	 * sequence starts it into m1n1's reset path, which waits at the release address.
	 */
	if (cpumask_test_and_clear_cpu(cpu, &apple_cpus_in_reset) && apple_cpu_start) {
		cpumask_clear_cpu(cpu, &apple_cpus_parked);
		smp_spin_table_cpu_prepare(cpu);
		writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start + 0x4);
		writel(BIT(MPIDR_AFFINITY_LEVEL(mpidr, 0)),
		       apple_cpu_start + 0x8 + 4 * MPIDR_AFFINITY_LEVEL(mpidr, 1));
		return;
	}

	cpumask_set_cpu(cpu, &apple_cpus_revive);
	apple_cpu_ipi(cpu);
}

#ifdef CONFIG_SUSPEND
static u64 *apple_boot_release;

/*
 * The way back if the boot CPU never returns: the SoC watchdog's reset (WD1, as apple_wdt arms
 * it; its suspend stopped it), armed in ->prepare, before any secondary goes down, and restored in
 * ->finish. Its own resume re-arms it when it was in use. WD1 did not fire once every core was
 * down (2026-11-12): macOS turns it off and keeps a deadline word instead, the ADT wdt's reg[2],
 * in seconds of the system counter, which resets the SoC once passed (tools/probe/wdtdl.c reset
 * the awake SoC with it; m1n1 clears it at boot). The DT has no node for it: its address is the
 * t6031/t6034 ADT's (work/scratch/agents/s2ram-wayback.md). apple_s2ram_deadline=SECONDS (0 none).
 */
#define APPLE_S2RAM_DEADLINE_PA	0x2a02c0008ULL
static unsigned int apple_s2ram_deadline = 60;
core_param(apple_s2ram_deadline, apple_s2ram_deadline, uint, 0644);
static void __iomem *apple_s2ram_dl;
/* macOS's AppleT6031PMGR::startS2RTimer: the AON master-mini PMGR + 0x4000 = 1 */
#define APPLE_S2RAM_S2RT_PA	0x2a05c4000ULL
static void __iomem *apple_s2ram_s2rt;
/* [tr] bisecting a reset at about +12 s: 1 no WD1 in ->prepare and ->finish, 2 no deadline there */
static unsigned int apple_s2ram_dbg;
core_param(apple_s2ram_dbg, apple_s2ram_dbg, uint, 0644);

/*
 * The CPU power clusters' control words, pmgr_cio + 4 x the ADT's soc-clusters physical ID (PMGR.md): bits 3:0 the
 * target and state, bit 4 busy. EACC 0, PACC0 1, PACC1 2 on t6031/t6034, none with a TVM. macOS's quiesceHW sets
 * the three targets to 0 with the boot core running, no wait (row 8, work/scratch/agents/deep-sleep-272.md); the
 * wake's program sets the boot cluster back, the kernel the others before the secondaries return.
 */
#define APPLE_PMGR_CLU_STATE	GENMASK(3, 0)
#define APPLE_PMGR_CLU_BUSY	BIT(4)
#define APPLE_S2RAM_CLU_PA	0x292818000ULL
#define APPLE_S2RAM_CLU_CPU	3
static void __iomem *apple_s2ram_clu;
static u32 apple_s2ram_clu_saved[APPLE_S2RAM_CLU_CPU];
static bool apple_s2ram_clu_down;

static void apple_s2ram_clusters_off(void)
{
	unsigned int i;

	for (i = 0; i < APPLE_S2RAM_CLU_CPU; i++) {
		u32 v = readl(apple_s2ram_clu + 4 * i);

		apple_s2ram_clu_saved[i] = v;
		writel(v & ~APPLE_PMGR_CLU_STATE, apple_s2ram_clu + 4 * i);
	}
	apple_s2ram_clu_down = true;
}

/*
 * The display down after its driver stopped the DCP (IOP 0x201, RUN off; appledrm.s2r_stop): DISP_CPU's
 * retention off, then DISP_FE, DISP_CPU and DISP_SYS off, children first, as the pmgr driver's genpd does
 * (pmgr-pwrstate.c), and DISP_INT's cluster target 0, waiting for its busy bit (quiesce row 8). macOS's RTBuddy
 * powers the DCP's domains off the same way (DCP.md); the always-on PMP report keeps genpd from it here.
 * Addresses from the ADT (s2r-coprocessors.md, PMGR.md).
 */
bool apple_s2ram_disp_stopped;
EXPORT_SYMBOL_GPL(apple_s2ram_disp_stopped);
#define APPLE_S2RAM_DISP_RET_PA		0x292290a1cULL	/* DISP_CPU's pwrgate word; +0x24 its memory groups */
#define APPLE_S2RAM_DISP_INT		4		/* DISP_INT's soc-clusters physical ID */
static const u64 apple_s2ram_disp_ps[] = { 0x292280298, 0x2922802a0, 0x292280200 };	/* FE, CPU, SYS */
static void __iomem *apple_s2ram_disp_psm[ARRAY_SIZE(apple_s2ram_disp_ps)];
static void __iomem *apple_s2ram_disp_ret;
static u32 apple_s2ram_disp_seen[ARRAY_SIZE(apple_s2ram_disp_ps) + 1];

static u32 apple_s2ram_wait(void __iomem *r, u32 mask, u32 val)
{
	u64 t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	u32 v;

	while (v = readl(r), (v & mask) != val && read_sysreg(cntvct_el0) < t)
		cpu_relax();
	return v;
}

static void apple_s2ram_disp_off(void)
{
	unsigned int i;
	u32 v;

	writel(readl(apple_s2ram_disp_ret) | GENMASK(1, 0), apple_s2ram_disp_ret);
	writel(readl(apple_s2ram_disp_ret + 0x24) & ~GENMASK(1, 0), apple_s2ram_disp_ret + 0x24);
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_disp_ps); i++) {
		v = readl(apple_s2ram_disp_psm[i]);
		writel(v & ~(BIT(28) | GENMASK(9, 8) | GENMASK(3, 0)), apple_s2ram_disp_psm[i]);
		apple_s2ram_disp_seen[i] = apple_s2ram_wait(apple_s2ram_disp_psm[i], GENMASK(7, 4), 0);
	}
	v = readl(apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT);
	writel(v & ~APPLE_PMGR_CLU_STATE, apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT);
	apple_s2ram_disp_seen[i] = apple_s2ram_wait(apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT,
						    APPLE_PMGR_CLU_STATE | APPLE_PMGR_CLU_BUSY, 0);
}

/*
 * The AP wake sources: AOP global + 0x400c to 0x402c is a disable mask, all 0 under Linux (every source
 * enabled). macOS writes valid & ~enabled, the ADT's 22 ap-wake-sources enabled
 * (AppleT6031PMGR::setAPWakeupSources, rda AppleT6031PMGR_272 0xfffffe0009f87ec8; s2r-blockers.md); the RTC's
 * path, NUB.SPMI0, stays enabled. Bus 0xa0004000 in the ADT's pmgr reg.
 */
#define APPLE_S2RAM_WAKE_PA	0x2a0004000ULL
static const u32 apple_s2ram_wake_mask[9] = {
	0x9fff5fff, 0xfd0fb7ff, 0xffffffff, 0xfffdefff, 0xfff00fff, 0xffffefff, 0xffffffff, 0xffffffff, 0x3fff,
};
static void __iomem *apple_s2ram_wake;
static u32 apple_s2ram_wake_saved[9];
static bool apple_s2ram_wake_set, apple_s2ram_aic_set;
bool apple_aic_s2r_mask(bool mask);

static void apple_s2ram_wake_mask_set(bool on)
{
	unsigned int i;

	if (on) {
		for (i = 0; i < 9; i++) {
			apple_s2ram_wake_saved[i] = readl(apple_s2ram_wake + 0xc + 4 * i);
			writel(apple_s2ram_wake_mask[i], apple_s2ram_wake + 0xc + 4 * i);
		}
		apple_s2ram_wake_set = true;
		apple_s2ram_aic_set = apple_aic_s2r_mask(true);
	} else {
		if (apple_s2ram_aic_set)
			apple_aic_s2r_mask(false);
		if (apple_s2ram_wake_set)
			for (i = 0; i < 9; i++)
				writel(apple_s2ram_wake_saved[i], apple_s2ram_wake + 0xc + 4 * i);
		apple_s2ram_wake_set = false;
	}
}

/*
 * The memory cache: AppleH15MemCacheController::mccEnableCacheMode(false) (rda AppleH15MCD
 * 0xfffffe0009846c64) writes 0 to +0x1c1c00 of each AMCC, then _mccWaitForWaysPwrOn (0xfffffe0009846618)
 * polls each plane's +0x1c04 until its data ways (bits 13:9) and tag ways (bits 8:4) read the target: 0
 * off, 12 on, after a write of 1. Six AMCCs at CPU 0x2_2000_0000 + n * 0x200_0000, four planes each,
 * 0x40000 apart (the ADT's plane-count-per-amcc). Mapped non-posted: posted writes to the AMCCs hung a
 * boot (mcc.c).
 */
#define APPLE_S2RAM_AMCC_PA	0x220000000ULL
#define APPLE_S2RAM_AMCCS	6
#define APPLE_S2RAM_AMCC_PLANES	4
#define AMCC_CACHE_MODE		0x1c1c00
#define AMCC_PLANE_WAYS(p)	((p) * 0x40000 + 0x1c04)
static void __iomem *apple_s2ram_amcc[APPLE_S2RAM_AMCCS];
static u32 apple_s2ram_slc_seen[2];	/* plane 0 of AMCC 0's ways word after the off and after the on */
static int apple_s2ram_slc_ret = 1;	/* 1 not tried, 0 off and back, -ETIMEDOUT */

static int apple_s2ram_slc_set(bool on, u32 *seen)
{
	u32 want = on ? 12 : 0, v = 0;
	unsigned int n, p;
	u64 t;

	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		writel(on, apple_s2ram_amcc[n] + AMCC_CACHE_MODE);
	t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 10;
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++) {
		for (p = 0; p < APPLE_S2RAM_AMCC_PLANES; p++) {
			do {
				v = readl(apple_s2ram_amcc[n] + AMCC_PLANE_WAYS(p));
				if (((v >> 9) & 0x1f) == want && ((v >> 4) & 0x1f) == want)
					break;
				if (read_sysreg(cntvct_el0) > t) {
					*seen = v;
					return -ETIMEDOUT;
				}
				cpu_relax();
			} while (1);
			if (!n && !p)
				*seen = v;
		}
	}
	return 0;
}

static void apple_s2ram_clusters_on(void)
{
	u64 t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	unsigned int i;
	u32 v;

	if (!apple_s2ram_clu_down)
		return;
	for (i = 0; i < APPLE_S2RAM_CLU_CPU; i++) {
		v = readl(apple_s2ram_clu + 4 * i);
		writel((v & ~APPLE_PMGR_CLU_STATE) | (apple_s2ram_clu_saved[i] & APPLE_PMGR_CLU_STATE),
		       apple_s2ram_clu + 4 * i);
	}
	for (i = 0; i < APPLE_S2RAM_CLU_CPU; i++)
		while (v = readl(apple_s2ram_clu + 4 * i),
		       ((v & APPLE_PMGR_CLU_STATE) != (apple_s2ram_clu_saved[i] & APPLE_PMGR_CLU_STATE) ||
			(v & APPLE_PMGR_CLU_BUSY)) && read_sysreg(cntvct_el0) < t)
			cpu_relax();
	apple_s2ram_clu_down = false;
}

static void apple_s2ram_deadline_arm(void)
{
	if (apple_s2ram_dl && apple_s2ram_deadline)
		writel(div_u64(read_sysreg(cntvct_el0), read_sysreg(cntfrq_el0)) + apple_s2ram_deadline,
		       apple_s2ram_dl);
}

#define APPLE_WDT_WD1_CUR_TIME	0x10
#define APPLE_WDT_WD1_BITE_TIME	0x14
#define APPLE_WDT_WD1_CTRL	0x1c
#define APPLE_WDT_CTRL_RESET_EN	BIT(2)
#define APPLE_S2RAM_WDT_S	60
static void __iomem *apple_s2ram_wdt;
static unsigned long apple_s2ram_wdt_rate;
static u32 apple_s2ram_wdt_saved[2];
static unsigned int apple_s2ram_wfis, apple_s2ram_lost;

static void apple_s2ram_wdt_arm(void)
{
	if (!apple_s2ram_wdt)
		return;
	apple_s2ram_wdt_saved[0] = readl_relaxed(apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	apple_s2ram_wdt_saved[1] = readl_relaxed(apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	writel_relaxed(apple_s2ram_wdt_rate * APPLE_S2RAM_WDT_S,
		       apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	writel(APPLE_WDT_CTRL_RESET_EN, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
}

static void apple_s2ram_wdt_restore(void)
{
	if (!apple_s2ram_wdt)
		return;
	writel_relaxed(apple_s2ram_wdt_saved[1], apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	writel(apple_s2ram_wdt_saved[0], apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
}

/* The boot CPU's last steps: XNU's arm64_prepare_for_sleep(deep). Called by cpu_suspend(). */
static int apple_s2ram_down(unsigned long unused)
{
	u64 c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
	u64 cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);
	u64 end, t;
	bool own = !(apple_s2ram & S2RAM_BOOT_AWAKE);
	unsigned int cpu;

	/* The way back: m1n1's reset path jumps here with the MMU off */
	*apple_boot_release = __pa_symbol(cpu_resume);
	dcache_clean_inval_poc((unsigned long)apple_boot_release,
			       (unsigned long)(apple_boot_release + 1));
	if (apple_s2ram_wdt)
		writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	apple_s2ram_deadline_arm();
	if ((apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt)
		writel(1, apple_s2ram_s2rt);

	/* XNU's order: the parked secondaries into their sleep WFI, each acked, 10 ms at most */
	if ((apple_s2ram & (S2RAM_SEC_DEEP | S2RAM_SEC_LATE)) == (S2RAM_SEC_DEEP | S2RAM_SEC_LATE)) {
		WRITE_ONCE(apple_s2ram_late_go, true);
		dsb(ish);
		for_each_cpu(cpu, &apple_cpus_parked)
			apple_cpu_ipi(cpu);
		t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
		while (!cpumask_equal(&apple_cpus_late_deep, &apple_cpus_parked) &&
		       read_sysreg(cntvct_el0) < t)
			cpu_relax();
	}

	if ((apple_s2ram & S2RAM_DISP_OFF) && READ_ONCE(apple_s2ram_disp_stopped) && apple_s2ram_disp_ret &&
	    apple_s2ram_clu && apple_s2ram_disp_psm[0] && apple_s2ram_disp_psm[1] && apple_s2ram_disp_psm[2])
		apple_s2ram_disp_off();
	if ((apple_s2ram & S2RAM_CLU_OFF) && own && apple_s2ram_clu)
		apple_s2ram_clusters_off();
	if ((apple_s2ram & S2RAM_WAKE_MASK) && apple_s2ram_wake)
		apple_s2ram_wake_mask_set(true);
	apple_s2ram_slc_ret = 1;
	if ((apple_s2ram & S2RAM_SLC_OFF) && apple_s2ram_amcc[APPLE_S2RAM_AMCCS - 1]) {
		apple_s2ram_slc_ret = apple_s2ram_slc_set(false, &apple_s2ram_slc_seen[0]);
		if (apple_s2ram_slc_ret)	/* half off: back on before the WFI */
			apple_s2ram_slc_set(true, &apple_s2ram_slc_seen[1]);
	}

	if (own) {
		write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
		isb();
	}
	end = read_sysreg(cntvct_el0) + 3 * read_sysreg(cntfrq_el0);
	apple_s2ram_wfis = 0;
	apple_s2ram_lost = 0;
	do {
		apple_s2ram_lost += apple_cpu_sleep_wfi();
		apple_s2ram_wfis++;
	} while (read_sysreg(cntvct_el0) < end);

	/* Three seconds of WFIs that returned: the core never went through reset */
	if (own) {
		write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
		write_sysreg_s(c6, SYS_IMP_APL_S3_5_C15_C6_2);
		isb();
	}
	*apple_boot_release = 0;
	dcache_clean_inval_poc((unsigned long)apple_boot_release,
			       (unsigned long)(apple_boot_release + 1));

	return -EBUSY;
}

/* The flags while a suspend to RAM is under way, for the coprocessors' drivers; 0 otherwise */
unsigned int apple_s2ram_mem_flags(void)
{
	return apple_s2ram_entering ? apple_s2ram : 0;
}
EXPORT_SYMBOL_GPL(apple_s2ram_mem_flags);

static int apple_s2ram_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM && (apple_s2ram & S2RAM_ENTER);
}

static int apple_s2ram_begin(suspend_state_t state)
{
	apple_s2ram_entering = state == PM_SUSPEND_MEM;
	return 0;
}

/* The ways back, before any secondary goes down */
static int apple_s2ram_prepare(void)
{
	cpumask_clear(&apple_cpus_late_deep);
	if (!(apple_s2ram_dbg & 1))
		apple_s2ram_wdt_arm();
	if (!(apple_s2ram_dbg & 2))
		apple_s2ram_deadline_arm();
	pr_info("apple_s2ram: prepared (dbg %#x)\n", apple_s2ram_dbg);
	return 0;
}

static int apple_s2ram_enter(suspend_state_t state)
{
	int ret = cpu_suspend(0, apple_s2ram_down);

	apple_s2ram_clusters_on();
	if (!apple_s2ram_slc_ret) {
		int on = apple_s2ram_slc_set(true, &apple_s2ram_slc_seen[1]);

		pr_info("apple_s2ram: the memory cache off (ways %#x), back on: %d (ways %#x)\n",
			apple_s2ram_slc_seen[0], on, apple_s2ram_slc_seen[1]);
	} else if (apple_s2ram_slc_ret < 0) {
		pr_info("apple_s2ram: the memory cache did not go off (ways %#x), on again (ways %#x)\n",
			apple_s2ram_slc_seen[0], apple_s2ram_slc_seen[1]);
	}
	if (apple_s2ram_wake_set) {
		apple_s2ram_wake_mask_set(false);
		pr_info("apple_s2ram: the wake mask restored (was %#x...), AIC masks %s\n",
			apple_s2ram_wake_saved[0], apple_s2ram_aic_set ? "restored" : "not readable, left");
	}

	/* Through cpu_resume: the cores went through reset */
	if (!ret && (apple_s2ram & S2RAM_SEC_PULSE))
		cpumask_copy(&apple_cpus_in_reset, &apple_cpus_parked);
	pr_info("apple_s2ram: %s (%d), flags %#x, %u WFIs returned, %u with the registers lost, %u of %u secondaries sent to sleep\n",
		ret ? "the boot CPU did not go through reset" : "back through the reset vector", ret,
		apple_s2ram, apple_s2ram_wfis, apple_s2ram_lost,
		cpumask_weight(&apple_cpus_late_deep), cpumask_weight(&apple_cpus_parked));
	if (apple_s2ram & S2RAM_DISP_OFF)
		pr_info("apple_s2ram: the display %s: FE %#x, CPU %#x, SYS %#x, DISP_INT %#x\n",
			READ_ONCE(apple_s2ram_disp_stopped) ? "down" : "left on (the DCP not stopped)",
			apple_s2ram_disp_seen[0], apple_s2ram_disp_seen[1], apple_s2ram_disp_seen[2],
			apple_s2ram_disp_seen[3]);
	WRITE_ONCE(apple_s2ram_late_go, false);

	return ret;
}

static void apple_s2ram_finish(void)
{
	if (apple_s2ram_dl && !(apple_s2ram_dbg & 2))
		writel(0, apple_s2ram_dl);
	if (!(apple_s2ram_dbg & 1))
		apple_s2ram_wdt_restore();
	pr_info("apple_s2ram: finished (dbg %#x)\n", apple_s2ram_dbg);
}

static void apple_s2ram_end(void)
{
	apple_s2ram_entering = false;
}

static const struct platform_suspend_ops apple_s2ram_ops = {
	.valid = apple_s2ram_valid,
	.begin = apple_s2ram_begin,
	.prepare = apple_s2ram_prepare,
	.enter = apple_s2ram_enter,
	.finish = apple_s2ram_finish,
	.end = apple_s2ram_end,
};

static int __init apple_s2ram_init(void)
{
	struct device_node *dn;
	unsigned int cpu;
	u64 addr = 0;

	if (!apple_parks || !(apple_s2ram & S2RAM_ENTER))
		return 0;

	dn = of_get_cpu_node(0, NULL);
	if (dn)
		of_property_read_u64(dn, "cpu-release-addr", &addr);
	of_node_put(dn);
	if (!addr) {
		pr_info("apple_s2ram: no release address for the boot CPU (m1n1)\n");
		return 0;
	}
	apple_boot_release = memremap(addr, sizeof(u64), MEMREMAP_WB);
	if (!apple_boot_release)
		return -ENOMEM;

	for_each_possible_cpu(cpu) {
		u64 start = 0;

		dn = of_get_cpu_node(cpu, NULL);
		if (!dn)
			continue;
		if (!of_property_read_u64(dn, "apple,cpu-start", &start) &&
		    !of_property_read_u32(dn, "apple,cpu-start-bit", &apple_cpu_start_bit[cpu]) &&
		    !apple_cpu_start)
			apple_cpu_start = ioremap_np(start, 0x40);
		of_node_put(dn);
	}

	dn = of_find_compatible_node(NULL, NULL, "apple,t8103-wdt");
	if (dn) {
		struct clk *clk = of_clk_get(dn, 0);

		apple_s2ram_wdt_rate = IS_ERR(clk) ? 0 : clk_get_rate(clk);
		if (!IS_ERR(clk))
			clk_put(clk);
		if (apple_s2ram_wdt_rate)
			apple_s2ram_wdt = of_iomap(dn, 0);
		of_node_put(dn);
	}
	if (!apple_s2ram_wdt) {
		pr_info("apple_s2ram: no watchdog for the way back; deep not offered\n");
		return 0;
	}
	apple_s2ram_dl = ioremap_np(APPLE_S2RAM_DEADLINE_PA, 4);
	apple_s2ram_s2rt = ioremap_np(APPLE_S2RAM_S2RT_PA, 4);
	apple_s2ram_clu = ioremap_np(APPLE_S2RAM_CLU_PA, 4 * (APPLE_S2RAM_DISP_INT + 1));
	apple_s2ram_disp_ret = ioremap_np(APPLE_S2RAM_DISP_RET_PA, 0x28);
	apple_s2ram_wake = ioremap_np(APPLE_S2RAM_WAKE_PA, 0x54);
	for (cpu = 0; cpu < APPLE_S2RAM_AMCCS; cpu++)
		apple_s2ram_amcc[cpu] = ioremap_np(APPLE_S2RAM_AMCC_PA + cpu * 0x2000000ULL, AMCC_CACHE_MODE + 4);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_disp_ps); cpu++)
		apple_s2ram_disp_psm[cpu] = ioremap_np(apple_s2ram_disp_ps[cpu], 4);

	suspend_set_ops(&apple_s2ram_ops);
	pr_info("apple_s2ram: deep offered, flags %#x, the boot CPU's release address %#llx, start block %s, watchdog %u s, deadline %u s%s\n",
		apple_s2ram, addr, apple_cpu_start ? "mapped" : "absent", APPLE_S2RAM_WDT_S,
		apple_s2ram_deadline, apple_s2ram_dl ? "" : " (unmapped)");

	return 0;
}
late_initcall(apple_s2ram_init);
#endif

/* A parked core stays in this kernel's text: no kexec leaves it behind */
bool smp_spin_table_parks_cpus(void)
{
	return apple_parks;
}

#else
static void apple_cpu_init(void) { }
static void apple_cpu_revive(unsigned int cpu) { }
bool smp_spin_table_parks_cpus(void) { return false; }
#endif

static int smp_spin_table_cpu_init(unsigned int cpu)
{
	struct device_node *dn;
	int ret;

	dn = of_get_cpu_node(cpu, NULL);
	if (!dn)
		return -ENODEV;

	apple_cpu_init();

	/*
	 * Determine the address from which the CPU is polling.
	 */
	ret = of_property_read_u64(dn, "cpu-release-addr",
				   &cpu_release_addr[cpu]);
	if (ret)
		pr_err("CPU %d: missing or invalid cpu-release-addr property\n",
		       cpu);

	of_node_put(dn);

	return ret;
}

static int smp_spin_table_cpu_prepare(unsigned int cpu)
{
	__le64 __iomem *release_addr;
	phys_addr_t pa_holding_pen = __pa_symbol(secondary_holding_pen);

	if (!cpu_release_addr[cpu])
		return -ENODEV;

	/*
	 * The cpu-release-addr may or may not be inside the linear mapping.
	 * As ioremap_cache will either give us a new mapping or reuse the
	 * existing linear mapping, we can use it to cover both cases. In
	 * either case the memory will be MT_NORMAL.
	 */
	release_addr = ioremap_cache(cpu_release_addr[cpu],
				     sizeof(*release_addr));
	if (!release_addr)
		return -ENOMEM;

	/*
	 * We write the release address as LE regardless of the native
	 * endianness of the kernel. Therefore, any boot-loaders that
	 * read this address need to convert this address to the
	 * boot-loader's endianness before jumping. This is mandated by
	 * the boot protocol.
	 */
	writeq_relaxed(pa_holding_pen, release_addr);
	dcache_clean_inval_poc((__force unsigned long)release_addr,
			    (__force unsigned long)release_addr +
				    sizeof(*release_addr));

	/*
	 * Send an event to wake up the secondary CPU.
	 */
	sev();

	iounmap(release_addr);

	return 0;
}

static int smp_spin_table_cpu_boot(unsigned int cpu)
{
	apple_cpu_revive(cpu);

	/*
	 * Update the pen release flag.
	 */
	write_pen_release(cpu_logical_map(cpu));

	/*
	 * Send an event, causing the secondaries to read pen_release.
	 */
	sev();

	return 0;
}

const struct cpu_operations smp_spin_table_ops = {
	.name		= "spin-table",
	.cpu_init	= smp_spin_table_cpu_init,
	.cpu_prepare	= smp_spin_table_cpu_prepare,
	.cpu_boot	= smp_spin_table_cpu_boot,
#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_KEXEC_CORE)
	.cpu_can_disable = smp_spin_table_cpu_can_disable,
	.cpu_disable	= smp_spin_table_cpu_disable,
	.cpu_die	= smp_spin_table_cpu_die,
	.cpu_kill	= smp_spin_table_cpu_kill,
#endif
};
