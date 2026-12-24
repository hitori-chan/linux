// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: the CPUs, their clusters and the commit
 *
 * The other CPUs are parked by the CPU hotplug (smp_spin_table.c), which leaves
 * their clusters on. One engine runs the clusters' power programs, one at a
 * time, and each waits without a limit until the last core of its cluster is
 * gone. So the order is macOS's (IOCPUSleepKernel, PE_cpu_machine_quiesce): the
 * cores of a cluster held right before their last WFI, then the cluster's word
 * cut, E first; after the S2R timer all let go at once.
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/bitfield.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/smp.h>

#include <asm/cacheflush.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>
#include <asm/smp_spin_table.h>
#include <asm/suspend.h>
#include <asm/sysreg.h>
#include <asm/virt.h>

#include "internal.h"

#define SYS_IMP_APL_PMCR0_EL1	sys_reg(3, 1, 15, 0, 0)
#define SYS_IMP_APL_SIQ_CFG_EL1	sys_reg(3, 4, 15, 10, 4)
#define SYS_IMP_APL_CYC_OVRD	sys_reg(3, 5, 15, 5, 0)
#define CYC_OVRD_SLEEP		(GENMASK_ULL(25, 24) | BIT_ULL(0))	/* its WFI a power-down */
#define SYS_IMP_APL_CPM_PWRDN	sys_reg(3, 5, 15, 6, 2)
#define CPM_PWRDN_SLEEP		(BIT_ULL(63) | BIT_ULL(0))
#define SYS_IMP_APL_IPI_SR_EL1	sys_reg(3, 5, 15, 1, 1)
#define IPI_SR_PENDING		BIT(0)

/* The cores' start block: a core's bit in the clusters' order, E from 0, P0 from 4, P1 from 10 */
#define START_STOP		0x0	/* write 1: held in reset */
#define START_GO		0x4	/* write 1: no longer */
#define START_PULSE(cluster)	(0x8 + 4 * (cluster))

static const u8 start_first[S2R_CLUSTERS] = { 0, 4, 10 };

/*
 * m1n1's slot of a core, two words before its cpu-release-addr: MPIDR, the times
 * it came through the reset path, the address it waits for.
 */
#define SLOT_PASSES		1
#define SLOT_RELEASE		2
#define SLOT_WORDS		3

static struct {
	u64 *slot;
	u64 passes;
} cores[NR_CPUS];
static u64 *boot_release;

static struct cpumask cpus_called, cpus_held;	/* right before their last WFI */
static struct cpumask cpus_came;	/* through m1n1, without a pulse of ours */
static bool cpus_release;

static u32 clu_was[S2R_CLUSTERS];

static unsigned int cluster_of(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1);
}

static u32 start_bit(unsigned int cpu)
{
	return BIT(start_first[cluster_of(cpu)] + MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0));
}

static u64 *slot_word(struct device_node *dn, unsigned int before, size_t words)
{
	u64 addr;

	if (of_property_read_u64(dn, "cpu-release-addr", &addr) || !addr)
		return NULL;
	return memremap(addr - before * sizeof(u64), words * sizeof(u64), MEMREMAP_WB);
}

/*
 * The boot CPU's release address tells an m1n1 with a way back: its reset path
 * waits there, where an older one would boot anew.
 */
int __init s2r_cpu_init(void)
{
	struct device_node *dn;
	unsigned int cpu;

	if (!is_kernel_in_hyp_mode() || cluster_of(0) != S2R_CLUSTER_P0)
		return -ENODEV;
	for_each_possible_cpu(cpu) {
		if (cluster_of(cpu) >= S2R_CLUSTERS)
			return -ENODEV;
		dn = of_get_cpu_node(cpu, NULL);
		if (!dn)
			return -ENODEV;
		if (cpu == 0)
			boot_release = slot_word(dn, 0, 1);
		else
			cores[cpu].slot = slot_word(dn, SLOT_RELEASE, SLOT_WORDS);
		of_node_put(dn);
		if (cpu ? !cores[cpu].slot : !boot_release)
			return cpu ? -ENODEV : -EOPNOTSUPP;
	}
	return 0;
}

/* A cluster without a CPU awake has nobody to end its program, which holds the others' */
bool s2r_cpus_online(void)
{
	return num_online_cpus() == num_possible_cpus();
}

/* m1n1 writes it with the MMU off */
static u64 core_passes(unsigned int cpu)
{
	u64 *p = cores[cpu].slot + SLOT_PASSES;

	dcache_inval_poc((unsigned long)p, (unsigned long)(p + 1));
	return READ_ONCE(*p);
}

/* ->prepare */
void s2r_cpu_prepare(void)
{
	unsigned int cpu;

	cpumask_clear(&cpus_held);
	cpumask_clear(&cpus_came);
	cpus_release = false;
	for_each_possible_cpu(cpu)
		if (cpu)
			cores[cpu].passes = core_passes(cpu);
}

/* Where m1n1's reset path sends this CPU, with the MMU off */
void s2r_cpu_boot_slot(void)
{
	WRITE_ONCE(*boot_release, __pa_symbol(cpu_resume));
	dcache_clean_inval_poc((unsigned long)boot_release, (unsigned long)(boot_release + 1));
}

/*
 * A cluster's own part of the sleep, its cores held (quiesceACC, rda
 * AppleT6031PMGR_272): the DVFM at its sleep state, its counters' control off;
 * the ACC's energy accumulators and throttlers off; then the automatic
 * performance state off.
 */
#define DVFM_CMD		0x20
#define DVFM_CMD_PS		GENMASK_ULL(4, 0)
#define DVFM_CMD_APSC_ACTIVE	BIT_ULL(7)
#define DVFM_CMD_APSC_OFF	BIT_ULL(23)
#define DVFM_CMD_SET		BIT_ULL(25)
#define DVFM_CMD_BUSY		BIT_ULL(31)
#define DVFM_COUNTERS		0x660
#define DVFM_COUNTERS_ON	GENMASK_ULL(4, 0)

static const u8 dvfm_sleep_ps[S2R_CLUSTERS] = { 1, 2, 2 };

static const struct {
	u32 off;
	u64 on;
} acc_regs[] = {
	{ 0x8080, 0xa800000000000000 },
	{ 0x250, BIT_ULL(63) },
	{ 0x270, BIT_ULL(63) },
	{ 0x8400, BIT_ULL(63) },
	{ 0x8408, BIT_ULL(63) },
};

/* set by m1n1 at boot, lost with the cluster's power, which restoreACC writes at every wake */
#define ACC_40F8		0x40f8

static u64 acc_was[S2R_CLUSTERS][ARRAY_SIZE(acc_regs)];

static void dvfm_wait(unsigned int k, u64 bit)
{
	void __iomem *r = s2r_reg(S2R_DVFM + k, DVFM_CMD);
	unsigned int i;

	for (i = 0; i < 400 && (readq(r) & bit); i++)
		udelay(1);
	if (readq(r) & bit)
		s2r_note("a cluster's performance state");
}

void s2r_acc_quiet(unsigned int k)
{
	void __iomem *cmd = s2r_reg(S2R_DVFM + k, DVFM_CMD);
	void __iomem *counters = s2r_reg(S2R_DVFM + k, DVFM_COUNTERS);
	unsigned int i;

	if ((readq(cmd) & DVFM_CMD_PS) != dvfm_sleep_ps[k]) {
		dvfm_wait(k, DVFM_CMD_BUSY);
		writeq((readq(cmd) & ~DVFM_CMD_PS) | dvfm_sleep_ps[k] | DVFM_CMD_SET, cmd);
		dvfm_wait(k, DVFM_CMD_BUSY);
	}
	writeq(readq(counters) & ~DVFM_COUNTERS_ON, counters);
	for (i = 0; i < ARRAY_SIZE(acc_regs); i++) {
		void __iomem *r = s2r_reg(S2R_ACC + k, acc_regs[i].off);

		acc_was[k][i] = readq(r);
		writeq(acc_was[k][i] & ~acc_regs[i].on, r);
	}
	writeq(readq(cmd) | DVFM_CMD_APSC_OFF, cmd);
	dvfm_wait(k, DVFM_CMD_APSC_ACTIVE);
}

/* The engine's word of a cluster: where its power program stands */
#define ENGINE_READY		BIT(10)	/* the cores are gone */

static bool engine_at_cores(unsigned int k)
{
	u32 v = readl(s2r_reg(S2R_CLU, CLU_ENGINE(k)));

	return ((v & 0xff) == 0x41 || (v & 0xff) == 0x45) && !(v & ENGINE_READY);
}

/* no program under way, or none begun */
static bool engine_idle(unsigned int k)
{
	u32 v = readl(s2r_reg(S2R_CLU, CLU_ENGINE(k))) & 0xff;

	return v == 0x40 || v == 0x44;
}

static bool engine_down(unsigned int k)
{
	return (readl(s2r_reg(S2R_CLU, CLU_ENGINE(k))) & 0xff) == 0x1a;
}

void s2r_clusters_save(void)
{
	unsigned int k;

	for (k = 0; k < S2R_CLUSTERS; k++)
		clu_was[k] = readl(s2r_reg(S2R_CLU, CLU(k)));
}

/* From here to the end only registers of this core's own, all as macOS's last core has them */
static void __noreturn s2r_last_wfi(u64 cyc_ovrd, bool boot)
{
	/* nothing pending may end the WFI */
	write_sysreg(0, cntp_ctl_el0);
	write_sysreg(0, cntv_ctl_el0);
	write_sysreg_s(0, SYS_CNTP_CTL_EL02);
	write_sysreg_s(0, SYS_CNTV_CTL_EL02);
	write_sysreg_s(0, SYS_IMP_APL_PMCR0_EL1);
	write_sysreg_s(0, SYS_IMP_APL_SIQ_CFG_EL1);
	write_sysreg_s(cyc_ovrd, SYS_IMP_APL_CYC_OVRD);
	write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
	isb();
	if (boot) {
		/* every word above is written before a held core goes on */
		smp_store_release(&cpus_release, true);
	} else {
		unsigned int cpu = smp_processor_id();

		writel(start_bit(cpu), s2r_reg(S2R_CPU_START, START_STOP));
		dsb(sy);
		cpumask_set_cpu(cpu, &cpus_held);
		/* pairs with the boot core's release */
		while (!smp_load_acquire(&cpus_release))
			cpu_relax();
	}
	/* the power manager may take this core, and its cluster with the last one */
	write_sysreg_s(read_sysreg_s(SYS_IMP_APL_CPM_PWRDN) | CPM_PWRDN_SLEEP,
		       SYS_IMP_APL_CPM_PWRDN);
	write_sysreg_s(cyc_ovrd | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
	asm volatile("1:	dsb	sy\n"
		     "	isb\n"
		     "	wfi\n"
		     "	b	1b\n" : : : "memory");
	unreachable();
}

static void s2r_parked_last(unsigned int cpu, u64 cyc_ovrd)
{
	s2r_last_wfi(cyc_ovrd, false);
}

/* The parked CPUs of these clusters to where only the boot CPU's word is missing */
static void clusters_hold(unsigned long clusters)
{
	u64 start = __arch_counter_get_cntvct();
	unsigned int cpu;

	cpumask_clear(&cpus_called);
	for_each_possible_cpu(cpu)
		if (cpu != smp_processor_id() && test_bit(cluster_of(cpu), &clusters))
			cpumask_set_cpu(cpu, &cpus_called);
	smp_spin_table_wake_parked(&cpus_called);
	while (!cpumask_subset(&cpus_called, &cpus_held)) {
		if (__arch_counter_get_cntvct() - start > s2r_ticks(10000)) {
			s2r_note("a CPU");
			return;
		}
		cpu_relax();
	}
}

static void cluster_cut(unsigned int k)
{
	s2r_rmw(s2r_reg(S2R_CLU, CLU(k)), CLU_STATE, 0);
}

/*
 * E's program takes the engine and waits for its cores, which go after the
 * timer; P1's is cut behind it, 0.92 ms later as macOS has it, and P0's last of
 * all, in s2r_clusters_off(). The boot CPU is P0's first on every T6034.
 */
void s2r_clusters_cut(void)
{
	u64 start;

	smp_spin_table_set_last(s2r_parked_last);
	clusters_hold(BIT(S2R_CLUSTER_E));
	s2r_acc_quiet(S2R_CLUSTER_E);
	cluster_cut(S2R_CLUSTER_E);
	start = __arch_counter_get_cntvct();

	clusters_hold(BIT(S2R_CLUSTER_P0) | BIT(S2R_CLUSTER_P1));
	s2r_pmp_request(PSREQ_P0);
	s2r_acc_quiet(S2R_CLUSTER_P1);
	while (__arch_counter_get_cntvct() - start < s2r_ticks(920))
		cpu_relax();
	cluster_cut(S2R_CLUSTER_P1);
	udelay(100);
	if (!engine_at_cores(S2R_CLUSTER_E) || !engine_at_cores(S2R_CLUSTER_P1))
		s2r_note("a cluster's engine");
}

/* P0's word, with E's and P1's written again as they read, as macOS does */
void s2r_clusters_off(void)
{
	unsigned int k;

	for (k = 0; k < S2R_CLUSTERS; k++)
		cluster_cut(k);
}

/*
 * The S2R timer: the always-on engine starts, and takes the SoC's power once the
 * clusters are down. No other register of the SoC is touched after it, and
 * nothing returns.
 */
void __noreturn s2r_commit(void)
{
	u64 cyc_ovrd = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);

	writel(1, s2r_reg(S2R_COMMIT, 0));
	s2r_last_wfi(cyc_ovrd, true);
}

/* A cluster other than this CPU's answers only while it is on, its engine done */
static bool cluster_is_on(unsigned int k)
{
	u32 v = readl(s2r_reg(S2R_CLU, CLU(k)));

	return (v & CLU_STATE) == CLU_STATE && !(v & CLU_BUSY) && engine_idle(k);
}

/*
 * One at a time, the engine done before the next word. After a timeout the next
 * is written all the same: cluster_is_on() tells for each alone whether its
 * block is touched.
 */
static void cluster_on(unsigned int k, bool own)
{
	void __iomem *r = s2r_reg(S2R_CLU, CLU(k));
	u64 start = __arch_counter_get_cntvct();
	u32 v;

	/* still on its way down: only another's can be */
	while (!own && !engine_idle(k) && !engine_down(k) &&
	       __arch_counter_get_cntvct() - start < s2r_ticks(20000))
		cpu_relax();
	v = readl(r);
	if ((v ^ clu_was[k]) & CLU_STATE)
		writel((v & ~CLU_STATE) | (clu_was[k] & CLU_STATE), r);
	start = __arch_counter_get_cntvct();
	while (!cluster_is_on(k) && __arch_counter_get_cntvct() - start < s2r_ticks(100000))
		cpu_relax();
	v = readl(r);
	if ((v & CLU_STATE) && (v & CLU_EVENT))
		writel(v, r);
	if (!cluster_is_on(k))
		pr_err("CPU cluster %u is not on again: %#x, its engine %#x\n", k, readl(r),
		       readl(s2r_reg(S2R_CLU, CLU_ENGINE(k))));
}

/* E's first core runs as soon as its cluster is on, and waits in m1n1 then */
static void cores_look(void)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		if (cpu && core_passes(cpu) != cores[cpu].passes)
			cpumask_set_cpu(cpu, &cpus_came);
}

/*
 * The other CPUs held in reset, before their clusters are on: the start block
 * loses the bits in the sleep. Each one's goes right before its pulse.
 */
void s2r_clusters_back(void)
{
	unsigned int own = cluster_of(smp_processor_id()), cpu, k, i;
	u32 stop = 0;

	cores_look();
	for_each_possible_cpu(cpu)
		if (cpu != smp_processor_id())
			stop |= start_bit(cpu);
	writel(stop, s2r_reg(S2R_CPU_START, START_STOP));

	cluster_on(own, true);
	for (k = 0; k < S2R_CLUSTERS; k++)
		if (k != own)
			cluster_on(k, false);
	cores_look();

	/* the cores' registers are m1n1's to set, the clusters' the engine's, but for these */
	for (k = 0; k < S2R_CLUSTERS; k++)
		if (k == own || cluster_is_on(k))
			writeq(1, s2r_reg(S2R_ACC + k, ACC_40F8));
	for (k = 0; k < S2R_CLUSTERS; k++)
		for (i = 0; i < ARRAY_SIZE(acc_regs) && (k == own || cluster_is_on(k)); i++)
			writeq(acc_was[k][i], s2r_reg(S2R_ACC + k, acc_regs[i].off));
}

/*
 * Brought up: out of reset, and m1n1's start pulse unless it came by itself,
 * looked at once more right before, as a second pulse would not be its first.
 */
static void core_start(unsigned int cpu)
{
	cores_look();
	writel(start_bit(cpu), s2r_reg(S2R_CPU_START, START_GO));
	if (!cpumask_test_and_clear_cpu(cpu, &cpus_came))
		writel(BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0)),
		       s2r_reg(S2R_CPU_START, START_PULSE(cluster_of(cpu))));
}

void s2r_cpus_lost(void)
{
	smp_spin_table_lost(core_start);
}
