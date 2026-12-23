// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spin Table SMP initialisation
 *
 * Copyright (C) 2013 ARM Ltd.
 */

#include <linux/bitfield.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/smp.h>
#include <linux/types.h>
#include <linux/mm.h>

#include <asm/cacheflush.h>
#include <asm/cpu_ops.h>
#include <asm/cputype.h>
#include <asm/io.h>
#include <asm/kexec.h>
#include <asm/mmu_context.h>
#include <asm/smp_plat.h>
#include <asm/smp_spin_table.h>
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
 * CPU hotplug on Apple Silicon, where the spin table cannot take a core down and nothing
 * restarts one whose cluster keeps its power: the PMGR's start pulse only releases a core from
 * a reset, and does nothing to one that has run since (t6034, m1n1's proxy, 2026-11-12). So an
 * offline core is parked here: it sleeps in a power-down WFI no IRQ ends, as XNU's
 * arm64_prepare_for_sleep() leaves a core it takes offline, but with FIQ left to wake it. A
 * fast IPI ends the WFI and the core goes on after it with its general registers lost and its
 * system registers kept (measured), so what m1n1 set up at boot holds. Brought back, it
 * restarts the kernel's secondary entry from the holding pen with the MMU off, as a core m1n1
 * releases.
 *
 * The core's bit in the PMGR's stopped-cores mask, which macOS sets for a core it takes offline
 * (ApplePMGR::configMiscCores()), stays clear: with it set and SIQ_CFG off, the first IPI to a
 * parked core reset the machine.
 *
 * A suspend to RAM (drivers/soc/apple/s2ram/) takes the parked cores' power. Its last step wakes
 * them into one of its own, which does set that bit, and they come back in reset, where the start
 * pulse does work.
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

static bool apple_parks;
static cpumask_t apple_cpus_parked, apple_cpus_revive, apple_cpus_in_reset;
static void (*apple_cpu_last)(unsigned int cpu, u64 cyc_ovrd);
static void (*apple_cpu_start)(unsigned int cpu);

/*
 * A parked core whose cluster then loses its power (drivers/soc/apple/cpu-cluster.c) keeps nothing:
 * the PMGR's start pulse restarts it at its reset vector. m1n1's vector writes on UARTs that Linux
 * may have powered down, so the driver points the core at apple_cpu_reset_entry instead. It sets
 * what m1n1's init_cpu() sets on an Everest core and goes to the holding pen, as a core m1n1
 * releases. The registers below hold what the core had when it was parked; the three m1n1 only
 * writes (HID26, the AMX pair) and the timer's redirect get m1n1's values.
 */
#define APPLE_RESET_SYSREGS(X)					\
	X(3, 0, 15, 4, 0)	/* HID4 */			\
	X(3, 0, 15, 14, 0)	/* HID13 */			\
	X(3, 0, 15, 15, 0)	/* HID14 */			\
	X(3, 0, 15, 9, 0)	/* HID9 */			\
	X(3, 0, 15, 15, 2)	/* HID16 */			\
	X(3, 0, 15, 11, 2)	/* HID18 */			\
	X(3, 0, 15, 0, 4)	/* HID27 */			\
	X(3, 0, 15, 2, 4)	/* unnamed */			\
	X(3, 0, 15, 12, 0)	/* HID12 */			\
	X(3, 0, 15, 3, 0)	/* HID3 */			\
	X(3, 0, 15, 2, 3)	/* unnamed */			\
	X(3, 4, 15, 10, 4)	/* SIQ_CFG */			\
	X(3, 5, 15, 5, 0)	/* CYC_OVRD */			\
	X(3, 5, 15, 4, 0)	/* ACC_CFG */

#define APPLE_RESET_CLUSTERS	4
#define APPLE_RESET_CORES	8
#define APPLE_RESET_SLOT	16	/* registers: the stub shifts by 7 */

#define APPLE_RESET_COUNT(...)	+ 1
static_assert(0 APPLE_RESET_SYSREGS(APPLE_RESET_COUNT) <= APPLE_RESET_SLOT);

#define APPLE_RESET_LOAD(op0, op1, crn, crm, op2)		\
	"ldr x3, [x2], #8\n"					\
	"msr s" #op0 "_" #op1 "_c" #crn "_c" #crm "_" #op2 ", x3\n"

/* Read with the MMU off: a slot is a cache line of its own, cleaned to memory by its core */
extern u64 apple_cpu_reset_regs[APPLE_RESET_CLUSTERS * APPLE_RESET_CORES][APPLE_RESET_SLOT];
u64 apple_cpu_reset_regs[APPLE_RESET_CLUSTERS * APPLE_RESET_CORES][APPLE_RESET_SLOT] __aligned(128);
static cpumask_t apple_cpus_reset, apple_cpus_saved;

asm(
	".pushsection .text, \"ax\"\n"
	".balign 4096\n"	/* the reset vector's register holds bits 47:12 */
	".global apple_cpu_reset_entry\n"
	".type apple_cpu_reset_entry, @function\n"
	"apple_cpu_reset_entry:\n"
		"msr daifset, #0xf\n"
		"msr oslar_el1, xzr\n"
		"mrs x0, mpidr_el1\n"
		"and x1, x0, #7\n"
		"ubfx x0, x0, #8, #2\n"
		"add x0, x1, x0, lsl #3\n"
		"adrp x2, apple_cpu_reset_regs\n"
		"add x2, x2, :lo12:apple_cpu_reset_regs\n"
		"add x2, x2, x0, lsl #7\n"
		APPLE_RESET_SYSREGS(APPLE_RESET_LOAD)
		"movz x3, #0x5588\n"			/* HID26 */
		"movk x3, #0x88f6, lsl #16\n"
		"movk x3, #0xf28f, lsl #32\n"
		"movk x3, #0x0003, lsl #48\n"
		"msr s3_0_c15_c0_3, x3\n"
		"msr s3_4_c15_c5_0, x1\n"		/* AMX_CTX: the core's number */
		"mov x3, #0x100\n"
		"msr s3_4_c15_c1_4, x3\n"		/* AMX_CTL */
		"msr s3_1_c15_c1_5, xzr\n"		/* AGTCNTRDIR_EL1, _EL12 */
		"msr s3_4_c15_c14_6, xzr\n"
		"isb\n"
		"b secondary_holding_pen\n"
	".size apple_cpu_reset_entry, . - apple_cpu_reset_entry\n"
	".popsection\n"
);
void apple_cpu_reset_entry(void);

#define APPLE_RESET_SAVE(op0, op1, crn, crm, op2)		\
	*reg++ = read_sysreg_s(sys_reg(op0, op1, crn, crm, op2));

static void apple_cpu_save_for_reset(unsigned int cpu)
{
	u64 mpidr = read_cpuid_mpidr();
	u64 *slot = apple_cpu_reset_regs[MPIDR_AFFINITY_LEVEL(mpidr, 1) * APPLE_RESET_CORES +
					 MPIDR_AFFINITY_LEVEL(mpidr, 0)];
	u64 *reg = slot;

	APPLE_RESET_SYSREGS(APPLE_RESET_SAVE)
	dcache_clean_inval_poc((unsigned long)slot, (unsigned long)(slot + APPLE_RESET_SLOT));
	cpumask_set_cpu(cpu, &apple_cpus_saved);
}

/*
 * The driver may cut @cpus' power: from now on each saves its registers as it parks. Returns the
 * reset vector for them, 0 when they cannot come back from one.
 */
phys_addr_t smp_spin_table_reset_entry(const struct cpumask *cpus)
{
	unsigned int cpu;

	if (!apple_parks)
		return 0;
	for_each_cpu(cpu, cpus) {
		u64 mpidr = cpu_logical_map(cpu);

		if (!cpu_release_addr[cpu] ||
		    MPIDR_AFFINITY_LEVEL(mpidr, 1) >= APPLE_RESET_CLUSTERS ||
		    MPIDR_AFFINITY_LEVEL(mpidr, 0) >= APPLE_RESET_CORES)
			return 0;
	}
	cpumask_or(&apple_cpus_reset, &apple_cpus_reset, cpus);
	return __pa_symbol(apple_cpu_reset_entry);
}

/* All of @cpus sleep in their park, their registers saved. Under the hotplug lock. */
bool smp_spin_table_parked(const struct cpumask *cpus)
{
	return cpumask_subset(cpus, &apple_cpus_parked) && cpumask_subset(cpus, &apple_cpus_saved);
}

/*
 * @cpus' power is going: no IPI wakes them any more. Each restarts before cpu_boot() has set up
 * its boot, so the pen must not still be open for the last CPU that passed it. Under the hotplug
 * lock.
 */
void smp_spin_table_cut(const struct cpumask *cpus)
{
	cpumask_andnot(&apple_cpus_parked, &apple_cpus_parked, cpus);
	write_pen_release(INVALID_HWID);
}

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
	void (*last)(unsigned int cpu, u64 cyc_ovrd);
	typeof(cpu_soft_restart) *restart;
	u64 siq = read_sysreg_s(SYS_IMP_APL_SIQ_CFG_EL1);
	u64 cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);

	if (cpumask_test_cpu(cpu, &apple_cpus_reset))
		apple_cpu_save_for_reset(cpu);

	write_sysreg_s(siq | SIQ_CFG_OFF, SYS_IMP_APL_SIQ_CFG_EL1);
	write_sysreg_s((cyc & ~(CYC_OVRD_IRQ_MODE | CYC_OVRD_WFI_MODE)) |
		       FIELD_PREP(CYC_OVRD_IRQ_MODE, CYC_OVRD_IRQ_MODE_OFF) |
		       FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN),
		       SYS_IMP_APL_CYC_OVRD);
	isb();

	do {
		cpumask_set_cpu(cpu, &apple_cpus_parked);
		apple_cpu_park_wfi();
		/* Interrupts are masked: nothing else takes the IPI that ended the WFI */
		write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
		isb();
		last = smp_load_acquire(&apple_cpu_last);
		if (last)
			last(cpu, cyc);
	} while (!cpumask_test_cpu(cpu, &apple_cpus_revive));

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

/* A fast IPI, which ends a parked core's WFI */
static void apple_cpu_ipi(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	write_sysreg_s(FIELD_PREP(IPI_RR_CPU, MPIDR_AFFINITY_LEVEL(mpidr, 0)) |
		       FIELD_PREP(IPI_RR_CLUSTER, MPIDR_AFFINITY_LEVEL(mpidr, 1)),
		       SYS_IMP_APL_IPI_RR_GLOBAL_EL1);
	isb();
}

static int smp_spin_table_cpu_prepare(unsigned int cpu);

/* Wake a parked core; the pen's release follows as at boot */
static void apple_cpu_revive(unsigned int cpu)
{
	if (!cpumask_test_cpu(cpu, &apple_cpus_parked))
		return;

	if (cpumask_test_and_clear_cpu(cpu, &apple_cpus_in_reset)) {
		/* the bootloader's reset path waits at the release address, as at boot */
		cpumask_clear_cpu(cpu, &apple_cpus_parked);
		smp_spin_table_cpu_prepare(cpu);
		apple_cpu_start(cpu);
		return;
	}

	cpumask_set_cpu(cpu, &apple_cpus_revive);
	apple_cpu_ipi(cpu);
}

void smp_spin_table_set_last(void (*last)(unsigned int cpu, u64 cyc_ovrd))
{
	smp_store_release(&apple_cpu_last, last);
}

void smp_spin_table_wake_parked(const struct cpumask *cpus)
{
	unsigned int cpu;

	/* the function first, then the IPIs */
	dsb(ish);
	for_each_cpu_and(cpu, cpus, &apple_cpus_parked)
		apple_cpu_ipi(cpu);
}

/* Not from the parked mask: cores whose caches went off wrote it last */
void smp_spin_table_lost(void (*start)(unsigned int cpu))
{
	smp_spin_table_set_last(NULL);
	apple_cpu_start = start;
	cpumask_andnot(&apple_cpus_in_reset, cpu_possible_mask, cpumask_of(smp_processor_id()));
	cpumask_copy(&apple_cpus_parked, &apple_cpus_in_reset);
}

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
