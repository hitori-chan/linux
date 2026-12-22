// SPDX-License-Identifier: GPL-2.0-only
/*
 * Contains implementation-defined CPU feature definitions.
 */

#define pr_fmt(fmt) "CPU features: " fmt

#include <asm/cpufeature.h>
#include <asm/apple_cpufeature.h>
#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/export.h>
#include <linux/irqflags.h>
#include <linux/moduleparam.h>
#include <linux/percpu.h>
#include <linux/preempt.h>
#include <linux/printk.h>
#include <linux/smp.h>
#include <asm/virt.h>

#ifdef CONFIG_ARM64_MEMORY_MODEL_CONTROL
static bool has_apple_feature(const struct arm64_cpu_capabilities *entry, int scope)
{
	u64 val;
	WARN_ON(scope == SCOPE_LOCAL_CPU && preemptible());

	if (read_cpuid_implementor() != ARM_CPU_IMP_APPLE)
		return false;

	val = read_sysreg(aidr_el1);
	return cpufeature_matches(val, entry);
}

static bool has_apple_tso(const struct arm64_cpu_capabilities *entry, int scope)
{
	u64 val;

	if (!has_apple_feature(entry, scope))
		return false;

	/*
	 * KVM and old versions of the macOS hypervisor will advertise TSO in
	 * AIDR_EL1, but then ignore writes to ACTLR_EL1. Test that the bit is
	 * actually writable before enabling TSO.
	 */

	val = read_sysreg(actlr_el1);
	write_sysreg(val ^ ACTLR_APPLE_TSO, actlr_el1);
	if (!((val ^ read_sysreg(actlr_el1)) & ACTLR_APPLE_TSO)) {
		pr_info_once("CPU advertises Apple TSO but it is broken, ignoring\n");
		return false;
	}

	write_sysreg(val, actlr_el1);
	return true;
}

static bool has_tso_fixed(const struct arm64_cpu_capabilities *entry, int scope)
{
	/* List of CPUs that always use the TSO memory model */
	static const struct midr_range fixed_tso_list[] = {
		MIDR_ALL_VERSIONS(MIDR_NVIDIA_DENVER),
		MIDR_ALL_VERSIONS(MIDR_NVIDIA_CARMEL),
		MIDR_ALL_VERSIONS(MIDR_FUJITSU_A64FX),
		{ /* sentinel */ }
	};

	return is_midr_in_range_list(fixed_tso_list);
}
#endif

static bool has_apple_actlr_virt_impdef(const struct arm64_cpu_capabilities *entry, int scope)
{
	u64 midr = read_cpuid_id() & MIDR_CPU_MODEL_MASK;

	return midr >= MIDR_APPLE_M1_ICESTORM && midr <= MIDR_APPLE_M1_FIRESTORM_MAX;
}

static bool has_apple_actlr_virt(const struct arm64_cpu_capabilities *entry, int scope)
{
	u64 midr = read_cpuid_id() & MIDR_CPU_MODEL_MASK;

	return midr >= MIDR_APPLE_M2_BLIZZARD && midr <= MIDR_CPU_MODEL(ARM_CPU_IMP_APPLE, 0xfff);
}

static const struct arm64_cpu_capabilities arm64_impdef_features[] = {
#ifdef CONFIG_ARM64_MEMORY_MODEL_CONTROL
	{
		.desc = "TSO memory model (Apple)",
		.capability = ARM64_HAS_TSO_APPLE,
		.type = ARM64_CPUCAP_EARLY_LOCAL_CPU_FEATURE,
		.matches = has_apple_tso,
		.field_pos = AIDR_APPLE_TSO_SHIFT,
		.field_width = 1,
		.sign = FTR_UNSIGNED,
		.min_field_value = 1,
		.max_field_value = 1,
	},
	{
		.desc = "TSO memory model (Fixed)",
		.capability = ARM64_HAS_TSO_FIXED,
		.type = ARM64_CPUCAP_EARLY_LOCAL_CPU_FEATURE,
		.matches = has_tso_fixed,
	},
#endif
	{
		.desc = "ACTLR virtualization (IMPDEF, Apple)",
		.capability = ARM64_HAS_ACTLR_VIRT_APPLE,
		.type = ARM64_CPUCAP_EARLY_LOCAL_CPU_FEATURE,
		.matches = has_apple_actlr_virt_impdef,
	},
	{
		.desc = "ACTLR virtualization (architectural?)",
		.capability = ARM64_HAS_ACTLR_VIRT,
		.type = ARM64_CPUCAP_EARLY_LOCAL_CPU_FEATURE,
		.matches = has_apple_actlr_virt,
	},
	{},
};

void __init init_cpucap_indirect_list_impdef(void)
{
	init_cpucap_indirect_list_from_array(arm64_impdef_features);
}

DEFINE_STATIC_KEY_FALSE(apple_mild_dsb);
DEFINE_STATIC_KEY_FALSE(apple_strong_dsb);
EXPORT_SYMBOL_GPL(apple_strong_dsb);

#ifdef CONFIG_ARM64_ACTLR_STATE
static bool mild_dsb;

struct mild_dsb_boot {
	u64 ahcr, acfg;
	bool saved;
};
static DEFINE_PER_CPU(struct mild_dsb_boot, mild_dsb_boot);

/* XNU's setting is known for the M3 Max alone. It takes EL2 to write. */
static bool mild_dsb_supported(void)
{
	u64 midr = read_cpuid_id() & MIDR_CPU_MODEL_MASK;

	return (midr == MIDR_APPLE_M3_SAWTOOTH_MAX || midr == MIDR_APPLE_M3_EVEREST_MAX) &&
	       is_kernel_in_hyp_mode() && system_has_actlr_state() &&
	       (read_sysreg(aidr_el1) & AIDR_APPLE_MDSB);
}

/* Interrupts off. */
static void mild_dsb_write(bool on)
{
	struct mild_dsb_boot *boot = this_cpu_ptr(&mild_dsb_boot);
	u64 ahcr = read_sysreg_s(SYS_APPLE_AHCR_EL2);
	u64 acfg = read_sysreg_s(SYS_APPLE_ACFG_EL1);

	if (on) {
		if (!boot->saved)
			*boot = (struct mild_dsb_boot){ ahcr, acfg, true };
		write_sysreg_s(ahcr | AHCR_APPLE_MDSB, SYS_APPLE_AHCR_EL2);
		apple_actlr_refresh();
		write_sysreg_s(acfg | ACFG_APPLE_MDSB, SYS_APPLE_ACFG_EL1);
	} else if (boot->saved) {
		write_sysreg_s((acfg & ~ACFG_APPLE_MDSB) | (boot->acfg & ACFG_APPLE_MDSB),
			       SYS_APPLE_ACFG_EL1);
		write_sysreg(apple_actlr_read(), actlr_el1);
		write_sysreg_s((ahcr & ~AHCR_APPLE_MDSB) | (boot->ahcr & AHCR_APPLE_MDSB),
			       SYS_APPLE_AHCR_EL2);
	}
	isb();
}

static void mild_dsb_cpu(void *unused)
{
	mild_dsb_write(READ_ONCE(mild_dsb));
}

static int mild_dsb_online(unsigned int cpu)
{
	guard(irqsave)();
	mild_dsb_cpu(NULL);
	return 0;
}

static int mild_dsb_offline(unsigned int cpu)
{
	guard(irqsave)();
	mild_dsb_write(false);
	return 0;
}

/* A CPU powers down with strong barriers, and may come back without the mode. */
static int mild_dsb_pm(struct notifier_block *nb, unsigned long event, void *unused)
{
	if (!READ_ONCE(mild_dsb))
		return NOTIFY_OK;

	switch (event) {
	case CPU_PM_ENTER:
		mild_dsb_write(false);
		break;
	case CPU_PM_ENTER_FAILED:
	case CPU_PM_EXIT:
		mild_dsb_write(true);
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block mild_dsb_pm_nb = {
	.notifier_call = mild_dsb_pm,
};

static int mild_dsb_set(const char *val, const struct kernel_param *kp)
{
	static bool registered;
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	if (system_state != SYSTEM_RUNNING)
		return -EBUSY;
	if (!mild_dsb_supported())
		return -ENODEV;

	if (!registered) {
		ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN, "arm64/apple:mild_dsb",
						mild_dsb_online, mild_dsb_offline);
		if (ret < 0)
			return ret;
		cpu_pm_register_notifier(&mild_dsb_pm_nb);
		registered = true;
	}

	cpus_read_lock();
	if (on) {
		/* The strong sites first, then the mode. */
		static_branch_enable_cpuslocked(&apple_strong_dsb);
		static_branch_enable_cpuslocked(&apple_mild_dsb);
	} else {
		static_branch_disable_cpuslocked(&apple_mild_dsb);
	}
	WRITE_ONCE(mild_dsb, on);
	on_each_cpu(mild_dsb_cpu, NULL, 1);
	cpus_read_unlock();

	return 0;
}

static void mild_dsb_count(void *count)
{
	if ((read_sysreg_s(SYS_APPLE_ACFG_EL1) & ACFG_APPLE_MDSB) &&
	    (read_sysreg(actlr_el1) & ACTLR_APPLE_MDSB))
		atomic_inc(count);
}

/* The CPUs that have it now, read from their registers. */
static int mild_dsb_get(char *buf, const struct kernel_param *kp)
{
	atomic_t count = ATOMIC_INIT(0);

	if (!mild_dsb_supported())
		return sysfs_emit(buf, "N\n");

	on_each_cpu(mild_dsb_count, &count, 1);
	return sysfs_emit(buf, "%c %d/%u CPUs\n", READ_ONCE(mild_dsb) ? 'Y' : 'N',
			  atomic_read(&count), num_online_cpus());
}

static const struct kernel_param_ops mild_dsb_ops = {
	.set = mild_dsb_set,
	.get = mild_dsb_get,
};
module_param_cb(apple_mild_dsb, &mild_dsb_ops, NULL, 0644);
MODULE_PARM_DESC(apple_mild_dsb,
		 "Make plain DSBs mild, as XNU does on the M3 Max (at run time only; default: N)");
#endif
