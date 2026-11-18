// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright The Asahi Linux Contributors
 *
 * CPU idle support for Apple SoCs
 */

#include <linux/init.h>
#include <linux/cpuidle.h>
#include <linux/moduleparam.h>
#include <linux/sysfs.h>
#include <linux/cpu_pm.h>
#include <linux/instrumentation.h>
#include <linux/moduleparam.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <asm/cpuidle.h>
#include <asm/fpsimd.h>
#include <asm/apple_m1_pmu.h>
#include <asm/virt.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>

enum idle_state {
	STATE_WFI,
	STATE_RET,
	STATE_PWRDOWN,
	STATE_COUNT
};

/*
 * The retention state: the core powers down in its WFI, keeps its system
 * registers, SP and PC, and loses x0-x30 (and, assumed until tested, the
 * FP/SIMD registers). It is the state CPU PD enters by force; macOS idles
 * every core in it whenever its next timer is past 50 us.
 *
 * ret_mode is CYC_OVRD's WFI mode (bits 25:24) during the WFI: 3 forces
 * the retention, 0 leaves the choice to the core (macOS's idle mode,
 * inferred). Every other WFI in the kernel keeps m1n1's 2 (clock-gated).
 */
static bool ret_on;
module_param_named(ret, ret_on, bool, 0444);
MODULE_PARM_DESC(ret, "Enable the retention state on every CPU at boot");

static unsigned int ret_mode = 3;
module_param(ret_mode, uint, 0644);
MODULE_PARM_DESC(ret_mode, "CYC_OVRD WFI mode in the retention state: 3 (forced) or 0 (the core's choice)");

static unsigned int ret_latency_us = 10;
module_param(ret_latency_us, uint, 0444);
MODULE_PARM_DESC(ret_latency_us, "Exit latency of the retention state");

static unsigned int ret_residency_us = 500;
module_param(ret_residency_us, uint, 0444);
MODULE_PARM_DESC(ret_residency_us, "Target residency of the retention state");

asm(
	".pushsection .cpuidle.text, \"ax\"\n"
	".type apple_cpu_deep_wfi, @function\n"
	"apple_cpu_deep_wfi:\n"
		"str x30, [sp, #-16]!\n"
		"stp x28, x29, [sp, #-16]!\n"
		"stp x26, x27, [sp, #-16]!\n"
		"stp x24, x25, [sp, #-16]!\n"
		"stp x22, x23, [sp, #-16]!\n"
		"stp x20, x21, [sp, #-16]!\n"
		"stp x18, x19, [sp, #-16]!\n"

		"mrs x0, s3_5_c15_c5_0\n"
		"orr x0, x0, #(3L << 24)\n"
		"msr s3_5_c15_c5_0, x0\n"

	"1:\n"
		"dsb sy\n"
		"wfi\n"

		"mrs x0, ISR_EL1\n"
		"cbz x0, 1b\n"

		"mrs x0, s3_5_c15_c5_0\n"
		"bic x0, x0, #(1L << 24)\n"
		"msr s3_5_c15_c5_0, x0\n"

		"ldp x18, x19, [sp], #16\n"
		"ldp x20, x21, [sp], #16\n"
		"ldp x22, x23, [sp], #16\n"
		"ldp x24, x25, [sp], #16\n"
		"ldp x26, x27, [sp], #16\n"
		"ldp x28, x29, [sp], #16\n"
		"ldr x30, [sp], #16\n"

		"ret\n"
	".popsection\n"
);

void apple_cpu_deep_wfi(void);

/*
 * x0: the WFI mode (0 or 3). Returns nonzero if the core retained, i.e.
 * lost its general registers: x19 holds 1 across the WFI and a retention
 * zeroes it (XNU tests LR the same way).
 */
asm(
	".pushsection .cpuidle.text, \"ax\"\n"
	".type apple_cpu_ret_wfi, @function\n"
	"apple_cpu_ret_wfi:\n"
		"stp x29, x30, [sp, #-112]!\n"
		"mov x29, sp\n"
		"stp x18, x19, [sp, #16]\n"
		"stp x20, x21, [sp, #32]\n"
		"stp x22, x23, [sp, #48]\n"
		"stp x24, x25, [sp, #64]\n"
		"stp x26, x27, [sp, #80]\n"
		"str x28, [sp, #96]\n"

		"mrs x1, s3_5_c15_c5_0\n"
		"bic x1, x1, #(3 << 24)\n"
		"orr x1, x1, x0, lsl #24\n"
		"msr s3_5_c15_c5_0, x1\n"
		"isb\n"
		"mov x19, #1\n"
		/* [tr] FP marker */
		".arch_extension fp\n"
		"fmov d8, x19\n"

	"1:\n"
		"dsb sy\n"
		"wfi\n"

		"mrs x0, ISR_EL1\n"
		"cbz x0, 1b\n"

		"mrs x1, s3_5_c15_c5_0\n"
		"bic x1, x1, #(3 << 24)\n"
		"orr x1, x1, #(2 << 24)\n"
		"msr s3_5_c15_c5_0, x1\n"
		"isb\n"

		"eor x0, x19, #1\n"
		/* [tr] bit 1: d8 lost */
		"fmov x1, d8\n"
		"cmp x1, #1\n"
		"cset x1, ne\n"
		"orr x0, x0, x1, lsl #1\n"

		"ldr x28, [sp, #96]\n"
		"ldp x26, x27, [sp, #80]\n"
		"ldp x24, x25, [sp, #64]\n"
		"ldp x22, x23, [sp, #48]\n"
		"ldp x20, x21, [sp, #32]\n"
		"ldp x18, x19, [sp, #16]\n"
		"ldp x29, x30, [sp], #112\n"
		"ret\n"
	".size apple_cpu_ret_wfi, . - apple_cpu_ret_wfi\n"
	".popsection\n"
);

unsigned long apple_cpu_ret_wfi(unsigned long mode);

static __cpuidle int apple_enter_wfi(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	cpu_do_idle();
	return index;
}

/* [tr] what the retention kept, per CPU */
enum { TR_CNTKCTL, TR_VBAR, TR_TPIDR, TR_MDCR, TR_PMCR0, TR_PMCR1, TR_FPCR, TR_NREGS };
static const char * const tr_names[TR_NREGS] = {
	"cntkctl", "vbar", "tpidr", "mdcr_el2", "pmcr0", "pmcr1", "fpcr",
};
struct tr_stats {
	u64 entries, gpr_lost, fp_lost;
	u64 mismatch[TR_NREGS];
	u64 before[TR_NREGS], after[TR_NREGS];
};
static DEFINE_PER_CPU(struct tr_stats, tr_stats);

static __always_inline void tr_read(u64 *r)
{
	r[TR_CNTKCTL] = read_sysreg(cntkctl_el1);
	r[TR_VBAR] = read_sysreg(vbar_el1);
	r[TR_TPIDR] = is_kernel_in_hyp_mode() ? read_sysreg(tpidr_el2) : read_sysreg(tpidr_el1);
	r[TR_MDCR] = is_kernel_in_hyp_mode() ? read_sysreg(mdcr_el2) : 0;
	r[TR_PMCR0] = read_sysreg_s(SYS_IMP_APL_PMCR0_EL1);
	r[TR_PMCR1] = read_sysreg_s(SYS_IMP_APL_PMCR1_EL1);
	r[TR_FPCR] = read_sysreg_s(SYS_FPCR);
}

static __cpuidle int apple_enter_ret(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	unsigned long mode = READ_ONCE(ret_mode) ? 3 : 0;
	struct tr_stats *st = this_cpu_ptr(&tr_stats);
	u64 before[TR_NREGS], after[TR_NREGS];
	unsigned long lost;
	int i;

	/*
	 * Only the FP/SIMD registers need care: the CPU's FP owner is
	 * dropped so that the next task reloads its state. The system
	 * registers survive, so no other CPU PM notifier runs.
	 */
	instrumentation_begin();
	fpsimd_save_and_flush_cpu_state();
	instrumentation_end();

	ct_cpuidle_enter();
	tr_read(before);
	lost = apple_cpu_ret_wfi(mode);
	tr_read(after);
	ct_cpuidle_exit();

	st->entries++;
	st->gpr_lost += lost & 1;
	st->fp_lost += (lost >> 1) & 1;
	for (i = 0; i < TR_NREGS; i++) {
		if (before[i] != after[i]) {
			st->mismatch[i]++;
			st->before[i] = before[i];
			st->after[i] = after[i];
		}
	}

	return index;
}

static int tr_show(struct seq_file *m, void *v)
{
	int cpu, i;

	for_each_possible_cpu(cpu) {
		struct tr_stats *st = per_cpu_ptr(&tr_stats, cpu);

		seq_printf(m, "cpu%d entries %llu gpr_lost %llu fp_lost %llu",
			   cpu, st->entries, st->gpr_lost, st->fp_lost);
		for (i = 0; i < TR_NREGS; i++)
			if (st->mismatch[i])
				seq_printf(m, " %s %llu (%llx->%llx)", tr_names[i],
					   st->mismatch[i], st->before[i], st->after[i]);
		seq_putc(m, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tr);

static __cpuidle int apple_enter_idle(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	/*
	 * Deep WFI will clobber FP state, among other things.
	 * The CPU PM notifier will take care of saving that and anything else
	 * that needs to be notified of the CPU powering down.
	 */
	if (cpu_pm_enter())
		return -1;

	ct_cpuidle_enter();

	switch(index) {
	case STATE_PWRDOWN:
		apple_cpu_deep_wfi();
		break;
	default:
		WARN_ON(1);
		break;
	}

	ct_cpuidle_exit();

	cpu_pm_exit();

	return index;
}

static struct cpuidle_driver apple_idle_driver = {
	.name = "apple_idle",
	.owner = THIS_MODULE,
	.states = {
		[STATE_WFI] = {
			.enter			= apple_enter_wfi,
			.enter_s2idle		= apple_enter_wfi,
			.exit_latency		= 1,
			.target_residency	= 1,
			.power_usage            = UINT_MAX,
			.name			= "WFI",
			.desc			= "CPU clock-gated",
			.flags			= 0,
		},
		[STATE_RET] = {
			.enter			= apple_enter_ret,
			.power_usage		= 1,
			.name			= "RET",
			.desc			= "CPU retention",
			.flags			= CPUIDLE_FLAG_RCU_IDLE,
		},
		[STATE_PWRDOWN] = {
			.enter			= apple_enter_idle,
			.enter_s2idle		= apple_enter_idle,
			.exit_latency		= 10,
			.target_residency	= 10000,
			.power_usage            = 0,
			.name			= "CPU PD",
			.desc			= "CPU/cluster powered down",
			.flags			= CPUIDLE_FLAG_RCU_IDLE,
		},
	},
	.safe_state_index = STATE_WFI,
	.state_count = STATE_COUNT,
};

/*
 * [tr] The power-down state's target residency in us, settable at run time
 * (cpuidle_apple.tr_pd_residency_us): the governor reads it at each choice.
 */
static int tr_pd_residency_set(const char *val, const struct kernel_param *kp)
{
	struct cpuidle_state *s = &apple_idle_driver.states[STATE_PWRDOWN];
	unsigned int us;
	int ret;

	ret = kstrtouint(val, 0, &us);
	if (ret)
		return ret;
	if (us < s->exit_latency || us > 100000)
		return -EINVAL;
	WRITE_ONCE(s->target_residency, us);
	WRITE_ONCE(s->target_residency_ns, (s64)us * NSEC_PER_USEC);
	return 0;
}

static int tr_pd_residency_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%u\n",
			  READ_ONCE(apple_idle_driver.states[STATE_PWRDOWN].target_residency));
}

static const struct kernel_param_ops tr_pd_residency_ops = {
	.set = tr_pd_residency_set,
	.get = tr_pd_residency_get,
};
module_param_cb(tr_pd_residency_us, &tr_pd_residency_ops, NULL, 0644);

static int apple_cpuidle_probe(struct platform_device *pdev)
{
	struct cpuidle_state *ret = &apple_idle_driver.states[STATE_RET];

	ret->exit_latency = ret_latency_us;
	ret->target_residency = ret_residency_us;
	if (!ret_on)
		ret->flags |= CPUIDLE_FLAG_OFF;

	debugfs_create_file("ret_stats", 0444,
			    debugfs_create_dir("apple_cpuidle", NULL), NULL, &tr_fops);

	return cpuidle_register(&apple_idle_driver, NULL);
}

static struct platform_driver apple_cpuidle_driver = {
	.driver = {
		.name = "cpuidle-apple",
	},
	.probe = apple_cpuidle_probe,
};

static int __init apple_cpuidle_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&apple_cpuidle_driver);
	if (ret)
		return ret;

	if (!of_machine_is_compatible("apple,arm-platform"))
		return 0;

	if (!(of_machine_is_compatible("apple,t8103") ||
	      of_machine_is_compatible("apple,t8112") ||
	      of_machine_is_compatible("apple,t8122") ||
	      of_machine_is_compatible("apple,t6000") ||
	      of_machine_is_compatible("apple,t6001") ||
	      of_machine_is_compatible("apple,t6002") ||
	      of_machine_is_compatible("apple,t6020") ||
	      of_machine_is_compatible("apple,t6021") ||
	      of_machine_is_compatible("apple,t6022") ||
	      of_machine_is_compatible("apple,t6030") ||
	      of_machine_is_compatible("apple,t6031") ||
	      of_machine_is_compatible("apple,t6032") ||
	      of_machine_is_compatible("apple,t6034")))
		return 0;

	pdev = platform_device_register_simple("cpuidle-apple", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&apple_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(apple_cpuidle_init);
