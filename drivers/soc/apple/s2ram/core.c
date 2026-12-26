// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034
 *
 * The drivers stop their blocks in their sleep callbacks, and the CPU hotplug
 * parks every CPU but the boot one. What is left is here, in one order: what no
 * driver has goes down, the PMP and the SMC are told, the power words, the
 * clusters and the clocks go, and one register (the S2R timer) starts the
 * always-on engine, which takes the SoC's power and leaves the memory in
 * self-refresh.
 *
 * A wake source brings the boot CPU back through its reset vector to m1n1, which
 * jumps to cpu_resume. The engine and iBoot's code have the fabric and the
 * memory up by then, and nothing else: here all that was on is on again before
 * the first driver runs. The drivers see pm_resume_via_firmware().
 *
 * The order is macOS's (IOCPUSleepKernel and _PE_cpu_machine_quiesce, rda
 * KC_PMGR_273). The entry can be given up until s2r_down() begins, never after.
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/suspend.h>

#include <asm/arch_timer.h>
#include <asm/suspend.h>

#include "internal.h"

/* apple_s2ram=off: only s2idle, as on every other Apple SoC */
static bool s2r_enabled = true;
core_param(apple_s2ram, s2r_enabled, bool, 0444);

/*
 * macOS lets VDD_CIO go for a sleep unless a USB-C port's always-on part is on at
 * slpa (syncVddCioState, rda AppleT6031PMGR_273 0xfffffe0009fb9c64). Here a port
 * with a cable is on when pmVC is computed, in the late suspend, and off at the
 * commit. With this the ports go off first and pmVC is what they then ask for.
 */
static bool cio_off;
core_param(apple_s2ram_cio_off, cio_off, bool, 0644);

/*
 * The SoC's watchdog is the way back from an entry or a wake that hangs: armed in
 * ->begin, stopped right before the commit, and armed again first of all at the
 * wake, by m1n1 and then here. In between the SMC stands in for it, below.
 */
#define WD0_CTRL		0x0c
#define WD1_CUR_TIME		0x10
#define WD1_BITE_TIME		0x14
#define WD1_CTRL		0x1c
#define WD1_CTRL_RESET_EN	BIT(2)
#define WD1_SECONDS		170

static void __iomem *wdt;
static u32 wd1_bite, wd1_was[2];
static bool wd1_armed;

/*
 * The SMC's watchdog of the AP (the ADT's wdt, reg 2 and 3). Once a second the SMC
 * resets the SoC if the system counter's seconds have reached the deadline word
 * (rda t603xsmc_273 0x1c150), whatever state the SoC is in. 0 is no deadline.
 *
 * With APWD_ENGINES it also hears the engines: each of their programs sets the
 * deadline 10 s ahead as it starts and 0 as it ends (0x1c1c4). That is macOS's way
 * (AppleARMWatchdogTimer's enableReconfigWatchdogMonitoring, 0xfffffe0008d18aa4):
 * the deadline of the commit ends with the engine's first program, and none runs
 * while the SoC sleeps, however long that is.
 *
 * A sleep that an alarm ends soon needs no such limit: there the engines are not
 * heard, and one deadline after the alarm stands until the wake takes it back. It
 * covers what macOS's way leaves open too, a sleep that its alarm does not end and
 * the time from the engine's last program to m1n1's watchdog.
 */
#define APWD_DEADLINE		0x0
#define APWD_CONFIG		0x4
#define APWD_CONFIG_BYTE	GENMASK(7, 0)
#define APWD_ENGINES		BIT(2)
/* else the SMC reads the PMGR's words for its log first, off as they may be */
#define APWD_NO_LOG		BIT(3)
#define APWD_COMMIT_S		10
/* over the 60 s that WD2 gives a program of the wake: the boot stage tells them apart */
#define APWD_ALARM_S		90
#define APWD_ALARM_MAX_S	3600

/*
 * [tr] apple_s2ram_dead, for the next sleep alone, whole or refused:
 *  4 as if no alarm were set: the engines move the deadline, as in a lid's sleep
 *  8 WD1 left armed over the commit, 30 s from there: a reset if it counts while the SoC is off
 * 32 the wake hangs once WD1 is armed again, with 20 s: a reset
 */
static unsigned int s2r_dead;
core_param(apple_s2ram_dead, s2r_dead, uint, 0644);

static u32 apwd_was;
static u32 alarm_at;	/* in the counter's seconds, 0 for none that is soon */

/* The least time from the SMC's answer to the commit: macOS's on this SoC */
#define SMC_SLEEP_US		50000

static const char * const block_names[] = {
	[APPLE_S2RAM_ANS] = "the ANS",
	[APPLE_S2RAM_DCP] = "the DCP",
	[APPLE_S2RAM_GPU] = "the GPU",
	[APPLE_S2RAM_PCIE] = "PCIe",
	[APPLE_S2RAM_SEP] = "the SEP",
};

static unsigned long blocks_stopped;
static const struct apple_s2ram_smc_ops *smc_ops;
static void *smc_data;
static u32 smc_event;
static bool last_step;

/*
 * [tr] apple_s2ram_sep: the SEP's SLEEP sent from ->prepare_late, after the noirq phase, and the
 * entry then given up whatever it answers. 0 off; 1 as the noirq phase leaves the SoC; first on
 * again: 2 the pins' domain, 3 the pins' and the ANS's, 4 every word genpd took. The SEP sleeps, or
 * is lost, until a restart: one arm a boot.
 */
static unsigned int sep_arm;
core_param(apple_s2ram_sep, sep_arm, uint, 0644);

static unsigned int sep_arm_now;
static int (*sep_sleep)(void *sep);
static void *sep_data;

static const char *note_first;
static unsigned int notes;

static u32 cntfrq;
static u64 wake_cnt;

/* CNTFRQ may not be back at the wake */
u64 s2r_ticks(unsigned int us)
{
	return div_u64((u64)us * cntfrq, USEC_PER_SEC);
}

/* Until (@r & @mask) == @val, @us at most. The last value read */
u32 s2r_poll(void __iomem *r, u32 mask, u32 val, unsigned int us)
{
	u64 start = __arch_counter_get_cntvct(), ticks = s2r_ticks(us);
	bool late;
	u32 v;

	do {
		late = __arch_counter_get_cntvct() - start >= ticks;
		v = readl(r);
	} while ((v & mask) != val && !late);
	return v;
}

/*
 * A step of the way down that got no answer. Nothing can be given up there and no
 * console has a line out before the power goes, so the wake's log has the first.
 */
void s2r_note(const char *what)
{
	if (!notes++)
		note_first = what;
}

void apple_s2ram_stopped(enum apple_s2ram_block block)
{
	set_bit(block, &blocks_stopped);
}
EXPORT_SYMBOL_GPL(apple_s2ram_stopped);

bool apple_s2ram_sep_late(int (*sleep)(void *sep), void *sep)
{
	if (!sep_arm_now)
		return false;
	sep_data = sep;
	sep_sleep = sleep;
	return true;
}
EXPORT_SYMBOL_GPL(apple_s2ram_sep_late);

/* [tr] every CPU up, interrupts on: the SEP's driver waits as in its late suspend */
static int sep_ladder(void)
{
	u64 start;
	int ret;

	s2r_tr_words(sep_arm_now);
	start = __arch_counter_get_cntvct();
	ret = sep_sleep(sep_data);
	pr_info("[tr] arm %u: SLEEP after the noirq phase: %s (%d) after %llu us\n", sep_arm_now,
		ret ? "NOT ASLEEP" : "ASLEEP", ret,
		div_u64((__arch_counter_get_cntvct() - start) * USEC_PER_SEC, cntfrq));
	return -ECANCELED;
}

void apple_s2ram_set_smc(const struct apple_s2ram_smc_ops *ops, void *smc)
{
	smc_data = smc;
	smc_ops = ops;
}
EXPORT_SYMBOL_GPL(apple_s2ram_set_smc);

/* In the last step nobody looks for a wakeup any more: an alarm of ours ends the sleep */
void apple_s2ram_event(u32 event)
{
	if (!READ_ONCE(smc_event))
		WRITE_ONCE(smc_event, event);
	if (!READ_ONCE(last_step))
		pm_system_wakeup();
}
EXPORT_SYMBOL_GPL(apple_s2ram_event);

unsigned int apple_s2ram_awake_ms(void)
{
	if (!wake_cnt)
		return UINT_MAX;
	return min_t(u64, div_u64((__arch_counter_get_cntvct() - wake_cnt) * MSEC_PER_SEC, cntfrq),
		     UINT_MAX);
}
EXPORT_SYMBOL_GPL(apple_s2ram_awake_ms);

static void wd1_arm(void)
{
	writel_relaxed(0, wdt + WD1_CUR_TIME);
	writel_relaxed(wd1_bite, wdt + WD1_BITE_TIME);
	writel(WD1_CTRL_RESET_EN, wdt + WD1_CTRL);
}

/*
 * To its driver, after its resume. One in use that has started it with its own
 * time, and it is not ours any more: the bite time tells. Else as it was.
 */
static void wd1_give_back(void)
{
	if (!wd1_armed)
		return;
	wd1_armed = false;
	if (readl(wdt + WD1_BITE_TIME) != wd1_bite)
		return;
	writel_relaxed(wd1_was[1], wdt + WD1_CTRL);
	writel_relaxed(0, wdt + WD1_CUR_TIME);
	writel(wd1_was[0], wdt + WD1_BITE_TIME);
}

/* [tr] WD0 to WD2's counts, the system counter in ms, WD1's control and bite time */
static u32 tr_wd[2][6];

static void tr_wd_look(u32 *v)
{
	unsigned int i;

	for (i = 0; i < 3; i++)
		v[i] = readl(wdt + 0x10 * i);
	v[3] = div_u64(__arch_counter_get_cntvct() * MSEC_PER_SEC, cntfrq);
	v[4] = readl(wdt + WD1_CTRL);
	v[5] = readl(wdt + WD1_BITE_TIME);
}

static u32 tr_wd1_bite(unsigned int seconds)
{
	return wd1_bite / WD1_SECONDS * seconds;
}

/* The clock of the SMC's deadline */
static u32 cnt_seconds(void)
{
	return div_u64(__arch_counter_get_cntvct(), cntfrq);
}

static void alarm_look(void)
{
	u32 in = s2r_alarm_in();

	alarm_at = in && in <= APWD_ALARM_MAX_S ? cnt_seconds() + in : 0;
	if (s2r_dead & 4) /* [tr] */
		alarm_at = 0;
}

static void apwd_arm(void)
{
	void __iomem *config = s2r_reg(S2R_APWD, APWD_CONFIG);

	apwd_was = readl(config);
	if (alarm_at) {
		s2r_rmw(config, APWD_CONFIG_BYTE, APWD_NO_LOG);
		writel(alarm_at + APWD_ALARM_S, s2r_reg(S2R_APWD, APWD_DEADLINE));
	} else {
		s2r_rmw(config, APWD_CONFIG_BYTE, APWD_NO_LOG | APWD_ENGINES);
		writel(cnt_seconds() + APWD_COMMIT_S, s2r_reg(S2R_APWD, APWD_DEADLINE));
	}
}

/* The engines unheard first: the clusters' run again before the wake is over */
static void apwd_stop(void)
{
	writel(apwd_was, s2r_reg(S2R_APWD, APWD_CONFIG));
	writel(0, s2r_reg(S2R_APWD, APWD_DEADLINE));
}

static int s2r_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM;
}

/* Before anything sleeps: what would hang the last step or the wake refuses the sleep */
static int s2r_begin(suspend_state_t state)
{
	int ret;

	blocks_stopped = 0;
	smc_event = 0;
	last_step = false;
	notes = 0;
	wake_cnt = 0;
	sep_arm_now = READ_ONCE(sep_arm);
	sep_sleep = NULL;

	/* ahead of the devices' suspend: one that hangs there is a reset too */
	wd1_was[0] = readl_relaxed(wdt + WD1_BITE_TIME);
	wd1_was[1] = readl_relaxed(wdt + WD1_CTRL);
	wd1_armed = true;
	wd1_arm();

	if (!s2r_cpus_online()) {
		pr_err("no suspend to RAM: it needs every CPU online\n");
		return -EBUSY;
	}
	if (apple_s2ram_pmp_lost() || apple_s2ram_pcie_lost()) {
		pr_err("no suspend to RAM: the last one took %s, which did not come back\n",
		       apple_s2ram_pmp_lost() ? "the PMP" : "PCIe");
		return -EBUSY;
	}
	ret = s2r_pmp_begin();
	if (ret)
		return ret;
	s2r_pwrgate_on();
	ret = s2r_pins_save();
	if (ret) {
		pr_err("no suspend to RAM: the pins' power domain is off\n");
		return ret;
	}
	pm_set_suspend_via_firmware();
	return 0;
}

static int s2r_prepare(void)
{
	s2r_cpu_prepare();
	/* its whole time again after the devices' suspend */
	wd1_arm();
	if (sep_arm_now)
		s2r_tr_note();
	return 0;
}

/* The last place that can give it up for a driver's sake, the CPUs still up */
static int s2r_prepare_late(void)
{
	unsigned int i;

	if (sep_arm_now) {
		if (sep_sleep)
			return sep_ladder();
		pr_err("[tr] arm %u: no SEP to sleep\n", sep_arm_now);
		return -ECANCELED;
	}

	for (i = 0; i < APPLE_S2RAM_NR_BLOCKS; i++) {
		if (!test_bit(i, &blocks_stopped)) {
			pr_err("no suspend to RAM: %s was not stopped\n", block_names[i]);
			return -EBUSY;
		}
	}
	if (!smc_ops || !s2r_pmp_ready()) {
		pr_err("no suspend to RAM: %s is not ready for it\n",
		       smc_ops ? "the PMP" : "the SMC");
		return -EBUSY;
	}
	return 0;
}

/* The way down, on the boot CPU alone. Nothing returns from it */
static int s2r_down(unsigned long unused)
{
	u32 vdd_cio = 0;
	u64 smc_told;

	WRITE_ONCE(last_step, true);
	s2r_spmi_ack();
	s2r_cpu_boot_slot();
	writel(0, wdt + WD1_CUR_TIME);
	s2r_clusters_save();
	s2r_alarm_keep();
	alarm_look();

	/* what needs the PMP's answer, then the PMP */
	s2r_autos_on();
	s2r_spmi_quiet();
	s2r_panel_off();
	s2r_volman_ack();
	s2r_audio_clocks_park();
	s2r_display_off();
	s2r_pmp_withdraw();
	s2r_sio_stop();
	s2r_pmp_sleep();

	/* the SMC: an event since ->enter's look is in its mailbox now */
	if (cio_off) {
		s2r_usb_off();
		vdd_cio = apple_s2ram_vdd_cio();
	}
	if (smc_ops->ap_sleeps(smc_data, vdd_cio))
		s2r_note("the SMC");
	if (READ_ONCE(smc_event)) {
		s2r_alarm_soon();
		alarm_look();
	}
	smc_told = __arch_counter_get_cntvct();

	/* the other CPUs and all that is left of the blocks */
	s2r_clusters_cut();
	s2r_pcie_off();
	writel(0, wdt + WD0_CTRL);
	s2r_cache_off();
	s2r_sep_disable();
	s2r_pmp_request(0);
	s2r_acc_quiet(S2R_CLUSTER_P0);
	s2r_pmp_request(0);
	s2r_tvms_off();
	s2r_perf_low();
	s2r_afr_off();
	s2r_clusters_off();
	s2r_display_clusters_off();
	s2r_dpe_off();
	s2r_clocks_park();
	s2r_keepalive_off();

	while (__arch_counter_get_cntvct() - smc_told < s2r_ticks(SMC_SLEEP_US))
		cpu_relax();

	/* only what is always on is touched from here */
	s2r_errors_mask();
	s2r_last_words_off();
	s2r_wake_mask_set();
	apple_aic_mask_all();
	s2r_spmi_ack();
	apwd_arm();
	tr_wd_look(tr_wd[0]); /* [tr] */
	if (s2r_dead & 8) { /* [tr] */
		writel(0, wdt + WD1_CUR_TIME);
		writel(tr_wd1_bite(30), wdt + WD1_BITE_TIME);
	} else {
		writel(0, wdt + WD1_CTRL);
	}
	s2r_commit();
}

/* The way up, still alone and with interrupts off, before any syscore op's resume */
static void s2r_up(void)
{
	wake_cnt = __arch_counter_get_cntvct();
	tr_wd_look(tr_wd[1]); /* [tr] */
	pm_set_resume_via_firmware();
	s2r_pmp_taken();
	s2r_pcie_taken();
	wd1_arm();
	apwd_stop();
	if (s2r_dead & 32) { /* [tr] */
		writel(tr_wd1_bite(20), wdt + WD1_BITE_TIME);
		for (;;)
			cpu_relax();
	}

	s2r_ps_back();
	s2r_wake_look();
	s2r_spmi_ack();
	s2r_pins_back();
	apple_aic_restore();
	s2r_clocks_back();
	s2r_afr_back();
	s2r_sep_enable();
	s2r_dpe_back();
	if (s2r_pmp_powered())
		s2r_perf_back();
	s2r_keepalive_back();
	s2r_spmi_back();
	s2r_alarm_back();
	s2r_audio_clocks_back();
	s2r_cache_counters_back();
	s2r_clusters_back();
	s2r_cache_on();
	s2r_wake_mask_back();
	s2r_cpus_lost();
}

/*
 * The last look for an event, with interrupts off and everything still up. The
 * SMC's mailbox is read, which makes one of its events a wakeup; an alarm is left
 * to its driver. Anything later stays pending in its block and ends the sleep.
 */
static bool s2r_event_pending(void)
{
	bool rang = false;

	s2r_wake_look();
	smc_ops->poll(smc_data);
	if (!pm_wakeup_pending()) {
		rang = s2r_alarm_rang();
		if (!rang)
			return false;
	}
	if (smc_event)
		pr_info("no suspend to RAM: an event came first, %#x from the SMC\n", smc_event);
	else
		pr_info("no suspend to RAM: %s came first\n", rang ? "an alarm" : "a wakeup");
	s2r_wake_print("up at that time:");
	return true;
}

static int s2r_enter(suspend_state_t state)
{
	int ret;

	if (s2r_event_pending())
		return -EBUSY;
	if (s2r_dead) /* [tr] */
		pr_warn("[tr] dead %u, the alarm in %u s\n", s2r_dead, s2r_alarm_in());
	s2r_ps_save();
	apple_aic_save();
	ret = cpu_suspend(0, s2r_down);
	if (ret)
		return ret;
	s2r_up();
	s2r_wake_print("woken by");
	pr_info("[tr] apwd: config %#x before, %s; WD0 %u -> %u, WD1 %u -> %u, WD2 %u -> %u ticks in %u ms; WD1 woke with control %#x, bite %u\n",
		apwd_was, alarm_at ? "one deadline" : "the engines'", tr_wd[0][0], tr_wd[1][0],
		tr_wd[0][1], tr_wd[1][1], tr_wd[0][2], tr_wd[1][2], tr_wd[1][3] - tr_wd[0][3],
		tr_wd[1][4], tr_wd[1][5]);
	if (notes)
		pr_warn("%u steps of the last sleep got no answer, the first: %s\n", notes,
			note_first);
	return 0;
}

/* The CPUs are up: the watchdog's whole time again for the devices' resume */
static void s2r_finish(void)
{
	if (wd1_armed)
		wd1_arm();
}

static void s2r_end(void)
{
	wd1_give_back();
	s2r_dead = 0;	/* [tr] */
}

static const struct platform_suspend_ops s2r_ops = {
	.valid = s2r_valid,
	.begin = s2r_begin,
	.prepare = s2r_prepare,
	.prepare_late = s2r_prepare_late,
	.enter = s2r_enter,
	.finish = s2r_finish,
	.end = s2r_end,
};

static int __init s2r_wdt_init(void)
{
	struct device_node *dn = of_find_compatible_node(NULL, NULL, "apple,t8103-wdt");
	unsigned long rate = 0;
	struct clk *clk;

	if (!dn)
		return -ENODEV;
	clk = of_clk_get(dn, 0);
	if (!IS_ERR(clk)) {
		rate = clk_get_rate(clk);
		clk_put(clk);
	}
	if (rate)
		wdt = of_iomap(dn, 0);
	of_node_put(dn);
	if (!wdt)
		return -ENODEV;
	/* odd, as no whole number of seconds is: another's bite time tells itself apart */
	wd1_bite = min_t(u64, (u64)rate * WD1_SECONDS, U32_MAX) | 1;
	return 0;
}

/*
 * The SMC on before the PMP's CPU runs, and after it on the way down, as macOS
 * has them (Wake 800 and 610). Both sleep in the same phases and no other link
 * joins them. Nothing of runtime PM.
 */
static int __init s2r_link_init(void)
{
	static const char * const nodes[] = { "apple,t6000-pmp-v2", "apple,t8103-smc" };
	struct platform_device *pdev[2] = {};
	unsigned int i;
	int ret = -ENODEV;

	for (i = 0; i < ARRAY_SIZE(nodes); i++) {
		struct device_node *dn = of_find_compatible_node(NULL, NULL, nodes[i]);

		pdev[i] = dn ? of_find_device_by_node(dn) : NULL;
		of_node_put(dn);
	}
	if (pdev[0] && pdev[1] &&
	    device_link_add(&pdev[0]->dev, &pdev[1]->dev, DL_FLAG_STATELESS))
		ret = 0;
	for (i = 0; i < ARRAY_SIZE(pdev); i++)
		if (pdev[i])
			platform_device_put(pdev[i]);
	return ret;
}

static int __init s2r_init(void)
{
	const char *missing;

	if (!s2r_enabled || !of_machine_is_compatible("apple,t6034"))
		return 0;

	cntfrq = arch_timer_get_cntfrq();
	if (s2r_wdt_init())
		missing = "watchdog";
	else if (s2r_cpu_init())
		missing = "release address of the boot CPU from m1n1";
	else if (s2r_link_init())
		missing = "PMP or SMC";
	else if (s2r_map() || s2r_ps_init() || apple_aic_sleep_init())
		missing = "memory or interrupt controller";
	else
		missing = NULL;
	if (missing) {
		pr_info("no suspend to RAM: no %s\n", missing);
		return 0;
	}
	suspend_set_ops(&s2r_ops);
	return 0;
}
late_initcall(s2r_init);
