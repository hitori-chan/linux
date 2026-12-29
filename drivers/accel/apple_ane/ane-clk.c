// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple Neural Engine driver: the engine's clock and voltage
 *
 * Copyright The Asahi Linux Contributors
 *
 * A PMGR block inside the engine's window has the engine's states: a table iBoot fills (a clock and
 * its voltages each) and one word, the state asked for in its low bits and the one in force above
 * them. The block raises the rail and changes the clock by itself. iBoot leaves state 0, the lowest.
 *
 * The word outlives the engine's power cluster, and the program that powers the cluster on waits for
 * state 0 without a time-out. So the word is back at 0, and read back, before ANE_SYS may go off. If it
 * does not come back, ANE_SYS stays on and the system does not sleep until the next boot.
 *
 * The state follows the engine's load as macOS's does (CLPC_273 0xfffffe0009f8f6ec): the share of the
 * time that calls are in flight, integrated against a target of 0.8. A client that keeps the engine
 * busy has the highest state after some 20 ms, and single calls, whose energy a higher state only
 * raises, run at the lowest. 4 ms after the last call the state is 0.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "ane.h"

#define ANE_CLK_WORD		0x1869000
#define ANE_CLK_ASKED		GENMASK(3, 0)
#define ANE_CLK_NOW		GENMASK(7, 4)
#define ANE_CLK_BUSY		BIT(30)
#define ANE_CLK_ON		BIT(31)
/* what the cluster's power-up program waits to see gone (AON_273 0x2a145da00) */
#define ANE_CLK_AWAY		(ANE_CLK_BUSY | ANE_CLK_NOW)
/* a state's row: +0 its clock, +8 and +0xc its voltages; iBoot fills the rows past the last with state 0's */
#define ANE_CLK_ROW(s)		(0x1869100 + 0x40 * (s))
#define ANE_CLK_ROW_DIV		GENMASK(4, 0)	/* less one */
#define ANE_CLK_ROW_MUL		GENMASK(16, 8)	/* of 12 MHz */
#define ANE_CLK_ROW_CODE	GENMASK(7, 0)	/* the rail's voltage, the logic's and the SRAM's */
/* as the kext waits before its next change (ApplePMGR_273 0xfffffe0009bf409c) */
#define ANE_CLK_TIMEOUT_US	8000

/*
 * 1,260 MHz of 2,364: macOS holds the states above under limits this driver does not have, the die's
 * heat and the power manager's budgets
 */
#define ANE_CLK_TOP		2

/*
 * What the Mac draws more with the engine always busy at each state, in mW: the thermal zone shares
 * the system's watts (t6034-j514m.dts). Estimates, from the voltages and state 0's measured 1.8 W
 */
static const u16 ane_clk_mw[ANE_CLK_TOP + 1] = { 1800, 3000, 4200 };

#define ANE_CLK_PERIOD_MS	4
#define ANE_CLK_IDLE_NS		(4 * NSEC_PER_MSEC)
/*
 * the effort, ANE_CLK_FULL the highest state's: gains of 2.35 up and 0.5 down for 10 ms of the busy
 * time's error. It goes a quarter past that, so that one slack period does not cost a state
 */
#define ANE_CLK_FULL		(1 << 16)
#define ANE_CLK_EFFORT_MAX	(ANE_CLK_FULL + ANE_CLK_FULL / 4)
#define ANE_CLK_GAIN_UP		154010
#define ANE_CLK_GAIN_DOWN	32768

static unsigned int clock;

static u32 ane_clk_read(struct apple_ane *ane)
{
	return readl(ane_reg(ane, ANE_CLK_WORD));
}

static bool ane_clk_at(u32 word, unsigned int state)
{
	return !(word & ANE_CLK_BUSY) && FIELD_GET(ANE_CLK_NOW, word) == state;
}

/*
 * The block holds a change open, or a state that is not the driver's: another write, or a cut of its
 * power, could leave the engine's cluster off for good. ANE_SYS stays on till the next boot, held by its
 * domain's own device and by the DART, which the module's removal does not detach.
 */
static void ane_clk_stick(struct apple_ane *ane, u32 word, unsigned int state)
{
	struct ane_clk *clk = &ane->clk;
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(ane->dev);
	struct device *dart = NULL;

	clk->stuck = true;
	clk->up = false;
	dev_err(ane->dev, "the clock's word is %#x at state %u, %u asked: no change more, and no system sleep till the next boot\n",
		word, clk->state, state);
	ane_sys_hold(ane);
	if (fwspec)
		dart = bus_find_device_by_fwnode(&platform_bus_type, fwspec->iommu_fwnode);
	if (dart)
		pm_runtime_get_noresume(dart);
	/* the refusal of a system sleep is the module's (ane_pm_notify) */
	__module_get(THIS_MODULE);
}

/* Under clk.lock, with ANE_SYS on */
static int ane_clk_set(struct apple_ane *ane, unsigned int state)
{
	struct ane_clk *clk = &ane->clk;
	u32 word;
	int ret;

	ret = read_poll_timeout(ane_clk_read, word, !(word & ANE_CLK_BUSY), 10, ANE_CLK_TIMEOUT_US, false, ane);
	if (ret || !(word & ANE_CLK_ON) || !ane_clk_at(word, clk->state) ||
	    FIELD_GET(ANE_CLK_ASKED, word) != clk->state)
		goto stuck;
	if (state == clk->state)
		return 0;
	writel((word & ~ANE_CLK_ASKED) | state, ane_reg(ane, ANE_CLK_WORD));
	ret = read_poll_timeout(ane_clk_read, word, ane_clk_at(word, state), 10, ANE_CLK_TIMEOUT_US, false, ane);
	if (ret)
		goto stuck;
	clk->state = state;
	clk->changes++;
	return 0;

stuck:
	ane_clk_stick(ane, word, state);
	return -EIO;
}

/* The states this machine's table has: clocks that rise, voltages that do not fall */
static void ane_clk_table(struct apple_ane *ane)
{
	struct ane_clk *clk = &ane->clk;
	unsigned int s, code = 0, sram = 0;

	for (s = 0; s < ANE_CLK_STATES; s++) {
		u32 row = readl(ane_reg(ane, ANE_CLK_ROW(s)));
		u32 c = FIELD_GET(ANE_CLK_ROW_CODE, readl(ane_reg(ane, ANE_CLK_ROW(s) + 8)));
		u32 r = FIELD_GET(ANE_CLK_ROW_CODE, readl(ane_reg(ane, ANE_CLK_ROW(s) + 0xc)));
		u32 mhz = 12 * FIELD_GET(ANE_CLK_ROW_MUL, row) / (FIELD_GET(ANE_CLK_ROW_DIV, row) + 1);

		if (!c || c < code || !r || r < sram || !mhz || (s && mhz <= clk->mhz[s - 1]))
			break;
		clk->mhz[s] = mhz;
		code = c;
		sram = r;
	}
	clk->states = s;
}

/* With the engine's domains just on. Its word is the wake program's or iBoot's: state 0 */
void ane_clk_begin(struct apple_ane *ane)
{
	struct ane_clk *clk = &ane->clk;
	u32 word;

	mutex_lock(&clk->lock);
	if (clk->stuck)
		goto out;
	clk->state = 0;
	clk->effort = 0;
	read_poll_timeout(ane_clk_read, word, !(word & ANE_CLK_BUSY), 10, ANE_CLK_TIMEOUT_US, false, ane);
	if (word & (ANE_CLK_AWAY | ANE_CLK_ASKED)) {
		ane_clk_stick(ane, word, 0);
		goto out;
	}
	if (!(word & ANE_CLK_ON)) {
		dev_warn_once(ane->dev, "the clock's word is %#x: the lowest clock alone\n", word);
		goto out;
	}
	if (!clk->states)
		ane_clk_table(ane);
	clk->up = clk->states > 1;
	spin_lock(&ane->job_lock);
	clk->parked = true;
	spin_unlock(&ane->job_lock);
out:
	mutex_unlock(&clk->lock);
}

/* Before the engine's domains go off, ANE_SYS held on by the caller */
void ane_clk_end(struct apple_ane *ane)
{
	struct ane_clk *clk = &ane->clk;

	mutex_lock(&clk->lock);
	/* read even where the driver left it at 0 */
	if (clk->up)
		ane_clk_set(ane, 0);
	clk->up = false;
	mutex_unlock(&clk->lock);
	cancel_delayed_work_sync(&clk->work);
}

/* Under job_lock, at each change of the calls in flight */
void ane_clk_load(struct apple_ane *ane)
{
	struct ane_clk *clk = &ane->clk;
	bool busy = !list_empty(&ane->inflight);
	ktime_t now;

	/* a load that was here a moment ago has its state at once, another waits to be one */
	if (busy && clk->parked && READ_ONCE(clock) && READ_ONCE(clk->hot) < ANE_CLK_TOP) {
		clk->parked = false;
		queue_delayed_work(system_highpri_wq, &clk->work,
				   READ_ONCE(clk->effort) ? 0 : msecs_to_jiffies(ANE_CLK_PERIOD_MS));
	}
	if (busy == clk->busy)
		return;
	now = ktime_get();
	if (!busy)
		clk->busy_ns += ktime_to_ns(ktime_sub(now, clk->since));
	clk->since = now;
	clk->busy = busy;
}

static void ane_clk_work(struct work_struct *w)
{
	struct ane_clk *clk = container_of(to_delayed_work(w), struct ane_clk, work);
	struct apple_ane *ane = container_of(clk, struct apple_ane, clk);
	unsigned int top, state;
	s64 dt, err, ns, idle;
	ktime_t now;
	bool busy, parked;

	mutex_lock(&clk->lock);
	if (!clk->up)
		goto out;
	top = min3(READ_ONCE(clock), clk->states - 1, ANE_CLK_TOP - READ_ONCE(clk->hot));

	spin_lock(&ane->job_lock);
	now = ktime_get();
	busy = clk->busy;
	ns = clk->busy_ns;
	idle = ktime_to_ns(ktime_sub(now, clk->since));
	/* the next call queues this again */
	clk->parked = !top || (!busy && idle >= ANE_CLK_IDLE_NS);
	parked = clk->parked;
	spin_unlock(&ane->job_lock);
	if (busy) {
		ns += idle;
		idle = 0;
	}

	dt = clamp_t(s64, ktime_to_ns(ktime_sub(now, clk->at)), 0, NSEC_PER_SEC);
	err = min(ns - clk->seen_ns, dt) - div_s64(4 * dt, 5);
	clk->at = now;
	clk->seen_ns = ns;
	err = div_s64(err * (err > 0 ? ANE_CLK_GAIN_UP : ANE_CLK_GAIN_DOWN), 10 * NSEC_PER_MSEC);
	WRITE_ONCE(clk->effort, clamp_t(s64, clk->effort + err, 0, ANE_CLK_EFFORT_MAX));

	state = parked ? 0 : min(clk->effort * top / ANE_CLK_FULL, top);
	if (state != clk->state && ane_clk_set(ane, state))
		goto out;
	if (!parked)
		queue_delayed_work(system_highpri_wq, &clk->work, msecs_to_jiffies(ANE_CLK_PERIOD_MS));
out:
	mutex_unlock(&clk->lock);
}

/*
 * The engine as a cooling device: state N takes the highest N clock states away. The sampler lowers
 * the clock at its next run; an idle engine is at the lowest already
 */
static int ane_cool_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = ANE_CLK_TOP;
	return 0;
}

static int ane_cool_get(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct ane_clk *clk = cdev->devdata;

	*state = READ_ONCE(clk->hot);
	return 0;
}

static int ane_cool_set(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct ane_clk *clk = cdev->devdata;

	if (state > ANE_CLK_TOP)
		return -EINVAL;
	WRITE_ONCE(clk->hot, state);
	return 0;
}

/* The share of the time since the last look that calls were in flight, at the state in force */
static int ane_cool_request(struct thermal_cooling_device *cdev, u32 *mw)
{
	struct ane_clk *clk = cdev->devdata;
	struct apple_ane *ane = container_of(clk, struct apple_ane, clk);
	u64 ns, ran;
	ktime_t now;
	s64 dt;

	spin_lock(&ane->job_lock);
	now = ktime_get();
	ns = clk->busy_ns;
	if (clk->busy)
		ns += ktime_to_ns(ktime_sub(now, clk->since));
	dt = ktime_to_ns(ktime_sub(now, clk->cool_at));
	ran = ns - clk->cool_ns;
	clk->cool_at = now;
	clk->cool_ns = ns;
	spin_unlock(&ane->job_lock);

	*mw = 0;
	if (dt > 0)
		*mw = mul_u64_u64_div_u64(min_t(u64, ran, dt), ane_clk_mw[min(READ_ONCE(clk->state), ANE_CLK_TOP)], dt);
	return 0;
}

static int ane_cool_state2power(struct thermal_cooling_device *cdev, unsigned long state, u32 *mw)
{
	if (state > ANE_CLK_TOP)
		return -EINVAL;
	*mw = ane_clk_mw[ANE_CLK_TOP - state];
	return 0;
}

static int ane_cool_power2state(struct thermal_cooling_device *cdev, u32 mw, unsigned long *state)
{
	unsigned int s;

	for (s = 0; s < ANE_CLK_TOP && ane_clk_mw[ANE_CLK_TOP - s] > mw; s++)
		;
	*state = s;
	return 0;
}

static const struct thermal_cooling_device_ops ane_cool_ops = {
	.get_max_state = ane_cool_max,
	.get_cur_state = ane_cool_get,
	.set_cur_state = ane_cool_set,
	.get_requested_power = ane_cool_request,
	.state2power = ane_cool_state2power,
	.power2state = ane_cool_power2state,
};

/* The engine that the device tree gives to a thermal zone, from its probe to its removal */
static struct apple_ane *ane_cool_engine;
static DEFINE_MUTEX(ane_cool_lock);

/*
 * Under ane_cool_lock. The case's zone shares its watts by weight alone, asked for or not: an engine that
 * stays at its lowest clock is no part of it, or the GPU and the CPUs would lose the engine's share
 */
static void ane_cool_update(void)
{
	struct apple_ane *ane = ane_cool_engine;
	struct thermal_cooling_device *cdev;

	if (!ane || !clock == !ane->clk.cdev)
		return;
	if (!clock) {
		thermal_cooling_device_unregister(ane->clk.cdev);
		ane->clk.cdev = NULL;
		WRITE_ONCE(ane->clk.hot, 0);
		return;
	}
	cdev = thermal_of_cooling_device_register(ane->dev->of_node, 0, "apple-ane", &ane->clk,
						  &ane_cool_ops);
	if (IS_ERR(cdev))
		dev_warn(ane->dev, "no cooling device: %pe\n", cdev);
	else
		ane->clk.cdev = cdev;
}

/* The probe's last step */
void ane_clk_cool(struct apple_ane *ane)
{
	if (!of_property_present(ane->dev->of_node, "#cooling-cells"))
		return;
	mutex_lock(&ane_cool_lock);
	ane_cool_engine = ane;
	ane_cool_update();
	mutex_unlock(&ane_cool_lock);
}

/* The removal's first */
void ane_clk_uncool(struct apple_ane *ane)
{
	mutex_lock(&ane_cool_lock);
	if (ane_cool_engine == ane) {
		ane_cool_engine = NULL;
		if (ane->clk.cdev)
			thermal_cooling_device_unregister(ane->clk.cdev);
		ane->clk.cdev = NULL;
	}
	mutex_unlock(&ane_cool_lock);
}

static int ane_clk_param_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&ane_cool_lock);
	ret = param_set_uint(val, kp);
	if (!ret)
		ane_cool_update();
	mutex_unlock(&ane_cool_lock);
	return ret;
}

static const struct kernel_param_ops ane_clk_param_ops = {
	.set = ane_clk_param_set,
	.get = param_get_uint,
};
module_param_cb(clock, &ane_clk_param_ops, &clock, 0644);
MODULE_PARM_DESC(clock, "The engine's highest clock state, up to 2 (0, the default: the lowest clock alone)");

static int ane_clk_show(struct seq_file *m, void *unused)
{
	struct apple_ane *ane = m->private;
	struct ane_clk *clk = &ane->clk;
	unsigned int s;

	mutex_lock(&clk->lock);
	seq_printf(m, "state %u changes %u effort %u%% busy %llu us%s%s\n", clk->state, clk->changes,
		   clk->effort * 100 / ANE_CLK_FULL, div_u64(READ_ONCE(clk->busy_ns), NSEC_PER_USEC),
		   clk->up ? "" : " off", clk->stuck ? " stuck" : "");
	if (clk->up || clk->stuck)
		seq_printf(m, "word %#x\n", ane_clk_read(ane));
	seq_puts(m, "MHz");
	for (s = 0; s < clk->states; s++)
		seq_printf(m, " %u", clk->mhz[s]);
	seq_puts(m, "\n");
	mutex_unlock(&clk->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ane_clk);

void ane_clk_debugfs(struct apple_ane *ane)
{
	debugfs_create_file("clock", 0400, ane->debugfs, ane, &ane_clk_fops);
}

/* With no call left; a boot that failed has cancelled nothing */
void ane_clk_fini(struct apple_ane *ane)
{
	cancel_delayed_work_sync(&ane->clk.work);
}

int ane_clk_init(struct apple_ane *ane)
{
	INIT_DELAYED_WORK(&ane->clk.work, ane_clk_work);
	return devm_mutex_init(ane->dev, &ane->clk.lock);
}
