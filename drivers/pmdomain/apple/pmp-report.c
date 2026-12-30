// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMP power state reporting driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/sched/topology.h>
#include <linux/slab.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/s2ram.h>
#include <asm/sysreg.h>
#include "pmgr-pwrstate.h"

#define PMP_REPORT_READY 0x1
/* an entry's second half, its last write's time from bit 10 up (_readPTD, ApplePMGR_273 0xfffffe0009c280d8) */
#define PMP_ENTRY_STAMP 8
#define PMP_STAMP_SHIFT 10
#define PMP_REPORT_ONLINE_TIMEOUT_US (60 * USEC_PER_SEC)

#define PMP_DVFS_VALID BIT_ULL(61)
#define PMP_DVFS_DCS GENMASK_ULL(51, 48)
#define PMP_DVFS_FAB GENMASK_ULL(35, 32)
#define PMP_DVFS_OWN GENMASK_ULL(4, 0)

struct apple_pmp_report_offsets {
	u32 tgt_read;
	u32 tgt_write;
	u32 actual;
	u32 status;
	/*
	 * The kernel boots the PMP itself (t6034): a request made before it
	 * is online waits for it, except the always-on ones, which must be
	 * in place before it starts.
	 */
	bool wait_online;
	/* the entries carry the time of their last write: apple_pmp_report_withdraw() */
	bool stamped;
	/* SOC-DEV-DVFS's write map: a device's DCS and fabric level floor */
	u32 dvfs_write;
};

struct apple_pmp_report {
	struct device *dev;
	const struct apple_pmp_report_offsets *offsets;
	void __iomem *base;
	spinlock_t lock;
	struct apple_pmp_floor *floor;
	struct list_head entries;	/* grows at their probes, none in a system sleep */
	u64 requests;	/* the requests' word as last written: apple_pmp_report_write_locked() */
	u64 asked;	/* the requests of apple_pmp_report_ask() */
};

/* The one whose PMP the kernel boots, and starts again after a suspend to RAM */
static struct apple_pmp_report *apple_pmp_report_own __maybe_unused;

/*
 * The CPU's DRAM and fabric floor (SOC-DEV-DVFS PACC0 and PACC1): macOS's
 * CLPC raises the P clusters' DCS and fabric floors for their work, and the
 * PMP applies a cluster's floor only while the cluster is up, so a floor
 * left up costs little at idle. The PMP takes the P clusters' floors only
 * with their power requests (macOS's restoreACC), which their always-on
 * report entries give. With the PMGR's keepalive a P core's lone DRAM miss
 * takes 105 ns at the top levels against 290. Under a load the top levels
 * cost about 1.5 W, and DCS 3 with FAB 1 about 0.5 W for 95 % of the top's
 * bandwidth and xz faster for less energy than no floor, so the floor
 * climbs a ladder. The stall policy
 * reads, on each P core busy for PMP_FLOOR_BUSY_PCT of a period, the
 * memory-stall counters CLPC reads (the first three of the always-on six,
 * configured as CLPC's configure<0u>(true) does): the first level when the
 * three stalled for PMP_FLOOR_STALL_PCT of its cycles, the top one when the
 * third did for PMP_FLOOR_DRAM_PCT, DRAM's latency (a pointer chase counts
 * 94 % of its cycles in the third, a dict walk 41 %, a stream 15 %; xz 6 % in
 * the third and 18 % in all three; a spin none), or the first for
 * PMP_FLOOR_QUEUE_PCT, the bandwidth (ten readers 55-62 % at every level, one
 * reader 1-5 %, xz -T8 4-5 %). The load policy takes the top level for
 * any busy P core. A level comes down after PMP_FLOOR_HOLD periods that ask
 * for less. The E cores move the E cluster's floor (EACC0) the same way,
 * from their own counters, when the DT names it, up to floor_e's level: with
 * the keepalive an E core's lone DRAM miss takes 363 ns without a floor
 * (macOS 392), 152 at the first level and 116 at the top, and xz on an E core
 * runs 15 % faster for the same energy at the first, 20 % faster for 25 % more
 * energy at the top. An E core counts only when busy for PMP_FLOOR_E_BUSY_PCT of
 * a period (floor_e_busy): a real-time video decode, in bursts on the E cores,
 * held the floor up 70 % of the time at 50 % for no speed, and 1 % at 90 %,
 * where xz and a reader keep it all their run.
 *
 * The clpc policy is CLPC's own (NormalThreadGroup::runController and
 * updateStallControllers): for each side, a PI controller on the first and
 * third counters' share of the cycles picks the DCS level, one on the first
 * and second's the fabric's, with CLPC's defaults, which this Mac's ADT
 * leaves. The error is the largest of the cores' shares less the target,
 * and the integral moves by the error times a gain for each 10 ms, its
 * up-gain or its down-gain by the error's sign, between 0 and 1. A level is
 * the highest whose threshold the integral reaches, the thresholds being
 * the midpoints between the domain's rates. CLPC weights a thread group's
 * share by its energy per instruction, which Linux does not know; here a
 * core's is weighted by its busy share of the period, from the cores busy
 * for PMP_FLOOR_CLPC_BUSY_PCT of it.
 *
 * A policy runs every PMP_FLOOR_PERIOD_MS. While the floor is down it runs
 * on a deferrable timer, which no idle CPU wakes for, and each CPU has a
 * deferrable timer of its own, its watch, pinned to it: firing only while
 * its CPU is awake, it moves an overdue run onto that CPU. A core that
 * starts a load is so seen within a period or two however long the CPU that
 * ran the policy last sleeps, as CLPC, which the scheduler's callouts run on
 * the busy core, sees it within 10 ms.
 */
#define PMP_FLOOR_PERIOD_MS 20
#define PMP_FLOOR_HOLD 5
#define PMP_FLOOR_BUSY_PCT 50
#define PMP_FLOOR_E_BUSY_PCT 90
#define PMP_FLOOR_STALL_PCT 10
#define PMP_FLOOR_DRAM_PCT 25
#define PMP_FLOOR_QUEUE_PCT 40
#define PMP_FLOOR_CLPC_BUSY_PCT 10
#define PMP_FLOOR_MAX_DEVS 3
#define PMP_FLOOR_MAX_LEVELS 2

#define AON_CPU_MSTALL_CTL0 sys_reg(3, 1, 15, 0, 3)
#define AON_CPU_MSTALL_CTL1 sys_reg(3, 1, 15, 1, 3)
#define AON_CPU_MSTALL_CTL2 sys_reg(3, 1, 15, 2, 3)
#define AON_CPU_MSTALL_CTR(n) sys_reg(3, 1, 15, 8 + (n), 3)

enum { FLOOR_OFF, FLOOR_LOAD, FLOOR_STALL, FLOOR_ALWAYS, FLOOR_CLPC };
static const char *const apple_pmp_floor_names[] = { "off", "load", "stall", "always", "clpc" };
static int floor_policy = FLOOR_STALL;
static unsigned int floor_e = 1;
static unsigned int floor_paced = 1;
static bool apple_pmp_paced;
static unsigned int floor_e_busy = PMP_FLOOR_E_BUSY_PCT;
static unsigned int floor_stall = PMP_FLOOR_STALL_PCT;
static unsigned int floor_dram = PMP_FLOOR_DRAM_PCT;
static unsigned int floor_queue = PMP_FLOOR_QUEUE_PCT;

struct apple_pmp_mstall {
	u64 all;	/* counters 0-2 */
	u64 queue;	/* counter 0 */
	u64 dram;	/* counter 2 */
};

/* the P clusters' floors, moved by the P cores, and the E cluster's, by the E cores */
enum { FLOOR_P, FLOOR_E, FLOOR_SIDES };

/* the clpc policy's controllers: DCS from counters 0 and 2, the fabric from 0 and 1 */
enum { CLPC_DCS, CLPC_FAB, CLPC_NCTL };

/*
 * CLPC's defaults, in 16.16 as its tunables are: {mem,soc}-cpu-stall-ratio-
 * {target,ki-up,ki-down}-{p,e} (kp none)
 */
static const struct {
	u32 target, ki_up, ki_down;
} apple_pmp_clpc_pi[FLOOR_SIDES][CLPC_NCTL] = {
	[FLOOR_P] = { { 0x148, 0x320000, 0xa0000 }, { 0x148, 0x320000, 0xa0000 } },
	[FLOOR_E] = { { 0x4ccd, 0x8000, 0xa0000 }, { 0x4ccd, 0xa0000, 0x320000 } },
};

/* the domains' rates, as CLPC::init sets them */
static const u16 apple_pmp_clpc_dcs_rate[] = { 767, 1533, 2133, 2733, 3200 };
static const u16 apple_pmp_clpc_fab_rate[] = { 534, 800, 1068 };

struct apple_pmp_floor_side {
	u32 dev[PMP_FLOOR_MAX_DEVS];
	unsigned int ndev, level, quiet;
	u64 cur;		/* the value written */
	u64 m[CLPC_NCTL];	/* the period's largest weighted share, 2^-24 */
	s64 x[CLPC_NCTL];	/* the integral, 0 to 2^24 */
};

struct apple_pmp_floor {
	struct apple_pmp_report *rep;
	struct delayed_work poll;	/* deferrable: no wakeups while the floor is down */
	struct delayed_work drop;	/* not deferrable: the floor comes down in an idle system */
	struct mutex lock;
	u64 val[PMP_FLOOR_MAX_LEVELS + 1];	/* [0]: no floor */
	u8 dcs[PMP_FLOOR_MAX_LEVELS + 1], fab[PMP_FLOOR_MAX_LEVELS + 1];
	u64 last_ns;
	struct apple_pmp_floor_side side[FLOOR_SIDES];
	unsigned int nlevel;
	bool online;
	bool suspended;
	unsigned long due;	/* the next run's time, in jiffies: an earlier one does nothing */
	u64 *idle, *wall;
	struct apple_pmp_mstall *stall;
	int cpuhp;
};

static struct apple_pmp_floor *apple_pmp_floor;
/* the pointer's publication and removal against a parameter's kick */
static DEFINE_MUTEX(apple_pmp_floor_param_lock);
static DEFINE_PER_CPU(struct timer_list, apple_pmp_floor_watch);

static void apple_pmp_floor_write(struct apple_pmp_floor *fl, int s, u64 val)
{
	struct apple_pmp_floor_side *sd = &fl->side[s];
	unsigned int i;

	if (sd->cur == val)
		return;
	sd->cur = val;
	for (i = 0; i < sd->ndev; i++)
		writeq(val, fl->rep->base + fl->rep->offsets->dvfs_write + 8 * sd->dev[i]);
}

/* the highest level side S's cores can ask for */
static unsigned int apple_pmp_floor_top(const struct apple_pmp_floor *fl, int s)
{
	if (s == FLOOR_E)
		return min(floor_e, fl->nlevel);
	return READ_ONCE(apple_pmp_paced) ? min(READ_ONCE(floor_paced), fl->nlevel) : fl->nlevel;
}

static void apple_pmp_floor_set(struct apple_pmp_floor *fl, int s, unsigned int level)
{
	if (s == FLOOR_E)
		level = min(level, floor_e);
	fl->side[s].level = level;
	apple_pmp_floor_write(fl, s, fl->val[level]);
}

static void apple_pmp_floor_set_all(struct apple_pmp_floor *fl, unsigned int level)
{
	int s;

	for (s = 0; s < FLOOR_SIDES; s++) {
		memset(fl->side[s].x, 0, sizeof(fl->side[s].x));
		apple_pmp_floor_set(fl, s, level);
	}
}

/* the highest level whose threshold V (2^-24) reaches: the midpoints between the N rates R */
static unsigned int apple_pmp_clpc_level(const u16 *r, unsigned int n, s64 v)
{
	/* twice the scale's ends: half a step below the first rate, above the last */
	s64 lo = max(2 * r[0] - (r[1] - r[0]), 0), span = 2 * r[n - 1] + (r[n - 1] - r[n - 2]) - lo;
	unsigned int i;

	for (i = 1; i < n; i++)
		if (v * span < ((s64)r[i - 1] + r[i] - lo) << 24)
			break;
	return i - 1;
}

/* one side's controllers over DT_US of elapsed time, and the floor they ask for */
static void apple_pmp_clpc_step(struct apple_pmp_floor *fl, int s, u64 dt_us)
{
	struct apple_pmp_floor_side *sd = &fl->side[s];
	unsigned int top = apple_pmp_floor_top(fl, s), dcs, fab;
	int c;

	for (c = 0; c < CLPC_NCTL; c++) {
		s64 err = (s64)sd->m[c] - ((s64)apple_pmp_clpc_pi[s][c].target << 8);
		u32 ki = err > 0 ? apple_pmp_clpc_pi[s][c].ki_up : apple_pmp_clpc_pi[s][c].ki_down;

		/* a gain is per 10 ms, as CLPC's setGainProperty makes it */
		sd->x[c] = clamp(sd->x[c] + div_s64((err * ki >> 16) * (s64)dt_us, 10 * USEC_PER_MSEC),
				 0LL, 1LL << 24);
	}
	dcs = min_t(unsigned int, fl->dcs[top],
		    apple_pmp_clpc_level(apple_pmp_clpc_dcs_rate, ARRAY_SIZE(apple_pmp_clpc_dcs_rate),
					 sd->x[CLPC_DCS]));
	fab = min_t(unsigned int, fl->fab[top],
		    apple_pmp_clpc_level(apple_pmp_clpc_fab_rate, ARRAY_SIZE(apple_pmp_clpc_fab_rate),
					 sd->x[CLPC_FAB]));
	apple_pmp_floor_write(fl, s, dcs || fab ? PMP_DVFS_VALID | FIELD_PREP(PMP_DVFS_DCS, dcs) |
					      FIELD_PREP(PMP_DVFS_FAB, fab) : 0);
}

/* configure<0u>(true), in its order: the enables, then each selector's half */
static int apple_pmp_mstall_on(unsigned int cpu)
{
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL0, GENMASK_ULL(31, 0), 3);
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL0, GENMASK_ULL(63, 32), 0xC7847ULL << 32);
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL1, GENMASK_ULL(31, 0), 0xC7841);
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL1, GENMASK_ULL(63, 32), 0x805ULL << 32);
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL2, GENMASK_ULL(31, 0), 0x80D);
	sysreg_clear_set_s(AON_CPU_MSTALL_CTL2, GENMASK_ULL(63, 32), 0x815ULL << 32);
	isb();
	return 0;
}

static void apple_pmp_mstall_again(void *unused)
{
	apple_pmp_mstall_on(smp_processor_id());
}

static void apple_pmp_mstall_read(void *info)
{
	struct apple_pmp_mstall *st = info;

	st->queue = read_sysreg_s(AON_CPU_MSTALL_CTR(0)) & GENMASK_ULL(47, 0);
	st->dram = read_sysreg_s(AON_CPU_MSTALL_CTR(2)) & GENMASK_ULL(47, 0);
	st->all = st->queue + (read_sysreg_s(AON_CPU_MSTALL_CTR(1)) & GENMASK_ULL(47, 0)) +
		  st->dram;
}

/* the level each side's cores ask for: 0 none, 1 to fl->nlevel */
static void apple_pmp_floor_want(struct apple_pmp_floor *fl, unsigned int *want)
{
	unsigned int busy;
	int cpu, s;

	for (s = 0; s < FLOOR_SIDES; s++) {
		want[s] = 0;
		memset(fl->side[s].m, 0, sizeof(fl->side[s].m));
	}
	for_each_possible_cpu(cpu) {
		u64 wall, idle = get_cpu_idle_time(cpu, &wall, 0);
		u64 dw = wall - fl->wall[cpu], di = idle - fl->idle[cpu], cycles, da, dq, dd;
		struct apple_pmp_mstall st, *prev = &fl->stall[cpu];

		s = arch_scale_cpu_capacity(cpu) == SCHED_CAPACITY_SCALE ? FLOOR_P : FLOOR_E;
		if (floor_policy == FLOOR_CLPC)
			busy = PMP_FLOOR_CLPC_BUSY_PCT;
		else
			busy = s == FLOOR_E ? floor_e_busy : PMP_FLOOR_BUSY_PCT;
		fl->idle[cpu] = idle;
		fl->wall[cpu] = wall;
		if (!cpu_online(cpu) || !fl->side[s].ndev ||
		    !dw || dw <= di || (dw - di) * 100 < dw * busy) {
			/* the next busy period's count starts over */
			prev->all = U64_MAX;
			continue;
		}
		if (floor_policy != FLOOR_STALL && floor_policy != FLOOR_CLPC) {
			want[s] = fl->nlevel;
			continue;
		}
		/* the core is busy, so awake: its own counters, read on it */
		if (smp_call_function_single(cpu, apple_pmp_mstall_read, &st, 1))
			continue;
		cycles = (dw - di) * cpufreq_quick_get(cpu) / USEC_PER_MSEC;
		da = st.all - prev->all;
		dq = st.queue - prev->queue;
		dd = st.dram - prev->dram;
		/* sums of 48-bit counters: a wrap reads as a negative count */
		if (floor_policy == FLOOR_CLPC) {
			if (prev->all != U64_MAX && (s64)da > 0 && (s64)dq >= 0 && (s64)dd >= 0 &&
			    da >= dd && cycles) {
				struct apple_pmp_floor_side *sd = &fl->side[s];
				u64 n[CLPC_NCTL] = { [CLPC_DCS] = dq + dd, [CLPC_FAB] = da - dd };
				int c;

				for (c = 0; c < CLPC_NCTL; c++)
					sd->m[c] = max(sd->m[c], mul_u64_u64_div_u64(
						mul_u64_u64_div_u64(n[c], 1ULL << 24, cycles), dw - di, dw));
			}
		} else if (prev->all != U64_MAX && (s64)da > 0 && (s64)dq >= 0 && (s64)dd >= 0 &&
			   cycles) {
			/* no cycles (no cpufreq policy for the CPU yet): every share would read as over */
			if (dd * 100 >= cycles * READ_ONCE(floor_dram) ||
			    dq * 100 >= cycles * READ_ONCE(floor_queue))
				want[s] = fl->nlevel;
			else if (da * 100 >= cycles * READ_ONCE(floor_stall))
				want[s] = max(want[s], 1U);
		}
		*prev = st;
	}
}

/* the next run, DW's, in DELAY */
static void apple_pmp_floor_again(struct apple_pmp_floor *fl, struct delayed_work *dw,
				  unsigned long delay)
{
	WRITE_ONCE(fl->due, jiffies + delay);
	mod_delayed_work(system_percpu_wq, dw, delay);
}

static void apple_pmp_floor_run(struct apple_pmp_floor *fl)
{
	struct apple_pmp_report *rep = fl->rep;
	unsigned long period = msecs_to_jiffies(PMP_FLOOR_PERIOD_MS);
	unsigned int want[FLOOR_SIDES];
	bool up = false;
	u64 now, dt;
	int s;

	mutex_lock(&fl->lock);
	/* suspended, or a second run queued for the time of one done */
	if (fl->suspended || time_before(jiffies, fl->due))
		goto out;
	if (!fl->online) {
		if (!(readq(rep->base + rep->offsets->status) & PMP_REPORT_READY)) {
			apple_pmp_floor_again(fl, &fl->poll, msecs_to_jiffies(100));
			goto out;
		}
		fl->online = true;
	}

	apple_pmp_floor_want(fl, want);
	now = ktime_get_ns();
	dt = min(now - fl->last_ns, (u64)NSEC_PER_SEC);
	fl->last_ns = now;
	if (floor_policy == FLOOR_OFF || floor_policy == FLOOR_ALWAYS) {
		apple_pmp_floor_set_all(fl, floor_policy == FLOOR_ALWAYS ? fl->nlevel : 0);
		goto out;	/* polled again only when the policy changes */
	}
	if (floor_policy == FLOOR_CLPC) {
		for (s = 0; s < FLOOR_SIDES; s++) {
			apple_pmp_clpc_step(fl, s, div_u64(dt, NSEC_PER_USEC));
			fl->side[s].level = 0;
			fl->side[s].quiet = 0;
			up |= fl->side[s].cur != 0;
		}
		apple_pmp_floor_again(fl, up ? &fl->drop : &fl->poll, period);
		goto out;
	}
	for (s = 0; s < FLOOR_SIDES; s++) {
		struct apple_pmp_floor_side *sd = &fl->side[s];

		want[s] = min(want[s], apple_pmp_floor_top(fl, s));
		if (want[s] >= sd->level || ++sd->quiet >= PMP_FLOOR_HOLD) {
			sd->quiet = 0;
			apple_pmp_floor_set(fl, s, want[s]);
		}
		up |= sd->level;
	}
	apple_pmp_floor_again(fl, up ? &fl->drop : &fl->poll, period);
out:
	mutex_unlock(&fl->lock);
}

static void apple_pmp_floor_poll(struct work_struct *work)
{
	apple_pmp_floor_run(container_of(to_delayed_work(work), struct apple_pmp_floor, poll));
}

static void apple_pmp_floor_drop(struct work_struct *work)
{
	apple_pmp_floor_run(container_of(to_delayed_work(work), struct apple_pmp_floor, drop));
}

static void apple_pmp_floor_kick(struct apple_pmp_floor *fl)
{
	cancel_delayed_work_sync(&fl->poll);
	cancel_delayed_work_sync(&fl->drop);
	WRITE_ONCE(fl->due, jiffies);
	schedule_delayed_work(&fl->poll, 0);
}

/* a CPU's watch: an overdue run moves onto this CPU, which is awake */
static void apple_pmp_floor_watch_fn(struct timer_list *t)
{
	struct apple_pmp_floor *fl = READ_ONCE(apple_pmp_floor);
	int policy = READ_ONCE(floor_policy);

	if (fl && !READ_ONCE(fl->suspended) && policy != FLOOR_OFF && policy != FLOOR_ALWAYS &&
	    time_after(jiffies, READ_ONCE(fl->due)))
		mod_delayed_work_on(smp_processor_id(), system_percpu_wq, &fl->poll, 0);
	mod_timer(t, jiffies + msecs_to_jiffies(PMP_FLOOR_PERIOD_MS));
}

/* a CPU coming online: its stall counters and its watch */
static int apple_pmp_floor_cpu_up(unsigned int cpu)
{
	struct timer_list *t = per_cpu_ptr(&apple_pmp_floor_watch, cpu);

	apple_pmp_mstall_on(cpu);
	t->expires = jiffies + msecs_to_jiffies(PMP_FLOOR_PERIOD_MS);
	add_timer_on(t, cpu);
	return 0;
}

static int apple_pmp_floor_cpu_down(unsigned int cpu)
{
	timer_delete_sync(per_cpu_ptr(&apple_pmp_floor_watch, cpu));
	return 0;
}

/* a parameter's change, taken by a run at once: not after the floor's removal cancelled its runs */
static void apple_pmp_floor_param_kick(void)
{
	mutex_lock(&apple_pmp_floor_param_lock);
	if (apple_pmp_floor)
		apple_pmp_floor_kick(apple_pmp_floor);
	mutex_unlock(&apple_pmp_floor_param_lock);
}

static int apple_pmp_floor_param_set(const char *val, const struct kernel_param *kp)
{
	int i = sysfs_match_string(apple_pmp_floor_names, val);

	if (i < 0)
		return i;
	floor_policy = i;
	apple_pmp_floor_param_kick();
	return 0;
}

static int apple_pmp_floor_param_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", apple_pmp_floor_names[floor_policy]);
}

static const struct kernel_param_ops apple_pmp_floor_param_ops = {
	.set = apple_pmp_floor_param_set,
	.get = apple_pmp_floor_param_get,
};
module_param_cb(floor, &apple_pmp_floor_param_ops, NULL, 0644);
MODULE_PARM_DESC(floor, "the CPU's DRAM and fabric floor: off, load (the top level for the P cores' busy time), stall (a level by their memory stalls), always (the top), clpc (macOS's controllers on the stalls)");

static int apple_pmp_floor_e_set(const char *val, const struct kernel_param *kp)
{
	unsigned int n;
	int ret = kstrtouint(val, 0, &n);

	if (ret)
		return ret;
	if (n > PMP_FLOOR_MAX_LEVELS)
		return -EINVAL;
	floor_e = n;
	apple_pmp_floor_param_kick();
	return 0;
}

static int apple_pmp_floor_paced_set(const char *val, const struct kernel_param *kp)
{
	return param_set_uint_minmax(val, kp, 0, PMP_FLOOR_MAX_LEVELS);
}

static const struct kernel_param_ops apple_pmp_floor_e_ops = {
	.set = apple_pmp_floor_e_set,
	.get = param_get_uint,
};
module_param_cb(floor_e, &apple_pmp_floor_e_ops, &floor_e, 0644);
MODULE_PARM_DESC(floor_e, "the E cluster's highest floor level, 0 for none");

static const struct kernel_param_ops apple_pmp_floor_paced_ops = {
	.set = apple_pmp_floor_paced_set,
	.get = param_get_uint,
};
module_param_cb(floor_paced, &apple_pmp_floor_paced_ops, &floor_paced, 0644);
MODULE_PARM_DESC(floor_paced, "the highest floor level the P clusters' cores ask for while a program keeps a pace of its own (drm/asahi), 0 for none");
/* a share in percent: past 100 means nothing, and a product with a busy core's cycles could wrap */
static int apple_pmp_floor_pct_set(const char *val, const struct kernel_param *kp)
{
	return param_set_uint_minmax(val, kp, 0, 100);
}

static const struct kernel_param_ops apple_pmp_floor_pct_ops = {
	.set = apple_pmp_floor_pct_set,
	.get = param_get_uint,
};
module_param_cb(floor_e_busy, &apple_pmp_floor_pct_ops, &floor_e_busy, 0644);
MODULE_PARM_DESC(floor_e_busy, "the share of a period, in percent, an E core is busy before its stalls count");
module_param_cb(floor_stall, &apple_pmp_floor_pct_ops, &floor_stall, 0644);
MODULE_PARM_DESC(floor_stall, "the stall policy's first level: the share of a busy core's cycles, in percent, its first three stall counters reach");
module_param_cb(floor_dram, &apple_pmp_floor_pct_ops, &floor_dram, 0644);
MODULE_PARM_DESC(floor_dram, "the stall policy's top level: the share, in percent, its third counter (DRAM's latency) reaches");
module_param_cb(floor_queue, &apple_pmp_floor_pct_ops, &floor_queue, 0644);
MODULE_PARM_DESC(floor_queue, "the stall policy's top level: the share, in percent, its first counter (the bandwidth) reaches");

/*
 * drm/asahi: the program that submits keeps a pace of its own under a ceiling on
 * the GPU's or the CPU's clocks, and its threads have room: their memory stalls
 * cost no picture. The P clusters' cores then ask for floor_paced at most, by
 * every policy but always; a floor above it goes after PMP_FLOOR_HOLD periods.
 */
void apple_pmp_report_paced(bool paced)
{
	WRITE_ONCE(apple_pmp_paced, paced);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_paced);

static void apple_pmp_floor_remove(void *data)
{
	struct apple_pmp_floor *fl = data;

	mutex_lock(&apple_pmp_floor_param_lock);
	WRITE_ONCE(apple_pmp_floor, NULL);
	mutex_unlock(&apple_pmp_floor_param_lock);
	/* the watches first: one may queue a run */
	if (fl->cpuhp > 0)
		cpuhp_remove_state(fl->cpuhp);
	cancel_delayed_work_sync(&fl->poll);
	cancel_delayed_work_sync(&fl->drop);
	apple_pmp_floor_set_all(fl, 0);
}

static int apple_pmp_floor_init(struct apple_pmp_report *rep)
{
	struct device *dev = rep->dev;
	static const char *const prop[FLOOR_SIDES] = {
		"apple,dvfs-floor-devices", "apple,dvfs-floor-e-devices",
	};
	struct apple_pmp_floor *fl;
	u32 lv[2 * PMP_FLOOR_MAX_LEVELS];
	int ret, n, i, s, cpu;

	if (!of_property_present(dev->of_node, prop[FLOOR_P]))
		return 0;
	if (!rep->offsets->dvfs_write)
		return -EINVAL;
	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;
	for (s = 0; s < FLOOR_SIDES; s++) {
		struct apple_pmp_floor_side *sd = &fl->side[s];

		n = of_property_count_u32_elems(dev->of_node, prop[s]);
		if (n == -EINVAL)
			continue;
		if (n < 1 || n > PMP_FLOOR_MAX_DEVS)
			return -EINVAL;
		sd->ndev = n;
		ret = of_property_read_u32_array(dev->of_node, prop[s], sd->dev, n);
		if (ret)
			return ret;
		for (i = 0; i < n; i++)
			if (sd->dev[i] > 2)
				return -EINVAL;
	}

	/* (DCS, FAB) pairs, the lowest first */
	n = of_property_count_u32_elems(dev->of_node, "apple,dvfs-floor-levels");
	if (n < 2 || n > ARRAY_SIZE(lv) || n % 2)
		return -EINVAL;
	ret = of_property_read_u32_array(dev->of_node, "apple,dvfs-floor-levels", lv, n);
	if (ret)
		return ret;
	fl->nlevel = n / 2;
	for (i = 0; i < fl->nlevel; i++) {
		if (lv[2 * i] > 4 || lv[2 * i + 1] > 2)
			return -EINVAL;
		fl->val[i + 1] = PMP_DVFS_VALID | FIELD_PREP(PMP_DVFS_DCS, lv[2 * i]) |
				 FIELD_PREP(PMP_DVFS_FAB, lv[2 * i + 1]);
		fl->dcs[i + 1] = lv[2 * i];
		fl->fab[i + 1] = lv[2 * i + 1];
	}

	fl->idle = devm_kcalloc(dev, nr_cpu_ids, sizeof(*fl->idle), GFP_KERNEL);
	fl->wall = devm_kcalloc(dev, nr_cpu_ids, sizeof(*fl->wall), GFP_KERNEL);
	fl->stall = devm_kcalloc(dev, nr_cpu_ids, sizeof(*fl->stall), GFP_KERNEL);
	if (!fl->idle || !fl->wall || !fl->stall)
		return -ENOMEM;
	fl->rep = rep;
	mutex_init(&fl->lock);
	INIT_DEFERRABLE_WORK(&fl->poll, apple_pmp_floor_poll);
	INIT_DELAYED_WORK(&fl->drop, apple_pmp_floor_drop);
	fl->due = jiffies;
	for_each_possible_cpu(cpu)
		timer_setup(per_cpu_ptr(&apple_pmp_floor_watch, cpu), apple_pmp_floor_watch_fn,
			    TIMER_DEFERRABLE | TIMER_PINNED);

	/* each CPU's stall counters and watch, as each comes online */
	fl->cpuhp = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "pmp_report:mstall",
				      apple_pmp_floor_cpu_up, apple_pmp_floor_cpu_down);

	rep->floor = fl;
	ret = devm_add_action_or_reset(dev, apple_pmp_floor_remove, fl);
	if (ret)
		return ret;
	/* the floor whole before a watch, which reads it unlocked, sees it */
	mutex_lock(&apple_pmp_floor_param_lock);
	smp_store_release(&apple_pmp_floor, fl);
	mutex_unlock(&apple_pmp_floor_param_lock);
	schedule_delayed_work(&fl->poll, 0);
	return 0;
}

static int apple_pmp_report_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_pmp_report *rep;
	int ret;

	rep = devm_kzalloc(dev, sizeof(*rep), GFP_KERNEL);
	if (!rep)
		return -ENOMEM;

	spin_lock_init(&rep->lock);
	INIT_LIST_HEAD(&rep->entries);
	rep->dev = dev;
	rep->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rep->base))
		return PTR_ERR(rep->base);
	rep->offsets = of_device_get_match_data(dev);
	dev_set_drvdata(dev, rep);
	/* The floor is a performance setting: without it the domains still work. */
	ret = apple_pmp_floor_init(rep);
	if (ret)
		dev_warn(dev, "no DVFS floor: %d\n", ret);
	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create child devices\n");

	if (rep->offsets->wait_online)
		apple_pmp_report_own = rep;
	return 0;
}

static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x = {
	.tgt_read = 0xf80,
	.tgt_write = 0x107c0,
	.actual = 0x1000,
	.status = 0x10,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t602x = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.actual = 0x2080,
	.status = 0x10,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030 = {
	.tgt_read = 0x1180,
	.tgt_write = 0x108c0,
	.actual = 0x11c0,
	.status = 0x10,
};

/* t6031/t6034 keep the t602x offsets; the kernel boots their PMP itself. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t6031 = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.actual = 0x2080,
	.status = 0x10,
	.wait_online = true,
	.stamped = true,
	.dvfs_write = 0x11080,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t8112 = {
	.tgt_read = 0xa00,
	.tgt_write = 0x10500,
	.actual = 0xa40,
	.status = 0x10,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t8122 = {
	.tgt_read = 0x1000,
	.tgt_write = 0x10800,
	.actual = 0x1080,
	.status = 0x10,
};

static const struct of_device_id apple_pmp_report_of_match[] = {
	{ .compatible = "apple,t6000-pmp-v2-report", .data = &apple_pmp_offsets_t600x },
	{ .compatible = "apple,t6020-pmp-v2-report", .data = &apple_pmp_offsets_t602x },
	{ .compatible = "apple,t6030-pmp-v2-report", .data = &apple_pmp_offsets_t6030 },
	{ .compatible = "apple,t6031-pmp-v2-report", .data = &apple_pmp_offsets_t6031 },
	{ .compatible = "apple,t8112-pmp-v2-report", .data = &apple_pmp_offsets_t8112 },
	{ .compatible = "apple,t8122-pmp-v2-report", .data = &apple_pmp_offsets_t8122 },
	{}
};

static void apple_pmp_report_note_used(struct apple_pmp_report *rep);

/* Through system sleep the floor is down, as CLPC's is. */
static int apple_pmp_report_suspend(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct apple_pmp_floor *fl = rep->floor;

	apple_pmp_report_note_used(rep);
	if (fl) {
		mutex_lock(&fl->lock);
		fl->suspended = true;
		apple_pmp_floor_set_all(fl, 0);
		mutex_unlock(&fl->lock);
		cancel_delayed_work_sync(&fl->poll);
		cancel_delayed_work_sync(&fl->drop);
	}
	return 0;
}

static int apple_pmp_report_resume(struct device *dev)
{
	struct apple_pmp_floor *fl = ((struct apple_pmp_report *)dev_get_drvdata(dev))->floor;

	/* a suspend to RAM took the counters' setup, and the boot CPU saw no hotplug since */
	if (fl && apple_s2ram_slept())
		on_each_cpu(apple_pmp_mstall_again, NULL, 1);
	/* the PTD is in the PMP's power domain: without the PMP the floor stays down */
	if (fl && !apple_s2ram_pmp_lost()) {
		mutex_lock(&fl->lock);
		fl->suspended = false;
		fl->due = jiffies;
		mutex_unlock(&fl->lock);
		schedule_delayed_work(&fl->poll, 0);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_pmp_report_pm_ops, apple_pmp_report_suspend,
				apple_pmp_report_resume);

static struct platform_driver apple_pmp_report_driver = {
	.probe = apple_pmp_report_probe,
	.driver = {
		.name = "apple-pmp-report",
		.suppress_bind_attrs = true,	/* a suspend to RAM needs it */
		.of_match_table = apple_pmp_report_of_match,
		.pm = pm_sleep_ptr(&apple_pmp_report_pm_ops),
	},
};

#define PMP_ENTRY_MAX_STATES 4
#define PMP_REPORT_T6031_GFX 0xd
#define PMP_REPORT_T6031_ANE 0xe
#define PMP_REPORT_T6031_DISPINT 0x10

/*
 * A media block's entry may vote for its domains' levels, as macOS's virtual
 * power gates (VENC0-FAST, -SOC-VMAX, -FAB-VMAX...) do: its SOC-DEV-DVFS slot
 * takes the word of the block's performance state, the block's own domain in
 * bits 4:0 and its first other (the fabric) in bits 35:32, while the PS-REQ
 * bit is set. The PMP takes the vote only with the request.
 */
struct apple_pmp_report_entry {
	struct device *dev;
	struct generic_pm_domain genpd;
	struct list_head list;
	u32 id;
	bool always_on;
	bool probed_on;	/* always on by the probe's request, genpd has not turned it on yet */
	bool on;
	bool used;	/* on for genpd as the system sleep began */
	bool left;	/* on for genpd, its request left to its first use */
	bool owed;	/* left as its block was not on, for late_look to ask */
	bool late;	/* on for genpd, its request without an answer */
	u8 told;	/* PMP_TOLD_*: in the log since the last request that was answered */
	bool missed;	/* an end without an answer: the next goes by the word's time */
	u8 looks;	/* times late_look was queued since the last answer */
	struct delayed_work late_look;
	u32 dvfs_idx;
	unsigned int nstate;
	unsigned int pstate;
	u64 dvfs_word[PMP_ENTRY_MAX_STATES + 1];	/* [0]: no vote */
};

#define PMP_TOLD_REQUEST BIT(0)
#define PMP_TOLD_END BIT(1)
#define PMP_TOLD_BLOCK BIT(2)

#define genpd_to_apple_pmp_report_entry(_genpd) \
	container_of(_genpd, struct apple_pmp_report_entry, genpd)

/*
 * The PMP finds a written word by its entry's mark of new data (t6031pmp_273 0x10291bc),
 * and a read of the word takes the mark, the AP's read too: a request that is read before
 * the PMP has looked is one it never sees. So this is the only read of the requests, with
 * a write behind it that has all of them and a new mark. rep->requests is for the rest.
 */
static void apple_pmp_report_write_locked(struct apple_pmp_report *rep, u64 bits, bool enable)
{
	u64 val;

	lockdep_assert_held(&rep->lock);
	val = readq(rep->base + rep->offsets->tgt_read);
	val &= ~bits;
	if (enable)
		val |= bits;
	WRITE_ONCE(rep->requests, val);
	writeq(val, rep->base + rep->offsets->tgt_write);
}

static void apple_pmp_report_write(struct apple_pmp_report *rep, u64 bits, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&rep->lock, flags);
	apple_pmp_report_write_locked(rep, bits, enable);
	spin_unlock_irqrestore(&rep->lock, flags);
}

static int apple_pmp_report_set_state(struct generic_pm_domain *genpd, bool enable)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	struct apple_pmp_report *rep = dev_get_drvdata(ent->dev->parent);
	u64 bit_val = BIT_ULL(ent->id);
	u64 val;
	int ret;

	/* a suspend to RAM took the PMP, the PTD with it: no access, and nothing to wait for */
	if (apple_s2ram_pmp_lost())
		return enable && !ent->always_on ? -ENODEV : 0;

	apple_pmp_report_write(rep, bit_val, enable);
	val = readq(rep->base + rep->offsets->status);
	if ((val & PMP_REPORT_READY) == 0) {
		if (!rep->offsets->wait_online || !enable || ent->always_on)
			return 0;
		dev_info(ent->dev, "waiting for the PMP to come online\n");
		ret = readq_poll_timeout(rep->base + rep->offsets->status, val,
					 val & PMP_REPORT_READY, 10000,
					 PMP_REPORT_ONLINE_TIMEOUT_US);
		if (ret) {
			dev_err(ent->dev, "the PMP did not come online\n");
			return ret;
		}
	}
	return readq_poll_timeout_atomic(
		rep->base + rep->offsets->actual,
		val,
		!!(val & bit_val) == !!enable,
		100,
		50000);
}

/* One line a kind, not one a use: a crashed PMP answers none of a video's frames */
static void apple_pmp_report_tell(struct apple_pmp_report_entry *ent, u8 what, const char *text)
{
	if (!(ent->told & what))
		dev_err(ent->dev, "%s\n", text);
	ent->told |= what;
}

/*
 * When the PMP last wrote its answer. The read of an entry's word latches its stamp, for
 * one read of it: alone it reads as 0. Under the lock, or two could take one latch.
 */
static u64 apple_pmp_report_answer_locked(struct apple_pmp_report *rep)
{
	void __iomem *ack = rep->base + rep->offsets->actual;

	lockdep_assert_held(&rep->lock);
	readq(ack);
	return readq(ack + PMP_ENTRY_STAMP) >> PMP_STAMP_SHIFT;
}

static u64 apple_pmp_report_answer(struct apple_pmp_report *rep)
{
	unsigned long flags;
	u64 stamp;

	spin_lock_irqsave(&rep->lock, flags);
	stamp = apple_pmp_report_answer_locked(rep);
	spin_unlock_irqrestore(&rep->lock, flags);
	return stamp;
}

/*
 * Takes back a request that got no answer. Its bit in the answer is 0 already, which
 * says nothing: the PMP may be about to touch the block for it. But it answers each
 * write of the requests it has seen, one that changes nothing included, and not before
 * it is done with the block (t6031pmp_273 0x100d5ec), and an entry carries the time of
 * its last write.
 *
 * A later answer than the one before the write is not enough: it may be to a word from
 * before the request, which the PMP reads next. So the word is written a second time,
 * after that answer: one later still is to a word the PMP read after it, and without the
 * bit to one that was taken back. No sample is taken behind a write, where an answer that
 * comes at once would count as the old one and none would follow (#1120, 1 of 20).
 *
 * A reader outside the lock (/dev/mem) can take the latch, and the sample is 0: then the
 * answer that stands is the first one, a sample behind the write, with the second to come.
 *
 * 50 ms at most, in a loop that does not sleep, as the noirq phases need it. The
 * domain's lock is held for all of it, rep->lock for each access alone, so the other
 * domains go on. A use of this domain that starts meanwhile waits for the lock. Then it
 * finds the domain off and asks anew; or still on, and asks anew after an end without an
 * answer, but fails while the request is the one without (apple_pmp_report_entry_start()).
 */
static int apple_pmp_report_withdraw(struct apple_pmp_report_entry *ent)
{
	struct apple_pmp_report *rep = dev_get_drvdata(ent->dev->parent);
	void __iomem *ack = rep->base + rep->offsets->actual;
	u64 bit = BIT_ULL(ent->id), before, first, stamp;
	unsigned long flags;
	int ret;

	if (!rep->offsets->stamped)
		return apple_pmp_report_set_state(&ent->genpd, false);
	if (apple_s2ram_pmp_lost())
		return 0;

	spin_lock_irqsave(&rep->lock, flags);
	before = apple_pmp_report_answer_locked(rep);
	apple_pmp_report_write_locked(rep, bit, false);
	spin_unlock_irqrestore(&rep->lock, flags);

	ret = read_poll_timeout_atomic(apple_pmp_report_answer, first, first > before,
				       100, 25000, false, rep);
	if (ret)
		return ret;
	apple_pmp_report_write(rep, bit, false);
	/* the word after its stamp: as new, or newer */
	return read_poll_timeout_atomic(apple_pmp_report_answer, stamp,
					stamp > first && !(readq(ack) & bit),
					100, 25000, false, rep);
}

/* late_look a second from now, then each time after twice as long, up to 17 min, until the PMP answers */
static void apple_pmp_report_look(struct apple_pmp_report_entry *ent)
{
	if (queue_delayed_work(pm_wq, &ent->late_look, HZ << ent->looks) && ent->looks < 10)
		ent->looks++;
}

/*
 * The PMP touches a block it has a request for: with the block off that is an SError.
 * genpd turns the block on first, but in a system resume it goes on without. Then the
 * request is left, to the look or to the next use.
 */
static bool apple_pmp_report_block_on(struct apple_pmp_report_entry *ent)
{
	if (apple_pmgr_ps_parents_on(&ent->genpd))
		return true;
	apple_pmp_report_tell(ent, PMP_TOLD_BLOCK, "its block is not on: no request");
	WRITE_ONCE(ent->left, true);
	ent->owed = true;
	apple_pmp_report_look(ent);
	return false;
}

static void apple_pmp_report_entry_vote(struct apple_pmp_report_entry *ent, u64 word)
{
	struct apple_pmp_report *rep = dev_get_drvdata(ent->dev->parent);

	if (apple_s2ram_pmp_lost())
		return;
	writeq(word, rep->base + rep->offsets->dvfs_write + 8 * ent->dvfs_idx);
}

/*
 * genpd sets a device's state before the domain's power-on and drops it after
 * the power-off; the vote waits for the request and goes before it, as macOS
 * orders them (AVE_DPM_PowerOn, AVE_DPM_PowerOff).
 */
static int apple_pmp_report_entry_set_performance_state(struct generic_pm_domain *genpd,
							 unsigned int state)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);

	if (state > ent->nstate)
		return -EINVAL;
	if (ent->on && state != ent->pstate)
		apple_pmp_report_entry_vote(ent, ent->dvfs_word[state]);
	ent->pstate = state;
	return 0;
}

/*
 * A request without an answer: the PMP may still take it, and then touches the block.
 * On an error genpd would turn the block off at once. So the domain counts as on, which
 * holds the block's, and apple_pmp_report_entry_start(), next in genpd's order, gives
 * the device the error. genpd then turns the domain off, which takes the request back.
 */
static int apple_pmp_report_entry_power_on(struct generic_pm_domain *genpd)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	int ret;

	if (!apple_s2ram_pmp_lost() && !apple_pmp_report_block_on(ent))
		return -EIO;
	ret = apple_pmp_report_set_state(genpd, true);
	if (ret == -ETIMEDOUT && !ent->always_on) {
		apple_pmp_report_tell(ent, PMP_TOLD_REQUEST, "no answer from the PMP to the request");
		WRITE_ONCE(ent->left, false);
		WRITE_ONCE(ent->late, true);
		return 0;
	}
	if (ret)
		return ret;
	ent->probed_on = false;
	ent->told = 0;
	ent->owed = false;
	ent->looks = 0;
	WRITE_ONCE(ent->left, false);
	WRITE_ONCE(ent->late, false);
	ent->on = true;
	if (ent->pstate)
		apple_pmp_report_entry_vote(ent, ent->dvfs_word[ent->pstate]);
	return 0;
}

/* genpd's call before a device's runtime resume, its domain on: under no lock */
static int apple_pmp_report_entry_start(struct device *dev)
{
	struct generic_pm_domain *genpd = pd_to_genpd(dev->pm_domain);
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	int ret = 0;

	if (!READ_ONCE(ent->late) && !READ_ONCE(ent->left))
		return 0;
	/* its resume may not sleep, and genpd never turns its domain off */
	if (pm_runtime_is_irq_safe(dev))
		return 0;

	mutex_lock(&genpd->mlock);
	/* the display's has its own time: apple_pmp_report_disp() */
	if (ent->left && ent->id != PMP_REPORT_T6031_DISPINT)
		ret = apple_pmp_report_entry_power_on(genpd);
	if (!ret && ent->late)
		ret = -ETIMEDOUT;
	mutex_unlock(&genpd->mlock);
	return ret;
}

/*
 * On an error genpd keeps the domain on, and the block's with it, and does not try
 * again by itself: apple_pmp_report_look() does, and its next use. For a request
 * that got no answer that use fails too.
 */
static int apple_pmp_report_entry_power_off(struct generic_pm_domain *genpd)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	int ret;

	if (ent->on && ent->pstate)
		apple_pmp_report_entry_vote(ent, 0);
	ent->on = false;
	ent->owed = false;
	/* after an end without an answer, a word without the bit may still be that end's */
	ret = ent->late || ent->missed ? apple_pmp_report_withdraw(ent) :
					 apple_pmp_report_set_state(genpd, false);
	if (ret) {
		if (!ent->late) {
			WRITE_ONCE(ent->left, true);
			ent->missed = true;
		}
		apple_pmp_report_tell(ent, PMP_TOLD_END,
				      "no answer from the PMP to the request's end: its block stays on");
		apple_pmp_report_look(ent);
		return ret;
	}
	ent->missed = false;
	ent->looks = 0;
	WRITE_ONCE(ent->left, false);
	WRITE_ONCE(ent->late, false);
	return 0;
}

/*
 * For a driver without runtime PM, which genpd does not call start for: in its probe,
 * before it touches the block. A request without an answer is taken back and made once
 * more, as a deferred probe may see no other try, and one that is left goes out.
 * -EPROBE_DEFER if @dev's own domain is one of these and its request is not answered;
 * the detach then takes it back.
 */
int apple_pmp_report_answered(struct device *dev)
{
	struct apple_pmp_report_entry *ent;
	struct generic_pm_domain *genpd;

	if (!dev->pm_domain)
		return 0;
	genpd = pd_to_genpd(dev->pm_domain);
	if (genpd->power_on != apple_pmp_report_entry_power_on)
		return 0;
	ent = genpd_to_apple_pmp_report_entry(genpd);

	mutex_lock(&genpd->mlock);
	if (ent->late && !apple_pmp_report_entry_power_off(genpd) &&
	    apple_pmp_report_entry_power_on(genpd))
		WRITE_ONCE(ent->left, true);
	mutex_unlock(&genpd->mlock);
	return apple_pmp_report_entry_start(dev) ? -EPROBE_DEFER : 0;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_answered);

/* A domain in use whose request a system resume left out gets it, one without a user goes off */
static void apple_pmp_report_entry_late_look(struct work_struct *work)
{
	struct apple_pmp_report_entry *ent = container_of(to_delayed_work(work),
							  struct apple_pmp_report_entry, late_look);

	mutex_lock(&ent->genpd.mlock);
	if (ent->owed && ent->genpd.status == GENPD_STATE_ON)
		apple_pmp_report_entry_power_on(&ent->genpd);
	mutex_unlock(&ent->genpd.mlock);
	queue_work(pm_wq, &ent->genpd.power_off_work);
}

/* In the devices' suspend: genpd drops no domain any more, and its noirq phases are still ahead */
static void apple_pmp_report_note_used(struct apple_pmp_report *rep)
{
	struct apple_pmp_report_entry *ent;

	list_for_each_entry(ent, &rep->entries, list) {
		mutex_lock(&ent->genpd.mlock);
		ent->used = ent->genpd.status == GENPD_STATE_ON;
		mutex_unlock(&ent->genpd.mlock);
	}
}

#ifdef CONFIG_APPLE_S2RAM
/*
 * A suspend to RAM ends every request, as the PMP sleeps last and answers that
 * itself. genpd does not ask again: its noirq resume finds the PMP down and counts
 * every domain as on all the same. So the PMP's driver has them all written here,
 * before the PMP's CPU runs, as at a boot, in one write. GFX's needs it: written
 * after the start, 0 to 10 ms, it is not answered until the same word is written a
 * second time (30 sleeps of 31); standing there as the PMP starts it is answered at
 * once, and the other domains' requests after that at their first write.
 *
 * Left to their first use:
 * - A media block that was idle as the sleep began. genpd drops it in its complete
 *   phase, and a driver that comes sooner brings the request with its vote.
 * - The Neural Engine, whose driver has stopped it by then: macOS wakes with it off, and
 *   with its request the PMP's first pass would be into its block.
 * - The display, whose request goes out as its driver wakes the DCP, after the
 *   display's power words, as macOS has it (KC_PMGR_273 _enableDeviceGated
 *   0xfffffe0009c04418).
 *
 * A block is asked for with its PMGR word on alone, as at a boot: with it off the
 * PMP's own access to the block is an SError. GFX needs AFR's too.
 */
void apple_pmp_report_ask(void)
{
	struct apple_pmp_report *rep = apple_pmp_report_own;
	struct apple_pmp_report_entry *ent;

	if (!rep)
		return;
	rep->asked = 0;
	list_for_each_entry(ent, &rep->entries, list) {
		bool held, ask;

		mutex_lock(&ent->genpd.mlock);
		held = ent->probed_on || ent->genpd.status == GENPD_STATE_ON;
		ent->left = held && (ent->id == PMP_REPORT_T6031_DISPINT ||
				     ent->id == PMP_REPORT_T6031_ANE || ent->late ||
				     (ent->nstate && !ent->used && !ent->pstate));
		ent->late = false;
		ent->owed = false;
		ask = held && !ent->left &&
		      (ent->id != PMP_REPORT_T6031_GFX || apple_s2ram_gfx_on()) &&
		      apple_pmp_report_block_on(ent);
		if (ask)
			rep->asked |= BIT_ULL(ent->id);
		ent->on = ask && !ent->probed_on;
		mutex_unlock(&ent->genpd.mlock);
	}
	apple_pmp_report_write(rep, rep->asked, true);

	/* a vote counts with its request alone */
	list_for_each_entry(ent, &rep->entries, list) {
		mutex_lock(&ent->genpd.mlock);
		if (ent->on && ent->pstate)
			apple_pmp_report_entry_vote(ent, ent->dvfs_word[ent->pstate]);
		mutex_unlock(&ent->genpd.mlock);
	}
}

/* The PMP's CPU runs again: up to 1 s for its firmware to be online, and as much for its answer */
int apple_pmp_report_online(void)
{
	struct apple_pmp_report *rep = apple_pmp_report_own;
	u64 status, val = 0;
	int ret;

	if (!rep)
		return -ENODEV;
	ret = readq_poll_timeout(rep->base + rep->offsets->status, status,
				 status & PMP_REPORT_READY, 1000, USEC_PER_SEC);
	if (!ret)
		ret = readq_poll_timeout(rep->base + rep->offsets->actual, val,
					 (val & rep->asked) == rep->asked, 1000, USEC_PER_SEC);
	if (ret)
		dev_err(rep->dev, "the PMP's status %#llx, its answer %#llx to %#llx\n", status,
			val, rep->asked);
	return ret;
}

/*
 * The DCP's driver, before it wakes the DCP: the display's request if it was
 * left, and its answer.
 */
void apple_pmp_report_disp(void)
{
	struct apple_pmp_report *rep = apple_pmp_report_own;
	struct apple_pmp_report_entry *ent;
	bool left = false;
	u64 val;

	if (!rep || apple_s2ram_pmp_lost())
		return;
	list_for_each_entry(ent, &rep->entries, list) {
		if (ent->id != PMP_REPORT_T6031_DISPINT)
			continue;
		mutex_lock(&ent->genpd.mlock);
		left = ent->left;
		if (left) {
			apple_pmp_report_write(rep, BIT_ULL(ent->id), true);
			ent->left = false;
			ent->on = true;
		}
		mutex_unlock(&ent->genpd.mlock);
		break;
	}
	if (left && readq_poll_timeout(rep->base + rep->offsets->actual, val,
				       val & BIT_ULL(PMP_REPORT_T6031_DISPINT), 100, 50000))
		dev_warn(rep->dev, "the PMP's answer %#llx, not the display\n", val);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_disp);

/* drm/asahi, before its first access after a suspend to RAM: GFX was asked for and answered */
bool apple_pmp_report_gfx(void)
{
	struct apple_pmp_report *rep = apple_pmp_report_own;

	if (!rep || apple_s2ram_pmp_lost())
		return false;
	return READ_ONCE(rep->requests) & readq(rep->base + rep->offsets->actual) &
	       BIT_ULL(PMP_REPORT_T6031_GFX);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_gfx);
#endif

/* apple,dvfs-index: the SOC-DEV-DVFS slot less 0x210; apple,dvfs-levels: (own, other) pairs for states 1 and up */
static int apple_pmp_report_entry_dvfs(struct apple_pmp_report_entry *ent)
{
	struct device_node *node = ent->dev->of_node;
	struct apple_pmp_report *rep = dev_get_drvdata(ent->dev->parent);
	u32 lv[2 * PMP_ENTRY_MAX_STATES];
	unsigned int i;
	int n, ret;

	if (!of_property_present(node, "apple,dvfs-index"))
		return 0;
	if (!rep->offsets->dvfs_write)
		return -EINVAL;
	ret = of_property_read_u32(node, "apple,dvfs-index", &ent->dvfs_idx);
	if (ret)
		return ret;
	if (ent->dvfs_idx < 3 || ent->dvfs_idx >= 0x30)
		return -EINVAL;
	n = of_property_count_u32_elems(node, "apple,dvfs-levels");
	if (n < 2 || n > ARRAY_SIZE(lv) || n % 2)
		return -EINVAL;
	ret = of_property_read_u32_array(node, "apple,dvfs-levels", lv, n);
	if (ret)
		return ret;
	ent->nstate = n / 2;
	for (i = 0; i < ent->nstate; i++) {
		/* the dvfs-domain table's three levels each */
		if (lv[2 * i] > 2 || lv[2 * i + 1] > 2)
			return -EINVAL;
		ent->dvfs_word[i + 1] = PMP_DVFS_VALID | FIELD_PREP(PMP_DVFS_FAB, lv[2 * i + 1]) |
					FIELD_PREP(PMP_DVFS_OWN, lv[2 * i]);
	}
	ent->genpd.set_performance_state = apple_pmp_report_entry_set_performance_state;
	ent->genpd.flags |= GENPD_FLAG_OPP_TABLE_FW;
	return 0;
}

static int apple_pmp_report_entry_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmp_report *rep = dev_get_drvdata(dev->parent);
	struct apple_pmp_report_entry *ent;
	int ret;
	const char *name;
	struct of_phandle_iterator it;

	ent = devm_kzalloc(dev, sizeof(*ent), GFP_KERNEL);
	if (!ent)
		return -ENOMEM;

	ent->dev = dev;

	ret = of_property_read_u32(node, "reg", &ent->id);
	if (ret)
		return dev_err_probe(dev, ret, "missing reg property\n");

	ret = of_property_read_string(node, "label", &name);
	if (ret < 0)
		return dev_err_probe(dev, ret, "missing label property\n");

	/* A device on the wakeup path keeps its domain on through system sleep. */
	ent->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
	if (of_property_read_bool(node, "apple,always-on")) {
		ent->always_on = true;
		ent->probed_on = true;
		apple_pmp_report_set_state(&ent->genpd, true);
	}

	ent->genpd.name = name;
	ent->genpd.power_on = apple_pmp_report_entry_power_on;
	ent->genpd.power_off = apple_pmp_report_entry_power_off;
	ent->genpd.dev_ops.start = apple_pmp_report_entry_start;
	INIT_DELAYED_WORK(&ent->late_look, apple_pmp_report_entry_late_look);
	ret = apple_pmp_report_entry_dvfs(ent);
	if (ret)
		return dev_err_probe(dev, ret, "bad apple,dvfs-index or apple,dvfs-levels\n");

	ret = pm_genpd_init(&ent->genpd, NULL, true);
	if (ret)
		return dev_err_probe(dev, ret, "pm_genpd_init failed\n");

	ret = of_genpd_add_provider_simple(node, &ent->genpd);
	if (ret)
		return dev_err_probe(dev, ret, "of_genpd_add_provider_simple failed\n");

	of_for_each_phandle(&it, ret, node, "power-domains", "#power-domain-cells", -1) {
		struct of_phandle_args parent, child;

		parent.np = it.node;
		parent.args_count = of_phandle_iterator_args(&it, parent.args, MAX_PHANDLE_ARGS);
		child.np = node;
		child.args_count = 0;
		ret = of_genpd_add_subdomain(&parent, &child);

		if (ret == -EPROBE_DEFER) {
			of_node_put(parent.np);
			goto err_remove;
		} else if (ret < 0) {
			dev_err(dev, "failed to add to parent domain: %d (%s -> %s)\n",
				ret, it.node->name, node->name);
			of_node_put(parent.np);
			goto err_remove;
		}
	}

	pm_genpd_remove_device(dev);
	spin_lock_irq(&rep->lock);
	list_add_tail(&ent->list, &rep->entries);
	spin_unlock_irq(&rep->lock);

	return 0;
err_remove:
	of_genpd_del_provider(node);
	cancel_delayed_work_sync(&ent->late_look);
	pm_genpd_remove(&ent->genpd);
	return ret;
}

static const struct of_device_id apple_pmp_report_entry_of_match[] = {
	{ .compatible = "apple,t6000-pmp-v2-report-entry" },
	{}
};

static struct platform_driver apple_pmp_report_entry_driver = {
	.probe = apple_pmp_report_entry_probe,
	.driver = {
		.name = "apple-pmp-report-entry",
		.suppress_bind_attrs = true,	/* its place in the list stays */
		.of_match_table = apple_pmp_report_entry_of_match,
	},
};

MODULE_DEVICE_TABLE(of, apple_pmp_report_of_match);
MODULE_DEVICE_TABLE(of, apple_pmp_report_entry_of_match);

static int __init apple_pmp_report_init(void)
{
	platform_driver_register(&apple_pmp_report_entry_driver);
	platform_driver_register(&apple_pmp_report_driver);
	return 0;
}

static void __exit apple_pmp_report_exit(void)
{
	platform_driver_unregister(&apple_pmp_report_entry_driver);
	platform_driver_unregister(&apple_pmp_report_driver);
}

module_init(apple_pmp_report_init);
module_exit(apple_pmp_report_exit);

MODULE_DESCRIPTION("PMP power state reporting driver for Apple SoCs");
MODULE_LICENSE("Dual MIT/GPL");
