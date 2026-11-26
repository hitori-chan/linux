// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple SoC package power limit: macOS's 100 ms package limiter as a powercap
 * zone, on the MacBook Pro's M3 Max (t6034).
 *
 * macOS 27.2's CLPC (AppleT6031CLPC) holds the package's power, as it
 * measures it, under the smallest of its budgets; Low Power Mode's is the
 * ADT's /arm-io/pmgr/clpc pkg-lpm-power-target, 23 W here. Each sample
 * (PackageLimiter::update100ms) a PI on the filtered measure gives a level L,
 * a share of pkg-lowpeak-max-power, and PowerSplitter::split gives the CPU
 * and the GPU each a fixed fraction of L. The CPU's share is held by a
 * second PI, on the CPU's own measure, whose effort sets the clusters'
 * ceilings (CPULimiter, DVFManager::setAbsolutePowerLimit); the GPU's goes to
 * its firmware as the PPM target (gPPMSetBudgetFunctionKey,
 * AGXArmFirmware::setPPMControllerTarget), which the firmware holds by a loop
 * of its own. The gains and filters are the ADT's pkg-lowpeak-limiter-* and
 * cpu-lowpeak-limiter-*, 8.24 fixed point per W, the integral gains per 10 ms.
 *
 * The measure is CLPC's (PackageLimiter::updateMetrics's lambda): the CPU
 * clusters' energy accumulators, which CLPC's sampleACC reads too, plus the
 * PMGR's energy nodes, each clamped at CLPC's bound for it. CLPC takes twelve
 * nodes: AMCC, DRAM, DCS, ISP, AVE, MSR, GPU, GPU SRAM, GPU CS, ANE, DISP
 * and DISPEXT (the ADT's pmgr hw-dpe-reg). The SoC's eight come here as
 * meters (apple_package_add_meter(): apple-soc-energy). The GPU's three are
 * read by macOS from the GPU's block only while the PMGR has GFX powered,
 * under the lock its own power-downs take, which Linux has no counterpart
 * of: the GPU firmware's energy counter stands for them, clamped at their
 * three bounds' sum. The ANE's is left out: macOS reads it only while the
 * ANE is powered, which only its driver knows. The nodes parameter takes the
 * meters out of the measure (build 3's) and leaves them read and shown, for
 * an A/B on one boot.
 * A cluster's ceiling comes from the energy model: its highest OPP whose
 * power is within the effort's share of its top OPP's.
 *
 * The zone has two constraints on the one 100 ms window: long_term, the
 * user's, and low_power, which the platform profile sets in Low Power mode.
 * The limit is the smaller. The loop samples every 12 ms, as macOS's (the
 * ADT's thermal-interval-ms), only while one is under the maximum, and does
 * not wake a cluster that idles.
 */

#include <linux/cleanup.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/energy_model.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/powercap.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/package.h>
#include <linux/workqueue.h>

/* the limit's horizon, which macOS's names call 100 ms */
#define APKG_WINDOW_US	100000
#define APKG_MAX_MW	152000		/* pkg-lowpeak-max-power, 16.16 */
#define APKG_MIN_MW	5000
/* a cluster idle at two samples running is read at least this often */
#define APKG_IDLE_READ	10

#define Q		24
#define ONE		(1LL << Q)
/* pkg-lowpeak-limiter-kp, -ki, -input-tc */
#define PKG_KP		100663
#define PKG_KI		23488
#define PKG_TC_US	60000
/*
 * cpu-lowpeak-limiter-kp, -ki, -input-tc: CPULimiter's second PI, which the
 * 100 ms share feeds as the package's 100 ms loop takes the lowpeak tunables
 * (inferred: the target's writer is not traced; cpu-avg-limiter-* is the other)
 */
#define CPU_KP		16442
#define CPU_KI		81369
#define CPU_TC_US	15000

/*
 * CLPC's clamps on the measure (T6031Config): the CPU clusters' sum, the GPU's
 * three nodes' (GPU 172.992, GPU SRAM 3.456 and GPU CS 28.938 W, for which the
 * firmware's measure stands here) and the whole; a meter brings its own
 */
#define APKG_CPU_CLAMP_MW	133212
#define APKG_GPU_CLAMP_MW	205386
#define APKG_SUM_CLAMP_MW	515537

enum { APKG_LONG_TERM, APKG_LOW_POWER, APKG_NR_CONSTRAINTS };

static const char *const apkg_constraint_names[APKG_NR_CONSTRAINTS] = {
	[APKG_LONG_TERM] = "long_term",
	[APKG_LOW_POWER] = "low_power",
};

/* pkg-power-split-cpu-fraction and -gpu-fraction, 0.45 each (the ANE's 0.10 has no actor here) */
static unsigned int cpu_split = 45;
module_param(cpu_split, uint, 0644);
MODULE_PARM_DESC(cpu_split, "The CPU's share of the level, in percent (macOS: 45)");
static unsigned int gpu_split = 45;
module_param(gpu_split, uint, 0644);
MODULE_PARM_DESC(gpu_split, "The GPU's share of the level, in percent (macOS: 45)");
/*
 * The sample period: the ADT's thermal-interval-ms, 12 ms here, which the
 * gains (per 10 ms) and the input filters (60 and 15 ms) fit; taken as
 * samplePowerAndThermals's period (inferred). The law scales by the time
 * between samples, but at 100 ms the CPU leg's loop gain passes 1.
 */
static unsigned int period_ms = 12;
module_param(period_ms, uint, 0644);
MODULE_PARM_DESC(period_ms, "The sample period in ms, 4 to 1000 (macOS: 12)");

/*
 * Whether the meters (the PMGR's energy nodes) join the measure, as CLPC's
 * do, or are only read and shown: 0 is build 3's measure, the CPU and the GPU
 */
static bool nodes = true;
module_param(nodes, bool, 0644);
MODULE_PARM_DESC(nodes, "The PMGR's energy nodes in the measure, as macOS's (1), or only shown (0)");

static unsigned long apkg_period(void)
{
	return msecs_to_jiffies(clamp(READ_ONCE(period_ms), 4U, 1000U));
}

struct apple_package_actor {
	struct list_head node;
	bool gpu;
	bool meter;
	const struct apple_package_actor_ops *ops;
	void *data;
	/* the counter at the last read, and the energy counted up to it */
	u64 last_uj;
	u64 acc_uj;
	ktime_t at;
	s64 mw;
	/* a CPU cluster */
	cpumask_t cpus;
	struct freq_qos_request qos;
	unsigned int khz;
	unsigned int idle_skips;
	bool was_idle;
	/* a GPU */
	u32 max_mw;
	u32 target_mw;
	/* a meter: its name and CLPC's clamp on its power */
	const char *name;
	u32 clamp_mw;
};

static void apkg_work_fn(struct work_struct *work);

static struct {
	struct mutex lock;
	struct list_head actors;
	u64 limit_uw[APKG_NR_CONSTRAINTS];
	bool enabled;
	bool running;
	bool fresh;
	struct delayed_work work;
	ktime_t at;
	u64 gone_uj;
	/* the last sample, mW: the package's raw and filtered, and each kind's filtered */
	s64 raw_mw, pkg_mw, cpu_mw, gpu_mw, soc_mw;
	/* the package PI: its integral and output (Q24), and the level and split in mW */
	s64 integ, out, level_mw, cpu_target_mw, gpu_target_mw;
	/* the CPU PI: its integral and the effort (Q24) */
	s64 effort_i, effort;
	struct powercap_control_type *ct;
	struct powercap_zone zone;
} apkg = {
	.lock = __MUTEX_INITIALIZER(apkg.lock),
	.actors = LIST_HEAD_INIT(apkg.actors),
	.work = __DELAYED_WORK_INITIALIZER(apkg.work, apkg_work_fn, TIMER_DEFERRABLE),
	.limit_uw = { APKG_MAX_MW * 1000ULL, APKG_MAX_MW * 1000ULL },
	.enabled = true,
	.integ = ONE,
	.effort_i = ONE,
	.effort = ONE,
};

static bool apkg_supported(void)
{
	return of_machine_is_compatible("apple,t6034");
}

static u64 apkg_limit_uw(void)
{
	return min(apkg.limit_uw[APKG_LONG_TERM], apkg.limit_uw[APKG_LOW_POWER]);
}

/* A cluster whose CPUs all idle now and at the last sample is left unread, at most APKG_IDLE_READ times running */
static bool apkg_skip(struct apple_package_actor *a)
{
	bool idle = true;
	int cpu;

	if (a->gpu || a->meter)
		return false;
	for_each_cpu(cpu, &a->cpus)
		if (!idle_cpu(cpu)) {
			idle = false;
			break;
		}
	if (idle && a->was_idle && a->idle_skips < APKG_IDLE_READ) {
		a->idle_skips++;
		return true;
	}
	a->was_idle = idle;
	a->idle_skips = 0;
	return false;
}

static void apkg_cpu_qos(struct apple_package_actor *a)
{
	struct cpufreq_policy *policy;

	if (freq_qos_request_active(&a->qos))
		return;
	policy = cpufreq_cpu_get(cpumask_first(&a->cpus));
	if (!policy)
		return;
	if (freq_qos_add_request(&policy->constraints, &a->qos, FREQ_QOS_MAX,
				 FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
		memset(&a->qos, 0, sizeof(a->qos));
	cpufreq_cpu_put(policy);
}

/* The cluster's highest OPP whose power is within @effort (Q24) of its top OPP's */
static unsigned int apkg_effort_khz(struct apple_package_actor *a, s64 effort)
{
	struct em_perf_domain *pd = em_cpu_get(cpumask_first(&a->cpus));
	struct em_perf_state *table;
	unsigned int khz = FREQ_QOS_MAX_DEFAULT_VALUE;
	unsigned long want;
	int i;

	if (!pd || effort >= ONE)
		return khz;
	rcu_read_lock();
	table = em_perf_state_from_pd(pd);
	want = (u64)table[pd->nr_perf_states - 1].power * effort >> Q;
	khz = table[0].frequency;
	for (i = pd->nr_perf_states - 1; i >= 0; i--) {
		if (table[i].power <= want) {
			khz = table[i].frequency;
			break;
		}
	}
	rcu_read_unlock();
	return khz;
}

static void apkg_set_cpu(struct apple_package_actor *a, unsigned int khz)
{
	apkg_cpu_qos(a);
	if (!freq_qos_request_active(&a->qos) || a->khz == khz)
		return;
	if (freq_qos_update_request(&a->qos, khz) >= 0)
		a->khz = khz;
}

static void apkg_set_gpu(struct apple_package_actor *a, u32 mw)
{
	if (mw >= a->max_mw)
		mw = U32_MAX;
	if (a->target_mw == mw)
		return;
	a->target_mw = mw;
	a->ops->set_target_mw(a->data, mw);
}

/* Every actor back to no limit */
static void apkg_release(void)
{
	struct apple_package_actor *a;

	list_for_each_entry(a, &apkg.actors, node) {
		if (a->gpu)
			apkg_set_gpu(a, U32_MAX);
		else if (!a->meter && freq_qos_request_active(&a->qos))
			apkg_set_cpu(a, FREQ_QOS_MAX_DEFAULT_VALUE);
	}
	apkg.integ = ONE;
	apkg.out = ONE;
	apkg.effort_i = ONE;
	apkg.effort = ONE;
	apkg.level_mw = APKG_MAX_MW;
}

static s64 apkg_filter(s64 f, s64 x, s64 dt_us, s64 tc_us)
{
	return f + (x - f) * dt_us / (dt_us + tc_us);
}

/* The energy since the last read; a counter that went back (a firmware restart) counts from 0 */
static u64 apkg_delta(struct apple_package_actor *a, u64 uj)
{
	return uj >= a->last_uj ? uj - a->last_uj : uj;
}

/* Reads an actor, counts its energy, and returns its mean power since the last read in mW, or -1 */
static s64 apkg_read(struct apple_package_actor *a, ktime_t now)
{
	s64 dt_us = ktime_us_delta(now, a->at);
	u64 uj, d;

	if (a->ops->energy_uj(a->data, &uj))
		return -1;
	d = apkg_delta(a, uj);
	a->acc_uj += d;
	a->last_uj = uj;
	a->at = now;
	/* uJ over us is W */
	return dt_us > 0 ? div64_s64(d * 1000, dt_us) : -1;
}

/* CLPC's measure: each kind's power, clamped as CLPC clamps it, summed; the meters only with nodes set */
static void apkg_sample(ktime_t now, s64 dt_us)
{
	struct apple_package_actor *a;
	s64 cpu = 0, gpu = 0, soc = 0, mw;

	list_for_each_entry(a, &apkg.actors, node) {
		if (apkg_skip(a))
			a->mw = 0;
		else if ((mw = apkg_read(a, now)) >= 0)
			a->mw = mw;
		if (a->meter)
			soc += min(a->mw, (s64)a->clamp_mw);
		else if (a->gpu)
			gpu += min(a->mw, (s64)APKG_GPU_CLAMP_MW);
		else
			cpu += a->mw;
	}
	cpu = min(cpu, (s64)APKG_CPU_CLAMP_MW);
	apkg.raw_mw = min(cpu + gpu + (READ_ONCE(nodes) ? soc : 0), (s64)APKG_SUM_CLAMP_MW);
	if (apkg.fresh) {
		apkg.pkg_mw = apkg.raw_mw;
		apkg.cpu_mw = cpu;
		apkg.gpu_mw = gpu;
		apkg.soc_mw = soc;
		apkg.fresh = false;
		return;
	}
	apkg.pkg_mw = apkg_filter(apkg.pkg_mw, apkg.raw_mw, dt_us, PKG_TC_US);
	apkg.cpu_mw = apkg_filter(apkg.cpu_mw, cpu, dt_us, CPU_TC_US);
	apkg.gpu_mw = apkg_filter(apkg.gpu_mw, gpu, dt_us, PKG_TC_US);
	apkg.soc_mw = apkg_filter(apkg.soc_mw, soc, dt_us, PKG_TC_US);
}

/*
 * PackageLimiter::update100ms's PI. Over the limit with the integral still
 * at its top (the loop just engaged, or the load just came), the integral
 * drops at once to the level each block's draw over its fraction asks for,
 * so the limit binds within a sample.
 */
static void apkg_control(s64 dt_us)
{
	struct apple_package_actor *a;
	s64 err = (s64)(apkg_limit_uw() / 1000) - apkg.pkg_mw;
	s64 p = PKG_KP * err / 1000;
	s64 i = clamp(apkg.integ + PKG_KI * err * dt_us / 10000000, 0LL, ONE);
	s64 cpu_frac = max(cpu_split, 1U), gpu_frac = max(gpu_split, 1U);
	s64 e, ec;

	if (err < 0 && apkg.integ >= ONE) {
		s64 need = max(apkg.cpu_mw * 100 / cpu_frac, apkg.gpu_mw * 100 / gpu_frac);

		i = min(i, clamp((need << Q) / APKG_MAX_MW - p, 0LL, ONE));
	}
	apkg.integ = i;
	apkg.out = clamp(i + p, 0LL, ONE);
	apkg.level_mw = apkg.out * APKG_MAX_MW >> Q;
	apkg.cpu_target_mw = apkg.level_mw * min(cpu_split, 100U) / 100;
	apkg.gpu_target_mw = apkg.level_mw * min(gpu_split, 100U) / 100;

	/* CPULimiter's PI on the CPU's own measure */
	ec = apkg.cpu_target_mw - apkg.cpu_mw;
	apkg.effort_i = clamp(apkg.effort_i + CPU_KI * ec * dt_us / 10000000, 0LL, ONE);
	e = clamp(apkg.effort_i + CPU_KP * ec / 1000, 0LL, ONE);
	apkg.effort = e;

	list_for_each_entry(a, &apkg.actors, node) {
		if (a->gpu)
			apkg_set_gpu(a, clamp(apkg.gpu_target_mw, 0LL, (s64)U32_MAX - 1));
		else if (!a->meter)
			apkg_set_cpu(a, apkg_effort_khz(a, e));
	}
}

static void apkg_work_fn(struct work_struct *work)
{
	ktime_t now = ktime_get();
	s64 dt_us;

	guard(mutex)(&apkg.lock);
	if (!apkg.running)
		return;
	dt_us = max(ktime_us_delta(now, apkg.at), 1LL);
	apkg.at = now;
	apkg_sample(now, dt_us);
	apkg_control(min(dt_us, (s64)USEC_PER_SEC));
	queue_delayed_work(system_unbound_wq, &apkg.work, apkg_period());
}

/* Starts or stops the loop as the limits, the switch and the actors ask; under the lock */
static void apkg_update(void)
{
	struct apple_package_actor *a;
	bool on = apkg.enabled && apkg_limit_uw() < APKG_MAX_MW * 1000ULL &&
		  !list_empty(&apkg.actors);
	ktime_t now = ktime_get();

	if (on == apkg.running)
		return;
	apkg.running = on;
	if (!on) {
		apkg_release();
		return;
	}
	list_for_each_entry(a, &apkg.actors, node) {
		apkg_read(a, now);
		a->was_idle = false;
	}
	apkg.fresh = true;
	apkg.at = now;
	queue_delayed_work(system_unbound_wq, &apkg.work, apkg_period());
}

static struct apple_package_actor *apkg_add(const struct apple_package_actor_ops *ops, void *data)
{
	struct apple_package_actor *a;
	u64 uj = 0;

	if (!apkg_supported() || !ops || !ops->energy_uj)
		return NULL;
	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return ERR_PTR(-ENOMEM);
	a->ops = ops;
	a->data = data;
	if (!ops->energy_uj(data, &uj))
		a->last_uj = uj;
	a->at = ktime_get();
	a->target_mw = U32_MAX;
	a->khz = FREQ_QOS_MAX_DEFAULT_VALUE;
	return a;
}

/**
 * apple_package_add_cpu() - a CPU cluster as an actor
 * @cpus: the cluster's CPUs, one cpufreq policy
 * @ops:  its energy
 * @data: for @ops
 *
 * Return: the actor, NULL on a SoC the limit does not cover, or an ERR_PTR.
 */
struct apple_package_actor *apple_package_add_cpu(const struct cpumask *cpus,
						  const struct apple_package_actor_ops *ops,
						  void *data)
{
	struct apple_package_actor *a = apkg_add(ops, data);

	if (IS_ERR_OR_NULL(a))
		return a;
	cpumask_copy(&a->cpus, cpus);
	guard(mutex)(&apkg.lock);
	list_add_tail(&a->node, &apkg.actors);
	apkg_update();
	return a;
}
EXPORT_SYMBOL_GPL(apple_package_add_cpu);

/**
 * apple_package_add_gpu() - a GPU as an actor
 * @max_mw: its power target without a limit
 * @ops:    its energy and power target
 * @data:   for @ops
 *
 * Return: the actor, NULL on a SoC the limit does not cover, or an ERR_PTR.
 */
struct apple_package_actor *apple_package_add_gpu(u32 max_mw,
						  const struct apple_package_actor_ops *ops,
						  void *data)
{
	struct apple_package_actor *a;

	if (!ops || !ops->set_target_mw)
		return ERR_PTR(-EINVAL);
	a = apkg_add(ops, data);
	if (IS_ERR_OR_NULL(a))
		return a;
	a->gpu = true;
	a->max_mw = max_mw;
	guard(mutex)(&apkg.lock);
	list_add_tail(&a->node, &apkg.actors);
	apkg_update();
	return a;
}
EXPORT_SYMBOL_GPL(apple_package_add_gpu);

/**
 * apple_package_add_meter() - a block's energy meter, whose power joins the
 * measure but which takes no limit: a PMGR energy node
 * @name:     its name, which outlives the meter
 * @clamp_mw: CLPC's bound on its power, or 0 for none
 * @ops:      its energy
 * @data:     for @ops
 *
 * Return: the meter, NULL on a SoC the limit does not cover, or an ERR_PTR.
 */
struct apple_package_actor *apple_package_add_meter(const char *name, u32 clamp_mw,
						    const struct apple_package_actor_ops *ops,
						    void *data)
{
	struct apple_package_actor *a = apkg_add(ops, data);

	if (IS_ERR_OR_NULL(a))
		return a;
	a->meter = true;
	a->name = name;
	a->clamp_mw = clamp_mw ?: U32_MAX;
	guard(mutex)(&apkg.lock);
	list_add_tail(&a->node, &apkg.actors);
	apkg_update();
	return a;
}
EXPORT_SYMBOL_GPL(apple_package_add_meter);

/**
 * apple_package_remove() - an actor gone: no callback runs once this returns
 * @a: from apple_package_add_cpu(), _gpu() or _meter(), or NULL
 */
void apple_package_remove(struct apple_package_actor *a)
{
	if (IS_ERR_OR_NULL(a))
		return;
	scoped_guard(mutex, &apkg.lock) {
		list_del(&a->node);
		apkg.gone_uj += a->acc_uj;
		if (!a->gpu && !a->meter && freq_qos_request_active(&a->qos))
			freq_qos_remove_request(&a->qos);
		apkg_update();
	}
	kfree(a);
}
EXPORT_SYMBOL_GPL(apple_package_remove);

/**
 * apple_package_set_profile_limit() - the low_power constraint
 * @uw: the limit in uW, or 0 for none
 *
 * The platform profile sets it as it enters Low Power and lifts it as it
 * leaves.
 */
void apple_package_set_profile_limit(u64 uw)
{
	guard(mutex)(&apkg.lock);
	apkg.limit_uw[APKG_LOW_POWER] = uw ? clamp(uw, APKG_MIN_MW * 1000ULL, APKG_MAX_MW * 1000ULL) :
					     APKG_MAX_MW * 1000ULL;
	apkg_update();
}
EXPORT_SYMBOL_GPL(apple_package_set_profile_limit);

static int apkg_get_max_energy_range_uj(struct powercap_zone *pcz, u64 *uj)
{
	*uj = U64_MAX;
	return 0;
}

static int apkg_get_energy_uj(struct powercap_zone *pcz, u64 *energy)
{
	struct apple_package_actor *a;
	u64 sum, uj;

	guard(mutex)(&apkg.lock);
	sum = apkg.gone_uj;
	list_for_each_entry(a, &apkg.actors, node)
		sum += a->acc_uj + (a->ops->energy_uj(a->data, &uj) ? 0 : apkg_delta(a, uj));
	*energy = sum;
	return 0;
}

static int apkg_get_max_power_range_uw(struct powercap_zone *pcz, u64 *uw)
{
	*uw = APKG_MAX_MW * 1000ULL;
	return 0;
}

static int apkg_get_power_uw(struct powercap_zone *pcz, u64 *uw)
{
	guard(mutex)(&apkg.lock);
	*uw = apkg.running ? max(apkg.pkg_mw, 0LL) * 1000 : 0;
	return 0;
}

static int apkg_set_enable(struct powercap_zone *pcz, bool mode)
{
	guard(mutex)(&apkg.lock);
	apkg.enabled = mode;
	apkg_update();
	return 0;
}

static int apkg_get_enable(struct powercap_zone *pcz, bool *mode)
{
	guard(mutex)(&apkg.lock);
	*mode = apkg.enabled;
	return 0;
}

static int apkg_release_zone(struct powercap_zone *pcz)
{
	return 0;
}

static const struct powercap_zone_ops apkg_zone_ops = {
	.get_max_energy_range_uj = apkg_get_max_energy_range_uj,
	.get_energy_uj = apkg_get_energy_uj,
	.get_max_power_range_uw = apkg_get_max_power_range_uw,
	.get_power_uw = apkg_get_power_uw,
	.set_enable = apkg_set_enable,
	.get_enable = apkg_get_enable,
	.release = apkg_release_zone,
};

static int apkg_set_power_limit_uw(struct powercap_zone *pcz, int id, u64 uw)
{
	if (id < 0 || id >= APKG_NR_CONSTRAINTS)
		return -EINVAL;
	guard(mutex)(&apkg.lock);
	apkg.limit_uw[id] = clamp(uw, APKG_MIN_MW * 1000ULL, APKG_MAX_MW * 1000ULL);
	apkg_update();
	return 0;
}

static int apkg_get_power_limit_uw(struct powercap_zone *pcz, int id, u64 *uw)
{
	if (id < 0 || id >= APKG_NR_CONSTRAINTS)
		return -EINVAL;
	guard(mutex)(&apkg.lock);
	*uw = apkg.limit_uw[id];
	return 0;
}

static int apkg_set_time_window_us(struct powercap_zone *pcz, int id, u64 us)
{
	return us == APKG_WINDOW_US ? 0 : -EINVAL;
}

static int apkg_get_time_window_us(struct powercap_zone *pcz, int id, u64 *us)
{
	*us = APKG_WINDOW_US;
	return 0;
}

static int apkg_get_max_power_uw(struct powercap_zone *pcz, int id, u64 *uw)
{
	*uw = APKG_MAX_MW * 1000ULL;
	return 0;
}

static int apkg_get_min_power_uw(struct powercap_zone *pcz, int id, u64 *uw)
{
	*uw = APKG_MIN_MW * 1000ULL;
	return 0;
}

static const char *apkg_get_name(struct powercap_zone *pcz, int id)
{
	return id >= 0 && id < APKG_NR_CONSTRAINTS ? apkg_constraint_names[id] : NULL;
}

static const struct powercap_zone_constraint_ops apkg_constraint_ops = {
	.set_power_limit_uw = apkg_set_power_limit_uw,
	.get_power_limit_uw = apkg_get_power_limit_uw,
	.set_time_window_us = apkg_set_time_window_us,
	.get_time_window_us = apkg_get_time_window_us,
	.get_max_power_uw = apkg_get_max_power_uw,
	.get_min_power_uw = apkg_get_min_power_uw,
	.get_name = apkg_get_name,
};

/* Q24 as thousandths */
static long apkg_milli(s64 q)
{
	return (long)(q * 1000 >> Q);
}

static int apkg_show(struct seq_file *m, void *v)
{
	struct apple_package_actor *a;

	guard(mutex)(&apkg.lock);
	seq_printf(m, "running %d enabled %d limit_mw %llu long_term_mw %llu low_power_mw %llu\n",
		   apkg.running, apkg.enabled, apkg_limit_uw() / 1000,
		   apkg.limit_uw[APKG_LONG_TERM] / 1000, apkg.limit_uw[APKG_LOW_POWER] / 1000);
	seq_printf(m, "pkg_mw %lld raw_mw %lld cpu_mw %lld gpu_mw %lld soc_mw %lld nodes %d\n",
		   apkg.pkg_mw, apkg.raw_mw, apkg.cpu_mw, apkg.gpu_mw, apkg.soc_mw, READ_ONCE(nodes));
	seq_printf(m, "integ_milli %ld out_milli %ld level_mw %lld split %u/%u cpu_target_mw %lld gpu_target_mw %lld\n",
		   apkg_milli(apkg.integ), apkg_milli(apkg.out), apkg.level_mw, cpu_split, gpu_split,
		   apkg.cpu_target_mw, apkg.gpu_target_mw);
	seq_printf(m, "effort_milli %ld effort_i_milli %ld\n",
		   apkg_milli(apkg.effort), apkg_milli(apkg.effort_i));
	list_for_each_entry(a, &apkg.actors, node) {
		if (a->gpu)
			seq_printf(m, "gpu mw %lld target_mw %u max_mw %u\n",
				   a->mw, a->target_mw, a->max_mw);
		else if (a->meter)
			seq_printf(m, "node %s mw %lld clamp_mw %u uj %llu\n",
				   a->name, a->mw, a->clamp_mw, a->acc_uj);
		else
			seq_printf(m, "cpu %*pbl mw %lld khz %u qos %d\n", cpumask_pr_args(&a->cpus),
				   a->mw, a->khz, freq_qos_request_active(&a->qos));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apkg);

static int __init apkg_init(void)
{
	struct powercap_zone *zone;

	if (!apkg_supported())
		return 0;
	apkg.ct = powercap_register_control_type(NULL, "apple-package", NULL);
	if (IS_ERR(apkg.ct)) {
		pr_err("apple-package: control type: %pe\n", apkg.ct);
		return PTR_ERR(apkg.ct);
	}
	zone = powercap_register_zone(&apkg.zone, apkg.ct, "package", NULL, &apkg_zone_ops,
				      APKG_NR_CONSTRAINTS, &apkg_constraint_ops);
	if (IS_ERR(zone)) {
		pr_err("apple-package: zone: %pe\n", zone);
		powercap_unregister_control_type(apkg.ct);
		return PTR_ERR(zone);
	}
	debugfs_create_file("apple_package", 0444, NULL, NULL, &apkg_fops);
	return 0;
}
/* the powercap class registers at fs_initcall; actors may come before or after */
late_initcall(apkg_init);
