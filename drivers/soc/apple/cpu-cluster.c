// SPDX-License-Identifier: GPL-2.0-only
/*
 * The power of an M3 Max (t6034) CPU cluster whose CPUs are all offline.
 *
 * An offline CPU is parked in a power-down WFI (arch/arm64/kernel/smp_spin_table.c), which leaves
 * its cluster on. Once the last one is parked, the CPU that finishes the hotplug cuts the
 * cluster; the first one to come back turns it on again, and each starts from its reset vector.
 *
 * The cluster's word in the PMGR takes the power's state (bits 3:0, bit 4 busy) and an engine of
 * the PMGR carries it out. The engine waits for the cluster's own power manager, which must have
 * been told that it may go: as iBoot's halt does for a cluster that is not its own, through
 * ACC_OVRD and CPM_PWRDN_CTL. macOS lets the cluster's last core say it instead, and quiets the
 * cluster first (ApplePMGR::quiesceACC): its request to the PMP dropped, the lowest performance
 * state, the throttlers and the APSC off.
 *
 * One cluster at a time: two engines at once race on the fabric's word. Hotplug is serial.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <asm/cputype.h>
#include <asm/smp.h>
#include <asm/smp_plat.h>

/* The cluster's word in the PMGR, and its engine's */
#define CLUSTER_STATE		GENMASK(3, 0)
#define CLUSTER_BUSY		BIT(4)
#define CLUSTER_ON		0xf
#define ENGINE			0x2000
#define ENGINE_OFF		0x1a
#define ENGINE_ON		0x40	/* or with bit 2 set */
#define ENGINE_TIMEOUT_US	100000

/* The cluster's block */
#define ACC_CMD			0x20020		/* cpufreq's command register */
#define ACC_CMD_PS		GENMASK_ULL(4, 0)
#define ACC_CMD_APSC_BUSY	BIT_ULL(7)
#define ACC_CMD_APSC_OFF	BIT_ULL(23)
#define ACC_CMD_SET		BIT_ULL(25)
#define ACC_CMD_BUSY		BIT_ULL(31)
#define ACC_CMD_TIMEOUT_US	400
#define ACC_PS_LOWEST		2		/* a P cluster's, macOS's for a cluster that goes */
#define CPM_PWRDN_CTL		0x40000
#define CPM_PWRDN_MAY_GO	(BIT_ULL(63) | BIT_ULL(0))
#define ACC_UNKNOWN		0x440f8		/* 1 from m1n1 at boot, and from macOS at each on */
#define ACC_THROTTLE_ON		BIT_ULL(63)
#define ACC_OVRD		0x50000
#define ACC_OVRD_WAKE		0x1c000000ULL
#define ACC_OVRD_KEEP		0xffffffef9c7e1fffULL
#define ACC_OVRD_SLEEP		0x63816000ULL
#define ACC_STATE		0x50090
#define ACC_STATE_MASK		GENMASK_ULL(19, 16)
#define ACC_STATES_AWAKE	(BIT(5) | BIT(6) | BIT(10))

static const u32 acc_throttlers[] = { 0x40250, 0x40270, 0x48400, 0x48408 };

/* A core's block */
#define CORE_STRIDE		0x100000
#define CORE_RVBAR		0x0
#define CORE_RVBAR_ADDR		GENMASK_ULL(47, 12)
#define CORE_STATE		0x100
#define CORE_STATE_RUN		GENMASK_ULL(7, 0)	/* 0: the core is down */

/*
 * What iBoot tunes in a P cluster before its cores start (iBoot 27.3's list for the second one,
 * 0x10071ca5248: a word and the mask of its bits) and the PMGR's engine does not bring back
 * itself. Measured lost over a cut: words of each core's (HID13, HID16, HID26 as the core's block
 * shows them) and one of the cluster's; others were kept. All are saved once, before the first
 * cut, and those that differ after a cut are written again before a core starts.
 */
struct acc_words {
	u32 offset;
	u16 count, stride;
	u8 size;
	u64 mask;
};

static const struct acc_words acc_core_tuning[] = {
	{ 0x48, 1, 0, 8, 0xff00000000000004 },
	{ 0x60, 1, 0, 8, 0x20000 },
	{ 0x78, 1, 0, 8, 0xf03fffffffffffff },
	{ 0x88, 1, 0, 8, 0x40000000000000 },
	{ 0xb8, 1, 0, 8, 0xffffffffffffffff },
	{ 0xc0, 1, 0, 8, 0xfffffffffff },
	{ 0xd0, 1, 0, 8, 0x400000000 },
	{ 0xe0, 1, 0, 8, 0x8 },
	{ 0xe8, 1, 0, 8, 0x470003 },
};

/* A core's last word reads 0: written blind, as iBoot does at a boot and macOS at each start */
#define CORE_TUNE_218		0x218
#define CORE_TUNE_218_MASK	GENMASK_ULL(63, 56)
#define CORE_TUNE_218_VAL	0xb2

static const struct acc_words acc_tuning[] = {
	{ 0x20000, 1, 0x0, 8, 0xf00ffffc3fff7bff },
	{ 0x20040, 1, 0x0, 8, 0xf000000000 },
	{ 0x20078, 1, 0x0, 8, 0x7c0000001fff },
	{ 0x20098, 1, 0x0, 8, 0xffffffffffff },
	{ 0x20108, 1, 0x0, 8, 0xfffffff },
	{ 0x206a8, 2, 0x8, 8, 0x3ffffffffffff },
	{ 0x206b8, 1, 0x0, 8, 0x40000037800fffff },
	{ 0x206e0, 2, 0x8, 8, 0x3ffffffffffff },
	{ 0x21078, 1, 0x0, 8, 0xc09000000000002 },
	{ 0x21080, 1, 0x0, 8, 0x1 },
	{ 0x210b0, 1, 0x0, 8, 0x1ffffffffffffff },
	{ 0x210b8, 2, 0x8, 8, 0xffffffffffffffff },
	{ 0x210c8, 1, 0x0, 8, 0xffff },
	{ 0x210d8, 2, 0x8, 8, 0x3ff000003ff },
	{ 0x40020, 1, 0x0, 8, 0xf0f0000000 },
	{ 0x40028, 1, 0x0, 8, 0x200000 },
	{ 0x40040, 1, 0x0, 8, 0x3f000000000 },
	{ 0x40050, 1, 0x0, 8, 0x600000 },
	{ 0x40220, 1, 0x0, 8, 0x1fffff8000 },
	{ 0x40240, 1, 0x0, 8, 0xff0000ffff0000 },
	{ 0x40248, 1, 0x0, 8, 0x7 },
	{ 0x40250, 1, 0x0, 8, 0xffff0fffff7fff },
	{ 0x40260, 1, 0x0, 8, 0x3 },
	{ 0x40270, 1, 0x0, 8, 0xff0000ffff7fff },
	{ 0x402c8, 1, 0x0, 8, 0x3f },
	{ 0x48080, 1, 0x0, 8, 0x2800000000000000 },
	{ 0x48400, 1, 0x0, 8, 0xffff0fffff7fff },
	{ 0x48408, 1, 0x0, 8, 0xff0000ffff7fff },
	{ 0x48880, 1, 0x0, 8, 0xc00c0 },
	{ 0x48a00, 2, 0x10, 8, 0xff },
	{ 0x48a20, 1, 0x0, 8, 0xff3f3f3f3fff3fff },
	{ 0x48a30, 1, 0x0, 8, 0x3fff },
	{ 0x48a40, 2, 0x40, 8, 0xffffffffffffffff },
	{ 0x48a48, 1, 0x0, 8, 0xff },
	{ 0x48a60, 2, 0x10, 8, 0xfffffffffffffff },
	{ 0x48a68, 1, 0x0, 8, 0xff },
	{ 0x48a90, 2, 0x10, 8, 0xffffffffffffffff },
	{ 0x48aa8, 1, 0x0, 8, 0xffffffffffffffff },
	{ 0x48ab0, 1, 0x0, 8, 0xffffffffffff },
	{ 0x48b00, 2, 0x8, 8, 0xffffffffffffffff },
	{ 0x48b10, 1, 0x0, 8, 0xffffffffff },
	{ 0x48b20, 1, 0x0, 8, 0xffffffffffffff },
	{ 0x48b28, 1, 0x0, 8, 0xff00ffffffffffff },
	{ 0x48b30, 1, 0x0, 8, 0x3fc1 },
	{ 0x48b50, 2, 0x8, 8, 0x1fffff8000 },
	{ 0x78018, 32, 0x40, 8, 0xffff },
	{ 0x78030, 32, 0x40, 8, 0xffff },
	{ 0x78848, 18, 0x8, 8, 0xffffff },
	{ 0xc5070, 1, 0x0, 8, 0xffffc000000003f },
	{ 0xc5080, 1, 0x0, 8, 0x7f7f7f7f7f7f7f7f },
	{ 0xc5088, 1, 0x0, 8, 0x7f7f7f7f7f },
	{ 0xc5090, 11, 0x8, 8, 0x7f7f7f7f7f7f },
	{ 0xc50e8, 1, 0x0, 8, 0xfffff07ffff0fff },
	{ 0xc50f8, 1, 0x0, 8, 0x1fffff },
	{ 0xc5100, 1, 0x0, 8, 0xffffffff },
	{ 0xc5120, 6, 0x8, 8, 0xffffffffffffffff },
	{ 0xc5150, 2, 0x8, 8, 0xfc },
	{ 0xc5160, 1, 0x0, 8, 0x8000000000000000 },
	{ 0xc5190, 2, 0x8, 8, 0xfffffffff },
	{ 0xc51a0, 1, 0x0, 8, 0xfc },
	{ 0x140078, 1, 0x0, 8, 0x63c },
	{ 0x170040, 1, 0x0, 4, 0x3ff },
	{ 0x170044, 1, 0x0, 4, 0x3ff },
};

/* The PMGR's words for the cores */
#define START_STOP		0x0	/* write 1: the core may not run */
#define START_READY		0x4	/* write 1: it may */
#define START_PULSE(cluster)	(0x8 + 4 * (cluster))

enum {
	CUT_NEVER,
	CUT_ONLY,	/* the cut alone */
	CUT_QUIESCED,	/* what macOS turns off first, too */
};

static unsigned int cut;
module_param(cut, uint, 0644);
MODULE_PARM_DESC(cut, "a cluster's power while its CPUs are all offline: 0 stays on (default), 1 cut, 2 cut after macOS's own quiesce");

struct acc {
	struct device *dev;
	void __iomem *acc, *cores, *start;
	struct regmap *pmgr;
	u32 word;
	u32 start_bit;
	cpumask_t cpus;
	cpumask_t down;		/* they lost their power and have not started since */
	phys_addr_t entry;
	struct hlist_node node;
	u64 cmd, throttle[ARRAY_SIZE(acc_throttlers)];
	u64 *tuning;
	bool tuned;		/* the tuning is saved */
	bool off;
	bool unrequested;	/* the PMP's request is dropped */
	bool refused;		/* the cores do not take our reset vector: never cut */
	bool lost;		/* stopped, but not restartable before a reboot */
};

static void __iomem *acc_core(struct acc *a, unsigned int cpu)
{
	return a->cores + CORE_STRIDE * MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0);
}

static u32 acc_core_bit(struct acc *a, unsigned int cpu)
{
	return BIT(a->start_bit + MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0));
}

/* The cores restart in this kernel, not in m1n1 */
static int acc_set_vectors(struct acc *a)
{
	unsigned int cpu;

	for_each_cpu(cpu, &a->cpus) {
		void __iomem *core = acc_core(a, cpu);
		u64 v;

		writeq(a->entry, core + CORE_RVBAR);
		v = readq(core + CORE_RVBAR);
		if ((v & CORE_RVBAR_ADDR) != a->entry) {
			dev_err(a->dev, "CPU %u keeps its reset vector %#llx\n", cpu, v);
			return -EPERM;
		}
	}
	return 0;
}

static int acc_command(struct acc *a, u64 clear, u64 set, u64 busy)
{
	void __iomem *cmd = a->acc + ACC_CMD;
	u64 v;
	int ret;

	ret = readq_poll_timeout(cmd, v, !(v & ACC_CMD_BUSY), 2, ACC_CMD_TIMEOUT_US);
	if (ret)
		return ret;
	writeq((v & ~clear) | set, cmd);
	return readq_poll_timeout(cmd, v, !(v & busy), 2, ACC_CMD_TIMEOUT_US);
}

enum acc_tune {
	TUNE_SAVE,
	TUNE_RESTORE,	/* writes back what differs */
	TUNE_CHECK,
};

/* Does @op with each of @base's @words and its saved value; counts in @diff those that differ */
static u64 *acc_tune_words(struct acc *a, enum acc_tune op, void __iomem *base,
			   const struct acc_words *words, int n, u64 *saved, unsigned int *diff)
{
	int i, k;

	for (i = 0; i < n; i++) {
		const struct acc_words *w = &words[i];

		for (k = 0; k < w->count; k++, saved++) {
			void __iomem *p = base + w->offset + k * w->stride;
			u64 v = w->size == 4 ? readl(p) : readq(p);

			if (op == TUNE_SAVE) {
				*saved = v;
				continue;
			}
			if (!((v ^ *saved) & w->mask))
				continue;
			(*diff)++;
			dev_dbg(a->dev, "%s +%#x: %#llx was %#llx\n",
				op == TUNE_CHECK ? "still" : "lost", w->offset + k * w->stride,
				v, *saved);
			if (op == TUNE_CHECK)
				continue;
			v = (v & ~w->mask) | (*saved & w->mask);
			if (w->size == 4)
				writel(v, p);
			else
				writeq(v, p);
		}
	}
	return saved;
}

static unsigned int acc_tune(struct acc *a, enum acc_tune op)
{
	unsigned int cpu, diff = 0;
	u64 *saved;

	saved = acc_tune_words(a, op, a->acc, acc_tuning, ARRAY_SIZE(acc_tuning), a->tuning, &diff);
	for_each_cpu(cpu, &a->cpus)
		saved = acc_tune_words(a, op, acc_core(a, cpu), acc_core_tuning,
				       ARRAY_SIZE(acc_core_tuning), saved, &diff);
	return diff;
}

static size_t acc_tuning_words(struct acc *a)
{
	size_t n = ARRAY_SIZE(acc_core_tuning) * cpumask_weight(&a->cpus);
	int i;

	for (i = 0; i < ARRAY_SIZE(acc_tuning); i++)
		n += acc_tuning[i].count;
	return n;
}

static void acc_save(struct acc *a)
{
	int i;

	if (!a->tuned) {
		acc_tune(a, TUNE_SAVE);
		a->tuned = true;
	}
	a->cmd = readq(a->acc + ACC_CMD);
	for (i = 0; i < ARRAY_SIZE(acc_throttlers); i++)
		a->throttle[i] = readq(a->acc + acc_throttlers[i]);
}

/* iBoot's tuning, which the cores must have before they start */
static void acc_retune(struct acc *a)
{
	unsigned int cpu, lost, left;

	lost = acc_tune(a, TUNE_RESTORE);
	for_each_cpu(cpu, &a->cpus) {
		void __iomem *p = acc_core(a, cpu) + CORE_TUNE_218;

		writeq((readq(p) & ~CORE_TUNE_218_MASK) |
		       FIELD_PREP(CORE_TUNE_218_MASK, CORE_TUNE_218_VAL), p);
	}
	left = lost ? acc_tune(a, TUNE_CHECK) : 0;
	if (left)
		dev_warn(a->dev, "%u of %u lost words of its tuning do not take their value\n",
			 left, lost);
	else
		dev_dbg(a->dev, "%u words of its tuning written again\n", lost);
}

/* What m1n1 and cpufreq had set; cpufreq sets its own state once a CPU is online */
static int acc_restore(struct acc *a)
{
	int i, ret;

	ret = acc_command(a, ACC_CMD_PS | ACC_CMD_APSC_OFF,
			  (a->cmd & (ACC_CMD_PS | ACC_CMD_APSC_OFF)) | ACC_CMD_SET, ACC_CMD_BUSY);
	for (i = 0; i < ARRAY_SIZE(acc_throttlers); i++)
		writeq(a->throttle[i], a->acc + acc_throttlers[i]);
	writeq(1, a->acc + ACC_UNKNOWN);
	return ret;
}

/* ApplePMGR::quiesceACC's order; the APSC goes last */
static int acc_quiesce(struct acc *a)
{
	int i, ret;

	a->unrequested = true;
	pm_runtime_put_sync(a->dev);
	ret = acc_command(a, ACC_CMD_PS, ACC_PS_LOWEST | ACC_CMD_SET, ACC_CMD_BUSY);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(acc_throttlers); i++)
		writeq(a->throttle[i] & ~ACC_THROTTLE_ON, a->acc + acc_throttlers[i]);
	return acc_command(a, 0, ACC_CMD_APSC_OFF, ACC_CMD_APSC_BUSY);
}

static int acc_request(struct acc *a)
{
	int ret;

	if (!a->unrequested)
		return 0;
	ret = pm_runtime_resume_and_get(a->dev);
	if (!ret)
		a->unrequested = false;
	return ret;
}

/* Tell the cluster's power manager that it may go, from another cluster (iBoot's halt) */
static int acc_let_go(struct acc *a)
{
	void __iomem *ovrd = a->acc + ACC_OVRD;
	u64 v;
	int ret;

	writeq(readq(ovrd) | ACC_OVRD_WAKE, ovrd);
	ret = readq_poll_timeout(a->acc + ACC_STATE, v,
				 BIT(FIELD_GET(ACC_STATE_MASK, v)) & ACC_STATES_AWAKE, 10, 10000);
	if (!ret) {
		writeq((readq(ovrd) & ACC_OVRD_KEEP) | ACC_OVRD_SLEEP, ovrd);
		writeq(readq(a->acc + CPM_PWRDN_CTL) | CPM_PWRDN_MAY_GO, a->acc + CPM_PWRDN_CTL);
	}
	writeq(readq(ovrd) & ~ACC_OVRD_WAKE, ovrd);
	readq(ovrd);
	return ret;
}

/* All the cluster's CPUs are parked. Until their stop bits are set an IPI brings them back. */
static void acc_cut(struct acc *a)
{
	ktime_t t0 = ktime_get();
	unsigned int cpu;
	u32 stop = 0, w;
	u64 v;
	int ret;

	regmap_read(a->pmgr, a->word, &w);
	if ((w & (CLUSTER_STATE | CLUSTER_BUSY)) != CLUSTER_ON) {
		dev_warn(a->dev, "not on (%#x): left alone\n", w);
		return;
	}
	for_each_cpu(cpu, &a->cpus) {
		ret = readq_poll_timeout(acc_core(a, cpu) + CORE_STATE, v, !(v & CORE_STATE_RUN),
					 10, 10000);
		if (ret) {
			dev_warn(a->dev, "CPU %u is not down (%#llx): the cluster stays on\n",
				 cpu, v);
			return;
		}
		stop |= acc_core_bit(a, cpu);
	}
	if (acc_set_vectors(a)) {
		a->refused = true;
		return;
	}

	acc_save(a);
	if (cut >= CUT_QUIESCED) {
		ret = acc_quiesce(a);
		if (ret) {
			dev_warn(a->dev, "not quiet (%d): the cluster stays on\n", ret);
			acc_restore(a);
			acc_request(a);
			return;
		}
	}

	writel(stop, a->start + START_STOP);
	readl(a->start + START_STOP);
	smp_spin_table_cut(&a->cpus);
	cpumask_copy(&a->down, &a->cpus);

	ret = acc_let_go(a);
	if (ret) {
		/* No start pulse moves a core whose cluster kept its power */
		a->lost = true;
		dev_err(a->dev, "its power manager does not answer: CPUs %*pbl are lost until a reboot\n",
			cpumask_pr_args(&a->cpus));
		return;
	}
	usleep_range(1000, 1200);

	/* No access to the cluster's or its cores' blocks from here until it is on again */
	a->off = true;
	regmap_update_bits(a->pmgr, a->word, CLUSTER_STATE, 0);
	ret = regmap_read_poll_timeout(a->pmgr, a->word + ENGINE, w, w == ENGINE_OFF, 20,
				       ENGINE_TIMEOUT_US);
	if (ret)
		dev_warn(a->dev, "its engine stands at %#x, not %#x\n", w, ENGINE_OFF);
	else
		dev_dbg(a->dev, "off in %lld us\n", ktime_us_delta(ktime_get(), t0));
}

static int acc_power_on(struct acc *a)
{
	ktime_t t0 = ktime_get();
	u32 w, e = 0;
	int ret;

	regmap_update_bits(a->pmgr, a->word, CLUSTER_STATE, CLUSTER_ON);
	ret = regmap_read_poll_timeout(a->pmgr, a->word, w,
				       (w & (CLUSTER_STATE | CLUSTER_BUSY)) == CLUSTER_ON, 20,
				       ENGINE_TIMEOUT_US);
	if (!ret)
		ret = regmap_read_poll_timeout(a->pmgr, a->word + ENGINE, e,
					       (e & ~BIT(2)) == ENGINE_ON, 20,
					       ENGINE_TIMEOUT_US);
	if (ret) {
		dev_err(a->dev, "does not come on (%#x, engine %#x)\n", w, e);
		return ret;
	}
	a->off = false;

	ret = acc_request(a);
	if (ret)
		dev_warn(a->dev, "the PMP does not take its request: %d\n", ret);
	acc_retune(a);
	ret = acc_restore(a);
	if (ret)
		dev_warn(a->dev, "its performance state does not settle: %d\n", ret);
	ret = acc_set_vectors(a);
	if (ret) {
		a->lost = true;
		return ret;
	}
	dev_dbg(a->dev, "on in %lld us\n", ktime_us_delta(ktime_get(), t0));
	return 0;
}

/* On the CPU that brings @cpu up, before it does */
static int acc_cpu_prepare(unsigned int cpu, struct hlist_node *node)
{
	struct acc *a = hlist_entry(node, struct acc, node);
	u64 mpidr = cpu_logical_map(cpu);
	int ret;

	if (!cpumask_test_cpu(cpu, &a->down))
		return 0;
	if (a->lost)
		return -EIO;
	if (a->off) {
		ret = acc_power_on(a);
		if (ret)
			return ret;
	}

	/* It runs to the holding pen, which cpu_boot() opens */
	cpumask_clear_cpu(cpu, &a->down);
	writel(acc_core_bit(a, cpu), a->start + START_READY);
	writel(BIT(MPIDR_AFFINITY_LEVEL(mpidr, 0)),
	       a->start + START_PULSE(MPIDR_AFFINITY_LEVEL(mpidr, 1)));
	return 0;
}

/*
 * On the CPU that took @cpu down, after it parked. The system's sleep has its own way down, and a
 * kexec's kernel finds the CPUs where this one parked them.
 */
static int acc_cpu_dead(unsigned int cpu, struct hlist_node *node)
{
	struct acc *a = hlist_entry(node, struct acc, node);
	cpumask_t ran;

	if (cut == CUT_NEVER || cpuhp_tasks_frozen || system_state > SYSTEM_RUNNING ||
	    a->refused || a->lost || a->off || !cpumask_test_cpu(cpu, &a->cpus))
		return 0;
	/* Those that did not start again since the last cut are still stopped */
	cpumask_andnot(&ran, &a->cpus, &a->down);
	if (smp_spin_table_parked(&ran))
		acc_cut(a);
	return 0;
}

static int acc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *cn;
	struct acc *a;
	int i, n, cpu, state, ret;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->dev = dev;

	a->pmgr = syscon_regmap_lookup_by_phandle_args(np, "apple,pmgr", 1, &a->word);
	if (IS_ERR(a->pmgr))
		return dev_err_probe(dev, PTR_ERR(a->pmgr), "no apple,pmgr\n");
	ret = of_property_read_u32(np, "apple,start-bit", &a->start_bit);
	if (ret)
		return dev_err_probe(dev, ret, "no apple,start-bit\n");

	n = of_count_phandle_with_args(np, "cpus", NULL);
	for (i = 0; i < n; i++) {
		cn = of_parse_phandle(np, "cpus", i);
		if (!cn)
			continue; /* a core this machine lacks: m1n1 removed its node */
		cpu = of_cpu_node_to_id(cn);
		of_node_put(cn);
		if (cpu >= 0)
			cpumask_set_cpu(cpu, &a->cpus);
	}
	if (cpumask_empty(&a->cpus))
		return dev_err_probe(dev, -ENODEV, "none of its CPUs is here\n");

	a->tuning = devm_kcalloc(dev, acc_tuning_words(a), sizeof(*a->tuning), GFP_KERNEL);
	if (!a->tuning)
		return -ENOMEM;

	a->entry = smp_spin_table_reset_entry(&a->cpus);
	if (!a->entry)
		return dev_err_probe(dev, -ENODEV, "its CPUs cannot be restarted\n");

	/* cpufreq and the energy counters have words of these blocks too: mapped, not reserved */
	a->acc = of_iomap(np, 0);
	a->cores = of_iomap(np, 1);
	a->start = of_iomap(np, 2);
	if (!a->acc || !a->cores || !a->start)
		return dev_err_probe(dev, -ENOMEM, "cannot map its registers\n");

	/* The PMP's request stays through the system's sleep: only a cut drops it */
	dev_pm_syscore_device(dev, true);
	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	state = cpuhp_setup_state_multi(CPUHP_BP_PREPARE_DYN, "soc/apple/cpu-cluster:prepare",
					acc_cpu_prepare, acc_cpu_dead);
	if (state < 0)
		return state;
	return cpuhp_state_add_instance_nocalls(state, &a->node);
}

static const struct of_device_id acc_of_match[] = {
	{ .compatible = "apple,t6034-cpu-cluster" },
	{}
};

static struct platform_driver acc_driver = {
	.driver = {
		.name = "apple-cpu-cluster",
		.of_match_table = acc_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = acc_probe,
};
builtin_platform_driver(acc_driver);
