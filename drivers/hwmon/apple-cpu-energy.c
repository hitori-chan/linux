// SPDX-License-Identifier: GPL-2.0-only
/*
 * The energy a CPU cluster of Apple's M3 (t6031, t6034) has drawn, as hwmon energy inputs: each core's and its
 * SRAM's accumulator and the cluster's CPM and CPM SRAM ones, 25 pJ a count, which macOS's PMGR reads for its
 * energy model (AppleT6031PMGR::getCPUCoreEnergyAccumulator, the CPM and SRAM siblings, and
 * energyAccumulatorToNanojoules; enableCPUEnergyAccumulators sets bits 63, 61 and 59 of the CPM's word at +0x80).
 *
 * One device a cluster: reg 0 the CPM's accumulators (+0, +8) and their enable (+0x80), reg 1 + N core N's (MPIDR
 * Aff0) accumulators (+0 the core, +8 its SRAM); apple,cpufreq the cluster's cpufreq node, whose CPUs it counts.
 * The words are read on one of the cluster's CPUs, so the cluster is powered while they are. With its last CPU
 * offline the cluster may lose its power, and the counts and their enable with it (drivers/soc/apple/cpu-cluster.c):
 * what they stood at is kept, and the first CPU back adds it when it finds the enable gone.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/smp.h>

#define CPM_CORE	0x0
#define CPM_SRAM	0x8
#define CPM_ENABLE	0x80
#define CPM_ENABLE_BITS	(BIT_ULL(63) | BIT_ULL(61) | BIT_ULL(59))
#define MAX_CORES	8
#define PJ_PER_COUNT	25

struct ace {
	void __iomem *cpm;
	void __iomem *core[MAX_CORES];
	cpumask_t cpus;
	const char *label;
	struct hlist_node node;
	/* counts: those of the powers before this one, and where this one's stood when the last CPU went */
	u64 base, last;
};

static int ace_cpuhp;

struct ace_read {
	struct ace *a;
	u64 sum;
};

static void ace_read_on_cluster(void *arg)
{
	struct ace_read *r = arg;
	struct ace *a = r->a;
	int i;

	r->sum = readq_relaxed(a->cpm + CPM_CORE) + readq_relaxed(a->cpm + CPM_SRAM);
	for (i = 0; i < MAX_CORES; i++)
		if (a->core[i])
			r->sum += readq_relaxed(a->core[i]) + readq_relaxed(a->core[i] + 8);
}

static void ace_enable_on_cluster(void *arg)
{
	struct ace *a = arg;
	u64 w = readq_relaxed(a->cpm + CPM_ENABLE);

	if ((w & CPM_ENABLE_BITS) != CPM_ENABLE_BITS)
		writeq_relaxed(w | CPM_ENABLE_BITS, a->cpm + CPM_ENABLE);
}

/* The first of the cluster's CPUs to come back: did the cluster lose its counts? */
static int ace_cpu_online(unsigned int cpu, struct hlist_node *node)
{
	struct ace *a = hlist_entry(node, struct ace, node);

	if (!cpumask_test_cpu(cpu, &a->cpus))
		return 0;
	if ((readq_relaxed(a->cpm + CPM_ENABLE) & CPM_ENABLE_BITS) != CPM_ENABLE_BITS) {
		a->base += a->last;
		a->last = 0;
		ace_enable_on_cluster(a);
	}
	return 0;
}

static int ace_cpu_offline(unsigned int cpu, struct hlist_node *node)
{
	struct ace *a = hlist_entry(node, struct ace, node);
	struct ace_read r = { .a = a };

	if (!cpumask_test_cpu(cpu, &a->cpus) ||
	    cpumask_any_and_but(&a->cpus, cpu_online_mask, cpu) < nr_cpu_ids)
		return 0;
	ace_read_on_cluster(&r);
	a->last = r.sum;
	return 0;
}

static umode_t ace_is_visible(const void *data, enum hwmon_sensor_types type, u32 attr, int channel)
{
	return 0444;
}

static int ace_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel, long *val)
{
	struct ace_read r = { .a = dev_get_drvdata(dev) };
	int ret;

	if (type != hwmon_energy || attr != hwmon_energy_input)
		return -EOPNOTSUPP;
	/* against a CPU of the cluster coming or going */
	guard(cpus_read_lock)();
	if (cpumask_intersects(&r.a->cpus, cpu_online_mask)) {
		ret = smp_call_function_any(&r.a->cpus, ace_read_on_cluster, &r, 1);
		if (ret)
			return ret;
	} else {
		r.sum = r.a->last;
	}
	/* µJ; a long holds 2^63 µJ */
	*val = div_u64(r.a->base + r.sum, 1000000 / PJ_PER_COUNT);
	return 0;
}

static int ace_read_string(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel,
			   const char **str)
{
	struct ace *a = dev_get_drvdata(dev);

	*str = a->label;
	return 0;
}

static const struct hwmon_ops ace_ops = {
	.is_visible = ace_is_visible,
	.read = ace_read,
	.read_string = ace_read_string,
};

static const struct hwmon_channel_info *const ace_info[] = {
	HWMON_CHANNEL_INFO(energy, HWMON_E_INPUT | HWMON_E_LABEL),
	NULL
};

static const struct hwmon_chip_info ace_chip = {
	.ops = &ace_ops,
	.info = ace_info,
};

static void ace_remove_cpuhp(void *data)
{
	struct ace *a = data;

	cpuhp_state_remove_instance_nocalls(ace_cpuhp, &a->node);
}

static int ace_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *freq;
	struct ace *a;
	int cpu, ret, ncores = 0;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->cpm = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(a->cpm))
		return PTR_ERR(a->cpm);

	freq = of_parse_phandle(dev->of_node, "apple,cpufreq", 0);
	if (!freq)
		return dev_err_probe(dev, -EINVAL, "no apple,cpufreq\n");
	for_each_possible_cpu(cpu) {
		struct device_node *cn = of_get_cpu_node(cpu, NULL);
		struct device_node *pd = cn ? of_parse_phandle(cn, "performance-domains", 0) : NULL;
		u64 hwid;
		/* MPIDR's Aff0: the CPU node's reg, which of_get_cpu_hwid() reads but does not export */
		unsigned int k = cn && !of_property_read_reg(cn, 0, &hwid, NULL) ? hwid & 0xff : MAX_CORES;

		if (pd == freq && k < MAX_CORES && !a->core[k]) {
			a->core[k] = devm_platform_ioremap_resource(pdev, 1 + k);
			if (IS_ERR(a->core[k])) {
				of_node_put(pd);
				of_node_put(cn);
				of_node_put(freq);
				return dev_err_probe(dev, PTR_ERR(a->core[k]), "core %u's accumulators\n", k);
			}
			cpumask_set_cpu(cpu, &a->cpus);
			ncores++;
		}
		of_node_put(pd);
		of_node_put(cn);
	}
	of_node_put(freq);
	if (!ncores)
		return dev_err_probe(dev, -ENODEV, "no CPU in the cluster\n");

	if (of_property_read_string(dev->of_node, "label", &a->label))
		a->label = dev_name(dev);
	platform_set_drvdata(pdev, a);

	/* as macOS does at boot: the accumulators count once their three bits are set */
	if (smp_call_function_any(&a->cpus, ace_enable_on_cluster, a, 1))
		return dev_err_probe(dev, -ENODEV, "no online CPU in the cluster\n");

	ret = cpuhp_state_add_instance_nocalls(ace_cpuhp, &a->node);
	if (ret)
		return dev_err_probe(dev, ret, "no hotplug callbacks\n");
	ret = devm_add_action_or_reset(dev, ace_remove_cpuhp, a);
	if (ret)
		return ret;

	return PTR_ERR_OR_ZERO(devm_hwmon_device_register_with_info(dev, "apple_cpu_energy", a, &ace_chip, NULL));
}

/* the enable may not survive the cluster's power-down in a sleep (not traced): set it again */
static int ace_resume(struct device *dev)
{
	struct ace *a = dev_get_drvdata(dev);

	smp_call_function_any(&a->cpus, ace_enable_on_cluster, a, 1);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ace_pm, NULL, ace_resume);

static const struct of_device_id ace_of_match[] = {
	{ .compatible = "apple,t6031-cluster-energy" },
	{}
};
MODULE_DEVICE_TABLE(of, ace_of_match);

static struct platform_driver ace_driver = {
	.driver = {
		.name = "apple-cpu-energy",
		.of_match_table = ace_of_match,
		.pm = pm_sleep_ptr(&ace_pm),
	},
	.probe = ace_probe,
};

static int __init ace_init(void)
{
	int ret;

	ace_cpuhp = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN, "hwmon/apple-cpu-energy:online",
					    ace_cpu_online, ace_cpu_offline);
	if (ace_cpuhp < 0)
		return ace_cpuhp;
	ret = platform_driver_register(&ace_driver);
	if (ret)
		cpuhp_remove_multi_state(ace_cpuhp);
	return ret;
}
module_init(ace_init);

static void __exit ace_exit(void)
{
	platform_driver_unregister(&ace_driver);
	cpuhp_remove_multi_state(ace_cpuhp);
}
module_exit(ace_exit);

MODULE_DESCRIPTION("Apple M3 CPU cluster energy accumulators");
MODULE_LICENSE("GPL");
