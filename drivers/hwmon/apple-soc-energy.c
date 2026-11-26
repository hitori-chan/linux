// SPDX-License-Identifier: GPL-2.0-only
/*
 * The energy of Apple M3 (t6031, t6034) SoC blocks, as hwmon energy inputs: the SoC's digital power estimator
 * (DPE) counters, which macOS's PMGR reads as its energy nodes (the ADT's pmgr hw-dpe-reg; ApplePMGR::initDriver,
 * ::_getEnergyNodeCounter and ::_readEnergyNodeCounter): the fabric's memory controller (AMCC), DRAM, the DRAM
 * controllers (DCS), the ISP, the video encoder (AVE), the scaler (MSR) and the two display controllers. Each is a
 * 64-bit count read as two 32-bit words, scale counts a nJ. The estimator counts once bit 0 of three words in each
 * of its 14 blocks is set, as AppleT6031PMGR::restoreSOCDPE sets them at every boot and wake.
 *
 * Each counter is also a meter of the package power limit (drivers/powercap/apple_package.c), which adds it to
 * the measure it holds, as macOS's CLPC adds these nodes, clamped at CLPC's bound for each.
 */

#include <linux/bits.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/package.h>

/* the estimator's 14 blocks (kSocDpeOffsetList) and the three words whose bit 0 enables each, in restoreSOCDPE's order */
#define DPE_BLOCK_FIRST	0x2400
#define DPE_BLOCK_LAST	0x5800
#define DPE_BLOCK_STEP	0x400
#define DPE_ENABLE	BIT(0)

static const u32 dpe_enable_words[] = { 0x200, 0x0, 0x300 };

struct ase_node {
	const char *label;
	u32 offset;
	/* counts a nJ: the hw-dpe-reg record's +0x8 */
	u32 scale;
	/* CLPC's clamp on its power (T6031Config) */
	u32 clamp_mw;
};

/* the ADT's hw-dpe-reg records on die 0 whose device is SOC_DPE (always on) */
static const struct ase_node t6031_nodes[] = {
	{ "AMCC", 0x3f08, 250, 71470 },
	{ "DRAM", 0x4708, 250, 38400 },
	{ "DCS", 0x4308, 250, 14669 },
	{ "ISP", 0x0200, 250, 1730 },
	{ "AVE", 0x0208, 250, 3060 },
	{ "MSR", 0x0210, 250, 4579 },
	{ "DISP", 0x4b08, 250, 5219 },
	{ "DISPEXT", 0x0218, 250, 12012 },
};

#define ASE_NR_NODES	ARRAY_SIZE(t6031_nodes)

struct ase;

struct ase_meter {
	struct ase *ase;
	const struct ase_node *node;
	struct apple_package_actor *actor;
};

struct ase {
	void __iomem *base;
	struct ase_meter meters[ASE_NR_NODES];
};

/* the high word, the low, the high again: a carry between the two reads is read again */
static u64 ase_count(struct ase *a, const struct ase_node *n)
{
	void __iomem *p = a->base + n->offset;
	u32 hi = readl_relaxed(p + 4), lo, hi2;

	for (;;) {
		lo = readl_relaxed(p);
		hi2 = readl_relaxed(p + 4);
		if (hi == hi2)
			return (u64)hi << 32 | lo;
		hi = hi2;
	}
}

static u64 ase_uj(struct ase *a, const struct ase_node *n)
{
	return div_u64(ase_count(a, n), n->scale * 1000);
}

static void ase_enable(struct ase *a)
{
	unsigned int i;
	u32 b, w;

	for (b = DPE_BLOCK_FIRST; b <= DPE_BLOCK_LAST; b += DPE_BLOCK_STEP)
		for (i = 0; i < ARRAY_SIZE(dpe_enable_words); i++) {
			w = readl_relaxed(a->base + b + dpe_enable_words[i]);
			if (!(w & DPE_ENABLE))
				writel_relaxed(w | DPE_ENABLE, a->base + b + dpe_enable_words[i]);
		}
}

static int ase_pkg_energy_uj(void *data, u64 *uj)
{
	struct ase_meter *m = data;

	*uj = ase_uj(m->ase, m->node);
	return 0;
}

static const struct apple_package_actor_ops ase_pkg_ops = {
	.energy_uj = ase_pkg_energy_uj,
};

static void ase_pkg_remove(void *actor)
{
	apple_package_remove(actor);
}

static umode_t ase_is_visible(const void *data, enum hwmon_sensor_types type, u32 attr, int channel)
{
	return 0444;
}

static int ase_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel, long *val)
{
	struct ase *a = dev_get_drvdata(dev);

	if (type != hwmon_energy || attr != hwmon_energy_input || channel >= ASE_NR_NODES)
		return -EOPNOTSUPP;
	/* µJ; a long holds 2^63 µJ */
	*val = ase_uj(a, &t6031_nodes[channel]);
	return 0;
}

static int ase_read_string(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel,
			   const char **str)
{
	if (channel >= ASE_NR_NODES)
		return -EOPNOTSUPP;
	*str = t6031_nodes[channel].label;
	return 0;
}

static const struct hwmon_ops ase_ops = {
	.is_visible = ase_is_visible,
	.read = ase_read,
	.read_string = ase_read_string,
};

#define ASE_E	(HWMON_E_INPUT | HWMON_E_LABEL)

static const struct hwmon_channel_info *const ase_info[] = {
	HWMON_CHANNEL_INFO(energy, ASE_E, ASE_E, ASE_E, ASE_E, ASE_E, ASE_E, ASE_E, ASE_E),
	NULL
};

static_assert(ASE_NR_NODES == 8);

static const struct hwmon_chip_info ase_chip = {
	.ops = &ase_ops,
	.info = ase_info,
};

static int ase_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *hwmon;
	unsigned int i;
	struct ase *a;
	int ret;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(a->base))
		return PTR_ERR(a->base);
	platform_set_drvdata(pdev, a);
	/* as macOS does at boot */
	ase_enable(a);
	hwmon = devm_hwmon_device_register_with_info(dev, "apple_soc_energy", a, &ase_chip, NULL);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);
	for (i = 0; i < ASE_NR_NODES; i++) {
		struct ase_meter *m = &a->meters[i];

		m->ase = a;
		m->node = &t6031_nodes[i];
		m->actor = apple_package_add_meter(m->node->label, m->node->clamp_mw, &ase_pkg_ops, m);
		if (IS_ERR(m->actor)) {
			dev_warn(dev, "%s not in the package power limit: %pe\n", m->node->label, m->actor);
			continue;
		}
		if (!m->actor)
			break;
		ret = devm_add_action_or_reset(dev, ase_pkg_remove, m->actor);
		if (ret)
			return ret;
	}
	return 0;
}

/* as macOS does at every wake (restoreHW); a no-op where the words kept their bit */
static int ase_resume(struct device *dev)
{
	ase_enable(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ase_pm, NULL, ase_resume);

static const struct of_device_id ase_of_match[] = {
	{ .compatible = "apple,t6031-soc-dpe" },
	{}
};
MODULE_DEVICE_TABLE(of, ase_of_match);

static struct platform_driver ase_driver = {
	.driver = {
		.name = "apple-soc-energy",
		.of_match_table = ase_of_match,
		.pm = pm_sleep_ptr(&ase_pm),
	},
	.probe = ase_probe,
};
module_platform_driver(ase_driver);

MODULE_DESCRIPTION("Apple M3 SoC digital power estimator energy counters");
MODULE_LICENSE("GPL");
