// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMGR device power state driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitops.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/mfd/syscon.h>
#include <linux/reset-controller.h>
#include <linux/module.h>
#include <linux/soc/apple/s2ram.h>

#define APPLE_PMGR_RESET        BIT(31)
#define APPLE_PMGR_AUTO_ENABLE  BIT(28)
#define APPLE_PMGR_PS_AUTO      GENMASK(27, 24)
#define APPLE_PMGR_PS_MIN       GENMASK(19, 16)
#define APPLE_PMGR_PS_RESET     BIT(12)
#define APPLE_PMGR_BUSY         BIT(11)
#define APPLE_PMGR_DEV_DISABLE  BIT(10)
#define APPLE_PMGR_WAS_CLKGATED BIT(9)
#define APPLE_PMGR_WAS_PWRGATED BIT(8)
#define APPLE_PMGR_PS_ACTUAL    GENMASK(7, 4)
#define APPLE_PMGR_PS_TARGET    GENMASK(3, 0)

#define APPLE_PMGR_FLAGS        (APPLE_PMGR_WAS_CLKGATED | APPLE_PMGR_WAS_PWRGATED)

#define APPLE_PMGR_PS_ACTIVE    0xf
#define APPLE_PMGR_PS_CLKGATE   0x4
#define APPLE_PMGR_PS_PWRGATE   0x0

#define APPLE_PMGR_PS_SET_TIMEOUT 100

/*
 * A SoC power cluster's control word (pmgr_cio + 4 x its ID): bits 3:0 the
 * target, which reads back as the state (0xf on, 0 off), bit 4 busy, bit 5 an
 * interrupt status, cleared by writing it back. macOS gates the ANE's and the
 * external displays' clusters once the device that roots each is off
 * (ApplePMGR::enableCluster: the cluster's rail's TVM cleared before a
 * power-off and set after a power-on, the target written, busy polled and
 * its timeout ignored). DISP_EXT's busy stays set after every change, its
 * state at the target, so the state decides.
 */
#define APPLE_PMGR_CLUSTER_STATE GENMASK(3, 0)
#define APPLE_PMGR_CLUSTER_BUSY  BIT(4)
#define APPLE_PMGR_CLUSTER_TIMEOUT 10000

/* A rail's TVM control (apple,tvm): bit 0 on; its status at +0x250, bit 1 busy */
#define APPLE_PMGR_TVM_ENABLE BIT(0)
#define APPLE_PMGR_TVM_STATUS 0x250
#define APPLE_PMGR_TVM_BUSY BIT(1)
#define APPLE_PMGR_TVM_TIMEOUT 1000
#define APPLE_PMGR_RESET_TIME 1

/*
 * A coprocessor CPU's power gate (apple,pwrgate: its word in the pwrgate-regs,
 * the counts of its flip-flop and memory groups): the retention is on with the
 * flip-flop groups' bits clear in the word and the memory groups' 2-bit fields
 * at +0x24 at 1, off with the bits set and the fields 0. Only with it on does
 * the core keep its state through the gating auto-PM does while the firmware
 * naps. macOS turns it off before the domain powers off and on once it is on
 * (ApplePMGR::_setPSLevel → _setPwrGateRetention).
 */
#define APPLE_PMGR_PWRGATE_MEM 0x24
#define APPLE_PMGR_PWRGATE_MAX 16

struct apple_pmgr_ps {
	struct device *dev;
	struct list_head leftover;
	struct generic_pm_domain genpd;
	struct reset_controller_dev rcdev;
	struct regmap *regmap;
	u32 offset;
	u32 min_state;
	bool force_disable;
	bool force_reset;
	bool externally_clocked;
	bool no_auto_pm;
	bool cluster;
	struct regmap *tvm;
	struct regmap *pwrgate;
	u32 pwrgate_offset, pwrgate_ff, pwrgate_mem;
};

#define genpd_to_apple_pmgr_ps(_genpd) container_of(_genpd, struct apple_pmgr_ps, genpd)
#define rcdev_to_apple_pmgr_ps(_rcdev) container_of(_rcdev, struct apple_pmgr_ps, rcdev)

static int apple_pmgr_cluster_tvm(struct apple_pmgr_ps *ps, bool on)
{
	u32 reg;
	int ret;

	if (!ps->tvm)
		return 0;

	if (on)
		return regmap_set_bits(ps->tvm, 0, APPLE_PMGR_TVM_ENABLE);

	ret = regmap_clear_bits(ps->tvm, 0, APPLE_PMGR_TVM_ENABLE);
	if (ret < 0)
		return ret;

	ret = regmap_read_poll_timeout_atomic(ps->tvm, APPLE_PMGR_TVM_STATUS, reg,
					      !(reg & APPLE_PMGR_TVM_BUSY), 1,
					      APPLE_PMGR_TVM_TIMEOUT);
	if (ret < 0)
		dev_err(ps->dev, "cluster %s: TVM still busy (status 0x%x)\n",
			ps->genpd.name, reg);
	return ret;
}

static int apple_pmgr_cluster_set(struct apple_pmgr_ps *ps, u32 pstate)
{
	bool on = pstate == APPLE_PMGR_PS_ACTIVE;
	u32 reg;
	int ret;

	if (!on) {
		ret = apple_pmgr_cluster_tvm(ps, false);
		if (ret < 0)
			return ret;
	}

	ret = regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_CLUSTER_STATE, pstate);
	if (ret < 0)
		return ret;

	ret = regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, reg,
					      !(reg & APPLE_PMGR_CLUSTER_BUSY), 1,
					      APPLE_PMGR_CLUSTER_TIMEOUT);
	if (ret == -ETIMEDOUT && FIELD_GET(APPLE_PMGR_CLUSTER_STATE, reg) == pstate)
		ret = 0;
	if (ret < 0) {
		dev_err(ps->dev, "cluster %s: still busy after 0x%x (now: 0x%x)\n",
			ps->genpd.name, pstate, reg);
		return ret;
	}

	return on ? apple_pmgr_cluster_tvm(ps, true) : 0;
}

static void apple_pmgr_ps_retention(struct apple_pmgr_ps *ps, bool on)
{
	u32 ff = GENMASK(ps->pwrgate_ff - 1, 0);
	u32 mem = GENMASK(2 * ps->pwrgate_mem - 1, 0);

	if (!ps->pwrgate)
		return;
	regmap_update_bits(ps->pwrgate, ps->pwrgate_offset, ff, on ? 0 : ff);
	regmap_update_bits(ps->pwrgate, ps->pwrgate_offset + APPLE_PMGR_PWRGATE_MEM, mem,
			   on ? 0x55555555 & mem : 0);
}

static int apple_pmgr_ps_set(struct generic_pm_domain *genpd, u32 pstate, bool auto_enable)
{
	int ret;
	struct apple_pmgr_ps *ps = genpd_to_apple_pmgr_ps(genpd);
	u32 reg, cur;

	if (ps->cluster)
		return apple_pmgr_cluster_set(ps, pstate);

	ret = regmap_read(ps->regmap, ps->offset, &reg);
	if (ret < 0)
		return ret;

	/* Resets are synchronous, and only work if the device is powered and clocked. */
	if (reg & APPLE_PMGR_RESET && pstate != APPLE_PMGR_PS_ACTIVE)
		dev_err(ps->dev, "PS %s: powering off with RESET active\n",
			genpd->name);

	if (pstate != APPLE_PMGR_PS_ACTIVE && (ps->force_disable || ps->force_reset)) {
		u32 reg_pre = reg & ~(APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS);

		if (ps->force_disable)
			reg_pre |= APPLE_PMGR_DEV_DISABLE;
		if (ps->force_reset)
			reg_pre |= APPLE_PMGR_PS_RESET;

		regmap_write(ps->regmap, ps->offset, reg_pre);

		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			(cur & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET)) ==
			(reg_pre & (APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET)), 1,
			APPLE_PMGR_PS_SET_TIMEOUT);

		if (ret < 0)
			dev_err(ps->dev, "PS %s: Failed to set reset/disable bits (now: 0x%x)\n",
				genpd->name, reg);
	}

	if (pstate != APPLE_PMGR_PS_ACTIVE)
		apple_pmgr_ps_retention(ps, false);

	reg &= ~(APPLE_PMGR_DEV_DISABLE | APPLE_PMGR_PS_RESET |
		 APPLE_PMGR_AUTO_ENABLE | APPLE_PMGR_FLAGS | APPLE_PMGR_PS_TARGET);
	reg |= FIELD_PREP(APPLE_PMGR_PS_TARGET, pstate);

	dev_dbg(ps->dev, "PS %s: pwrstate = 0x%x: 0x%x\n", genpd->name, pstate, reg);

	regmap_write(ps->regmap, ps->offset, reg);

	if (ps->externally_clocked && pstate == APPLE_PMGR_PS_ACTIVE) {
		/*
		 * If this clock domain requires an external clock, then
		 * consider the "clock gated" state to be good enough.
		 */
		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) >= APPLE_PMGR_PS_CLKGATE, 1,
			APPLE_PMGR_PS_SET_TIMEOUT);
	} else {
		ret = regmap_read_poll_timeout_atomic(
			ps->regmap, ps->offset, cur,
			FIELD_GET(APPLE_PMGR_PS_ACTUAL, cur) == pstate, 1,
			APPLE_PMGR_PS_SET_TIMEOUT);
	}

	if (ret < 0)
		dev_err(ps->dev, "PS %s: Failed to reach power state 0x%x (now: 0x%x)\n",
			genpd->name, pstate, reg);
	else if (pstate == APPLE_PMGR_PS_ACTIVE)
		apple_pmgr_ps_retention(ps, true);
	else if (pstate == APPLE_PMGR_PS_PWRGATE)
		/*
		 * The actual state reads 0 before the gate has closed, and the gate
		 * closes only while the parent runs, which genpd may turn off next.
		 */
		regmap_read_poll_timeout_atomic(ps->regmap, ps->offset, cur,
						!(cur & APPLE_PMGR_BUSY), 1,
						APPLE_PMGR_PS_SET_TIMEOUT);

	/* read again at each power-on, so a property added at runtime holds from the next one */
	if (auto_enable && !ps->no_auto_pm &&
	    !of_property_read_bool(ps->dev->of_node, "apple,no-auto-pm")) {
		/* Not all devices implement this; this is a no-op where not implemented. */
		reg |= APPLE_PMGR_AUTO_ENABLE;
		regmap_write(ps->regmap, ps->offset, reg);
	}

	return ret;
}

static bool apple_pmgr_ps_is_active(struct apple_pmgr_ps *ps)
{
	u32 reg = 0;

	regmap_read(ps->regmap, ps->offset, &reg);
	if (ps->cluster)
		return FIELD_GET(APPLE_PMGR_CLUSTER_STATE, reg) == APPLE_PMGR_PS_ACTIVE;

	/*
	 * We consider domains as active if they are actually on, or if they have auto-PM
	 * enabled and the intended target is on.
	 */
	return (FIELD_GET(APPLE_PMGR_PS_ACTUAL, reg) == APPLE_PMGR_PS_ACTIVE ||
		(FIELD_GET(APPLE_PMGR_PS_TARGET, reg) == APPLE_PMGR_PS_ACTIVE &&
		 reg & APPLE_PMGR_AUTO_ENABLE));
}

static int apple_pmgr_ps_power_on(struct generic_pm_domain *genpd)
{
	return apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_ACTIVE, true);
}

/*
 * A suspend to RAM lowers these itself, after PCIe's PHY and clocks and with
 * the ANS's CPU idle (drivers/soc/apple/s2ram/).
 */
static bool apple_pmgr_ps_held(struct generic_pm_domain *genpd)
{
	static const char * const held[] = { "ans", "apcie_st", "apcie_sys_st", "apcie_sys_st1" };

	return apple_s2ram_entering() &&
	       match_string(held, ARRAY_SIZE(held), genpd->name) >= 0;
}

static int apple_pmgr_ps_power_off(struct generic_pm_domain *genpd)
{
	if (apple_pmgr_ps_held(genpd))
		return 0;
	return apple_pmgr_ps_set(genpd, APPLE_PMGR_PS_PWRGATE, false);
}

#ifdef CONFIG_APPLE_S2RAM
#define APPLE_PMGR_CYCLE_MAX 4

/**
 * apple_pmgr_ps_cycle() - a device's power states off and on again beneath genpd
 * @dev: a device with one power domain, this driver's
 *
 * For a coprocessor that parked its CPU for a suspend to RAM that was then
 * given up: only its power's return starts it again, and genpd turns nothing
 * off before the system sleep has completed, later than the display's resume
 * wants it. The words and their order are genpd's own at a runtime power-off
 * and power-on: the device's domain, then each parent that only this chain
 * holds on.
 *
 * The caller sees to it that nothing uses the blocks: in the early resume,
 * where the drivers of the others in the domain have still to resume.
 *
 * Return: 0 once every state was off and is on again, or a negative error.
 */
int apple_pmgr_ps_cycle(struct device *dev)
{
	struct generic_pm_domain *chain[APPLE_PMGR_CYCLE_MAX], *genpd;
	struct gpd_link *link;
	unsigned long flags;
	int i, n = 0, off, on, ret = 0;

	if (IS_ERR_OR_NULL(dev->pm_domain))
		return -ENODEV;

	for (genpd = pd_to_genpd(dev->pm_domain); genpd && n < APPLE_PMGR_CYCLE_MAX;
	     genpd = link ? link->parent : NULL) {
		if (genpd->power_off != apple_pmgr_ps_power_off ||
		    (genpd->flags & GENPD_FLAG_ALWAYS_ON) || genpd->status != GENPD_STATE_ON ||
		    atomic_read(&genpd->sd_count) != (n ? 1 : 0) || (n && genpd->device_count))
			break;
		chain[n++] = genpd;
		link = list_is_singular(&genpd->child_links) ?
		       list_first_entry(&genpd->child_links, struct gpd_link, child_node) : NULL;
	}
	if (!n)
		return -EBUSY;

	for (off = 0; off < n && !ret; off++) {
		spin_lock_irqsave(&chain[off]->slock, flags);
		ret = apple_pmgr_ps_set(chain[off], APPLE_PMGR_PS_PWRGATE, false);
		spin_unlock_irqrestore(&chain[off]->slock, flags);
	}
	usleep_range(1000, 2000);
	for (i = off - 1; i >= 0; i--) {
		spin_lock_irqsave(&chain[i]->slock, flags);
		on = apple_pmgr_ps_set(chain[i], APPLE_PMGR_PS_ACTIVE, true);
		spin_unlock_irqrestore(&chain[i]->slock, flags);
		if (on && !ret)
			ret = on;
	}
	dev_dbg(dev, "%d power states from %s off and on again: %d\n", off, chain[0]->name, ret);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmgr_ps_cycle);
#endif

/*
 * iBoot hands some domains over clock-gated (target 4) that no device asks for.
 * genpd takes them as off, so nothing ever lowers them. macOS powers off, at
 * boot and at every wake, each device that no driver requested
 * (ApplePMGR::_syncDevicePsStatusV1). leftover_off does the same with the
 * domains found so at the probe; 0 clock-gates them again.
 */
static LIST_HEAD(apple_pmgr_leftovers);
static DEFINE_MUTEX(apple_pmgr_leftover_lock);
static bool leftover_off;

static void apple_pmgr_ps_leftover_set(struct apple_pmgr_ps *ps, bool off)
{
	u32 from = off ? APPLE_PMGR_PS_CLKGATE : APPLE_PMGR_PS_PWRGATE;
	u32 to = off ? APPLE_PMGR_PS_PWRGATE : APPLE_PMGR_PS_CLKGATE;
	unsigned long flags;
	u32 reg;

	spin_lock_irqsave(&ps->genpd.slock, flags);
	/* a domain that a device has asked for since is genpd's */
	if (ps->genpd.status == GENPD_STATE_OFF &&
	    regmap_read(ps->regmap, ps->offset, &reg) == 0 &&
	    FIELD_GET(APPLE_PMGR_PS_TARGET, reg) == from)
		apple_pmgr_ps_set(&ps->genpd, to, false);
	spin_unlock_irqrestore(&ps->genpd.slock, flags);
}

static int apple_pmgr_leftover_param_set(const char *val, const struct kernel_param *kp)
{
	struct apple_pmgr_ps *ps;
	int ret;

	guard(mutex)(&apple_pmgr_leftover_lock);
	ret = param_set_bool(val, kp);
	if (ret)
		return ret;

	list_for_each_entry(ps, &apple_pmgr_leftovers, leftover)
		apple_pmgr_ps_leftover_set(ps, leftover_off);
	return 0;
}

static const struct kernel_param_ops apple_pmgr_leftover_ops = {
	.set = apple_pmgr_leftover_param_set,
	.get = param_get_bool,
};
module_param_cb(leftover_off, &apple_pmgr_leftover_ops, &leftover_off, 0644);
MODULE_PARM_DESC(leftover_off,
		 "Power off the domains the bootloader left clock-gated (T6034, default: N)");

static void apple_pmgr_ps_leftover_add(struct apple_pmgr_ps *ps)
{
	guard(mutex)(&apple_pmgr_leftover_lock);
	list_add_tail(&ps->leftover, &apple_pmgr_leftovers);
	if (leftover_off)
		apple_pmgr_ps_leftover_set(ps, true);
}

static int apple_pmgr_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	unsigned long flags;

	spin_lock_irqsave(&ps->genpd.slock, flags);

	if (ps->genpd.status == GENPD_STATE_OFF)
		dev_err(ps->dev, "PS 0x%x: asserting RESET while powered down\n", ps->offset);

	dev_dbg(ps->dev, "PS 0x%x: assert reset\n", ps->offset);
	/* Quiesce device before asserting reset */
	regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_DEV_DISABLE,
			   APPLE_PMGR_DEV_DISABLE);
	regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_RESET,
			   APPLE_PMGR_RESET);

	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return 0;
}

static int apple_pmgr_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	unsigned long flags;

	spin_lock_irqsave(&ps->genpd.slock, flags);

	dev_dbg(ps->dev, "PS 0x%x: deassert reset\n", ps->offset);
	regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_RESET, 0);
	regmap_update_bits(ps->regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_DEV_DISABLE, 0);

	if (ps->genpd.status == GENPD_STATE_OFF)
		dev_err(ps->dev, "PS 0x%x: RESET was deasserted while powered down\n", ps->offset);

	spin_unlock_irqrestore(&ps->genpd.slock, flags);

	return 0;
}

static int apple_pmgr_reset_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = apple_pmgr_reset_assert(rcdev, id);
	if (ret)
		return ret;

	usleep_range(APPLE_PMGR_RESET_TIME, 2 * APPLE_PMGR_RESET_TIME);

	return apple_pmgr_reset_deassert(rcdev, id);
}

static int apple_pmgr_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_pmgr_ps *ps = rcdev_to_apple_pmgr_ps(rcdev);
	u32 reg = 0;

	regmap_read(ps->regmap, ps->offset, &reg);

	return !!(reg & APPLE_PMGR_RESET);
}

static const struct reset_control_ops apple_pmgr_reset_ops = {
	.assert		= apple_pmgr_reset_assert,
	.deassert	= apple_pmgr_reset_deassert,
	.reset		= apple_pmgr_reset_reset,
	.status		= apple_pmgr_reset_status,
};

static int apple_pmgr_reset_xlate(struct reset_controller_dev *rcdev,
				  const struct of_phandle_args *reset_spec)
{
	return 0;
}

static int apple_pmgr_ps_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmgr_ps *ps;
	struct regmap *regmap;
	struct of_phandle_iterator it;
	int ret;
	const char *name;
	bool active, leftover;
	u32 reg = 0;

	regmap = syscon_node_to_regmap(node->parent);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;

	ps->dev = dev;
	ps->regmap = regmap;

	ret = of_property_read_string(node, "label", &name);
	if (ret < 0) {
		dev_err(dev, "missing label property\n");
		return ret;
	}

	ret = of_property_read_u32(node, "reg", &ps->offset);
	if (ret < 0) {
		dev_err(dev, "missing reg property\n");
		return ret;
	}

	ps->genpd.flags |= GENPD_FLAG_IRQ_SAFE;
	ps->genpd.name = name;
	ps->genpd.power_on = apple_pmgr_ps_power_on;
	ps->genpd.power_off = apple_pmgr_ps_power_off;

	/* a cluster's word has neither auto-PM, a minimum state nor a reset */
	ps->cluster = of_device_is_compatible(node, "apple,t6031-pmgr-cluster");
	if (ps->cluster) {
		ps->no_auto_pm = true;
		ps->tvm = syscon_regmap_lookup_by_phandle_optional(node, "apple,tvm");
		if (IS_ERR(ps->tvm))
			return PTR_ERR(ps->tvm);
	}

	ret = of_property_read_u32(node, "apple,min-state", &ps->min_state);
	if (ret == 0 && !ps->cluster && ps->min_state <= APPLE_PMGR_PS_ACTIVE)
		regmap_update_bits(regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_PS_MIN,
				   FIELD_PREP(APPLE_PMGR_PS_MIN, ps->min_state));

	if (of_property_read_bool(node, "apple,no-auto-pm"))
		ps->no_auto_pm = true;

	if (of_property_read_bool(node, "apple,force-disable"))
		ps->force_disable = true;

	if (of_property_read_bool(node, "apple,force-reset"))
		ps->force_reset = true;

	if (of_property_read_bool(node, "apple,externally-clocked"))
		ps->externally_clocked = true;

	/* without its gate the domain works as before: on, or gated with its state lost */
	if (!ps->cluster && of_property_present(node, "apple,pwrgate")) {
		u32 args[3];

		ps->pwrgate = syscon_regmap_lookup_by_phandle_args(node, "apple,pwrgate", 3, args);
		if (IS_ERR(ps->pwrgate)) {
			dev_warn(dev, "PS %s: no power gate: %pe\n", name, ps->pwrgate);
			ps->pwrgate = NULL;
		} else if (!args[1] || args[1] > APPLE_PMGR_PWRGATE_MAX ||
			   !args[2] || args[2] > APPLE_PMGR_PWRGATE_MAX) {
			dev_warn(dev, "PS %s: bad apple,pwrgate groups\n", name);
			ps->pwrgate = NULL;
		} else {
			ps->pwrgate_offset = args[0];
			ps->pwrgate_ff = args[1];
			ps->pwrgate_mem = args[2];
		}
	}

	active = apple_pmgr_ps_is_active(ps);
	/* seen on the T6034 alone so far */
	leftover = !active && !ps->cluster &&
		   !of_property_read_bool(node, "apple,always-on") &&
		   of_machine_is_compatible("apple,t6034") &&
		   regmap_read(regmap, ps->offset, &reg) == 0 &&
		   FIELD_GET(APPLE_PMGR_PS_TARGET, reg) == APPLE_PMGR_PS_CLKGATE;
	if (of_property_read_bool(node, "apple,always-on")) {
		ps->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
		if (!active) {
			dev_warn(dev, "always-on domain %s is not on at boot\n", name);
			/* Turn it on so pm_genpd_init does not fail */
			active = apple_pmgr_ps_power_on(&ps->genpd) == 0;
		}
	} else {
		/*
		 * A device on the wakeup path keeps its domain on through system
		 * sleep, on at boot or not: a USB port's dwc3 core powered up after
		 * boot by a cable plugged in later needs it as much.
		 */
		ps->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
	}

	/* A cluster on at boot gets its rail's TVM, as macOS's restoreHW does */
	if (active && ps->cluster)
		apple_pmgr_cluster_tvm(ps, true);

	/* A domain on at boot gets its gate's retention before auto-PM may gate it */
	if (active)
		apple_pmgr_ps_retention(ps, true);

	/* Turn on auto-PM if the domain is already on */
	if (active && !ps->no_auto_pm)
		regmap_update_bits(regmap, ps->offset, APPLE_PMGR_FLAGS | APPLE_PMGR_AUTO_ENABLE,
				   APPLE_PMGR_AUTO_ENABLE);

	ret = pm_genpd_init(&ps->genpd, NULL, !active);
	if (ret < 0) {
		dev_err(dev, "pm_genpd_init failed\n");
		return ret;
	}

	ret = of_genpd_add_provider_simple(node, &ps->genpd);
	if (ret < 0) {
		dev_err(dev, "of_genpd_add_provider_simple failed\n");
		return ret;
	}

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

	/*
	 * Do not participate in regular PM; parent power domains are handled via the
	 * genpd hierarchy.
	 */
	pm_genpd_remove_device(dev);

	if (ps->cluster)
		return 0;

	ps->rcdev.owner = THIS_MODULE;
	ps->rcdev.nr_resets = 1;
	ps->rcdev.ops = &apple_pmgr_reset_ops;
	ps->rcdev.of_node = dev->of_node;
	ps->rcdev.of_reset_n_cells = 0;
	ps->rcdev.of_xlate = apple_pmgr_reset_xlate;

	ret = devm_reset_controller_register(dev, &ps->rcdev);
	if (ret < 0)
		goto err_remove;

	if (leftover)
		apple_pmgr_ps_leftover_add(ps);

	return 0;
err_remove:
	of_genpd_del_provider(node);
	pm_genpd_remove(&ps->genpd);
	return ret;
}

static const struct of_device_id apple_pmgr_ps_of_match[] = {
	{ .compatible = "apple,t8103-pmgr-pwrstate" },
	{ .compatible = "apple,pmgr-pwrstate" },
	{ .compatible = "apple,t6031-pmgr-cluster" },
	{}
};

MODULE_DEVICE_TABLE(of, apple_pmgr_ps_of_match);

static struct platform_driver apple_pmgr_ps_driver = {
	.probe = apple_pmgr_ps_probe,
	.driver = {
		.name = "apple-pmgr-pwrstate",
		.of_match_table = apple_pmgr_ps_of_match,
	},
};

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("PMGR power state driver for Apple SoCs");

module_platform_driver(apple_pmgr_ps_driver);
