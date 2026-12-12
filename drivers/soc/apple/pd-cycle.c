// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * A power cycle of a device's domains after a system sleep, for a coprocessor
 * only its domain's power-off resets: the GPU's, held asleep by a sleep aborted
 * before genpd's power-off. genpd turns nothing off during a system sleep, and
 * the PM core holds a runtime reference on every device until it completes, so
 * the cycle runs from PM_POST_SUSPEND.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/export.h>
#include <linux/notifier.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/suspend.h>

struct apple_pd_cycle {
	struct notifier_block nb;
	struct device *dev;
	void (*after)(void *data, bool on);
	void *data;
	bool wanted;
};

static int apple_pd_cycle_notify(struct notifier_block *nb, unsigned long action,
				 void *unused)
{
	struct apple_pd_cycle *c = container_of(nb, struct apple_pd_cycle, nb);

	int ret;

	if (action != PM_POST_SUSPEND || !READ_ONCE(c->wanted))
		return NOTIFY_DONE;
	WRITE_ONCE(c->wanted, false);

	/*
	 * The chain holds pm_notifier_lock for reading, and an unbind holds the
	 * device lock while it unregisters (the write side): a bind or unbind
	 * now leaves the cycle to the next sleep.
	 */
	if (!device_trylock(c->dev)) {
		dev_info(c->dev, "power cycle skipped: the device is busy\n");
		return NOTIFY_DONE;
	}
	ret = pm_runtime_put_sync(c->dev);
	if (ret < 0) {
		/* the domain did not go off: the reference back, no cycle */
		dev_warn(c->dev, "power cycle: the domain stayed on (%d)\n", ret);
		pm_runtime_get_noresume(c->dev);
		goto out;
	}
	/* off for a while before it comes back (whether the reset needs it: not measured) */
	msleep(20);
	ret = pm_runtime_get_sync(c->dev);
	if (ret < 0) {
		/*
		 * The domain is off: the driver closes what reaches it, and checks
		 * the domain before a later wake (apple_pd_cycle_powered()); the
		 * next sleep's resume or cycle tries again. The reference stays
		 * held, and the device is marked active again: left suspended,
		 * genpd would power the domain off after a later resume powered it
		 * on (genpd_complete()'s power-off counts the device as idle) under
		 * a GPU that resume woke, and the next cycle's put would not power
		 * it off.
		 */
		dev_err(c->dev, "power cycle: the domain did not come back on (%d)\n", ret);
		pm_runtime_disable(c->dev);
		ret = pm_runtime_set_active(c->dev);
		pm_runtime_enable(c->dev);
		if (ret)
			dev_err(c->dev, "power cycle: the device stays suspended (%d)\n", ret);
		c->after(c->data, false);
		goto out;
	}
	c->after(c->data, true);
out:
	device_unlock(c->dev);

	return NOTIFY_OK;
}

/**
 * apple_pd_cycle_register() - runtime PM on @dev, held on, for later cycles
 * @dev: the device whose domains a cycle turns off and on
 * @after: runs after a cycle, with the device lock held; @on false when the
 *	domain did not come back on
 * @data: @after's argument
 */
struct apple_pd_cycle *apple_pd_cycle_register(struct device *dev,
					       void (*after)(void *data, bool on),
					       void *data)
{
	struct apple_pd_cycle *c;
	int ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->nb.notifier_call = apple_pd_cycle_notify;
	c->dev = dev;
	c->after = after;
	c->data = data;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = register_pm_notifier(&c->nb);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		kfree(c);
		return ERR_PTR(ret);
	}

	return c;
}
EXPORT_SYMBOL_GPL(apple_pd_cycle_register);

void apple_pd_cycle_unregister(struct apple_pd_cycle *c)
{
	unregister_pm_notifier(&c->nb);
	pm_runtime_disable(c->dev);
	pm_runtime_put_noidle(c->dev);
	kfree(c);
}
EXPORT_SYMBOL_GPL(apple_pd_cycle_unregister);

/**
 * apple_pd_cycle_powered() - whether @dev's domain is on, as genpd last set it
 * @dev: the device
 *
 * A power-on that failed, at a runtime resume or a system resume, leaves the
 * domain off, so a driver that may meet a domain a sleep left unpowered checks
 * this before it touches its registers.
 */
bool apple_pd_cycle_powered(struct device *dev)
{
	return dev_pm_genpd_is_on(dev);
}
EXPORT_SYMBOL_GPL(apple_pd_cycle_powered);

/* a cycle at the end of the system sleep this is called in */
void apple_pd_cycle_request(struct apple_pd_cycle *c)
{
	WRITE_ONCE(c->wanted, true);
}
EXPORT_SYMBOL_GPL(apple_pd_cycle_request);
