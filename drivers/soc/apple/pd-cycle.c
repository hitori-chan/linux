// SPDX-License-Identifier: GPL-2.0-only
/*
 * A coprocessor that only its domain's power-off resets, after a system sleep
 * that may not have taken its power: the GPU's, parked by its own sleep. The PM
 * core holds a runtime reference on every device until the system's sleep has
 * completed, so genpd turns nothing off before PM_POST_SUSPEND, where this runs.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/export.h>
#include <linux/notifier.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/apple/s2ram.h>
#include <linux/suspend.h>

struct apple_sleep_end {
	struct notifier_block nb;
	struct device *dev;
	void (*back)(void *data);
	void (*lost)(void *data);
	void *data;
	bool due;
};

static int apple_sleep_end_notify(struct notifier_block *nb, unsigned long action, void *unused)
{
	struct apple_sleep_end *e = container_of(nb, struct apple_sleep_end, nb);
	unsigned int i;

	if (action != PM_POST_SUSPEND || !READ_ONCE(e->due))
		return NOTIFY_DONE;
	WRITE_ONCE(e->due, false);

	/*
	 * An unbind holds the lock while it waits for this chain in the
	 * unregistration: not waited for without end.
	 */
	for (i = 0; !device_trylock(e->dev); i++) {
		if (i == 100) {
			dev_err(e->dev, "not started again after the sleep: the device is busy\n");
			e->lost(e->data);
			return NOTIFY_DONE;
		}
		msleep(20);
	}
	e->back(e->data);
	device_unlock(e->dev);

	return NOTIFY_OK;
}

/**
 * apple_sleep_end_register() - a call at the end of a system sleep
 * @dev: the device
 * @back: runs at the end of each system sleep that apple_sleep_end_due() marked,
 *        every device resumed, under @dev's lock
 * @lost: runs instead, without the lock, when that is not to be had: it touches
 *        no hardware and lets go whoever waits for @back, an unbind too
 * @data: given to both
 */
struct apple_sleep_end *apple_sleep_end_register(struct device *dev,
						 void (*back)(void *data),
						 void (*lost)(void *data), void *data)
{
	struct apple_sleep_end *e;
	int ret;

	e = kzalloc_obj(*e);
	if (!e)
		return ERR_PTR(-ENOMEM);
	e->nb.notifier_call = apple_sleep_end_notify;
	e->dev = dev;
	e->back = back;
	e->lost = lost;
	e->data = data;

	ret = register_pm_notifier(&e->nb);
	if (ret) {
		kfree(e);
		return ERR_PTR(ret);
	}

	return e;
}
EXPORT_SYMBOL_GPL(apple_sleep_end_register);

void apple_sleep_end_unregister(struct apple_sleep_end *e)
{
	unregister_pm_notifier(&e->nb);
	kfree(e);
}
EXPORT_SYMBOL_GPL(apple_sleep_end_unregister);

/* @back at the end of the system sleep under way */
void apple_sleep_end_due(struct apple_sleep_end *e)
{
	WRITE_ONCE(e->due, true);
}
EXPORT_SYMBOL_GPL(apple_sleep_end_due);

/**
 * apple_pd_cycle() - a device's power domains off and on again
 * @dev: the device, without runtime PM, its hardware idle and its driver
 *       touching nothing of it
 * @off: whether the hardware reads off
 *
 * Runtime PM is on for the cycle alone. The domains' other devices have to be
 * runtime suspended or on their way there (a mailbox its client stopped): @off
 * is waited for.
 *
 * Return: 0 with the domains on after @off was seen, -EBUSY when it was not, or
 * the error of the power-on, which leaves them off.
 */
int apple_pd_cycle(struct device *dev, bool (*off)(void))
{
	unsigned int i;
	int ret, on;

	if (pm_runtime_enabled(dev))
		return -EINVAL;
	pm_runtime_get_noresume(dev);
	ret = pm_runtime_set_active(dev);
	if (ret) {
		pm_runtime_put_noidle(dev);
		return ret;
	}
	pm_runtime_enable(dev);

	ret = pm_runtime_put_sync_suspend(dev);
	for (i = 0; i < 100 && !off(); i++)
		msleep(20);
	if (off()) {
		dev_dbg(dev, "power off after %u ms\n", i * 20);
		msleep(20);
		ret = 0;
	} else {
		dev_err(dev, "the power stayed on (%d, the domain %s)\n", ret,
			dev_pm_genpd_is_on(dev) ? "on" : "off");
		ret = -EBUSY;
	}

	on = pm_runtime_get_sync(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	if (on < 0) {
		dev_err(dev, "the domain did not come back on: %d\n", on);
		return on;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pd_cycle);
