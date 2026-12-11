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
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/suspend.h>

struct apple_pd_cycle {
	struct notifier_block nb;
	struct device *dev;
	void (*after)(void *data);
	void *data;
	bool wanted;
};

static int apple_pd_cycle_notify(struct notifier_block *nb, unsigned long action,
				 void *unused)
{
	struct apple_pd_cycle *c = container_of(nb, struct apple_pd_cycle, nb);

	if (action != PM_POST_SUSPEND || !READ_ONCE(c->wanted))
		return NOTIFY_DONE;
	WRITE_ONCE(c->wanted, false);

	device_lock(c->dev);
	pm_runtime_put_sync(c->dev);
	/* the parent domain's power-off is queued on pm_wq */
	msleep(20);
	pm_runtime_get_sync(c->dev);
	c->after(c->data);
	device_unlock(c->dev);

	return NOTIFY_OK;
}

/**
 * apple_pd_cycle_register() - runtime PM on @dev, held on, for later cycles
 * @dev: the device whose domains a cycle turns off and on
 * @after: runs after a cycle, with the device lock held
 * @data: @after's argument
 */
struct apple_pd_cycle *apple_pd_cycle_register(struct device *dev,
					       void (*after)(void *data),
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

/* a cycle at the end of the system sleep this is called in */
void apple_pd_cycle_request(struct apple_pd_cycle *c)
{
	WRITE_ONCE(c->wanted, true);
}
EXPORT_SYMBOL_GPL(apple_pd_cycle_request);
