// SPDX-License-Identifier: GPL-2.0

#include <linux/interrupt.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/apple/s2ram.h>
#include <linux/spmi.h>
#include <linux/suspend.h>

#include "tps6598x.h"

#define tps_to_sn(tps) container_of_const((tps), struct sn201202x, cd.tps)

/* From the last register access or event to the controller's sleep */
#define SN201202X_AUTOSUSPEND_MS 1000

/* As macOS: the wait for a wakeup's interrupt, and the misses after which no sleep is sent */
#define SN201202X_WAKE_MS 2000
#define SN201202X_WAKES_MISSED 3

/*
 * The interrupt tells that the controller is awake, whatever the command's reply was. One that
 * stays out is waited for once: the access goes on, and the next one asks again.
 */
static int sn201202x_wake(struct sn201202x *sn)
{
	int err;

	reinit_completion(&sn->wake_completion);
	err = spmi_command_wakeup(sn->sdev);
	sn->maybe_asleep = !wait_for_completion_timeout(&sn->wake_completion,
							msecs_to_jiffies(SN201202X_WAKE_MS));
	if (!sn->maybe_asleep)
		return 0;

	sn->wakes_missed++;
	err = err ?: -ETIMEDOUT;
	dev_warn(&sn->sdev->dev, "no answer to a wakeup: %d\n", err);
	return err;
}

static int regmap_sn201202x_select_reg(struct spmi_device *sdev, u8 reg)
{
	int err;
	u8 val;
	bool warned = false;
	int attempts = 5;
	struct tps6598x *tps = spmi_device_get_drvdata(sdev);
	struct sn201202x *sn = tps_to_sn(tps);

	if (reg >= 0x80) {
		WARN_ON(1);
		return -EINVAL;
	}
	if (sn->maybe_asleep)
		sn201202x_wake(sn);
	reinit_completion(&sn->select_completion);
	err = spmi_register_zero_write(sdev, reg);
	if (err)
		return err;

	if (!wait_for_completion_timeout(&sn->select_completion, msecs_to_jiffies(100)))
		return -ETIMEDOUT;
	sn->maybe_asleep = false;

	while (--attempts) {
		err = spmi_register_read(sdev, 0, &val);
		if (err)
			return err;
		if (val == (reg | 0x80)) {
			if (!warned) {
				dev_warn(tps->dev,
					 "Got interrupt but selection not complete?\n");
				warned = true;
			}
			msleep(20);
			continue;
		}
		if (val == reg)
			return 0;
		return -EIO;
	}

	return -EIO;
}

static int regmap_sn201202x_read(void *context,
				 const void *reg, size_t reg_size,
				 void *val, size_t val_size)
{
	struct spmi_device *sdev = context;
	int err;
	unsigned int offset = 0x20;
	size_t len;
	u8 addr;

	if (reg_size != 1) {
		WARN_ON(1);
		return -EINVAL;
	}
	if (val_size > 0x40) {
		WARN_ON(1);
		return -EINVAL;
	}

	addr = *(u8 *)reg;

	PM_RUNTIME_ACQUIRE_AUTOSUSPEND(&sdev->dev, pm);
	err = PM_RUNTIME_ACQUIRE_ERR(&pm);
	if (err)
		return err;

	err = regmap_sn201202x_select_reg(context, addr);
	if (err)
		return err;

	while (val_size) {
		len = min_t(size_t, val_size, 16);
		err = spmi_ext_register_read(context, offset, val, len);
		if (err)
			return err;
		offset += len;
		val += len;
		val_size -= len;
	}

	return 0;
}

static int regmap_sn201202x_write(void *context, const void *data,
				  size_t count)
{
	struct spmi_device *sdev = context;
	int err;
	unsigned int offset = 0xa0;
	size_t len;
	u8 addr;

	if (count < 1) {
		WARN_ON(1);
		return -EINVAL;
	}

	addr = *(u8 *)data;
	data += 1;
	count -= 1;

	if (count > 0x40) {
		WARN_ON(1);
		return -EINVAL;
	}

	PM_RUNTIME_ACQUIRE_AUTOSUSPEND(&sdev->dev, pm);
	err = PM_RUNTIME_ACQUIRE_ERR(&pm);
	if (err)
		return err;

	err = regmap_sn201202x_select_reg(context, addr);
	if (err)
		return err;

	while (count) {
		len = min_t(size_t, count, 16);
		err = spmi_ext_register_write(context, offset, data, len);
		if (err)
			return err;
		offset += len;
		data += len;
		count -= len;
	}

	return err;
}

static irqreturn_t sn201202x_irq(int irq, void *data)
{
	struct completion *c = data;

	complete(c);
	return IRQ_HANDLED;
}

static const struct regmap_bus regmap_sn201202x = {
	.read				= regmap_sn201202x_read,
	.write				= regmap_sn201202x_write,
	.reg_format_endian_default	= REGMAP_ENDIAN_NATIVE,
	.val_format_endian_default	= REGMAP_ENDIAN_NATIVE,
};

static struct regmap *__devm_regmap_init_sn201202x(struct spmi_device *sdev,
						   const struct regmap_config *config,
						   struct lock_class_key *lock_key,
						   const char *lock_name)
{
	return __devm_regmap_init(&sdev->dev, &regmap_sn201202x, sdev, config,
				  lock_key, lock_name);
}

#define devm_regmap_init_sn201202x(dev, config)				\
	__regmap_lockdep_wrapper(__devm_regmap_init_sn201202x, #config,	\
				dev, config)

static const struct of_device_id sn201202x_of_match[] = {
	{ .compatible = "apple,sn201202x", (void *)TIPD_VARIANT_SN201202X},
	{}
};

static int sn201202x_sleep(struct sn201202x *sn)
{
	int err;

	reinit_completion(&sn->sleep_completion);
	err = spmi_command_sleep(sn->sdev);
	if (err)
		return err;
	if (!wait_for_completion_timeout(&sn->sleep_completion, msecs_to_jiffies(100)))
		dev_err_ratelimited(&sn->sdev->dev, "Waiting for sleep complete irq timed out\n");
	return 0;
}

static int sn201202x_probe(struct spmi_device *device)
{
	const struct of_device_id *match;
	const struct tipd_data *data;
	struct sn201202x *sn;
	struct tps6598x *tps;
	int irq_select, irq_sleep, irq_wake;
	int ret;

	match = of_match_device(sn201202x_of_match, &device->dev);
	if (!match)
		return -EINVAL;
	data = tipd_hw_variants[(enum tipd_hw_variant)match->data];

	sn = devm_kzalloc(&device->dev, data->tps_struct_size, GFP_KERNEL);
	if (!sn)
		return -ENOMEM;
	sn->sdev = device;
	tps = &sn->cd.tps;

	mutex_init(&tps->lock);
	tps->dev = &device->dev;
	tps->data = data;

	tps->irq = of_irq_get_byname(device->dev.of_node, "irq");
	if (tps->irq < 0)
		return tps->irq;
	irq_select = of_irq_get_byname(device->dev.of_node, "select");
	if (irq_select < 0)
		return irq_select;
	irq_sleep = of_irq_get_byname(device->dev.of_node, "sleep");
	if (irq_sleep < 0)
		return irq_sleep;
	irq_wake = of_irq_get_byname(device->dev.of_node, "wake");
	if (irq_wake < 0)
		return irq_wake;

	init_completion(&sn->select_completion);
	init_completion(&sn->sleep_completion);
	init_completion(&sn->wake_completion);

	ret = devm_request_irq(&device->dev, irq_select, sn201202x_irq,
			       0, NULL, &sn->select_completion);
	if (ret)
		return ret;
	ret = devm_request_irq(&device->dev, irq_sleep, sn201202x_irq,
			       0, NULL, &sn->sleep_completion);
	if (ret)
		return ret;
	ret = devm_request_irq(&device->dev, irq_wake, sn201202x_irq,
			       0, NULL, &sn->wake_completion);
	if (ret)
		return ret;

	spmi_device_set_drvdata(device, tps);
	tps->regmap = devm_regmap_init_sn201202x(device, &tps6598x_regmap_config);
	if (IS_ERR(tps->regmap))
		return PTR_ERR(tps->regmap);

	ret = sn201202x_wake(sn);
	if (ret)
		return ret;

	ret = tipd_init(tps);
	if (ret) {
		spmi_command_sleep(device);
		return ret;
	}

	/* The bus holds a reference for a driver that knows nothing of runtime PM: let go here */
	pm_runtime_set_autosuspend_delay(&device->dev, SN201202X_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(&device->dev);
	pm_runtime_put_autosuspend(&device->dev);
	return 0;
}

static void sn201202x_remove(struct spmi_device *device)
{
	struct tps6598x *tps = spmi_device_get_drvdata(device);
	struct sn201202x *sn = tps_to_sn(tps);

	/* Awake already, by the bus. Its reference from before the probe is given back */
	pm_runtime_get_noresume(&device->dev);
	pm_runtime_dont_use_autosuspend(&device->dev);

	tipd_remove(tps);
	spmi_command_sleep(sn->sdev);
}

/*
 * For a suspend to RAM macOS puts each port controller in system power state
 * S3, about a second before its sleep's commit, and back in S0 at the wake.
 */
static int sn201202x_power_state(struct tps6598x *tps, u8 state)
{
	int err;

	mutex_lock(&tps->lock);
	err = tps->data->switch_power_state(tps, state);
	mutex_unlock(&tps->lock);
	if (err)
		dev_warn(tps->dev, "system power state S%u: %d\n", state, err);
	else
		dev_dbg(tps->dev, "system power state S%u\n", state);
	return err;
}

/* Never fails: runtime PM keeps an error, and refuses every access after it */
static int __maybe_unused sn201202x_runtime_resume(struct device *dev)
{
	struct tps6598x *tps = dev_get_drvdata(dev);
	struct sn201202x *sn = tps_to_sn(tps);

	sn201202x_wake(sn);
	return 0;
}

/*
 * Between two events on the port the controller has nothing to do for Linux: it raises its
 * interrupt from its sleep, and its firmware goes on with the port.
 *
 * No lock is taken: a holder of tps->lock may be waiting for this to end, for an access. What
 * is read is written with a reference held.
 */
static int __maybe_unused sn201202x_runtime_suspend(struct device *dev)
{
	struct tps6598x *tps = dev_get_drvdata(dev);
	struct sn201202x *sn = tps_to_sn(tps);

	if (sn->maybe_asleep || sn->wakes_missed >= SN201202X_WAKES_MISSED)
		return -EBUSY;

	if (tps->status & TPS_STATUS_PLUG_PRESENT) {
		/* Until the event that ends the mode */
		if (tps->data_status & (TPS_DATA_STATUS_DP_CONNECTION |
					TPS_DATA_STATUS_TBT_CONNECTION |
					CD321X_DATA_STATUS_USB4_CONNECTION))
			return -EBUSY;

		/* Asked again a delay later */
		if (ktime_before(ktime_get(), sn->cd.contract_by)) {
			pm_runtime_mark_last_busy(dev);
			return -EBUSY;
		}
	}

	if (sn201202x_sleep(sn)) {
		/* Asleep or not is not known */
		sn201202x_wake(sn);
		return -EBUSY;
	}
	return 0;
}

static int __maybe_unused sn201202x_resume(struct device *dev)
{
	struct tps6598x *tps = dev_get_drvdata(dev);
	struct sn201202x *sn = tps_to_sn(tps);
	int err;

	sn201202x_wake(sn);
	enable_irq(tps->irq);
	if (sn->s3_sent) {
		sn->s3_sent = false;
		sn201202x_power_state(tps, TPS_SYSTEM_POWER_STATE_S0);
	}
	err = tipd_resume(tps);
	if (!err && pm_suspend_via_firmware())
		cd321x_look_again(tps);
	return err;
}

static int __maybe_unused sn201202x_suspend(struct device *dev)
{
	struct tps6598x *tps = dev_get_drvdata(dev);
	struct sn201202x *sn = tps_to_sn(tps);
	int err;

	/* Awake to runtime PM until the resume: a system sleep holds a reference */
	err = pm_runtime_resume(dev);
	if (err < 0)
		return err;

	err = tipd_suspend(tps);
	if (err)
		return err;
	sn->s3_sent = apple_s2ram_entering() &&
		      tps->data->switch_power_state &&
		      !sn201202x_power_state(tps, TPS_SYSTEM_POWER_STATE_S3);
	/*
	 * An event from here on is handled after the wake: its handler reads the controller,
	 * and the interrupts of a sleep are replayed before sn201202x_resume().
	 */
	disable_irq(tps->irq);
	err = sn201202x_sleep(sn);
	if (err)
		goto out_resume;

	return 0;

out_resume:
	/* Asleep or not is not known */
	sn201202x_wake(sn);
	enable_irq(tps->irq);
	if (sn->s3_sent) {
		sn->s3_sent = false;
		sn201202x_power_state(tps, TPS_SYSTEM_POWER_STATE_S0);
	}
	tipd_resume(tps);
	return err;
}

MODULE_DEVICE_TABLE(of, sn201202x_of_match);

static const struct dev_pm_ops sn201202x_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(sn201202x_suspend, sn201202x_resume)
	SET_RUNTIME_PM_OPS(sn201202x_runtime_suspend, sn201202x_runtime_resume, NULL)
};

static struct spmi_driver sn201202x_driver = {
	.driver = {
		.name = "sn201202x",
		.pm = &sn201202x_pm_ops,
		.of_match_table = sn201202x_of_match,
	},
	.probe = sn201202x_probe,
	.remove = sn201202x_remove,
};
module_spmi_driver(sn201202x_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TI SN201202x USB Power Delivery Controller Driver");
