// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC (System Management Controller) MFD driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/math.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/s2ram.h>
#include <linux/unaligned.h>

#define SMC_ENDPOINT			0x20

/* We don't actually know the true size here but this seem reasonable */
#define SMC_SHMEM_SIZE			0x1000
#define SMC_MAX_SIZE			255

#define SMC_MSG_READ_KEY		0x10
#define SMC_MSG_WRITE_KEY		0x11
#define SMC_MSG_GET_KEY_BY_INDEX	0x12
#define SMC_MSG_GET_KEY_INFO		0x13
#define SMC_MSG_INITIALIZE		0x17
#define SMC_MSG_NOTIFICATION		0x18
#define SMC_MSG_RW_KEY			0x20

#define SMC_DATA			GENMASK_ULL(63, 32)
#define SMC_WSIZE			GENMASK_ULL(31, 24)
#define SMC_SIZE			GENMASK_ULL(23, 16)
#define SMC_ID				GENMASK_ULL(15, 12)
#define SMC_MSG				GENMASK_ULL(7, 0)
#define SMC_RESULT			SMC_MSG

#define SMC_TIMEOUT_MS		500

static const struct mfd_cell apple_smc_devs[] = {
	MFD_CELL_NAME("macsmc-input"),
	MFD_CELL_NAME("macsmc-power"),
	MFD_CELL_NAME("macsmc-profile"),
	MFD_CELL_OF("macsmc-gpio", NULL, NULL, 0, 0, "apple,smc-gpio"),
	MFD_CELL_OF("macsmc-low-gpio", NULL, NULL, 0, 0, "apple,smc-low-gpio"),
	MFD_CELL_OF("macsmc-hwmon", NULL, NULL, 0, 0, "apple,smc-hwmon"),
	MFD_CELL_OF("macsmc-reboot", NULL, NULL, 0, 0, "apple,smc-reboot"),
	MFD_CELL_OF("macsmc-rtc", NULL, NULL, 0, 0, "apple,smc-rtc"),
};

static int apple_smc_cmd_locked(struct apple_smc *smc, u64 cmd, u64 arg,
				  u64 size, u64 wsize, u32 *ret_data)
{
	u8 result;
	int ret;
	u64 msg;

	lockdep_assert_held(&smc->mutex);

	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (smc->atomic_mode)
		return -EIO;
	/* Told the AP sleeps: macOS holds every key command back until the wake */
	if (smc->asleep)
		return -EBUSY;

	reinit_completion(&smc->cmd_done);

	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, cmd) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_WSIZE, wsize) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, arg));

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, false);
	if (ret) {
		dev_err(smc->dev, "Failed to send command\n");
		return ret;
	}

	if (wait_for_completion_timeout(&smc->cmd_done, msecs_to_jiffies(SMC_TIMEOUT_MS)) <= 0) {
		dev_err(smc->dev, "Command timed out (%llx)", msg);
		return -ETIMEDOUT;
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	if (ret_data)
		*ret_data = FIELD_GET(SMC_DATA, smc->cmd_ret);

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}

static int apple_smc_cmd(struct apple_smc *smc, u64 cmd, u64 arg,
			 u64 size, u64 wsize, u32 *ret_data)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_cmd_locked(smc, cmd, arg, size, wsize, ret_data);
}

static int apple_smc_rw_locked(struct apple_smc *smc, smc_key key,
				const void *wbuf, size_t wsize,
				void *rbuf, size_t rsize)
{
	u64 smc_size, smc_wsize;
	u32 rdata;
	int ret;
	u64 cmd;

	lockdep_assert_held(&smc->mutex);

	if (rsize > SMC_MAX_SIZE)
		return -EINVAL;
	if (wsize > SMC_MAX_SIZE)
		return -EINVAL;

	if (rsize && wsize) {
		cmd = SMC_MSG_RW_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		smc_size = rsize;
		smc_wsize = wsize;
	} else if (wsize && !rsize) {
		cmd = SMC_MSG_WRITE_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		/*
		 * Setting size to the length we want to write and wsize to 0
		 * looks silly but that's how the SMC protocol works ¯\_(ツ)_/¯
		 */
		smc_size = wsize;
		smc_wsize = 0;
	} else if (!wsize && rsize) {
		cmd = SMC_MSG_READ_KEY;
		smc_size = rsize;
		smc_wsize = 0;
	} else {
		return -EINVAL;
	}

	ret = apple_smc_cmd_locked(smc, cmd, key, smc_size, smc_wsize, &rdata);
	if (ret < 0)
		return ret;

	if (rsize) {
		/*
		 * Small data <= 4 bytes is returned as part of the reply
		 * message which is sent over the mailbox FIFO. Everything
		 * bigger has to be copied from SRAM which is mapped as
		 * Device memory.
		 */
		if (rsize <= 4)
			memcpy(rbuf, &rdata, rsize);
		else
			memcpy_fromio(rbuf, smc->shmem.iomem, rsize);
	}

	return ret;
}

int apple_smc_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, NULL, 0, buf, size);
}
EXPORT_SYMBOL(apple_smc_read);

int apple_smc_write(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, buf, size, NULL, 0);
}
EXPORT_SYMBOL(apple_smc_write);

int apple_smc_rw(struct apple_smc *smc, smc_key key, const void *wbuf, size_t wsize,
		 void *rbuf, size_t rsize)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, wbuf, wsize, rbuf, rsize);
}
EXPORT_SYMBOL(apple_smc_rw);

int apple_smc_get_key_by_index(struct apple_smc *smc, int index, smc_key *key)
{
	int ret;

	ret = apple_smc_cmd(smc, SMC_MSG_GET_KEY_BY_INDEX, index, 0, 0, key);

	*key = swab32(*key);
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_by_index);

int apple_smc_get_key_info(struct apple_smc *smc, smc_key key, struct apple_smc_key_info *info)
{
	u8 key_info[6];
	int ret;

	guard(mutex)(&smc->mutex);

	ret = apple_smc_cmd_locked(smc, SMC_MSG_GET_KEY_INFO, key, 0, 0, NULL);
	if (ret >= 0 && info) {
		memcpy_fromio(key_info, smc->shmem.iomem, sizeof(key_info));
		info->size = key_info[0];
		info->type_code = get_unaligned_be32(&key_info[1]);
		info->flags = key_info[5];
	}
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_info);

int apple_smc_enter_atomic(struct apple_smc *smc)
{
	guard(mutex)(&smc->mutex);

	/*
	 * Disable notifications since this is called before shutdown and no
	 * notification handler will be able to handle the notification
	 * using atomic operations only. Also ignore any failure here
	 * because we're about to shut down or reboot anyway.
	 * We can't use apple_smc_write_flag here since that would try to lock
	 * smc->mutex again.
	 */
	const u8 flag = 0;

	apple_smc_rw_locked(smc, SMC_KEY(NTAP), &flag, sizeof(flag), NULL, 0);

	smc->atomic_mode = true;

	return 0;
}
EXPORT_SYMBOL(apple_smc_enter_atomic);

int apple_smc_write_atomic(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	guard(spinlock_irqsave)(&smc->lock);
	unsigned int polls = 0;
	u8 result;
	int ret;
	u64 msg;

	if (size > SMC_MAX_SIZE || size == 0)
		return -EINVAL;

	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (!smc->atomic_mode)
		return -EIO;

	memcpy_toio(smc->shmem.iomem, buf, size);
	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, SMC_MSG_WRITE_KEY) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, key));
	smc->atomic_pending = true;

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, true);
	if (ret < 0) {
		/* no reply is coming: a pending flag left set would swallow the next command's */
		smc->atomic_pending = false;
		dev_err(smc->dev, "Failed to send command (%d)\n", ret);
		return ret;
	}

	/*
	 * Interrupts are off: the wait has the other commands' bound, so an SMC
	 * that never answers cannot hold the CPU here for good.
	 */
	while (smc->atomic_pending) {
		if (polls++ >= SMC_TIMEOUT_MS * 10) {
			/*
			 * The atomic mode ends at a resume: a flag left set
			 * would swallow the next reply.
			 */
			smc->atomic_pending = false;
			dev_err(smc->dev, "Atomic command timed out (%llx)", msg);
			return -ETIMEDOUT;
		}
		ret = apple_rtkit_poll(smc->rtk);
		if (ret < 0) {
			dev_err(smc->dev, "RTKit poll failed (%llx)", msg);
			return ret;
		}
		udelay(100);
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}
EXPORT_SYMBOL(apple_smc_write_atomic);

static void apple_smc_rtkit_crashed(void *cookie, const void *bfr, size_t bfr_len)
{
	struct apple_smc *smc = cookie;

	smc->boot_stage = APPLE_SMC_ERROR_CRASHED;
	dev_err(smc->dev, "SMC crashed! Your system will reboot in a few seconds...\n");
}

static int apple_smc_rtkit_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_smc *smc = cookie;
	size_t bfr_end;

	if (!bfr->iova) {
		dev_err(smc->dev, "RTKit wants a RAM buffer\n");
		return -EIO;
	}

	if (check_add_overflow(bfr->iova, bfr->size - 1, &bfr_end))
		return -EFAULT;

	if (bfr->iova < smc->sram->start || bfr->iova > smc->sram->end ||
	    bfr_end > smc->sram->end) {
		dev_err(smc->dev, "RTKit buffer request outside SRAM region: [0x%llx, 0x%llx]\n",
			(unsigned long long)bfr->iova,
			(unsigned long long)bfr_end);
		return -EFAULT;
	}

	bfr->iomem = smc->sram_base + (bfr->iova - smc->sram->start);
	bfr->is_mapped = true;

	return 0;
}

/*
 * The events that end a suspend to RAM, or its entry: what macsmc-input reports
 * as a wakeup, and the SMC's own word to an AP it was told sleeps, one for
 * whatever its wake mask lets through; MBSW names it.
 */
#define SMC_EV_WAKE	0x7007
#define SMC_EV_BTN	0x7201
#define SMC_EV_LID	0x7203

static bool apple_smc_event_wakes(u32 event)
{
	u8 what = event >> 8;

	switch (event >> 16) {
	case SMC_EV_WAKE:
		return true;
	case SMC_EV_BTN:	/* the power button or Touch ID's, pressed */
		return (what == 0x01 || what == 0x06) && (event & 0xff);
	case SMC_EV_LID:	/* opened */
		return !what;
	default:
		return false;
	}
}

/*
 * In the mailbox's interrupt, or a poll with interrupts off. The SMC sends an
 * event once, and its handlers run on a workqueue, which the entry's last step
 * does not wait for: told to the PM core here, so that it cannot be missed.
 */
static void apple_smc_sleep_event(struct apple_smc *smc, u32 event)
{
	if (!smc->entering)
		return;
	if ((smc->asleep || smc->atomic_mode) && !smc->wake_event)
		WRITE_ONCE(smc->wake_event, event);
	/*
	 * Not once the SoC slept: the event that woke it is sent in the resume,
	 * and an abort raised then stays up until the next suspend.
	 */
	if (!apple_s2ram_slept() && apple_smc_event_wakes(event))
		apple_s2ram_event(event);
}

static bool apple_smc_rtkit_recv_early(void *cookie, u8 endpoint, u64 message)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return false;
	}

	if (smc->boot_stage == APPLE_SMC_BOOTING) {
		int ret;

		smc->shmem.iova = message;
		smc->shmem.size = SMC_SHMEM_SIZE;
		ret = apple_smc_rtkit_shmem_setup(smc, &smc->shmem);
		if (ret < 0) {
			smc->boot_stage = APPLE_SMC_ERROR_NO_SHMEM;
			dev_err(smc->dev, "Failed to initialize shared memory (%d)\n", ret);
		} else {
			smc->boot_stage = APPLE_SMC_INITIALIZED;
		}
		complete(&smc->init_done);
	} else if (FIELD_GET(SMC_MSG, message) == SMC_MSG_NOTIFICATION) {
		/* Handle these in the RTKit worker thread */
		apple_smc_sleep_event(smc, FIELD_GET(SMC_DATA, message));
		return false;
	} else {
		smc->cmd_ret = message;
		if (smc->atomic_pending)
			smc->atomic_pending = false;
		else
			complete(&smc->cmd_done);
	}

	return true;
}

static void apple_smc_rtkit_recv(void *cookie, u8 endpoint, u64 message)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return;
	}

	if (FIELD_GET(SMC_MSG, message) != SMC_MSG_NOTIFICATION) {
		dev_warn(smc->dev, "Received unknown message from worker: 0x%llx\n", message);
		return;
	}

	blocking_notifier_call_chain(&smc->event_handlers, FIELD_GET(SMC_DATA, message), NULL);
}

static const struct apple_rtkit_ops apple_smc_rtkit_ops = {
	.crashed = apple_smc_rtkit_crashed,
	.recv_message = apple_smc_rtkit_recv,
	.recv_message_early = apple_smc_rtkit_recv_early,
	.shmem_setup = apple_smc_rtkit_shmem_setup,
};

static void apple_smc_rtkit_shutdown(void *data)
{
	struct apple_smc *smc = data;

	/* Shut down SMC firmware, if it's not completely wedged */
	if (apple_rtkit_is_running(smc->rtk))
		apple_rtkit_quiesce(smc->rtk);
}

static void apple_smc_disable_notifications(void *data)
{
	struct apple_smc *smc = data;

	apple_smc_write_flag(smc, SMC_KEY(NTAP), false);
}

static int apple_smc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc;
	__be32 count;
	int ret;

	smc = devm_kzalloc(dev, sizeof(*smc), GFP_KERNEL);
	if (!smc)
		return -ENOMEM;

	mutex_init(&smc->mutex);
	spin_lock_init(&smc->lock);
	smc->dev = &pdev->dev;
	smc->sram_base = devm_platform_get_and_ioremap_resource(pdev, 1, &smc->sram);
	if (IS_ERR(smc->sram_base))
		return dev_err_probe(dev, PTR_ERR(smc->sram_base), "Failed to map SRAM region");

	smc->rtk = devm_apple_rtkit_init(dev, smc, NULL, 0, &apple_smc_rtkit_ops);
	if (IS_ERR(smc->rtk))
		return dev_err_probe(dev, PTR_ERR(smc->rtk), "Failed to initialize RTKit");

	smc->boot_stage = APPLE_SMC_BOOTING;
	ret = apple_rtkit_wake(smc->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to wake up SMC");

	ret = devm_add_action_or_reset(dev, apple_smc_rtkit_shutdown, smc);
	if (ret)
		return ret;

	ret = apple_rtkit_start_ep(smc->rtk, SMC_ENDPOINT);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to start SMC endpoint");

	init_completion(&smc->init_done);
	init_completion(&smc->cmd_done);

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT,
				       FIELD_PREP(SMC_MSG, SMC_MSG_INITIALIZE), NULL, false);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to send init message");

	if (wait_for_completion_timeout(&smc->init_done, msecs_to_jiffies(SMC_TIMEOUT_MS)) == 0) {
		dev_err(dev, "Timed out initializing SMC");
		return -ETIMEDOUT;
	}

	if (smc->boot_stage != APPLE_SMC_INITIALIZED) {
		dev_err(dev, "SMC failed to boot successfully, boot stage=%d\n", smc->boot_stage);
		return -EIO;
	}

	dev_set_drvdata(&pdev->dev, smc);
	BLOCKING_INIT_NOTIFIER_HEAD(&smc->event_handlers);

	ret = apple_smc_read(smc, SMC_KEY(#KEY), &count, sizeof(count));
	if (ret >= 0 && ret != sizeof(count))
		ret = -EINVAL;
	if (ret < 0)
		return dev_err_probe(smc->dev, ret, "Failed to get key count");
	smc->key_count = be32_to_cpu(count);

	/* Enable notifications */
	apple_smc_write_flag(smc, SMC_KEY(NTAP), true);
	ret = devm_add_action_or_reset(dev, apple_smc_disable_notifications, smc);
	if (ret)
		return ret;

	ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE,
				   apple_smc_devs, ARRAY_SIZE(apple_smc_devs),
				   NULL, 0, NULL);
	if (ret)
		return dev_err_probe(smc->dev, ret, "Failed to register sub-devices");


	return 0;
}

/*
 * A suspend to RAM, as macOS 27 tells the SMC (AppleSMCPMU, AppleSMC,
 * AppleSMCKeysEndpoint), in its order:
 *
 *  - MBSE = slpw before the drivers sleep, pmVC (the VDD_CIO rail's request) a
 *    while after it, and WKTP = 2 when the SMC's own turn comes;
 *  - pmVC again after the SMC's children;
 *  - in the boot CPU's last step, with interrupts off and after the CPU
 *    clusters are down: MBSE = slpa, then the AP power state 0x201. From slpa on
 *    the SMC waits for the AP's power to go, and resets a Mac whose does not
 *    (seen after 20 to 70 s), so nothing may end the entry after it;
 *  - at the wake 0x20, MBSE and MBSW (the wake's reasons) read, MBSE = waka and
 *    pmVC once more;
 *  - WKTP = 0 once the wake is a full one. The SMC takes every wake for one of
 *    macOS's silent ones ("power nap") until then: it keeps the fans off,
 *    refuses their targets, and asks the AP to sleep again once the Mac is warm.
 *    macOS's powerd sends it (_unclamp_silent_running) with the display's power,
 *    a user's activity or a program that wants the Mac up. Linux has no other
 *    kind of wake.
 *
 * The waits are the M3 Max's apple,smc-sleep-policy. The commit's, after the
 * echo of 0x201, is the core driver's.
 */
#define SMC_SLPW_PMVC_US	170000
#define SMC_PMVC_SLPA_MS	355
#define SMC_SLPA_IDLE_US	2300

/* An entry's last look before anything goes down */
static void apple_smc_sleep_poll(void *data)
{
	struct apple_smc *smc = data;

	apple_rtkit_poll(smc->rtk);
}

static int apple_smc_ap_sleeps(void *data)
{
	struct apple_smc *smc = data;
	int ret;

	/* only for its own length: after it, asleep refuses commands until the wake */
	smc->atomic_mode = true;
	ret = apple_smc_write_u32_atomic(smc, SMC_KEY(MBSE), SMC_KEY(slpa));
	if (ret < 0) {
		smc->atomic_mode = false;
		return ret;
	}
	udelay(SMC_SLPA_IDLE_US);
	ret = apple_rtkit_ap_sleep_atomic(smc->rtk);
	smc->asleep = true;
	smc->atomic_mode = false;
	return ret;
}

static const struct apple_s2ram_smc_ops apple_smc_s2ram_ops = {
	.poll = apple_smc_sleep_poll,
	.ap_sleeps = apple_smc_ap_sleeps,
};

static void apple_smc_vdd_cio(struct apple_smc *smc)
{
	u32 val = apple_s2ram_vdd_cio();
	int ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), val);

	if (ret)
		dev_warn(smc->dev, "pmVC = %#x: %d\n", val, ret);
}

static int apple_smc_prepare(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	smc->entering = apple_s2ram_entering();
	if (!smc->entering)
		return 0;
	smc->wake_event = 0;
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpw));
	if (ret)
		dev_warn(dev, "MBSE = slpw: %d\n", ret);
	smc->sleep_told = true;
	fsleep(SMC_SLPW_PMVC_US);
	apple_smc_vdd_cio(smc);
	return 0;
}

static int apple_smc_suspend(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!smc->entering)
		return 0;
	/* the SoC's way down starts the nap, whatever becomes of this write */
	smc->napping = true;
	if (!apple_smc_key_exists(smc, SMC_KEY(WKTP)))
		return 0;
	ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), 2);
	if (ret)
		dev_warn(dev, "WKTP = 2: %d\n", ret);
	return 0;
}

static int apple_smc_resume(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!smc->napping)
		return 0;
	smc->napping = false;
	ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), 0);
	if (ret && apple_smc_key_exists(smc, SMC_KEY(WKTP)))
		dev_warn(dev, "WKTP = 0: %d, the fans may stay off\n", ret);
	return 0;
}

static int apple_smc_suspend_late(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (!smc->entering)
		return 0;
	/* the USB blocks' power is as the sleep has it by now */
	apple_smc_vdd_cio(smc);
	msleep(SMC_PMVC_SLPA_MS);
	apple_s2ram_set_smc(&apple_smc_s2ram_ops, smc);
	return 0;
}

/*
 * MBSW, the event that made the SMC wake the AP, latched from slpa to waka: the
 * ADT's event_name-bitN of smc-pmu. Its default mask lets nearly all of them
 * through, so nothing has to be armed. The alarm is the PMU's and wakes the AP
 * itself: no bit here.
 */
static void apple_smc_wake_reason(struct apple_smc *smc, u64 mbsw)
{
	static const char * const names[64] = {
		[0] = "the power button", [8] = "the lid", [9] = "the SD slot",
		[10] = "the headphone jack", [11] = "the charger",
		[12] = "the keyboard or touchpad", [13] = "Wi-Fi or Bluetooth",
		[40] = "power attached", [41] = "power detached", [42] = "a USB-C plug",
		[43] = "a USB 2 plug", [44] = "a USB 2 wakeup", [45] = "aupo", [48] = "rtc",
	};
	u32 event = READ_ONCE(smc->wake_event);

	if (!mbsw && !event)
		dev_info(smc->dev, "woken by no event of the SMC's\n");
	else
		dev_info(smc->dev, "woken by %s (MBSW %#llx), first event %#010x\n",
			 mbsw ? names[__ffs64(mbsw)] ?: "an event with no name" : "no reason",
			 mbsw, event);
}

static void apple_smc_wake(struct apple_smc *smc)
{
	bool asleep = smc->asleep;
	u32 mbse = 0;
	u64 mbsw = 0;
	int ret, acked;

	/*
	 * 0x20 only after a 0x201: the SMC panics on the AP power state it already
	 * holds ("Invalid AP power", then a reset), which an entry that stopped
	 * before its last step would send it.
	 */
	ret = apple_rtkit_send_ap_awake(smc->rtk);
	if (ret > 0)
		ret = read_poll_timeout(apple_rtkit_ap_asleep_acked, acked, acked, 1000,
					SMC_TIMEOUT_MS * USEC_PER_MSEC, false, smc->rtk, false) ?:
		      min(acked, 0);
	if (ret < 0)
		dev_warn(smc->dev, "the AP's wake: %d\n", ret);
	mutex_lock(&smc->mutex);
	smc->asleep = false;
	mutex_unlock(&smc->mutex);

	/* macOS reads both before waka, which clears the reasons */
	apple_smc_read_u32(smc, SMC_KEY(MBSE), &mbse);
	ret = apple_smc_read(smc, SMC_KEY(MBSW), &mbsw, sizeof(mbsw));
	if (asleep && ret >= 0)
		apple_smc_wake_reason(smc, mbsw);
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));
	if (ret)
		dev_warn(smc->dev, "MBSE = waka: %d (MBSE was %#x)\n", ret, mbse);
	apple_smc_vdd_cio(smc);
	smc->sleep_told = false;
}

static int apple_smc_resume_early(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (!smc->entering)
		return 0;
	apple_s2ram_set_smc(NULL, NULL);
	if (smc->asleep)
		apple_smc_wake(smc);
	/* nor after an entry that was given up: no event ends anything now */
	smc->entering = false;
	return 0;
}

/* An entry that stopped before its last step still told the SMC slpw */
static void apple_smc_complete(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (smc->sleep_told)
		apple_smc_wake(smc);
	smc->entering = false;
}

static const struct dev_pm_ops apple_smc_pm_ops = {
	.prepare = apple_smc_prepare,
	.complete = apple_smc_complete,
	SYSTEM_SLEEP_PM_OPS(apple_smc_suspend, apple_smc_resume)
	LATE_SYSTEM_SLEEP_PM_OPS(apple_smc_suspend_late, apple_smc_resume_early)
};

static const struct of_device_id apple_smc_of_match[] = {
	{ .compatible = "apple,t8103-smc" },
	{ .compatible = "apple,smc" },
	{},
};
MODULE_DEVICE_TABLE(of, apple_smc_of_match);

static struct platform_driver apple_smc_driver = {
	.driver = {
		.name = "macsmc",
		.of_match_table = apple_smc_of_match,
		.pm = pm_sleep_ptr(&apple_smc_pm_ops),
	},
	.probe = apple_smc_probe,
};
module_platform_driver(apple_smc_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC driver");
