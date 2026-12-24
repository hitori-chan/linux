// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC (System Management Controller) MFD driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <clocksource/arm_arch_timer.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#include <asm/arch_timer.h>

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
	/* Told the AP sleeps: macOS blocks every key command until the wake */
	if (smc->s2r_asleep)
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
			/* the atomic mode ends at a resume: a flag left set would swallow the next reply */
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
 * The events that end a suspend to RAM, or its entry: what macsmc-input reports as a wakeup, and the SMC's own word to an
 * AP it was told sleeps, one for whatever its wake mask lets through (rda t603xsmc_273 0x98a4, 0x1bca4; MBSW names it).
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
 * In the mailbox's interrupt or a poll with interrupts off. The SMC sends an event once, and its handlers run on a
 * workqueue, which the entry's last step does not wait for: told to the PM core here, so that it cannot be missed.
 */
static void apple_smc_s2r_event(struct apple_smc *smc, u32 event)
{
	if (!smc->s2r)
		return;
	if ((smc->s2r_asleep || smc->atomic_mode) && !smc->s2r_event)
		WRITE_ONCE(smc->s2r_event, event);
	if (!apple_smc_event_wakes(event))
		return;
	if (!READ_ONCE(apple_s2ram_late_event))
		WRITE_ONCE(apple_s2ram_late_event, event);
	pm_system_wakeup();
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
		apple_smc_s2r_event(smc, FIELD_GET(SMC_DATA, message));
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
 * A suspend to RAM, as macOS 27.2 tells the SMC (AppleSMCPMU, AppleSMC, AppleSMCKeysEndpoint): MBSE = slpw before
 * the drivers sleep, WKTP = 2 when the SMC sleeps, MBSE = slpa after its children (no key command after it until
 * the wake) and the AP power state 0x201; at the wake 0x20, MBSE and MBSW (the wake reasons) read, MBSE = waka.
 * Only for mem, which this platform offers only with arch/arm64's apple_s2ram.
 */
#define SMC_S2R_SLPW	BIT(0)
#define SMC_S2R_WKTP	BIT(1)
#define SMC_S2R_SLPA	BIT(2)
#define SMC_S2R_APPWR	BIT(3)
#define SMC_S2R_STAGE	BIT(4)	/* macsmc-reboot's boot stage 0x50 */
/* [tr] iBoot's halt word, slps, in place of slpa (pmu-sleep.md §2): an attended entry only */
#define SMC_S2R_SLPS	BIT(5)
/*
 * Build 46: pmVC, the VDD_CIO rail's request, as macOS 27.2's PMGR writes it at each sleep (syncVddCioState, rda
 * AppleT6031PMGR_272 0xfffffe0009f8c904; 0x101 while any ATC's usb_aon is on, else 0x100: IDLE-SOC.md), at the
 * spacings macOS keeps on the M3 Pro (the M3 Pro's apple,smc-sleep-policy, minimums; not read here): 286.3 ms after
 * slpw, again in the late suspend, 4.446 s before slpa, and the AP power state 560 us after slpa. At the wake again,
 * after waka, by the same rule (macOS writes it at each wake).
 */
#define SMC_S2R_PMVC	BIT(6)
/*
 * Build 48: slpa and the AP power state late, in the boot CPU's last step with interrupts off (atomic SMC write,
 * the echo polled), after quiesceHW as macOS's SMC sleep actions follow the PMGR's (S2RAM.md "The order"), the
 * commit 9.51 ms or more after the echo (the M3 Pro's apple,smc-sleep-policy, not read here: slpa, 560 us, AP idle,
 * 9510 us, the commit). Not in ->suspend_late then.
 */
#define SMC_S2R_LATE	BIT(7)
#define SMC_S2R_ACK_POLL_US	50000
#define SMC_S2R_SLPW_PMVC_US	286300
#define SMC_S2R_PMVC_SLPA_MS	4446
#define SMC_S2R_SLPA_IDLE_US	560
/*
 * Build 72: the M3 Max's own spacings in place of the M3 Pro's above (Aurora's apple,smc-sleep-policy for t6031, in its
 * first head that slept; linux#6131): slpw to pmVC 170 ms, pmVC to slpa 355 ms, slpa to the AP idle 2.3 ms, and 50 ms to
 * the commit (the boot CPU's last step reads apple_s2ram_max_waits).
 */
#define SMC_S2R_MAX	BIT(8)
#define SMC_S2R_MAX_SLPW_PMVC_US	170000
#define SMC_S2R_MAX_PMVC_SLPA_MS	355
#define SMC_S2R_MAX_SLPA_IDLE_US	2300
/*
 * slpa late by default: sent from ->suspend_late (0x1f) it starts the SMC's own wait for the AP's power-down, and a
 * suspend that comes back short of its last step (pm_test, an error) is reset by the SMC some 70 s later.
 */
unsigned int apple_smc_s2r_handshake = 0x9f;
EXPORT_SYMBOL_GPL(apple_smc_s2r_handshake);
module_param_named(s2r_handshake, apple_smc_s2r_handshake, uint, 0644);
MODULE_PARM_DESC(s2r_handshake, "Tell the SMC of a suspend to RAM as macOS does: 1 slpw, 2 WKTP, 4 slpa, 8 AP power, 16 boot stage; 32 [tr] slps for slpa; 64 pmVC at macOS's spacings; 128 slpa and the AP power late, in the boot CPU's last step; 256 the M3 Max's spacings");

/* build 48: the SMC armed for the late notice (handshake 128), for the boot CPU's last step */
static struct apple_smc *apple_smc_late;

static bool apple_smc_s2r_max(void)
{
	return apple_smc_s2r_handshake & SMC_S2R_MAX;
}

static void apple_smc_s2r_late_look(void)
{
	struct apple_smc *smc = READ_ONCE(apple_smc_late);

	if (smc)
		apple_rtkit_poll(smc->rtk);
}

static int apple_smc_s2r_late_notice(void)
{
	struct apple_smc *smc = READ_ONCE(apple_smc_late);
	u64 f = arch_timer_get_cntfrq(), t0, t1;
	unsigned int us;
	int ret, acked = 0;

	if (!smc)
		return -ENODEV;
	/* atomic for its own length: after it, s2r_asleep refuses commands until the wake (not -EIO) */
	smc->atomic_mode = true;
	ret = apple_smc_write_u32_atomic(smc, SMC_KEY(MBSE), SMC_KEY(slpa));
	apple_s2ram_socd(0x192, 0, (u32)ret);	/* [tr] */
	/* [tr] build 49: the summary the last step marks (0x1a1): pmVC sent and its result, slpa's */
	apple_s2ram_late_info = (u16)ret | (u64)smc->s2r_pmvc << 48 | (u64)(u8)smc->s2r_pmvc_ret << 56;
	if (ret < 0) {
		smc->atomic_mode = false;
		return ret;
	}
	smc->s2r_told = true;
	udelay(apple_smc_s2r_max() ? SMC_S2R_MAX_SLPA_IDLE_US : SMC_S2R_SLPA_IDLE_US);
	t0 = __arch_counter_get_cntvct();
	ret = apple_rtkit_send_ap_asleep_atomic(smc->rtk);
	smc->s2r_asleep = true;
	smc->s2r_ap_told = !ret;
	for (us = 0; !ret && us < SMC_S2R_ACK_POLL_US; us += 10) {
		acked = apple_rtkit_ap_asleep_acked(smc->rtk, true);
		if (acked)
			break;
		udelay(10);
	}
	t1 = __arch_counter_get_cntvct();
	/* [tr] 0x194's neighbour: the echo (1, 0 none, negative another) and its microseconds */
	apple_s2ram_socd(0x195, (u32)(ret ?: acked), div64_u64((t1 - t0) * USEC_PER_SEC, f));
	/* [tr] build 49: the echo (or the send's error) and its microseconds */
	apple_s2ram_late_info |= (u64)(u16)(ret ?: acked) << 16 |
				 (u64)min_t(u64, div64_u64((t1 - t0) * USEC_PER_SEC, f), 0xffff) << 32;
	smc->atomic_mode = false;
	if (ret)
		return ret;
	return acked == 1 ? 0 : (acked ?: -ETIMEDOUT);
}

static int apple_smc_s2r_pmvc(struct apple_smc *smc, u32 val)
{
	int ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), val);

	if (ret)
		dev_warn(smc->dev, "s2r: pmVC = %#x: %d\n", val, ret);
	smc->s2r_pmvc = true;
	smc->s2r_pmvc_ret = ret;
	smc->s2r_pmvc_at = ktime_get();
	apple_s2ram_socd(0x194, val, (u32)ret);	/* [tr] */
	return ret;
}

static int apple_smc_prepare(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	WRITE_ONCE(apple_s2ram_late_event, 0);
	smc->s2r = apple_smc_s2r_handshake && pm_suspend_target_state == PM_SUSPEND_MEM;
	if (!smc->s2r)
		return 0;
	smc->s2r_pmvc = false;
	smc->s2r_event = 0;
	dev_info(dev, "s2r: handshake %#x\n", apple_smc_s2r_handshake);
	if (!(apple_smc_s2r_handshake & SMC_S2R_SLPW))
		return 0;
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpw));
	if (ret)
		dev_warn(dev, "s2r: MBSE = slpw: %d\n", ret);
	apple_s2ram_socd(0x190, (u32)ret, 0);	/* [tr] */
	smc->s2r_told = true;
	if (apple_smc_s2r_handshake & SMC_S2R_PMVC) {
		fsleep(apple_smc_s2r_max() ? SMC_S2R_MAX_SLPW_PMVC_US : SMC_S2R_SLPW_PMVC_US);
		apple_smc_s2r_pmvc(smc, apple_s2ram_vdd_cio());
	}
	return 0;
}

static int apple_smc_suspend(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!smc->s2r || !(apple_smc_s2r_handshake & SMC_S2R_WKTP) || !apple_smc_key_exists(smc, SMC_KEY(WKTP)))
		return 0;
	ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), 2);
	if (ret)
		dev_warn(dev, "s2r: WKTP = 2: %d\n", ret);
	apple_s2ram_socd(0x191, (u32)ret, 0);	/* [tr] */
	return 0;
}

static int apple_smc_suspend_late(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!smc->s2r || !(apple_smc_s2r_handshake & (SMC_S2R_SLPA | SMC_S2R_APPWR)))
		return 0;
	if (apple_smc_s2r_handshake & SMC_S2R_PMVC) {
		s64 left;

		/* again after the other devices' suspend (macOS's after ANS's stop), then its wait before slpa */
		apple_smc_s2r_pmvc(smc, apple_s2ram_vdd_cio());
		left = (apple_smc_s2r_max() ? SMC_S2R_MAX_PMVC_SLPA_MS : SMC_S2R_PMVC_SLPA_MS) -
		       ktime_ms_delta(ktime_get(), smc->s2r_pmvc_at);
		if (left > 0)
			msleep(left);
	}
	if (apple_smc_s2r_handshake & SMC_S2R_LATE) {
		/* the boot CPU's last step tells it (apple_smc_s2r_late_notice) */
		WRITE_ONCE(apple_s2ram_max_waits, apple_smc_s2r_max());
		WRITE_ONCE(apple_smc_late, smc);
		WRITE_ONCE(apple_s2ram_late_look, apple_smc_s2r_late_look);
		WRITE_ONCE(apple_s2ram_late_notice, apple_smc_s2r_late_notice);
		dev_info(dev, "s2r: slpa and the AP power left to the boot CPU's last step\n");
		return 0;
	}
	if (apple_smc_s2r_handshake & SMC_S2R_SLPA) {
		bool slps = apple_smc_s2r_handshake & SMC_S2R_SLPS;

		apple_s2ram_socd(0x192, slps, 0);	/* [tr] */
		ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), slps ? SMC_KEY(slps) : SMC_KEY(slpa));
		if (ret) {
			dev_err(dev, "s2r: MBSE = %s: %d\n", slps ? "slps" : "slpa", ret);
			return ret;
		}
		smc->s2r_told = true;
		if (apple_smc_s2r_handshake & SMC_S2R_PMVC)
			fsleep(apple_smc_s2r_max() ? SMC_S2R_MAX_SLPA_IDLE_US : SMC_S2R_SLPA_IDLE_US);
	}
	mutex_lock(&smc->mutex);
	smc->s2r_asleep = true;
	mutex_unlock(&smc->mutex);
	/* Sent, its echo or not: the SMC holds the state from the message on */
	smc->s2r_ap_told = apple_smc_s2r_handshake & SMC_S2R_APPWR;
	ret = smc->s2r_ap_told ? apple_rtkit_set_ap_asleep(smc->rtk, true) : -ENOEXEC;
	apple_s2ram_socd(0x193, (u32)ret, 0);	/* [tr] */
	dev_info(dev, "s2r: told the SMC (%s, AP power 0x201: %d)\n",
		 (apple_smc_s2r_handshake & SMC_S2R_SLPS) ? "slps" : "slpa", ret);
	return 0;
}

/*
 * MBSW, the event that made the SMC wake the AP, latched from slpa to waka: the ADT's event_name-bitN of smc-pmu. It lets
 * them all through by default, but for 10, 11, 46 and 48 (t603xsmc_273: 0x9e7c4, 0xd428, 0xd440; MBSw masks more), so
 * nothing has to be armed. The alarm is the PMU's and wakes the AP itself: 0 here.
 */
static void apple_smc_s2r_reason(struct apple_smc *smc, u64 mbsw)
{
	static const char * const names[64] = {
		[0] = "the power button", [8] = "the lid", [9] = "the SD slot", [10] = "the headphone jack",
		[11] = "the charger", [12] = "the keyboard or touchpad", [13] = "Wi-Fi or Bluetooth",
		[40] = "power attached", [41] = "power detached", [42] = "a USB-C plug", [43] = "a USB 2 plug",
		[44] = "a USB 2 wakeup", [45] = "aupo", [48] = "rtc",
	};
	unsigned int bit = mbsw ? __ffs64(mbsw) : 0;
	u32 event = READ_ONCE(smc->s2r_event);

	if (!mbsw && !event)
		dev_info(smc->dev, "s2r: the SMC woke nobody\n");
	else
		dev_info(smc->dev, "s2r: the SMC's wake: %s (MBSW %#llx), its first event %#010x\n",
			 mbsw ? names[bit] ?: "an event with no name" : "no reason", mbsw, event);
}

static void apple_smc_s2r_wake(struct apple_smc *smc)
{
	bool told = smc->s2r_asleep;	/* slpa */
	u32 mbse = 0;
	u64 mbsw = 0;
	int ret, r1, r2;

	/*
	 * 0x20 only after a 0x201: the SMC panics on the AP power state it already holds
	 * ("Invalid AP power", then a reset), which an entry stopped before ->suspend_late met
	 * through ->complete (#801)
	 */
	ret = smc->s2r_ap_told ? apple_rtkit_set_ap_asleep(smc->rtk, false) : -ENOEXEC;
	smc->s2r_ap_told = false;
	mutex_lock(&smc->mutex);
	smc->s2r_asleep = false;
	mutex_unlock(&smc->mutex);
	r1 = apple_smc_read_u32(smc, SMC_KEY(MBSE), &mbse);
	r2 = apple_smc_read(smc, SMC_KEY(MBSW), &mbsw, sizeof(mbsw));
	dev_info(smc->dev, "s2r: AP power 0x20: %d; MBSE %#x (%d), wake reasons MBSW %#llx (%d)\n",
		 ret, mbse, r1, mbsw, r2);
	if (told && r2 >= 0)
		apple_smc_s2r_reason(smc, mbsw);
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));
	if (ret)
		dev_warn(smc->dev, "s2r: MBSE = waka: %d\n", ret);
	if (smc->s2r_pmvc) {
		apple_smc_s2r_pmvc(smc, apple_s2ram_vdd_cio());
		smc->s2r_pmvc = false;
	}
	smc->s2r_told = false;
}

static int apple_smc_resume_early(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (READ_ONCE(apple_smc_late) == smc) {
		WRITE_ONCE(apple_s2ram_late_look, NULL);
		WRITE_ONCE(apple_s2ram_late_notice, NULL);
		WRITE_ONCE(apple_smc_late, NULL);
		apple_rtkit_ap_ack_inline(smc->rtk, false);
		smc->atomic_mode = false;
	}

	if (smc->s2r && smc->s2r_asleep)
		apple_smc_s2r_wake(smc);
	return 0;
}

/* An entry that stopped before ->suspend_late still told the SMC slpw: undo it as the wake does */
static void apple_smc_complete(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (smc->s2r && smc->s2r_told)
		apple_smc_s2r_wake(smc);
	smc->s2r = false;
}

static const struct dev_pm_ops apple_smc_pm_ops = {
	.prepare = apple_smc_prepare,
	.complete = apple_smc_complete,
	SYSTEM_SLEEP_PM_OPS(apple_smc_suspend, NULL)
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
