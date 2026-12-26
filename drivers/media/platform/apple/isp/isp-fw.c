// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#include "isp-fw.h"

#include <asm/io.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>
#include <linux/types.h>

#include "isp-cmd.h"
#include "isp-fw.h"
#include "isp-iommu.h"
#include "isp-ipc.h"
#include "isp-regs.h"
#include "isp-v4l2.h"

#define ISP_FIRMWARE_MDELAY    1
#define ISP_FIRMWARE_MAX_TRIES 1000

#define ISP_FIRMWARE_IPC_SIZE  0x1c000
#define ISP_FIRMWARE_DATA_SIZE 0x28000

#define ISP_COPROC_IN_WFI      0x3

static inline u32 isp_coproc_read32(struct apple_isp *isp, u32 reg)
{
	return readl(isp->coproc + reg);
}

static inline void isp_coproc_write32(struct apple_isp *isp, u32 reg, u32 val)
{
	writel(val, isp->coproc + reg);
}

static inline u32 isp_gpio_read32(struct apple_isp *isp, u32 reg)
{
	return readl(isp->gpio + reg);
}

static inline void isp_gpio_write32(struct apple_isp *isp, u32 reg, u32 val)
{
	writel(val, isp->gpio + reg);
}

static int apple_isp_power_up_domains(struct apple_isp *isp)
{
	int ret;

	if (isp->pds_active)
		return 0;

	for (int i = 1; i < isp->pd_count; i++) {
		ret = pm_runtime_resume_and_get(isp->pd_dev[i]);
		if (ret < 0) {
			dev_err(isp->dev,
				"Failed to power up power domain %d: %d\n", i, ret);
			while (--i >= 1)
				pm_runtime_put_sync(isp->pd_dev[i]);
			return ret;
		}
	}

	isp->pds_active = true;

	return 0;
}

static void apple_isp_power_down_domains(struct apple_isp *isp)
{
	int ret;

	if (!isp->pds_active)
		return;

	for (int i = isp->pd_count - 1; i >= 1; i--) {
		ret = pm_runtime_put_sync(isp->pd_dev[i]);
		if (ret < 0)
			dev_err(isp->dev,
				"Failed to power down power domain %d: %d\n", i, ret);
	}

	isp->pds_active = false;
}

void *apple_isp_translate(struct apple_isp *isp, struct isp_surf *surf,
			  dma_addr_t iova, size_t size)
{
	dma_addr_t end = iova + size;
	if (!surf) {
		dev_err(isp->dev,
			"Failed to translate IPC iova 0x%llx (0x%zx): No surface\n",
			(long long)iova, size);
		return NULL;
	}

	if (end < iova || iova < surf->iova ||
	    end > (surf->iova + surf->size)) {
		dev_err(isp->dev,
			"Failed to translate IPC iova 0x%llx (0x%zx): Out of bounds\n",
			(long long)iova, size);
		return NULL;
	}

	if (!surf->virt) {
		dev_err(isp->dev,
			"Failed to translate IPC iova 0x%llx (0x%zx): No VMap\n",
			(long long)iova, size);
		return NULL;
	}

	return surf->virt + (iova - surf->iova);
}

struct isp_firmware_bootargs {
	u32 pad_0[2];
	u64 ipc_iova;
	u64 shared_base;
	u64 shared_size;
	u64 extra_iova;
	u64 extra_size;
	u32 platform_id;
	u32 pad_40;
	u64 logbuf_addr;
	u64 logbuf_size;
	u64 logbuf_entsize;
	u32 ipc_size;
	u32 pad_60[5];
	u32 unk5;
	u32 pad_7c[13];
	u32 pad_b0;
	u32 unk7;
	u32 pad_b8[5];
	u32 unk_iova1;
	u32 pad_c0[47];
	u32 unk9;
} __packed;
static_assert(sizeof(struct isp_firmware_bootargs) == 0x180);

struct isp_chan_desc {
	char name[64];
	u32 type;
	u32 src;
	u32 num;
	u32 pad;
	u64 iova;
	u32 padding[0x2a];
} __packed;
static_assert(sizeof(struct isp_chan_desc) == 0x100);

static const struct isp_chan_ops tm_ops = {
	.handle = ipc_tm_handle,
};

static const struct isp_chan_ops sm_ops = {
	.handle = ipc_sm_handle,
};

static const struct isp_chan_ops bt_ops = {
	.handle = ipc_bt_handle,
};

static const struct isp_chan_ops it_ops = {
	.handle = ipc_it_handle,
};

static irqreturn_t apple_isp_isr(int irq, void *dev)
{
	struct apple_isp *isp = dev;

	isp_mbox2_write32(isp, ISP_MBOX2_IRQ_ACK,
			 isp_mbox_read32(isp, ISP_MBOX_IRQ_INTERRUPT));

	return IRQ_WAKE_THREAD;
}

static irqreturn_t apple_isp_isr_thread(int irq, void *dev)
{
	struct apple_isp *isp = dev;

	wake_up_all(&isp->wait);

	ipc_chan_handle(isp, isp->chan_sm);
	wake_up_all(&isp->wait); /* Some commands depend on sm */

	ipc_chan_handle(isp, isp->chan_tm);

	ipc_chan_handle(isp, isp->chan_bt);
	wake_up_all(&isp->wait);

	ipc_chan_handle(isp, isp->chan_it);

	return IRQ_HANDLED;
}

static void isp_disable_irq(struct apple_isp *isp)
{
	isp_mbox_write32(isp, isp->hw->mbox_irq_enable, 0x0);
	free_irq(isp->irq, isp);
}

/*
 * The firmware did not answer: whatever it still does, it may be reading the command buffer, so nothing more is sent
 * until it is booted again, which the next start of the camera does. The stream's client gets -EIO, not a wait for good.
 */
void apple_isp_firmware_dead(struct apple_isp *isp)
{
	if (test_and_set_bit(ISP_STATE_DEAD, &isp->state))
		return;

	/* macOS looks at word 6 on a timeout too (27.3 HandleFirmwareTimeout), 0x8042007 apart: inferred, its own panic */
	dev_err(isp->dev, "the firmware does not answer (0x%x), it is booted again at the camera's next start\n",
		isp_gpio_read32(isp, ISP_GPIO_6));
	if (test_bit(ISP_STATE_STREAMING, &isp->state))
		vb2_queue_error(&isp->vbq);
}

static int isp_enable_irq(struct apple_isp *isp)
{
	int err;

	err = request_threaded_irq(isp->irq, apple_isp_isr,
				   apple_isp_isr_thread, 0, "apple-isp", isp);
	if (err < 0) {
		isp_err(isp, "failed to request IRQ#%u (%d)\n", isp->irq, err);
		return err;
	}

	isp_dbg(isp, "about to enable interrupts...\n");

	isp_mbox_write32(isp, isp->hw->mbox_irq_enable, 0xf);

	return 0;
}

/*
 * t603x's fabric registers: AppleH13CamIn::PerformPowerGatingDisabledReset's table for ISP version 0xF on
 * platforms 0x15B-0x15D (14.8.3 fffffe00073da0f0, 27.2 fffffe0007512fe0); ISP_COPROC_FABRIC_* are its M1's and M2's.
 */
static const u32 isp_fabric_t6031[] = { 0xd48, 0xe58, 0xf68, 0x1078 };

/*
 * t603x's reset as both kexts run it (14.8.3 fffffe000982e9b8, 27.2 fffffe00096f36e8): EDPRCR's request, then up to
 * 101 ms (IODelay(1000) a try) for its bit 1 to clear and IOSleep(50); the platform's fabric registers; the interrupt
 * masks; eight reads of each of the two registers after them; IOSleep(50).
 */
static void isp_reset_coproc_t6031(struct apple_isp *isp)
{
	int i;

	isp_coproc_write32(isp, ISP_COPROC_EDPRCR, 0x2);
	for (i = 0; i < 101 && (isp_coproc_read32(isp, ISP_COPROC_EDPRCR) & BIT(1)); i++)
		usleep_range(1000, 1100);
	msleep(50);

	for (i = 0; i < ARRAY_SIZE(isp_fabric_t6031); i++)
		isp_coproc_write32(isp, isp_fabric_t6031[i], 0xff00ff);

	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_0, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_1, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_2, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_3, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_4, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_5, 0xffffffff);

	for (i = 0; i < 8; i++)
		isp_coproc_read32(isp, ISP_COPROC_READ_0);
	for (i = 0; i < 8; i++)
		isp_coproc_read32(isp, ISP_COPROC_READ_1);
	msleep(50);
}

/* Each fabric port's transactions still outstanding, in the order of its limits above: LLT, bulk CPU, bulk DMA, RT */
static const u32 isp_fabric_busy_t6031[] = { 0xd4c, 0xe5c, 0xf6c, 0x1090 };

/* up to 101 ms a port, as macOS waits */
static bool isp_fabric_drain_t6031(struct apple_isp *isp)
{
	bool idle = true;

	for (int i = 0; i < ARRAY_SIZE(isp_fabric_busy_t6031); i++) {
		u32 val = 0;

		for (int j = 0; j < 101; j++) {
			val = isp_coproc_read32(isp, isp_fabric_busy_t6031[i]);
			if (!val)
				break;
			usleep_range(1000, 1100);
		}
		idle &= !val;
	}

	return idle;
}

/*
 * t6031 before its power goes, as AppleH13CamIn::ISP_Suspend does it whether or not the firmware suspended (27.3
 * fffffe00097021a8-fffffe0009702410): what is in flight completes, then the fabric's limits close, so that a
 * processor still running reaches no memory. A power domain with transactions in flight may never go off.
 */
static void isp_close_fabric_t6031(struct apple_isp *isp)
{
	u32 val;

	udelay(10);
	isp_fabric_drain_t6031(isp);
	udelay(10);

	val = isp_coproc_read32(isp, ISP_COPROC_FABRIC_CTRL_T6031);
	isp_coproc_write32(isp, ISP_COPROC_FABRIC_CTRL_T6031, val & ~ISP_COPROC_FABRIC_CTRL_STOP);
	for (int i = 0; i < ARRAY_SIZE(isp_fabric_t6031); i++)
		isp_coproc_write32(isp, isp_fabric_t6031[i], 0);

	if (!isp_fabric_drain_t6031(isp))
		dev_warn(isp->dev, "powered off with transactions outstanding: 0x%x 0x%x 0x%x 0x%x\n",
			 isp_coproc_read32(isp, isp_fabric_busy_t6031[0]), isp_coproc_read32(isp, isp_fabric_busy_t6031[1]),
			 isp_coproc_read32(isp, isp_fabric_busy_t6031[2]), isp_coproc_read32(isp, isp_fabric_busy_t6031[3]));
}

/* The sensor's stream stopped at its interface: the firmware, which did not suspend, did not stop it. */
static void isp_reset_sif_t6031(struct apple_isp *isp)
{
	msleep(100);
	isp_gpio_write32(isp, ISP_GPIO_SIF_T6031, isp_gpio_read32(isp, ISP_GPIO_SIF_T6031) | ISP_GPIO_SIF_RESET);
	udelay(100);
	isp_gpio_write32(isp, ISP_GPIO_SIF_T6031, isp_gpio_read32(isp, ISP_GPIO_SIF_T6031) & ~ISP_GPIO_SIF_RESET);
}

static int isp_reset_coproc(struct apple_isp *isp)
{
	int retries;
	u32 status;
	u32 val;

	if (isp->hw->gen == ISP_GEN_T6031) {
		isp_reset_coproc_t6031(isp);
		goto wfi;
	}

	isp_coproc_write32(isp, ISP_COPROC_EDPRCR, 0x2);

	isp_coproc_write32(isp, ISP_COPROC_FABRIC_0, 0xff00ff);
	isp_coproc_write32(isp, ISP_COPROC_FABRIC_1, 0xff00ff);
	isp_coproc_write32(isp, ISP_COPROC_FABRIC_2, 0xff00ff);
	isp_coproc_write32(isp, ISP_COPROC_FABRIC_3, 0xff00ff);

	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_0, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_1, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_2, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_3, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_4, 0xffffffff);
	isp_coproc_write32(isp, ISP_COPROC_IRQ_MASK_5, 0xffffffff);

	for (retries = 0; retries < 128; retries++) {
		val = isp_coproc_read32(isp, 0x818);
		if (val == 0)
			break;
	}

	for (retries = 0; retries < 128; retries++) {
		val = isp_coproc_read32(isp, 0x81c);
		if (val == 0)
			break;
	}

wfi:
	for (retries = 0; retries < ISP_FIRMWARE_MAX_TRIES; retries++) {
		status = isp_coproc_read32(isp, ISP_COPROC_STATUS);
		if (status & ISP_COPROC_IN_WFI) {
			isp_dbg(isp, "%d: coproc in WFI (status: 0x%x)\n",
				retries, status);
			break;
		}
		mdelay(ISP_FIRMWARE_MDELAY);
	}
	if (retries >= ISP_FIRMWARE_MAX_TRIES) {
		isp_err(isp, "coproc NOT in WFI (status: 0x%x)\n", status);
		return -ENODEV;
	}

	return 0;
}

/* Before any of the firmware's memory is unmapped: one that did not suspend may still run on it. */
static void isp_firmware_shutdown_stage1(struct apple_isp *isp)
{
	isp_gpio_write32(isp, ISP_GPIO_1, 0xfeedbabe); /* real funny */
	if (isp->hw->close_fabric)
		isp_close_fabric_t6031(isp);
	/* macOS leaves t6031's to the power-off, which disables the processor's domain first (27.3 fffffe00096fdd0c) */
	if (!isp->hw->close_fabric || !isp->cpu_force_disable)
		isp_coproc_write32(isp, ISP_COPROC_CONTROL, 0x0);

	apple_isp_power_down_domains(isp);
}

static int isp_firmware_boot_stage1(struct apple_isp *isp)
{
	int err, retries;
	// u32 val;

	isp_gpio_write32(isp, ISP_GPIO_CLOCK_EN, 0x1);

#if 0
	/* This doesn't work well with system sleep */
	val = isp_gpio_read32(isp, ISP_GPIO_1);
	if (val == 0xfeedbabe) {
		err = isp_reset_coproc(isp);
		if (err < 0)
			return err;
	}
#endif

	err = isp_reset_coproc(isp);
	if (err < 0)
		return err;

	isp_gpio_write32(isp, ISP_GPIO_0, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_1, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_2, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_3, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_4, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_5, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_6, 0x0);
	isp_gpio_write32(isp, ISP_GPIO_7, 0x0);

	isp_mbox_write32(isp, isp->hw->mbox_irq_enable, 0x0);

	isp_coproc_write32(isp, ISP_COPROC_CONTROL, 0x0);
	isp_coproc_write32(isp, ISP_COPROC_CONTROL, 0x10);

	/* Wait for ISP_GPIO_7 to 0x0 -> 0x8042006 */
	for (retries = 0; retries < ISP_FIRMWARE_MAX_TRIES; retries++) {
		u32 val = isp_gpio_read32(isp, ISP_GPIO_7);
		if (val == 0x8042006) {
			isp_dbg(isp,
				"got first magic number (0x%x) from firmware\n",
				val);
			break;
		}
		mdelay(ISP_FIRMWARE_MDELAY);
	}
	if (retries >= ISP_FIRMWARE_MAX_TRIES) {
		isp_err(isp,
			"never received first magic number from firmware\n");
		return -ENODEV;
	}

	return 0;
}

int apple_isp_alloc_firmware_surface(struct apple_isp *isp)
{
	/* These are static, so let's do it once and for all */
	isp->ipc_surf = isp_alloc_surface_vmap(isp, ISP_FIRMWARE_IPC_SIZE);
	if (!isp->ipc_surf) {
		isp_err(isp, "failed to alloc shared surface for ipc\n");
		return -ENOMEM;
	}
	dev_info(isp->dev, "IPC surface iova: 0x%llx\n",
		 (long long)isp->ipc_surf->iova);

	isp->data_surf = isp_alloc_surface_vmap(isp, ISP_FIRMWARE_DATA_SIZE);
	if (!isp->data_surf) {
		isp_err(isp, "failed to alloc shared surface for data files\n");
		isp_free_surface(isp, isp->ipc_surf);
		return -ENOMEM;
	}
	dev_info(isp->dev, "Data surface iova: 0x%llx\n",
		 (long long)isp->data_surf->iova);

	return 0;
}

void apple_isp_free_firmware_surface(struct apple_isp *isp)
{
	isp_free_surface(isp, isp->data_surf);
	isp_free_surface(isp, isp->ipc_surf);
}

static void isp_firmware_shutdown_stage2(struct apple_isp *isp)
{
	if (isp->extra_surf)
		isp_free_surface(isp, isp->extra_surf);
	isp->extra_surf = NULL;
}

static int isp_firmware_boot_stage2(struct apple_isp *isp)
{
	struct isp_firmware_bootargs args;
	dma_addr_t args_iova;
	void *args_virt;
	int retries;

	u32 num_ipc_chans = isp_gpio_read32(isp, ISP_GPIO_0);
	u32 args_offset = isp_gpio_read32(isp, ISP_GPIO_1);
	u32 extra_size = isp_gpio_read32(isp, ISP_GPIO_3);
	isp->num_ipc_chans = num_ipc_chans;

	if (!isp->num_ipc_chans) {
		dev_err(isp->dev, "No IPC channels found\n");
		return -ENODEV;
	}

	if (isp->num_ipc_chans != 7)
		dev_warn(isp->dev, "unexpected channel count (%d)\n",
			 num_ipc_chans);

	isp->extra_surf = isp_alloc_surface_vmap(isp, extra_size);
	if (!isp->extra_surf) {
		isp_err(isp, "failed to alloc surface for extra heap\n");
		return -ENOMEM;
	}

	args_iova = isp->ipc_surf->iova + args_offset + 0x40;
	args_virt = isp->ipc_surf->virt + args_offset + 0x40;
	isp->cmd_iova = args_iova + sizeof(args) + 0x40;
	isp->cmd_virt = args_virt + sizeof(args) + 0x40;

	memset(&args, 0, sizeof(args));
	args.ipc_iova = isp->ipc_surf->iova;
	args.ipc_size = isp->ipc_surf->size;
	args.shared_base = isp->fw.heap_top & 0xffffffff;
	args.shared_size = 0x10000000UL - args.shared_base;
	args.extra_iova = isp->extra_surf->iova;
	args.extra_size = isp->extra_surf->size;
	args.platform_id = isp->platform_id;
	args.unk5 = 0x40;
	args.unk7 = 0x1; // 0?
	args.unk_iova1 = args_iova + sizeof(args) - 0xc;
	args.unk9 = 0x3;
	memcpy(args_virt, &args, sizeof(args));

	isp_gpio_write32(isp, ISP_GPIO_0, args_iova);
	/* TODO: handle this via Kconfig depends? hardware is only present on
	 *       64-bit SoCs.
	 */
	if (IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT))
		isp_gpio_write32(isp, ISP_GPIO_1, args_iova >> 32);
	dma_wmb();

	/* Wait for ISP_GPIO_7 to 0xf7fbdff9 -> 0x8042006 */
	isp_gpio_write32(isp, ISP_GPIO_7, 0xf7fbdff9);

	for (retries = 0; retries < ISP_FIRMWARE_MAX_TRIES; retries++) {
		u32 val = isp_gpio_read32(isp, ISP_GPIO_7);
		if (val == 0x8042006) {
			isp_dbg(isp,
				"got second magic number (0x%x) from firmware\n",
				val);
			break;
		}
		mdelay(ISP_FIRMWARE_MDELAY);
	}
	if (retries >= ISP_FIRMWARE_MAX_TRIES) {
		isp_err(isp,
			"never received second magic number from firmware\n");
		return -ENODEV;
	}

	return 0;
}

static inline struct isp_channel *isp_get_chan_index(struct apple_isp *isp,
						     const char *name)
{
	for (int i = 0; i < isp->num_ipc_chans; i++) {
		if (!strcasecmp(isp->ipc_chans[i]->name, name))
			return isp->ipc_chans[i];
	}
	return NULL;
}

static void isp_free_channel_info(struct apple_isp *isp)
{
	if (!isp->ipc_chans)
		return;

	for (int i = 0; i < isp->num_ipc_chans; i++) {
		struct isp_channel *chan = isp->ipc_chans[i];
		if (!chan)
			continue;
		kfree(chan->name);
		kfree(chan);
		isp->ipc_chans[i] = NULL;
	}
	kfree(isp->ipc_chans);
	isp->ipc_chans = NULL;
}

static int isp_fill_channel_info(struct apple_isp *isp)
{
	u64 table_iova = isp_gpio_read32(isp, ISP_GPIO_0) |
			 ((u64)isp_gpio_read32(isp, ISP_GPIO_1)) << 32;
	void *table_virt = apple_isp_ipc_translate(
		isp, table_iova,
		sizeof(struct isp_chan_desc) * isp->num_ipc_chans);

	if (!table_virt) {
		dev_err(isp->dev, "Failed to find channel table\n");
		return -EIO;
	}

	isp->ipc_chans = kcalloc(isp->num_ipc_chans,
				 sizeof(struct isp_channel *), GFP_KERNEL);
	if (!isp->ipc_chans)
		goto out;

	for (int i = 0; i < isp->num_ipc_chans; i++) {
		struct isp_chan_desc desc;
		void *desc_virt = table_virt + (i * sizeof(desc));
		struct isp_channel *chan =
			kzalloc(sizeof(struct isp_channel), GFP_KERNEL);
		if (!chan)
			goto out;
		isp->ipc_chans[i] = chan;

		memcpy(&desc, desc_virt, sizeof(desc));
		chan->name = kstrdup(desc.name, GFP_KERNEL);
		chan->type = desc.type;
		chan->src = desc.src;
		chan->doorbell = 1 << chan->src;
		chan->num = desc.num;
		chan->size = desc.num * ISP_IPC_MESSAGE_SIZE;
		chan->iova = desc.iova;
		chan->virt =
			apple_isp_ipc_translate(isp, desc.iova, chan->size);
		chan->cursor = 0;
		mutex_init(&chan->lock);

		if (!chan->virt) {
			dev_err(isp->dev, "Failed to find channel buffer\n");
			goto out;
		}

		if ((chan->type != ISP_IPC_CHAN_TYPE_COMMAND) &&
		    (chan->type != ISP_IPC_CHAN_TYPE_REPLY) &&
		    (chan->type != ISP_IPC_CHAN_TYPE_REPORT)) {
			isp_err(isp, "invalid ipc chan type (%d)\n",
				chan->type);
			goto out;
		}

		isp_dbg(isp, "chan: %s type: %d src: %d num: %d iova: %pad\n",
			chan->name, chan->type, chan->src, chan->num,
			&chan->iova);
	}

	isp->chan_tm = isp_get_chan_index(isp, "TERMINAL");
	isp->chan_io = isp_get_chan_index(isp, "IO");
	isp->chan_dg = isp_get_chan_index(isp, "DEBUG");
	isp->chan_bh = isp_get_chan_index(isp, "BUF_H2T");
	isp->chan_bt = isp_get_chan_index(isp, "BUF_T2H");
	isp->chan_sm = isp_get_chan_index(isp, "SHAREDMALLOC");
	isp->chan_it = isp_get_chan_index(isp, "IO_T2H");

	if (!isp->chan_tm || !isp->chan_io || !isp->chan_dg || !isp->chan_bh ||
	    !isp->chan_bt || !isp->chan_sm || !isp->chan_it) {
		isp_err(isp, "did not find all of the required ipc chans\n");
		goto out;
	}

	isp->chan_tm->ops = &tm_ops;
	isp->chan_sm->ops = &sm_ops;
	isp->chan_bt->ops = &bt_ops;
	isp->chan_it->ops = &it_ops;

	return 0;
out:
	isp_free_channel_info(isp);
	return -ENOMEM;
}

static void isp_firmware_shutdown_stage3(struct apple_isp *isp)
{
	isp_free_channel_info(isp);
}

static int isp_firmware_boot_stage3(struct apple_isp *isp)
{
	int err, retries;

	err = isp_fill_channel_info(isp);
	if (err < 0)
		return err;

	/* Mask the command channels to prepare for submission */
	for (int i = 0; i < isp->num_ipc_chans; i++) {
		struct isp_channel *chan = isp->ipc_chans[i];
		if (chan->type != ISP_IPC_CHAN_TYPE_COMMAND)
			continue;
		for (int j = 0; j < chan->num; j++) {
			struct isp_message msg;
			void *msg_virt = chan->virt + (j * sizeof(msg));

			memset(&msg, 0, sizeof(msg));
			msg.arg0 = ISP_IPC_FLAG_ACK;
			memcpy(msg_virt, &msg, sizeof(msg));
		}
	}
	dma_wmb();

	/* Wait for ISP_GPIO_3 to 0x8042006 -> 0x0 */
	isp_gpio_write32(isp, ISP_GPIO_3, 0x8042006);

	for (retries = 0; retries < ISP_FIRMWARE_MAX_TRIES; retries++) {
		u32 val = isp_gpio_read32(isp, ISP_GPIO_3);
		if (val == 0x0) {
			isp_dbg(isp,
				"got third magic number (0x%x) from firmware\n",
				val);
			break;
		}
		mdelay(ISP_FIRMWARE_MDELAY);
	}
	if (retries >= ISP_FIRMWARE_MAX_TRIES) {
		isp_err(isp,
			"never received third magic number from firmware\n");
		return -ENODEV;
	}

	isp_dbg(isp, "firmware booted!\n");

	return 0;
}

static int isp_stop_command_processor(struct apple_isp *isp)
{
	int retries;

#if 0
	int res = isp_cmd_stop(isp, 0);
	if (res) {
		isp_err(isp, "isp_cmd_stop() failed\n");
		return res;
	}

	/* Wait for ISP_GPIO_0 to 0xf7fbdff9 -> 0x8042006 */
	isp_gpio_write32(isp, ISP_GPIO_0, 0xf7fbdff9);

	isp_cmd_power_down(isp);
#else
	if (test_bit(ISP_STATE_DEAD, &isp->state))
		return -EIO;

	isp_gpio_write32(isp, ISP_GPIO_0, 0xf7fbdff9);

	int res = isp_cmd_suspend(isp);
	if (res) {
		isp_err(isp, "isp_cmd_suspend() failed\n");
		return res;
	}
#endif

	for (retries = 0; retries < ISP_FIRMWARE_MAX_TRIES; retries++) {
		u32 val = isp_gpio_read32(isp, ISP_GPIO_0);
		if (val == 0x8042006) {
			isp_dbg(isp, "got magic number (0x%x) from firmware\n",
				val);
			break;
		}
		mdelay(ISP_FIRMWARE_MDELAY);
	}
	if (retries >= ISP_FIRMWARE_MAX_TRIES) {
		isp_err(isp, "never received magic number from firmware\n");
		return -ENODEV;
	}

	/* macOS gives it 200 ms and goes on without */
	if (isp->hw->close_fabric) {
		for (retries = 0; retries < 20; retries++) {
			if (isp_coproc_read32(isp, ISP_COPROC_STATUS) & ISP_COPROC_IN_WFI)
				break;
			usleep_range(10000, 11000);
		}
		if (retries == 20)
			dev_warn(isp->dev, "suspended, but not in WFI\n");
	}

	return 0;
}

static int isp_start_command_processor(struct apple_isp *isp)
{
	int err;

	err = isp_cmd_print_enable(isp, 1);
	if (err)
		return err;

	err = isp_cmd_set_isp_pmu_base(isp, isp->hw->pmu_base);
	if (err)
		return err;

	if (isp->hw->dsid_count == 1) {
		err = isp_cmd_set_dsid_clr_req_base(
			isp, isp->hw->dsid_clr_base0, isp->hw->dsid_clr_range0);
		if (err)
			return err;
	} else {
		err = isp_cmd_set_dsid_clr_req_base2(
			isp, isp->hw->dsid_clr_base0, isp->hw->dsid_clr_base1,
			isp->hw->dsid_clr_base2, isp->hw->dsid_clr_base3,
			isp->hw->dsid_clr_range0, isp->hw->dsid_clr_range1,
			isp->hw->dsid_clr_range2, isp->hw->dsid_clr_range3);
		if (err)
			return err;
	}

	if (isp->hw->clock_scratch) {
		err = isp_cmd_pmp_ctrl_set(
			isp, isp->hw->clock_scratch, isp->hw->clock_base,
			isp->hw->clock_bit, isp->hw->clock_size,
			isp->hw->bandwidth_scratch, isp->hw->bandwidth_base,
			isp->hw->bandwidth_bit, isp->hw->bandwidth_size);
		if (err)
			return err;
	}

	err = isp_cmd_start(isp, 0);
	if (err)
		return err;

	/* Now we can access CISP_CMD_CH_* commands */

	return 0;
}

static void isp_collect_gc_surface(struct apple_isp *isp)
{
	struct isp_surf *tmp, *surf;

	isp->log_surf = NULL;
	isp->bt_surf = NULL;

	list_for_each_entry_safe_reverse(surf, tmp, &isp->gc, head) {
		isp_dbg(isp, "freeing iova: %pad size: 0x%llx virt: %pS\n",
			&surf->iova, surf->size, (void *)surf->virt);
		isp_free_surface(isp, surf);
	}
}

static int isp_firmware_boot(struct apple_isp *isp)
{
	int err;

	clear_bit(ISP_STATE_DEAD, &isp->state);

	err = apple_isp_power_up_domains(isp);
	if (err < 0)
		return err;

	err = isp_firmware_boot_stage1(isp);
	if (err < 0) {
		isp_err(isp, "failed firmware boot stage 1: %d\n", err);
		goto shutdown_stage1;
	}

	err = isp_firmware_boot_stage2(isp);
	if (err < 0) {
		isp_err(isp, "failed firmware boot stage 2: %d\n", err);
		goto shutdown_stage1;
	}

	err = isp_firmware_boot_stage3(isp);
	if (err < 0) {
		isp_err(isp, "failed firmware boot stage 3: %d\n", err);
		goto shutdown_stage1;
	}

	err = isp_enable_irq(isp);
	if (err < 0) {
		isp_err(isp, "failed to enable interrupts: %d\n", err);
		goto shutdown_stage1;
	}

	err = isp_start_command_processor(isp);
	if (err < 0) {
		isp_err(isp, "failed to start command processor: %d\n", err);
		goto disable_irqs;
	}

	flush_workqueue(isp->wq);

	return 0;

disable_irqs:
	isp_disable_irq(isp);
shutdown_stage1:
	if (isp->hw->close_fabric)
		isp_reset_sif_t6031(isp);
	isp_firmware_shutdown_stage1(isp);
	isp_firmware_shutdown_stage3(isp);
	isp_firmware_shutdown_stage2(isp);
	isp_collect_gc_surface(isp);
	return err;
}

static void isp_firmware_shutdown(struct apple_isp *isp)
{
	flush_workqueue(isp->wq);
	if (isp_stop_command_processor(isp) && isp->hw->close_fabric)
		isp_reset_sif_t6031(isp);
	isp_disable_irq(isp);
	isp_firmware_shutdown_stage1(isp);
	isp_firmware_shutdown_stage3(isp);
	isp_firmware_shutdown_stage2(isp);
	isp_collect_gc_surface(isp);
}

/* The processor's own domain goes off in an idle request: now, or a start right after finds it not power cycled. */
static void isp_power_put(struct apple_isp *isp)
{
	pm_runtime_put_sync(isp->dev);
	if (isp->pd_dev)
		pm_runtime_suspend(isp->pd_dev[0]);
}

int apple_isp_firmware_boot(struct apple_isp *isp)
{
	int err;

	/* Needs to be power cycled for IOMMU to behave correctly */
	err = pm_runtime_resume_and_get(isp->dev);
	if (err < 0) {
		dev_err(isp->dev, "failed to enable power: %d\n", err);
		return err;
	}

	err = isp_firmware_boot(isp);
	if (err) {
		dev_err(isp->dev, "failed to boot firmware: %d\n", err);
		isp_power_put(isp);
		return err;
	}

	return 0;
}

void apple_isp_firmware_shutdown(struct apple_isp *isp)
{
	isp_firmware_shutdown(isp);
	isp_power_put(isp);
}
