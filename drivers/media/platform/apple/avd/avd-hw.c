/* SPDX-License-Identifier: MIT */

#include "linux/dev_printk.h"
#include <linux/iopoll.h>
#include <linux/moduleparam.h>

#include "avd.h"
#include "avd-regs.h"

/* The plan is to move this to the cm3 */

#define AVD_V3_VP_INSN_FIFO_IOVA	0x4068
#define AVD_V3_VP_INSN_FIFO_MASK	0x4084
#define AVD_V3_VP_INSN_FIFO_CACH	0x40a0
#define AVD_V3_VP_INSN_FIFO_XFER	0x40bc
#define AVD_V3_VP_CTRL_UNK	  0x4040
#define AVD_V3_CTRL_CM3_IRQ_MASK	0x405c

#define AVD_V4_VP_INSN_FIFO_IOVA_HI	0x30c
#define AVD_V4_VP_INSN_FIFO_IOVA_LO	0x150
#define AVD_V4_VP_INSN_FIFO_MASK	0x18c
#define AVD_V4_VP_INSN_FIFO_CACH	0x1c8
#define AVD_V4_VP_INSN_FIFO_XFER	0x204
#define AVD_V4_VP_CTRL_CM3_IRQ_MASK	0x0fc
#define AVD_V4_PP_CTRL_CM3_IRQ_MASK	0x120

/* seems stabile after this */
#define AVD_V5_VP_INSN_FIFO_IOVA_HI	0x20c
#define AVD_V5_VP_INSN_FIFO_IOVA_LO	0x1d0
#define AVD_V5_VP_INSN_FIFO_MASK	0x248
#define AVD_V5_VP_INSN_FIFO_CACH	0x284
#define AVD_V5_VP_INSN_FIFO_XFER	0x2c0
#define AVD_V5_VP_CTRL_CM3_IRQ_MASK	0x15c
#define AVD_V5_PP_CTRL_CM3_IRQ_MASK	0x190

#define AVD_CM3_UNK	  BIT(0)
#define AVD_CM3_ERROR	BIT(1)
#define AVD_CM3_DONE	BIT(2)
#define AVD_CM3_FULL	BIT(3)

#define AVD_VP_CM3_MASK (AVD_CM3_UNK | AVD_CM3_ERROR | AVD_CM3_DONE)
#define AVD_PP_CM3_MASK (AVD_CM3_UNK | AVD_CM3_DONE)

/*
 * The decoder's AXI-to-fabric bridge and wrapper as AppleAVD (macOS 27.3)
 * sets them at each power-up of a t6031 or t6034, before the firmware runs
 * (CAvdApCommIxora::loadTunables): the bridge's flow control, arbiter weights
 * and limits, its dynamic clock and power gating (CPG_CNTL, CLK_CNTL_CG), and
 * the wrapper's clock gating. The domain's power-off loses them.
 */
struct avd_tunable {
	u32 off, mask, val;
};

static const struct avd_tunable t6031_axi2af[] = {
	{ 0x200, 0x800000ff, 0x80000030 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_CMD_TALLOC */
	{ 0x204, 0x80ff00ff, 0x80150009 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_CMD_LLT_NP_ALLOC */
	{ 0x208, 0x80ff00ff, 0x80150009 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_CMD_BULK_PST_ALLOC */
	{ 0x20c, 0x80ff00ff, 0x80150009 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_CMD_BULK_NP_ALLOC */
	{ 0x240, 0x8000007f, 0x8000001a }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_DATA_TALLOC */
	{ 0x244, 0x807f007f, 0x80160002 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_DATA_LLT_NP_ALLOC */
	{ 0x248, 0x807f007f, 0x80160002 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_DATA_BULK_PST_ALLOC */
	{ 0x24c, 0x807f007f, 0x80160002 }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_DATA_BULK_NP_ALLOC */
	{ 0x250, 0x8000007f, 0x8000002c }, /* UPSTREAM_FLOW_CNTL_UPSTREAM_DATA_FRIDX_ALLOC */
	{ 0x000, 0x00000203, 0x00000201 }, /* UPSTREAM_ARB_CFG */
	{ 0x00c, 0x000fffff, 0x00001681 }, /* UPSTREAM_ARB_GC_SATURATION */
	{ 0x010, 0x000fffff, 0x00001680 }, /* UPSTREAM_ARB_GC_SATURATION_ADJ */
	{ 0x014, 0x00000fff, 0x000001e0 }, /* UPSTREAM_ARB_M_LLT_AR_WEIGHT */
	{ 0x018, 0x00000fff, 0x000001e0 }, /* UPSTREAM_ARB_M_LLT_AW_WEIGHT */
	{ 0x01c, 0x00000fff, 0x000005a0 }, /* UPSTREAM_ARB_M_BULK_AR_WEIGHT */
	{ 0x020, 0x00000fff, 0x000005a0 }, /* UPSTREAM_ARB_M_BULK_AW_WEIGHT */
	{ 0x024, 0x00000fff, 0x000005a0 }, /* UPSTREAM_ARB_S_R_WEIGHT */
	{ 0x028, 0x00000fff, 0x000005a0 }, /* UPSTREAM_ARB_S_B_WEIGHT */
	{ 0x02c, 0x00000fff, 0x000005a0 }, /* UPSTREAM_ARB_PIO_CPL_WEIGHT */
	{ 0x034, 0xffffffff, 0x0000ffff }, /* UPSTREAM_ARB_SHARED_TLIMIT0 */
	{ 0x038, 0xffffffff, 0x0000ffff }, /* UPSTREAM_ARB_SHARED_TLIMIT1 */
	{ 0x108, 0xffff0033, 0x00100031 }, /* DOWNSTREAM_ARB_PULL_CFG */
	{ 0x10c, 0x000fffff, 0x00001681 }, /* DOWNSTREAM_ARB_PULL_GC_SATURATION */
	{ 0x110, 0x000fffff, 0x00001680 }, /* DOWNSTREAM_ARB_PULL_GC_SATURATION_ADJ */
	{ 0x114, 0x00000fff, 0x000001e0 }, /* DOWNSTREAM_ARB_PULL_M_LLT_R_WEIGHT */
	{ 0x118, 0x00000fff, 0x000001e0 }, /* DOWNSTREAM_ARB_PULL_M_LLT_B_WEIGHT */
	{ 0x11c, 0x00000fff, 0x000005a0 }, /* DOWNSTREAM_ARB_PULL_M_BULK_R_WEIGHT */
	{ 0x120, 0x00000fff, 0x000005a0 }, /* DOWNSTREAM_ARB_PULL_M_BULK_B_WEIGHT */
	{ 0x124, 0x00000fff, 0x000005a0 }, /* DOWNSTREAM_ARB_PULL_S_AR_WEIGHT */
	{ 0x128, 0x00000fff, 0x000005a0 }, /* DOWNSTREAM_ARB_PULL_S_AW_WEIGHT */
	{ 0x12c, 0x00000fff, 0x000005a0 }, /* DOWNSTREAM_ARB_PULL_PIO_NP_WEIGHT */
	{ 0x600, 0xc3f103ff, 0xc0210010 }, /* CPG_CNTL */
	{ 0xc00, 0x01ffffff, 0x01ffffff }, /* CLK_CNTL_CG */
	{ 0xd48, 0x07ff07ff, 0x00300000 }, /* AXI_CONFIG_TLIMIT_LLT */
	{ 0xe58, 0x07ff07ff, 0x01400010 }, /* AXI_CONFIG_TLIMIT_BULK */
};

#define AVD_WRAP_IDLE			0x14
#define AVD_WRAP_CLOCKGATE_EN		0x18
#define AVD_WRAP_ADS_KPS_CLOCKGATE_EN	0x48

/* [tr] 0: the words as the power-up leaves them; read at each firmware boot */
static bool tr_gating = true;
module_param(tr_gating, bool, 0644);

static void avd_gate(struct avd_dev *avd)
{
	const struct avd_tunable *t;
	static int last = -1;

	if (!avd->axi2af || !avd->wrap)
		return;

	if (last != tr_gating)
		dev_info(avd->dev, "[tr] gating %d; at power-up CPG_CNTL %08x CLK_CNTL_CG %08x wrap %08x %08x %08x\n",
			 tr_gating, readl(avd->axi2af + 0x600), readl(avd->axi2af + 0xc00),
			 readl(avd->wrap + AVD_WRAP_IDLE), readl(avd->wrap + AVD_WRAP_CLOCKGATE_EN),
			 readl(avd->wrap + AVD_WRAP_ADS_KPS_CLOCKGATE_EN));
	last = tr_gating;
	avd->tr_gated = tr_gating;
	if (!tr_gating)
		return;

	for (t = t6031_axi2af; t < t6031_axi2af + ARRAY_SIZE(t6031_axi2af); t++)
		writel_relaxed((readl_relaxed(avd->axi2af + t->off) & ~t->mask) | t->val,
			       avd->axi2af + t->off);

	writel_relaxed(readl_relaxed(avd->wrap + AVD_WRAP_CLOCKGATE_EN) | 1,
		       avd->wrap + AVD_WRAP_CLOCKGATE_EN);
	writel_relaxed(readl_relaxed(avd->wrap + AVD_WRAP_ADS_KPS_CLOCKGATE_EN) | 1,
		       avd->wrap + AVD_WRAP_ADS_KPS_CLOCKGATE_EN);
	avd_idle(avd, true);
}

/*
 * The wrapper's idle bit: set while no job is queued, cleared before the next
 * one's first instruction (AppleAVD's PriorityQueue, avdCtrlIdle).
 */
void avd_idle(struct avd_dev *avd, bool idle)
{
	if (avd->wrap && avd->tr_gated)
		writel(idle, avd->wrap + AVD_WRAP_IDLE);
}

int avd_boot(struct avd_dev *avd)
{
	u32 val;
	int ret;

	if (avd->variant->revision != 3)
		dev_info_once(avd->dev, "booting hw version: %04x",
				readl_relaxed(avd->ctrl));

	memcpy_toio(avd->code, avd->fw->data, avd->fw->size);
	avd_gate(avd);

	writel_relaxed(AVD_MBOX_ENABLE, avd->mbox + AVD_REG_MBOX1_STATUS);
	writel_relaxed(AVD_MBOX1_NOT_EMPTY, avd->mbox + AVD_REG_MBOX_IRQ_ENABLE);
	writel_relaxed(AVD_RUN_CTRL_UNK_RUN, avd->mbox + AVD_REG_RUN_CTRL);

	/* wait for cm3 to boot */
	ret = readl_poll_timeout(avd->mbox + AVD_REG_FLAG0_SET,
			val, val == 1, 10, 10000);
	if (ret)
		return ret;

	return 0;
}

void avd_shutdown(struct avd_dev *avd)
{
	writel_relaxed(AVD_RUN_CTRL_UNK_STOP, avd->mbox + AVD_REG_RUN_CTRL);
	writel_relaxed(1, avd->mbox + AVD_REG_FLAG0_CLR);
	writel_relaxed(0, avd->mbox + AVD_REG_MBOX_IRQ_ENABLE);
}

#define w32(reg, val) (writel_relaxed(val, avd->ctrl + (reg)))
#define m32(reg, val) (w32(reg, (val) | readl_relaxed(avd->ctrl + (reg))))

void t8103_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot)
{
	w32(AVD_V3_VP_INSN_FIFO_IOVA + (fifo_idx * 4), addr >> 8);
	w32(AVD_V3_VP_INSN_FIFO_MASK + (fifo_idx * 4), 0);
	w32(AVD_V3_VP_INSN_FIFO_CACH + (fifo_idx * 4), 0);
	w32(AVD_V3_VP_INSN_FIFO_XFER + (fifo_idx * 4), 0);

	w32(AVD_V3_VP_CTRL_UNK + (vp_slot * 4), 0);
	m32(AVD_V3_CTRL_CM3_IRQ_MASK,
	    AVD_VP_CM3_MASK << (vp_slot * 5) | (AVD_PP_CM3_MASK << 20));
}

void t8112_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot)
{
	if (avd->variant->quirks & AVD_QUIRK_LSR) {
		w32(AVD_V4_VP_INSN_FIFO_IOVA_LO + (fifo_idx * 4), addr >> 8);
	} else {
		w32(AVD_V4_VP_INSN_FIFO_IOVA_HI + (fifo_idx * 4), addr >> 32);
		w32(AVD_V4_VP_INSN_FIFO_IOVA_LO + (fifo_idx * 4), addr & 0xffffffff);
	}
	w32(AVD_V4_VP_INSN_FIFO_MASK + (fifo_idx * 4), 0);
	w32(AVD_V4_VP_INSN_FIFO_CACH + (fifo_idx * 4), 0);
	w32(AVD_V4_VP_INSN_FIFO_XFER + (fifo_idx * 4), 0);

	m32(AVD_V4_VP_CTRL_CM3_IRQ_MASK + (vp_slot * 4), AVD_VP_CM3_MASK);
	m32(AVD_V4_PP_CTRL_CM3_IRQ_MASK, AVD_PP_CM3_MASK);
}

void t8122_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot)
{
	w32(AVD_V5_VP_INSN_FIFO_IOVA_HI + (fifo_idx * 4), addr >> 32);
	w32(AVD_V5_VP_INSN_FIFO_IOVA_LO + (fifo_idx * 4), addr & 0xffffffff);
	w32(AVD_V5_VP_INSN_FIFO_MASK + (fifo_idx * 4), 0);
	w32(AVD_V5_VP_INSN_FIFO_CACH + (fifo_idx * 4), 0);
	w32(AVD_V5_VP_INSN_FIFO_XFER + (fifo_idx * 4), 0);

	m32(AVD_V5_VP_CTRL_CM3_IRQ_MASK + (vp_slot * 4), AVD_VP_CM3_MASK);
	m32(AVD_V5_PP_CTRL_CM3_IRQ_MASK, AVD_PP_CM3_MASK);
}

void avd_status(struct avd_dev *avd, u32 vp)
{
	/*
	 * the command 0x2d000000 resets theese
	 *
	 * 0  config 0x80000000 or 0xc0000000
	 * 1  related to buffers? example 0x0e6733a0
	 * 2  unkown zero
	 * 3  unkown zero
	 * 4  mb parsed? starts at zero same as h264 cm3_set_mb_dims
	 * 5  status 0x3f on succes, could be usefull
	 * 6  slice bytes parsed
	 * 7  insn bytes written/parsed
	 */
	u32 start;
	u32 val[8];
	if (avd->variant->revision == 3)
		start = vp << 12;
	else
		start = 0x1000 | (vp << 8);

	for (int i = 0; i < 8; i++)
		val[i] = readl_relaxed(avd->ctrl + start + (i * 4));

	dev_info(avd->dev, "VP%d: %08x %08x %08x %08x", vp, val[0], val[1],
		 val[2], val[3]);
	dev_info(avd->dev, "VP%d: %08x %08x %08x %08x", vp, val[4], val[5],
		 val[6], val[7]);
}

#undef w32
#undef r32
#undef m32
