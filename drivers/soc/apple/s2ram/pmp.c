// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: the PMP, the SoC's power management processor
 *
 * It answers the requests for power that blocks need gone before they go off, so
 * it is the last coprocessor to sleep: pmp.rs hands it over in its late suspend.
 * A sleep takes its power. The engine's wake program writes its __TEXT, its
 * vector and its DART back; its __DATA is copied here once its CPU stands still
 * and written back before it runs, as macOS does (saveSRAM, RTBuddy_273
 * 0xfffffe000b7d6604; restoreSRAM 0xfffffe000b7d66c8).
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/vmalloc.h>

#include "internal.h"

/* The PTD, the table between the CPUs and the PMP */
#define PTD_PSREQ		0x2000	/* the devices' requests, read */
#define PTD_ACTUAL		0x2080	/* the PMP's answer */
#define PTD_PSREQ_SET		0x11000
#define PTD_DVFS_SET(slot)	(0x11080 + 8 * (slot))
#define PTD_DVFS_NO_DEMAND	BIT_ULL(61)
#define PTD_IRQ_CLEAR		0x1834c

#define PSREQ_CPUS		(BIT_ULL(10) | PSREQ_P0 | PSREQ_P1)
/* media, the displays */
#define PSREQ_BLOCKS		(GENMASK_ULL(29, 27) | GENMASK_ULL(23, 16))

/* Its CPU: RUN, and what pmp.rs sets with it */
#define ASC_CPU_CONTROL		0x44
#define ASC_RUN			BIT(4)
#define ASC_RUN_WITH		BIT(5)
#define ASC_CPU_STATUS		0x8000
#define ASC_IDLE		BIT(0)	/* in its naps too */
#define ASC_STOPPED		BIT(1)

#define SRAM_TEXT		0x0
#define SRAM_DATA		0x58000
#define SRAM_SIZE		0xfa000
/*
 * The word that its reset code goes by (t6031pmp_273 0x1000414): its sleep
 * writes this one, for a start on the context in __DATA; the one that is there
 * while it runs ends in a loop, any other is a cold start.
 */
#define SRAM_WARM		(SRAM_DATA + 0x2bc18)
#define SRAM_WARM_START		0xcafe4b0b

/* what the engine leaves of its word and its SRAM's; bits 9:8 aside */
#define PS_PMP_LEFT		0x0f000044
#define PS_PMP_SRAM_LEFT	0x0f000000

static struct apple_rtkit *pmp_rtk;
static u32 *sram_copy;
static bool pmp_gone, sram_saved, words_on;

/* ->begin: 0, or an error that refuses the entry */
int s2r_pmp_begin(void)
{
	pmp_rtk = NULL;
	sram_saved = false;
	words_on = false;
	if (!sram_copy)
		sram_copy = vmalloc(SRAM_SIZE);
	return sram_copy ? 0 : -ENOMEM;
}

void apple_s2ram_pmp_handover(struct apple_rtkit *rtk)
{
	pmp_rtk = rtk;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_handover);

bool s2r_pmp_ready(void)
{
	return pmp_rtk;
}

/* No answer is awaited: with the PMP asleep none comes */
void s2r_pmp_request(u64 blocks)
{
	writeq(blocks, s2r_reg(S2R_PTD, PTD_PSREQ_SET));
}

static void pmp_request_wait(u64 blocks, u64 mask)
{
	u64 v;

	s2r_pmp_request(blocks);
	if (readq_poll_timeout_atomic(s2r_reg(S2R_PTD, PTD_ACTUAL), v, !((v ^ blocks) & mask), 10,
				      10000))
		s2r_note("the PMP, of a request's end");
}

/*
 * The requests withdrawn while the PMP can answer: a stopped one keeps a block's
 * supply up for good. What is left is P0's and P1's, until their clusters go;
 * E's is answered though Linux never makes it. Then no demand in the clusters'
 * performance slots, as macOS in two rounds, the fourth slot in both.
 */
void s2r_pmp_withdraw(void)
{
	static const u8 slots[] = { 0, 1, 2, 4 };
	unsigned int i, n;

	pmp_request_wait(readq(s2r_reg(S2R_PTD, PTD_PSREQ)) & ~PSREQ_BLOCKS, PSREQ_BLOCKS);
	pmp_request_wait(PSREQ_P0 | PSREQ_P1, ~PSREQ_CPUS);

	for (n = 0; n < 2; n++)
		for (i = 0; i < ARRAY_SIZE(slots); i++)
			writeq(PTD_DVFS_NO_DEMAND, s2r_reg(S2R_PTD, PTD_DVFS_SET(slots[i])));
	writel(BIT(16), s2r_reg(S2R_PTD, PTD_IRQ_CLEAR));
}

/*
 * Its firmware's sleep, then its CPU stopped as stopCPU has it (AppleA7IOP
 * 0xfffffe0008c26110): only once its status reads stopped, which the engine's
 * program waits for without a limit; idle alone lets it go on as macOS would.
 */
void s2r_pmp_sleep(void)
{
	void __iomem *ctrl = s2r_reg(S2R_PMP_ASC, ASC_CPU_CONTROL);
	u32 v, o;

	if (apple_rtkit_sleep_atomic(pmp_rtk)) {
		s2r_note("the PMP's sleep");
		return;
	}
	v = s2r_poll(s2r_reg(S2R_PMP_ASC, ASC_CPU_STATUS), ASC_STOPPED, ASC_STOPPED, 10000);
	if (!(v & (ASC_STOPPED | ASC_IDLE))) {
		s2r_note("the PMP's CPU");
		return;
	}
	s2r_rmw(ctrl, ASC_RUN, 0);
	s2r_rmw(ctrl, ASC_RUN_WITH, 0);
	for (o = SRAM_TEXT; o < SRAM_SIZE; o += 4)
		sram_copy[o / 4] = readl_relaxed(s2r_reg(S2R_PMP_SRAM, o));
	sram_saved = true;
}

void s2r_pmp_taken(void)
{
	WRITE_ONCE(pmp_gone, true);
}

/*
 * Its word, then its SRAM's, from where the engine's wake program leaves them,
 * as restoreHW has them (KC_PMGR_273 0xfffffe0009bef0f4): the least auto state
 * first (_setPSAutoMinLevel), then the target and its actual state (_setPSLevel).
 * Not written if one reads otherwise, nor the second if the first does not
 * answer. The auto-gating stays off, as iBoot leaves it.
 */
void s2r_pmp_words_on(void)
{
	static const struct {
		u32 word, left, min;
	} words[] = {
		{ PS_PMP, PS_PMP_LEFT, PS_MIN },
		{ PS_PMP_SRAM, PS_PMP_SRAM_LEFT, 0 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		void __iomem *r = s2r_word(words[i].word);
		u32 v = readl(r);

		if ((v & ~PS_FLAGS) == words[i].left) {
			if (words[i].min)
				writel(words[i].left | words[i].min, r);
			writel(words[i].left | words[i].min | PS_ON, r);
			v = s2r_poll(r, PS_ACTUAL, PS_ACTUAL, 10000);
			if ((v & PS_ACTUAL) == PS_ACTUAL)
				continue;
		}
		pr_err("the PMP stays off: +%#lx reads %#010x\n", words[i].word & GENMASK(23, 0),
		       v);
		return;
	}
	words_on = true;
}

bool s2r_pmp_powered(void)
{
	return words_on;
}

bool apple_s2ram_pmp_lost(void)
{
	return READ_ONCE(pmp_gone);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_lost);

/* The words from @from to @to that are not the copy's */
static unsigned int sram_differs(u32 from, u32 to)
{
	unsigned int n = 0;
	u32 o;

	for (o = from; o < to; o += 4)
		n += readl_relaxed(s2r_reg(S2R_PMP_SRAM, o)) != sram_copy[o / 4];
	return n;
}

/*
 * pmp.rs's early resume, its CPU standing still. __TEXT is the engine's to write
 * back: only compared. 0, or an error that ends its way back here.
 */
int apple_s2ram_pmp_restore(void)
{
	unsigned int n;
	u32 o;

	if (!words_on)
		return -ENODEV;
	if (!sram_saved || sram_copy[SRAM_WARM / 4] != SRAM_WARM_START) {
		pr_err("the PMP did not go to sleep for a warm start\n");
		return -ENODATA;
	}
	n = sram_differs(SRAM_TEXT, SRAM_DATA);
	if (n) {
		pr_err("the PMP's __TEXT is not the one from before the sleep: %u words\n", n);
		return -EIO;
	}
	for (o = SRAM_DATA; o < SRAM_SIZE; o += 4)
		writel_relaxed(sram_copy[o / 4], s2r_reg(S2R_PMP_SRAM, o));
	n = sram_differs(SRAM_DATA, SRAM_SIZE);
	if (n) {
		pr_err("the PMP's SRAM did not take its __DATA: %u words\n", n);
		return -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_restore);

void apple_s2ram_pmp_back(void)
{
	WRITE_ONCE(pmp_gone, false);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_back);
