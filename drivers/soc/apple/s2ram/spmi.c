// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: what wakes the SoC, and the SPMI buses
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/kernel.h>
#include <linux/printk.h>

#include "internal.h"

#define SPMI_STATUS		0x00
#define SPMI_STATUS_RX_EMPTY	BIT(24)
#define SPMI_CMD		0x04
#define SPMI_CMD_EXT_WRITEL	0x30
#define SPMI_CMD_EXT_READL	0x38
#define SPMI_CMD_ACTIVE		BIT(15)
#define SPMI_RSP		0x08
#define SPMI_IRQ_ENABLE(n)	(0x20 + 4 * (n))
#define SPMI_NOTIFY_ENABLE	0x40
#define SPMI_NOTIFY_SLEEP	0x2000001
#define SPMI_IRQ_STATUS(n)	(0x60 + 4 * (n))	/* the last is the notify word */
#define SPMI_FIFO_CTRL		0xa4
#define SPMI_FIFO_FLUSH		BIT(0)

/* the PMU's interrupt, its alarm's, in nub-spmi0's first word */
#define SPMI_IRQ_PMU		BIT(2)

/* power words of the buses that have one, in S2R_SPMI's order */
static const u32 spmi_ps[S2R_SPMI_BUSES] = {
	[1] = MINI(0xf0), [2] = MINI(0x78), [4] = MINI(0xf8),
};

#define SPMI_BUS_AOP		3	/* no word of ours and no user in Linux: left quiet */

static struct {
	u32 notify;
	u32 enable[3];
	bool quiet;
} spmi_was[S2R_SPMI_BUSES];

/*
 * nub-spmi0's pending interrupts, which Linux leaves set where it masks them:
 * one that is pending at the commit ends the sleep at once, and one that a write
 * of the last step raised is no driver's. But for the PMU's own: that is the
 * alarm, a wake before the sleep and rtc-macsmc's after it.
 */
void s2r_spmi_ack(void)
{
	unsigned int i;

	for (i = 0; i <= 8; i++) {
		u32 v = readl(s2r_reg(S2R_SPMI, SPMI_IRQ_STATUS(i)));

		if (!i)
			v &= ~SPMI_IRQ_PMU;
		if (v)
			writel(v, s2r_reg(S2R_SPMI, SPMI_IRQ_STATUS(i)));
	}
}

/* As macOS's SPMI drivers leave their buses for a sleep, in their order */
void s2r_spmi_quiet(void)
{
	unsigned int n, i;

	for (n = 0; n < S2R_SPMI_BUSES; n++) {
		spmi_was[n].quiet = false;
		if (spmi_ps[n] && !(readl(s2r_word(spmi_ps[n])) & PS_ACTUAL))
			continue;
		spmi_was[n].notify = readl(s2r_reg(S2R_SPMI + n, SPMI_NOTIFY_ENABLE));
		for (i = 0; i < ARRAY_SIZE(spmi_was[n].enable); i++)
			spmi_was[n].enable[i] = readl(s2r_reg(S2R_SPMI + n, SPMI_IRQ_ENABLE(i)));
		spmi_was[n].quiet = true;
		writel(SPMI_NOTIFY_SLEEP, s2r_reg(S2R_SPMI + n, SPMI_NOTIFY_ENABLE));
	}
}

/* Only a bus whose word is on: an access to one that is off hangs the core */
void s2r_spmi_back(void)
{
	unsigned int n, i;

	for (n = 0; n < S2R_SPMI_BUSES; n++) {
		if (!spmi_was[n].quiet || n == SPMI_BUS_AOP ||
		    (spmi_ps[n] && !(readl(s2r_word(spmi_ps[n])) & PS_TARGET)))
			continue;
		for (i = 0; i < ARRAY_SIZE(spmi_was[n].enable); i++)
			writel(spmi_was[n].enable[i], s2r_reg(S2R_SPMI + n, SPMI_IRQ_ENABLE(i)));
		writel(spmi_was[n].notify, s2r_reg(S2R_SPMI + n, SPMI_NOTIFY_ENABLE));
	}
}

/*
 * The PMU, target 0xb, by hand: its driver's transfers sleep, and the bus is
 * nobody's here. 10 ms for each word of an answer.
 */
#define PMU_SID			0xb

static u32 pmu_answer(void)
{
	s2r_poll(s2r_reg(S2R_SPMI, SPMI_STATUS), SPMI_STATUS_RX_EMPTY, 0, 10000);
	return readl(s2r_reg(S2R_SPMI, SPMI_RSP));
}

static void pmu_command(u32 op, u16 reg)
{
	writel(SPMI_FIFO_FLUSH, s2r_reg(S2R_SPMI, SPMI_FIFO_CTRL));
	writel(op | PMU_SID << 8 | (u32)reg << 16 | SPMI_CMD_ACTIVE, s2r_reg(S2R_SPMI, SPMI_CMD));
}

static void pmu_write(u16 reg, u8 val)
{
	pmu_command(SPMI_CMD_EXT_WRITEL, reg);
	writel(val, s2r_reg(S2R_SPMI, SPMI_CMD));
	pmu_answer();
}

static u8 pmu_read(u16 reg)
{
	pmu_command(SPMI_CMD_EXT_READL, reg);
	pmu_answer();		/* the reply, then the byte */
	return pmu_answer();
}

/*
 * The PMU's alarm, as rtc-macsmc and macOS set it (AppleDialogSPMIPMURTC's
 * programRTCAlarm, rda AppleSPMIPMU_273 0xfffffe0009e4b588).
 */
#define RTC_CTRL		0x2000
#define RTC_CTRL_MONITOR	BIT(0)
#define RTC_CTRL_EVENT		BIT(1)
#define RTC_CTRL_ENABLE		BIT(6)
#define RTC_SECS		0x2004
#define RTC_ALARM		0x2008
#define RTC_IRQ_MASK		0x200e
#define RTC_IRQ_MASKED		BIT(0)

static struct {
	u32 at;
	u8 mask, ctrl;
	bool taken;
} alarm_was;

/* a byte at a time, so again until two agree */
static u32 rtc_read(u16 reg)
{
	unsigned int i, tries = 0;
	u32 v = 0, was;

	do {
		was = v;
		for (i = 0, v = 0; i < 4; i++)
			v |= (u32)pmu_read(reg + i) << (8 * i);
	} while ((!tries || v != was) && ++tries < 5);
	return v;
}

/*
 * An alarm that rings before the PMU sleeps, a while after the commit, may end no
 * sleep, and nothing else would. So none may ring in the entry's last seconds.
 */
#define ALARM_ENTRY_S		3

static bool alarm_near(u32 secs)
{
	u8 ctrl = pmu_read(RTC_CTRL);

	return (ctrl & RTC_CTRL_ENABLE) &&
	       ((ctrl & RTC_CTRL_EVENT) ||
		rtc_read(RTC_ALARM) - rtc_read(RTC_SECS) <= secs);
}

/*
 * It rang and its driver has not had it, or it is about to. The PMU's interrupt
 * without an alarm behind it, or without a driver, is acknowledged: nothing of
 * the entry does so from here on, and it would end the sleep.
 */
bool s2r_alarm_rang(void)
{
	void __iomem *status = s2r_reg(S2R_SPMI, SPMI_IRQ_STATUS(0));

	if (readl(status) & SPMI_IRQ_PMU) {
		if ((readl(s2r_reg(S2R_SPMI, SPMI_IRQ_ENABLE(0))) & SPMI_IRQ_PMU) &&
		    (pmu_read(RTC_CTRL) & RTC_CTRL_EVENT))
			return true;
		writel(SPMI_IRQ_PMU, status);
	}
	return alarm_near(ALARM_ENTRY_S);
}

/*
 * The same before the SEP's sleep, as an entry given up after it leaves the SEP
 * asleep: a second more, so that ->enter's look finds none that this one let pass.
 */
bool s2r_alarm_close(void)
{
	return alarm_near(ALARM_ENTRY_S + 1);
}

/* Seconds until the alarm that is set rings, 0 without one. A masked one wakes nothing */
u32 s2r_alarm_in(void)
{
	s32 in;

	if (!(pmu_read(RTC_CTRL) & RTC_CTRL_ENABLE) ||
	    (pmu_read(RTC_IRQ_MASK) & RTC_IRQ_MASKED))
		return 0;
	in = rtc_read(RTC_ALARM) - rtc_read(RTC_SECS);
	return max(in, 0);
}

static void alarm_set(u32 at, u8 mask, u8 ctrl)
{
	unsigned int i;

	if (pmu_read(RTC_CTRL) & RTC_CTRL_EVENT)
		pmu_write(RTC_CTRL, RTC_CTRL_EVENT);
	/* off while its second is written a byte at a time */
	pmu_write(RTC_CTRL, RTC_CTRL_MONITOR);
	for (i = 0; i < 4; i++)
		pmu_write(RTC_ALARM + i, at >> (8 * i));
	pmu_write(RTC_IRQ_MASK, mask);
	pmu_write(RTC_CTRL, ctrl);
}

/*
 * The last step read an event of the SMC's, too late to give the entry up. The
 * SMC sends each once, so nothing would end the sleep for it: the alarm does, as
 * soon as it safely can. The one that was set comes back at the wake.
 */
void s2r_alarm_soon(void)
{
	if (alarm_was.taken)
		return;
	alarm_was.at = rtc_read(RTC_ALARM);
	alarm_was.mask = pmu_read(RTC_IRQ_MASK);
	alarm_was.ctrl = pmu_read(RTC_CTRL) & ~RTC_CTRL_EVENT;
	alarm_was.taken = true;
	alarm_set(rtc_read(RTC_SECS) + ALARM_ENTRY_S, 0, RTC_CTRL_MONITOR | RTC_CTRL_ENABLE);
	/* one that rang has raised the line already: the new one has to raise it again */
	writel(SPMI_IRQ_PMU, s2r_reg(S2R_SPMI, SPMI_IRQ_STATUS(0)));
}

/* The same for an alarm that came near, or rang, since ->enter's look */
void s2r_alarm_keep(void)
{
	if (alarm_near(ALARM_ENTRY_S))
		s2r_alarm_soon();
}

void s2r_alarm_back(void)
{
	u32 now;

	if (!alarm_was.taken)
		return;
	alarm_was.taken = false;
	now = rtc_read(RTC_SECS);
	/* the PMU looks for the second itself: one that has passed meanwhile rings now */
	if ((alarm_was.ctrl & RTC_CTRL_ENABLE) && (s32)(alarm_was.at - now) < 2)
		alarm_set(now + 2, 0, RTC_CTRL_MONITOR | RTC_CTRL_ENABLE);
	else
		alarm_set(alarm_was.at, alarm_was.mask, alarm_was.ctrl);
	/* ours, not its driver's */
	writel(SPMI_IRQ_PMU, s2r_reg(S2R_SPMI, SPMI_IRQ_STATUS(0)));
	pr_info("woken by an alarm of our own, for an event or an alarm in the last step\n");
}

/*
 * The AP's wake sources: nine words of masks, and beside them the sources that
 * are up. macOS masks all but the ADT's ap-wake-sources (setAPWakeupSources,
 * rda AppleT6031PMGR_272 0xfffffe0009f87ec8) and reads the others for its wake
 * reason (getAPWakeupSources, AppleT6031PMGR_273 0xfffffe0009fb550c). Linux
 * leaves every one enabled while awake.
 */
#define WAKE_WORDS		9
#define WAKE_MASK(i)		(0xc + 4 * (i))
#define WAKE_UP(i)		(0x30 + 4 * (i))

static const u32 wake_mask[WAKE_WORDS] = {
	0x9fff5fff, 0xfd0fb7ff, 0xffffffff, 0xfffdefff, 0xfff00fff, 0xffffefff, 0xffffffff,
	0xffffffff, 0x00003fff,
};

static const struct {
	u16 bit;
	const char *name;
} wake_sources[] = {
	{ 13, "the AOP's GPIO IRQ 4" },
	{ 15, "the AOP's GPIO IRQ 6" },
	{ 29, "the AOP's outbox" },
	{ 30, "the AOP" },
	{ 43, "NUB.WakeupAP" },
	{ 46, "the nub's GPIO IRQ 2" },
	{ 52, "the AP's watchdog" },
	{ 53, "NUB.APWakeupTime" },
	{ 54, "NUB.SPMI0Sw0IRQ" },
	{ 55, "NUB.SPMI0Sw1IRQ" },
	{ 57, "the PMU (an alarm)" },
	{ 108, "the SMC" },
	{ 113, "the SMC's outbox" },
	{ 140, "ATC0's CIO" },
	{ 141, "ATC1's CIO" },
	{ 142, "ATC2's CIO" },
	{ 143, "ATC3's CIO" },
	{ 144, "ATC0's USB" },
	{ 145, "ATC1's USB" },
	{ 146, "ATC2's USB" },
	{ 147, "ATC3's USB" },
	{ 172, "the MTP (a key, the touchpad)" },
};

static u32 wake_was[WAKE_WORDS], wake_up[WAKE_WORDS];

void s2r_wake_mask_set(void)
{
	unsigned int i;

	for (i = 0; i < WAKE_WORDS; i++) {
		wake_was[i] = readl(s2r_reg(S2R_WAKE, WAKE_MASK(i)));
		writel(wake_mask[i], s2r_reg(S2R_WAKE, WAKE_MASK(i)));
	}
}

void s2r_wake_mask_back(void)
{
	unsigned int i;

	for (i = 0; i < WAKE_WORDS; i++)
		writel(wake_was[i], s2r_reg(S2R_WAKE, WAKE_MASK(i)));
}

/* before an acknowledgement, or a driver, takes what is up */
void s2r_wake_look(void)
{
	unsigned int i;

	for (i = 0; i < WAKE_WORDS; i++)
		wake_up[i] = readl(s2r_reg(S2R_WAKE, WAKE_UP(i)));
}

void s2r_wake_print(const char *what)
{
	unsigned int i, n = 0;
	char buf[128] = "";

	for (i = 0; i < ARRAY_SIZE(wake_sources); i++)
		if (wake_up[wake_sources[i].bit / 32] & BIT(wake_sources[i].bit % 32))
			n += scnprintf(buf + n, sizeof(buf) - n, "%s%s", n ? ", " : "",
				       wake_sources[i].name);
	pr_info("%s %s\n", what, n ? buf : "no source that is known");
}
