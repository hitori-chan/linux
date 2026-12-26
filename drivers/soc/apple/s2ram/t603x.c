// SPDX-License-Identifier: GPL-2.0-only
/*
 * The T6034's blocks and power words for a suspend to RAM. The addresses are
 * the CPU's: the ADT's pmgr, apcie, spmi, pmp, sio and gpio nodes' reg entries;
 * the words' names are the DT's (t6031-pmgr.dtsi).
 */

#include <linux/kernel.h>

#include "internal.h"

void __iomem *s2r_io[S2R_NR_BLOCKS];

static const struct {
	u64 pa;
	u32 size;
} s2r_blocks[S2R_NR_BLOCKS] = {
	[S2R_PMGR0]		= { 0x292280000, 0x8024 },
	[S2R_PMGR1]		= { 0x292800000, 0x674 },
	[S2R_MINI]		= { 0x2a0280000, 0x809c },
	[S2R_GPU_PM]		= { 0x408e80000, 0xc224 },
	[S2R_DISP_RET]		= { 0x292290a1c, 0x28 },
	[S2R_CLU]		= { 0x292818000, 0x2018 },
	[S2R_PWRGATE]		= { 0x292828000, 0x44 },
	[S2R_VOLMAN]		= { 0x292850064, 0x8 },
	[S2R_CPU_START]		= { 0x292888000, 0x14 },
	[S2R_TVM]		= { 0x292900000, 0x18254 },
	[S2R_GPU_TVM]		= { 0x408e94000, 0x1254 },
	[S2R_KEEPALIVE0]	= { 0x2929dc000, 0x94c },
	[S2R_KEEPALIVE1]	= { 0x2922d0000, 0x94c },
	[S2R_CLOCKS]		= { 0x290038000, 0x128 },
	[S2R_NCO]		= { 0x29003c000, 0xc004 },
	[S2R_SOC_DPE]		= { 0x290200000, 0x5b04 },
	[S2R_PERF]		= { 0x29020c000, 0x404 },
	[S2R_PMP_ASC]		= { 0x290c00000, 0x8004 },
	[S2R_PMP_SRAM]		= { 0x290700000, 0xfa000 },
	[S2R_PTD]		= { 0x2903c0000, 0x18350 },
	[S2R_PMP_DART]		= { 0x290300000, 0x708 },
	[S2R_MTP_DART]		= { 0x2ac808000, 0x708 },
	[S2R_AOP_DART]		= { 0x2a8818000, 0x708 },
	[S2R_AOP_PINS]		= { 0x2a8824000, 0x910 },
	[S2R_SIO]		= { 0x391c00000, 0x8118 },
	[S2R_WAKE]		= { 0x2a0004000, 0x54 },
	[S2R_APWD]		= { 0x2a02c0008, 0x8 },
	[S2R_GPU_FLAGS]		= { 0x2a02dd010, 0x4 },
	[S2R_COMMIT]		= { 0x2a05c4000, 0x4 },
	[S2R_PINS]		= { 0x2b3000000, 0xc4c },
	[S2R_PCIE_CFG]		= { 0x580000000, 0x872c },
	[S2R_PCIE_PORT0]	= { 0x594008000, 0x830 },
	[S2R_PCIE_PORT1]	= { 0x595008000, 0x830 },
	[S2R_PCIE_AXI2AF]	= { 0x59c000600, 0x4 },
	[S2R_PCIE_PHY]		= { 0x59e00c000, 0x8 },
	[S2R_PCIE_PHY0]		= { 0x59e020000, 0x4 },
	[S2R_PCIE_PHY1]		= { 0x59e024000, 0x4 },
	[S2R_PCIE_AUS4L]	= { 0x59e040000, 0x80 },
	[S2R_PCIE_CLKGEN]	= { 0x59e088000, 0x2204 },
	/*
	 * As macOS quiets them: nub-spmi0, nub-spmi2, nub-spmi-a1, aop-spmi0,
	 * nub-spmi3, nub-spmi-a0
	 */
	[S2R_SPMI + 0]		= { 0x2a1014000, 0x100 },
	[S2R_SPMI + 1]		= { 0x2a1094000, 0x100 },
	[S2R_SPMI + 2]		= { 0x2a1198000, 0x100 },
	[S2R_SPMI + 3]		= { 0x2a8894000, 0x100 },
	[S2R_SPMI + 4]		= { 0x2a10d4000, 0x100 },
	[S2R_SPMI + 5]		= { 0x2a1188000, 0x100 },
	/* a cluster each: E, P0, P1 */
	[S2R_ACC + 0]		= { 0x210e40000, 0x8410 },
	[S2R_ACC + 1]		= { 0x211e40000, 0x8410 },
	[S2R_ACC + 2]		= { 0x212e40000, 0x8410 },
	[S2R_DVFM + 0]		= { 0x210e20000, 0x668 },
	[S2R_DVFM + 1]		= { 0x211e20000, 0x668 },
	[S2R_DVFM + 2]		= { 0x212e20000, 0x668 },
	/* the memory controllers */
	[S2R_AMCC + 0]		= { 0x220000000, 0x1c1c04 },
	[S2R_AMCC + 1]		= { 0x222000000, 0x1c1c04 },
	[S2R_AMCC + 2]		= { 0x224000000, 0x1c1c04 },
	[S2R_AMCC + 3]		= { 0x226000000, 0x1c1c04 },
	[S2R_AMCC + 4]		= { 0x228000000, 0x1c1c04 },
	[S2R_AMCC + 5]		= { 0x22a000000, 0x1c1c04 },
};

/* All of it non-posted, as the SoC's fabric wants it, or nothing */
int __init s2r_map(void)
{
	unsigned int i;

	for (i = 0; i < S2R_NR_BLOCKS; i++) {
		s2r_io[i] = ioremap_np(s2r_blocks[i].pa, s2r_blocks[i].size);
		if (!s2r_io[i])
			goto err;
	}
	return 0;
err:
	while (i--) {
		iounmap(s2r_io[i]);
		s2r_io[i] = NULL;
	}
	return -ENOMEM;
}

/*
 * Every power word that Linux may have on, a parent before its children. Not
 * here: the cores' (PMGR1 + 0x8 to 0xa0), which only the start block may move;
 * the PMP's, its SRAM's, APCIE_PHY_SW's and GFX's, which have steps of their
 * own; and those of PMGR1 that no domain of the DT's is (0x510 to 0x530, 0x570
 * to 0x590, 0x5d8 to 0x620).
 */
const struct s2r_words s2r_ps_words[] = {
	{ PMGR0(0x100), 0x8, 6, S2R_RAISE },
	{ PMGR0(0x138), 0x10, 13, S2R_RAISE },
	{ PMGR0(0x200), 0, 1, S2R_CLU_PS },		/* DISP_SYS */
	{ PMGR0(0x208), 0x8, 18, S2R_RAISE },
	{ PMGR0(0x298), 0x8, 2, S2R_CLU_PS },		/* DISP_FE, DISP_CPU */
	{ PMGR0(0x2a8), 0x8, 22, S2R_RAISE },
	{ PMGR0(0x360), 0x10, 19, S2R_RAISE },
	{ PMGR0(0x498), 0x8, 10, S2R_CLU_PS },		/* the panel's */
	{ PMGR0(0x4e8), 0x8, 7, S2R_RAISE },
	{ PMGR0(0x520), 0, 1, S2R_CLU_PS },		/* ANE_SYS */
	{ PMGR0(0x538), 0x8, 2, S2R_RAISE },
	{ PMGR0(0x550), 0x10, 3, S2R_RAISE },
	{ PMGR0(0x590), 0x10, 2, S2R_RAISE },
	{ PMGR0(0x5a8), 0x10, 2, S2R_RAISE },
	{ PMGR0(0x5c0), 0, 1, S2R_RAISE },
	{ PMGR0(0xc00), 0, 1, S2R_RAISE },
	{ PMGR0(0x4008), 0, 1, S2R_RAISE },
	{ PMGR0(0x4030), 0x8, 5, S2R_RAISE },
	{ PMGR0(0x8000), 0x8, 5, S2R_RAISE },
	{ PMGR1(0x100), 0x8, 15, S2R_RAISE },
	{ PMGR1(0x180), 0x10, 42, S2R_RAISE },
	{ PMGR1(0x418), 0x8, 31, S2R_RAISE },
	{ PMGR1(0x538), 0x8, 3, S2R_RAISE },
	{ PMGR1(0x598), 0x8, 8, S2R_RAISE },
	{ PMGR1(0x638), 0, 1, S2R_RAISE },
	{ PMGR1(0x670), 0, 1, S2R_RAISE },
	{ MINI(0x58), 0x8, 6, S2R_RAISE },
	{ MINI(0x90), 0x8, 17, S2R_RAISE },
	{ MINI(0x120), 0x10, 3, S2R_RAISE },
	{ MINI(0x148), 0x8, 3, S2R_RAISE },
	{ MINI(0x2000), 0x8, 10, S2R_NUB },		/* the MTP's */
	{ MINI(0x2050), 0, 1, S2R_RAISE },		/* MTP_DMA */
	{ MINI(0x4000), 0x8, 29, S2R_NUB },		/* the AOP's */
	{ MINI(0x40f0), 0x8, 2, S2R_NUB },
	{ MINI(0x8010), 0x8, 18, S2R_NUB },
	{ GPU_PM(0x000), 0, 1, S2R_RAISE },
	{ GPU_PM(0x100), 0, 1, S2R_RAISE },		/* AFR */
	{ }
};

/*
 * Clock-gated words that gate themselves under macOS and stay put under Linux:
 * the always-on engine's program waits for their actual state.
 */
const u32 s2r_auto_words[] = {
	PMGR1(0x100), PMGR1(0x108),			/* AIC, DWI */
	PMGR1(0x120), PMGR1(0x128),			/* SOC_DPE, PMS_C1PPT */
	PMGR1(0x160),					/* GPIO */
	PMGR0(0x278), PMGR0(0x280),			/* SPI_P, UART_P */
	PMGR0(0x288), PMGR0(0x290),			/* AUDIO_P, AES */
	PMGR0(0x2e0), PMGR0(0x2e8), PMGR0(0x2f0),	/* UART_N, UART0, UART1 */
	PMGR0(0x2f8), PMGR0(0x300), PMGR0(0x308),	/* UART2 to 4 */
	PMGR0(0x310), PMGR0(0x318),			/* UART5, UART6 */
	MINI(0x60), MINI(0x98),				/* NUB_SPMI_AHB_FAB, NUB_GPIO */
	0
};

/* The panel's, which the DCP's firmware leaves on: children first */
const u32 s2r_panel_words[] = {
	PMGR0(0x530), PMGR0(0x4e0), PMGR0(0x4d8), PMGR0(0x4d0), PMGR0(0x4c8), PMGR0(0x4c0),
	PMGR0(0x4b8), PMGR0(0x4b0), PMGR0(0x4a8), PMGR0(0x4a0), PMGR0(0x498), PMGR0(0x490),
	0
};

/*
 * Those of the words below that are the USB-C ports', each port in the order genpd
 * and macOS take it down. ATC0's are not among them: if they are on, VDD_CIO stays.
 */
const u32 s2r_usb_words[] = {
	MINI(0xc0), MINI(0xb8), MINI(0xb0),		/* ATC3 to 1_COMMON_DP */
	MINI(0x158), PMGR1(0x460), MINI(0xe8),		/* ATC3_USB, _COMMON, _USB_AON */
	MINI(0x150), PMGR1(0x458), MINI(0xe0),		/* ATC2's */
	MINI(0x148), PMGR1(0x450), MINI(0xd8),		/* ATC1's */
	0
};

/* What is still up right before the commit and has to be off for it: children first */
const u32 s2r_off_words[] = {
	PMGR1(0x428), PMGR1(0x438),			/* SCODEC, PRORES */
	MINI(0xc0), MINI(0xb8), MINI(0xb0), MINI(0xa8),	/* ATC3 to 0_COMMON_DP */
	MINI(0x158), MINI(0x150), MINI(0x148),		/* ATC3 to 1_USB */
	MINI(0xe8), MINI(0xe0), MINI(0xd8),		/* ATC3 to 1_USB_AON */
	MINI(0xa0),					/* NUB_OCLA */
	PMGR1(0x460), PMGR1(0x458), PMGR1(0x450),	/* ATC3 to 1_COMMON */
	PMGR0(0x4038), PMGR0(0x100),			/* DPRX, ISPSENS0 */
	PMGR0(0x348), PMGR0(0x340), PMGR0(0x338),	/* DPA4 to 2 */
	PMGR0(0x330), PMGR0(0x328),			/* DPA1, DPA0 */
	PMGR0(0x500), PMGR0(0x4f8), PMGR0(0x4f0),	/* MCA3 to 1 */
	PMGR0(0x4e8),					/* MCA0 */
	PMGR0(0x320), PMGR0(0x2d8),			/* SIO_ADMA, QSPI */
	PMGR0(0x2d0), PMGR0(0x2c8), PMGR0(0x2c0),	/* SPI5 to 3 */
	PMGR0(0x2b0), PMGR0(0x2a8),			/* SPI1, SPI0 */
	PMGR0(0x270), PMGR0(0x268), PMGR0(0x258),	/* I2C8, I2C7, I2C5 */
	PMGR0(0x250), PMGR0(0x248), PMGR0(0x240),	/* I2C4 to 2 */
	PMGR0(0x238), PMGR0(0x230),			/* I2C1, I2C0 */
	PMGR0(0x228), PMGR0(0x220), PMGR0(0x218),	/* FPWM2 to 0 */
	PMGR1(0x158), PMGR1(0x150), PMGR1(0x148),	/* PMS_FPWM4 to 2 */
	PMGR1(0x140), PMGR1(0x138),			/* PMS_FPWM1, PMS_FPWM0 */
	PMGR1(0x130), PMGR1(0x168),			/* PMGR_SOC_OCLA, MSG */
	PMGR0(0x2b8), PMGR0(0x260),			/* SPI2, I2C6 */
	0
};
