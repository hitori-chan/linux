/* SPDX-License-Identifier: GPL-2.0-only */
/* drivers/pmdomain/apple/pmp-report.c: the blocks' power requests to the PMP */
#ifndef _LINUX_SOC_APPLE_PMP_REPORT_H
#define _LINUX_SOC_APPLE_PMP_REPORT_H

struct device;

int apple_pmp_report_answered(struct device *dev);
void apple_pmp_report_paced(bool paced);

#endif
