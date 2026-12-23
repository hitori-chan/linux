/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_NVME_H_
#define _LINUX_SOC_APPLE_NVME_H_

#include <linux/errno.h>
#include <linux/kconfig.h>

struct block_device;

/* For built-in callers: the module does not export it */
#if IS_BUILTIN(CONFIG_NVME_APPLE)
int apple_nvme_flush(struct block_device *bdev);
#else
static inline int apple_nvme_flush(struct block_device *bdev)
{
	return -EOPNOTSUPP;
}
#endif

#endif
