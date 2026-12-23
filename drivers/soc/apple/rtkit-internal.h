/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple RTKit IPC library
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef _APPLE_RTKIT_INTERAL_H
#define _APPLE_RTKIT_INTERAL_H

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/workqueue.h>

#define APPLE_RTKIT_APP_ENDPOINT_START 0x20
#define APPLE_RTKIT_MAX_ENDPOINTS 0x100

struct apple_rtkit {
	void *cookie;
	const struct apple_rtkit_ops *ops;
	struct device *dev;

	struct apple_mbox *mbox;

	struct completion epmap_completion;
	struct completion iop_pwr_ack_completion;
	struct completion ap_pwr_ack_completion;

	int boot_result;
	int version;

	unsigned int iop_power_state;
	unsigned int ap_power_state;
	/* apple_rtkit_set_ack_timeout(), in ms */
	unsigned int ack_timeout;
	/* build 48: the AP power echo handled in the mailbox's rx itself (no rtk->wq: interrupts off) */
	bool rx_inline_ap_ack;
	bool rx_inline_iop_ack;
	bool crashed;
	bool sync_syslog_ack;
	bool keep_awake;
	/*
	 * From apple_rtkit_prepare_resume() to apple_rtkit_resume()'s end: the
	 * firmware restarts on the context it saved at 0x201; warm_hello is set
	 * when it says hello on the way.
	 */
	bool warm_restart;
	bool warm_hello;
	/* apple_rtkit_sleep() stopped the mailbox: its block may be unpowered */
	bool slept;

	DECLARE_BITMAP(endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	/* the endpoints the AP has started: a warm restart starts them again */
	DECLARE_BITMAP(started, APPLE_RTKIT_MAX_ENDPOINTS);

	struct apple_rtkit_shmem ioreport_buffer;
	struct apple_rtkit_shmem crashlog_buffer;
	struct apple_rtkit_shmem oslog_buffer;
	struct apple_rtkit_shmem kdebug_buffer0;
	struct apple_rtkit_shmem kdebug_buffer1;

	struct apple_rtkit_shmem syslog_buffer;
	char *syslog_msg_buffer;
	size_t syslog_n_entries;
	size_t syslog_msg_size;

	struct workqueue_struct *wq;
};

void apple_rtkit_crashlog_dump(struct apple_rtkit *rtk, u8 *bfr, size_t size);

#endif
