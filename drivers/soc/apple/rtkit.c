// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple RTKit IPC library
 * Copyright (C) The Asahi Linux Contributors
 */

#include <linux/delay.h>
#include "rtkit-internal.h"

#include <linux/jiffies.h>
#include <linux/of.h>

#define APPLE_RTKIT_ACK_TIMEOUT_MS 1000

enum {
	APPLE_RTKIT_PWR_STATE_OFF = 0x00, /* power off, cannot be restarted */
	APPLE_RTKIT_PWR_STATE_SLEEP = 0x01, /* sleeping, can be restarted */
	APPLE_RTKIT_PWR_STATE_IDLE = 0x201, /* sleeping, retain state */
	APPLE_RTKIT_PWR_STATE_QUIESCED = 0x10, /* running but no communication */
	APPLE_RTKIT_PWR_STATE_ON = 0x20, /* normal operating state */
	APPLE_RTKIT_PWR_STATE_INIT = 0x220, /* init after starting the coproc */
};

enum {
	APPLE_RTKIT_EP_MGMT = 0,
	APPLE_RTKIT_EP_CRASHLOG = 1,
	APPLE_RTKIT_EP_SYSLOG = 2,
	APPLE_RTKIT_EP_DEBUG = 3,
	APPLE_RTKIT_EP_IOREPORT = 4,
	APPLE_RTKIT_EP_OSLOG = 8,
	APPLE_RTKIT_EP_TRACEKIT = 0xa,
};

#define APPLE_RTKIT_MGMT_TYPE GENMASK_ULL(59, 52)

enum {
	APPLE_RTKIT_MGMT_HELLO = 1,
	APPLE_RTKIT_MGMT_HELLO_REPLY = 2,
	APPLE_RTKIT_MGMT_STARTEP = 5,
	APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE = 6,
	APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK = 7,
	APPLE_RTKIT_MGMT_EPMAP = 8,
	APPLE_RTKIT_MGMT_EPMAP_REPLY = 8,
	APPLE_RTKIT_MGMT_SET_AP_PWR_STATE = 0xb,
	APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK = 0xb,
};

#define APPLE_RTKIT_MGMT_HELLO_MINVER GENMASK_ULL(15, 0)
#define APPLE_RTKIT_MGMT_HELLO_MAXVER GENMASK_ULL(31, 16)

#define APPLE_RTKIT_MGMT_EPMAP_LAST   BIT_ULL(51)
#define APPLE_RTKIT_MGMT_EPMAP_BASE   GENMASK_ULL(34, 32)
#define APPLE_RTKIT_MGMT_EPMAP_BITMAP GENMASK_ULL(31, 0)

#define APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE BIT_ULL(0)

#define APPLE_RTKIT_MGMT_STARTEP_EP   GENMASK_ULL(39, 32)
#define APPLE_RTKIT_MGMT_STARTEP_FLAG BIT_ULL(1)

#define APPLE_RTKIT_MGMT_PWR_STATE GENMASK_ULL(15, 0)

#define APPLE_RTKIT_CRASHLOG_CRASH 1

#define APPLE_RTKIT_BUFFER_REQUEST	1
#define APPLE_RTKIT_BUFFER_REQUEST_SIZE GENMASK_ULL(51, 44)
#define APPLE_RTKIT_BUFFER_REQUEST_IOVA GENMASK_ULL(43, 0)

#define APPLE_RTKIT_SYSLOG_TYPE GENMASK_ULL(59, 52)

#define APPLE_RTKIT_SYSLOG_LOG 5

#define APPLE_RTKIT_SYSLOG_INIT	     8
#define APPLE_RTKIT_SYSLOG_N_ENTRIES GENMASK_ULL(7, 0)
#define APPLE_RTKIT_SYSLOG_MSG_SIZE  GENMASK_ULL(31, 24)

/*
 * oslog: the coalescer's index, then the message's type (RTBuddyOSLogEndpoint::_messageHandler,
 * RTBuddy_273 0xfffffe000b7b5cd4)
 */
#define APPLE_RTKIT_OSLOG_INDEX GENMASK_ULL(63, 60)
#define APPLE_RTKIT_OSLOG_TYPE GENMASK_ULL(59, 56)
#define APPLE_RTKIT_OSLOG_BUFFER_REQUEST 1
#define APPLE_RTKIT_OSLOG_FLUSH 2
#define APPLE_RTKIT_OSLOG_OFFSET GENMASK_ULL(31, 0)
#define APPLE_RTKIT_OSLOG_SIZE GENMASK_ULL(55, 36)
#define APPLE_RTKIT_OSLOG_IOVA GENMASK_ULL(35, 0)

#define APPLE_RTKIT_KDEBUG_TYPE GENMASK_ULL(55, 48)
#define APPLE_RTKIT_KDEBUG_DATA GENMASK_ULL(47, 0)

enum {
	APPLE_RTKIT_KDEBUG_GET_BUFFER = 1,
	APPLE_RTKIT_KDEBUG_SET_BUFFER0 = 1,
	APPLE_RTKIT_KDEBUG_SET_BUFFER1 = 2,
	APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER0 = 2,
	APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER1 = 3,
	APPLE_RTKIT_KDEBUG_START = 8,
};

#define APPLE_RTKIT_MIN_SUPPORTED_VERSION 11
#define APPLE_RTKIT_MAX_SUPPORTED_VERSION 12

struct apple_rtkit_rx_work {
	struct apple_rtkit *rtk;
	u8 ep;
	u64 msg;
	struct work_struct work;
};

bool apple_rtkit_is_running(struct apple_rtkit *rtk)
{
	if (rtk->crashed)
		return false;
	if ((rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		return false;
	if ((rtk->ap_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		return false;
	return true;
}
EXPORT_SYMBOL_GPL(apple_rtkit_is_running);

/* [tr] how far a start came: the map, the IOP's answer, the AP's */
void apple_rtkit_dump_state(struct apple_rtkit *rtk)
{
	dev_info(rtk->dev,
		 "RTKit: [tr] crashed %d, endpoint map %d (result %d), a warm hello %d, IOP %#x, AP %#x\n",
		 rtk->crashed, completion_done(&rtk->epmap_completion), rtk->boot_result,
		 rtk->warm_hello, rtk->iop_power_state, rtk->ap_power_state);
}
EXPORT_SYMBOL_GPL(apple_rtkit_dump_state);

bool apple_rtkit_is_crashed(struct apple_rtkit *rtk)
{
	return rtk->crashed;
}
EXPORT_SYMBOL_GPL(apple_rtkit_is_crashed);

static int apple_rtkit_management_send(struct apple_rtkit *rtk, u8 type,
					u64 msg)
{
	int ret;

	msg &= ~APPLE_RTKIT_MGMT_TYPE;
	msg |= FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, type);
	ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_MGMT, msg, NULL, false);

	if (ret)
		dev_err(rtk->dev, "RTKit: Failed to send management message: %d\n", ret);

	return ret;
}

static void apple_rtkit_management_rx_hello(struct apple_rtkit *rtk, u64 msg)
{
	u64 reply;

	int min_ver = FIELD_GET(APPLE_RTKIT_MGMT_HELLO_MINVER, msg);
	int max_ver = FIELD_GET(APPLE_RTKIT_MGMT_HELLO_MAXVER, msg);
	int want_ver = min(APPLE_RTKIT_MAX_SUPPORTED_VERSION, max_ver);

	dev_dbg(rtk->dev, "RTKit: Min ver %d, max ver %d\n", min_ver, max_ver);

	if (min_ver > APPLE_RTKIT_MAX_SUPPORTED_VERSION) {
		dev_err(rtk->dev, "RTKit: Firmware min version %d is too new\n",
			min_ver);
		goto abort_boot;
	}

	if (max_ver < APPLE_RTKIT_MIN_SUPPORTED_VERSION) {
		dev_err(rtk->dev, "RTKit: Firmware max version %d is too old\n",
			max_ver);
		goto abort_boot;
	}

	dev_info(rtk->dev, "RTKit: Initializing (protocol version %d)%s\n",
		 want_ver, READ_ONCE(rtk->warm_restart) ? ", a warm restart" : "");
	rtk->version = want_ver;
	if (READ_ONCE(rtk->warm_restart))
		rtk->warm_hello = true;

	reply = FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MINVER, want_ver);
	reply |= FIELD_PREP(APPLE_RTKIT_MGMT_HELLO_MAXVER, want_ver);
	apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_HELLO_REPLY, reply);

	return;

abort_boot:
	rtk->boot_result = -EINVAL;
	complete_all(&rtk->epmap_completion);
}

static void apple_rtkit_management_rx_epmap(struct apple_rtkit *rtk, u64 msg)
{
	int i, ep, ret;
	u64 reply;
	unsigned long bitmap = FIELD_GET(APPLE_RTKIT_MGMT_EPMAP_BITMAP, msg);
	u32 base = FIELD_GET(APPLE_RTKIT_MGMT_EPMAP_BASE, msg);

	dev_dbg(rtk->dev,
		"RTKit: received endpoint bitmap 0x%lx with base 0x%x\n",
		bitmap, base);

	for_each_set_bit(i, &bitmap, 32) {
		ep = 32 * base + i;
		dev_dbg(rtk->dev, "RTKit: Discovered endpoint 0x%02x\n", ep);
		set_bit(ep, rtk->endpoints);
	}

	reply = FIELD_PREP(APPLE_RTKIT_MGMT_EPMAP_BASE, base);
	if (msg & APPLE_RTKIT_MGMT_EPMAP_LAST)
		reply |= APPLE_RTKIT_MGMT_EPMAP_LAST;
	else
		reply |= APPLE_RTKIT_MGMT_EPMAP_REPLY_MORE;

	apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_EPMAP_REPLY, reply);

	if (!(msg & APPLE_RTKIT_MGMT_EPMAP_LAST))
		return;

	for_each_set_bit(ep, rtk->endpoints, APPLE_RTKIT_APP_ENDPOINT_START) {
		switch (ep) {
		/* the management endpoint is started by default */
		case APPLE_RTKIT_EP_MGMT:
			break;

		/* without starting these RTKit refuses to boot */
		case APPLE_RTKIT_EP_SYSLOG:
		case APPLE_RTKIT_EP_CRASHLOG:
		case APPLE_RTKIT_EP_DEBUG:
		case APPLE_RTKIT_EP_IOREPORT:
		case APPLE_RTKIT_EP_OSLOG:
		case APPLE_RTKIT_EP_TRACEKIT:
			dev_dbg(rtk->dev,
				"RTKit: Starting system endpoint 0x%02x\n", ep);
			ret = apple_rtkit_start_ep(rtk, ep);
			if (ret)
				goto error;
			/*
			 * Once per firmware boot, as macOS
			 * (RTBuddyKdebugEndpoint::enable, from the first roll
			 * call only): each one makes the firmware ask for its
			 * trace buffers and register them again, the old ones
			 * never freed (rda t603xdcp_273 sub_244C4). Its table
			 * of 192 fills up, and it panics ("!kb reg:80000005").
			 */
			if (ep == APPLE_RTKIT_EP_DEBUG &&
			    !READ_ONCE(rtk->warm_restart)) {
				u64 msg = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
						     APPLE_RTKIT_KDEBUG_START);

				ret = apple_rtkit_send_message(rtk, ep, msg,
							       NULL, false);
				if (ret)
					goto error;
			}
			break;

		default:
			dev_warn(rtk->dev,
				 "RTKit: Unknown system endpoint: 0x%02x\n",
				 ep);
		}
	}

	/*
	 * A co-processor whose RTKit hibernates at its first idle (no
	 * keep-awake reference held) loses the doorbells that follow; take
	 * the reference while the boot still keeps it busy.
	 */
	/*
	 * A warm restart keeps the firmware's count, in its DRAM (the G15 GPU's
	 * resume path writes none of it): the reference is not taken twice.
	 */
	if (rtk->keep_awake && !READ_ONCE(rtk->warm_restart)) {
		ret = apple_rtkit_hold_awake(rtk);
		if (ret)
			goto error;
	}

	rtk->boot_result = 0;
	complete_all(&rtk->epmap_completion);
	return;

error:
	rtk->boot_result = ret;
	complete_all(&rtk->epmap_completion);
}

static void apple_rtkit_management_rx_iop_pwr_ack(struct apple_rtkit *rtk,
						  u64 msg)
{
	unsigned int new_state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg);

	dev_dbg(rtk->dev, "RTKit: IOP power state transition: 0x%x -> 0x%x\n",
		rtk->iop_power_state, new_state);
	rtk->iop_power_state = new_state;

	complete_all(&rtk->iop_pwr_ack_completion);
}

static void apple_rtkit_management_rx_ap_pwr_ack(struct apple_rtkit *rtk,
						 u64 msg)
{
	unsigned int new_state = FIELD_GET(APPLE_RTKIT_MGMT_PWR_STATE, msg);

	dev_dbg(rtk->dev, "RTKit: AP power state transition: 0x%x -> 0x%x\n",
		rtk->ap_power_state, new_state);
	rtk->ap_power_state = new_state;

	complete_all(&rtk->ap_pwr_ack_completion);
}

static void apple_rtkit_management_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_MGMT_HELLO:
		apple_rtkit_management_rx_hello(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_EPMAP:
		apple_rtkit_management_rx_epmap(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK:
		apple_rtkit_management_rx_iop_pwr_ack(rtk, msg);
		break;
	case APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK:
		apple_rtkit_management_rx_ap_pwr_ack(rtk, msg);
		break;
	default:
		dev_warn(
			rtk->dev,
			"RTKit: unknown management message: 0x%llx (type: 0x%02x)\n",
			msg, type);
	}
}

static int apple_rtkit_common_rx_get_buffer(struct apple_rtkit *rtk,
					    struct apple_rtkit_shmem *buffer,
					    u8 ep, u64 msg)
{
	u64 reply;
	int err;

	/*
	 * A warm restart that asks again for a buffer it has gets the same one:
	 * the firmware's context, and its pointers into it, are the ones saved
	 * at 0x201.
	 */
	if (READ_ONCE(rtk->warm_restart) && buffer->size) {
		dev_info(rtk->dev,
			 "RTKit: ep 0x%02x asked again for its buffer after a restart\n",
			 ep);
		goto send_reply;
	}

	/* The different size vs. IOVA shifts look odd but are indeed correct this way */
	if (ep == APPLE_RTKIT_EP_OSLOG) {
		buffer->size = FIELD_GET(APPLE_RTKIT_OSLOG_SIZE, msg);
		buffer->iova = FIELD_GET(APPLE_RTKIT_OSLOG_IOVA, msg) << 12;
	} else {
		buffer->size = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_SIZE, msg) << 12;
		buffer->iova = FIELD_GET(APPLE_RTKIT_BUFFER_REQUEST_IOVA, msg);
	}

	buffer->buffer = NULL;
	buffer->iomem = NULL;
	buffer->is_mapped = false;

	dev_dbg(rtk->dev, "RTKit: buffer request for 0x%zx bytes at %pad\n",
		buffer->size, &buffer->iova);

	if (buffer->iova && !rtk->ops->shmem_setup) {
		err = -EINVAL;
		goto error;
	}

	if (rtk->ops->shmem_setup) {
		err = rtk->ops->shmem_setup(rtk->cookie, buffer);
		if (err)
			goto error;
	} else {
		buffer->buffer = dma_alloc_coherent(rtk->dev, buffer->size,
						    &buffer->iova, GFP_KERNEL);
		if (!buffer->buffer) {
			err = -ENOMEM;
			goto error;
		}
	}

send_reply:
	if (!buffer->is_mapped) {
		/* oslog uses different fields and needs a shifted IOVA instead of size */
		if (ep == APPLE_RTKIT_EP_OSLOG) {
			reply = FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE,
					   APPLE_RTKIT_OSLOG_BUFFER_REQUEST);
			reply |= FIELD_PREP(APPLE_RTKIT_OSLOG_SIZE, buffer->size);
			reply |= FIELD_PREP(APPLE_RTKIT_OSLOG_IOVA,
					    buffer->iova >> 12);
		} else {
			reply = FIELD_PREP(APPLE_RTKIT_SYSLOG_TYPE,
					   APPLE_RTKIT_BUFFER_REQUEST);
			reply |= FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_SIZE,
					    buffer->size >> 12);
			reply |= FIELD_PREP(APPLE_RTKIT_BUFFER_REQUEST_IOVA,
					    buffer->iova);
		}
		apple_rtkit_send_message(rtk, ep, reply, NULL, false);
	}

	return 0;

error:
	dev_err(rtk->dev, "RTKit: failed buffer request for 0x%zx bytes (%d)\n",
		buffer->size, err);

	buffer->buffer = NULL;
	buffer->iomem = NULL;
	buffer->iova = 0;
	buffer->size = 0;
	buffer->is_mapped = false;
	return err;
}

static void apple_rtkit_free_buffer(struct apple_rtkit *rtk,
				    struct apple_rtkit_shmem *bfr)
{
	if (bfr->size == 0)
		return;

	if (rtk->ops->shmem_destroy)
		rtk->ops->shmem_destroy(rtk->cookie, bfr);
	else if (bfr->buffer)
		dma_free_coherent(rtk->dev, bfr->size, bfr->buffer, bfr->iova);

	bfr->buffer = NULL;
	bfr->iomem = NULL;
	bfr->iova = 0;
	bfr->size = 0;
	bfr->is_mapped = false;
}

static int apple_rtkit_kdebug_alloc_buffer(struct apple_rtkit *rtk,
					   struct apple_rtkit_shmem *buffer,
					   size_t size)
{
	int err;

	/* Firmware may still be using buffers from an earlier request. */
	if (buffer->size)
		return buffer->size == size ? 0 : -EINVAL;

	buffer->size = size;
	buffer->iova = 0;
	buffer->buffer = NULL;
	buffer->iomem = NULL;
	buffer->is_mapped = false;

	if (rtk->ops->shmem_setup) {
		err = rtk->ops->shmem_setup(rtk->cookie, buffer);
		if (err)
			goto error;
	} else {
		buffer->buffer = dma_alloc_coherent(rtk->dev, buffer->size,
						    &buffer->iova, GFP_KERNEL);
		if (!buffer->buffer) {
			err = -ENOMEM;
			goto error;
		}
	}

	return 0;

error:
	buffer->size = 0;
	return err;
}

static void apple_rtkit_kdebug_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_KDEBUG_TYPE, msg);
	u64 count, reply;
	size_t size;
	int err;

	switch (type) {
	case APPLE_RTKIT_KDEBUG_GET_BUFFER:
		count = FIELD_GET(APPLE_RTKIT_KDEBUG_DATA, msg);
		if (!count || count > (SIZE_MAX - 0x3fff) / 0x20) {
			err = -EINVAL;
			goto error;
		}

		size = ALIGN((size_t)count * 0x20, 0x4000);
		err = apple_rtkit_kdebug_alloc_buffer(rtk, &rtk->kdebug_buffer0,
						      size);
		if (err)
			goto error;

		err = apple_rtkit_kdebug_alloc_buffer(rtk, &rtk->kdebug_buffer1,
						      0x4000);
		if (err)
			goto error;

		reply = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
				   APPLE_RTKIT_KDEBUG_SET_BUFFER0) |
			FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA,
				   rtk->kdebug_buffer0.iova);
		err = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_DEBUG, reply,
					       NULL, false);
		if (err)
			goto error;

		reply = FIELD_PREP(APPLE_RTKIT_KDEBUG_TYPE,
				   APPLE_RTKIT_KDEBUG_SET_BUFFER1) |
			FIELD_PREP(APPLE_RTKIT_KDEBUG_DATA,
				   rtk->kdebug_buffer1.iova);
		err = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_DEBUG, reply,
					       NULL, false);
		if (err)
			goto error;
		break;
	case APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER0:
	case APPLE_RTKIT_KDEBUG_PREALLOC_BUFFER1:
		break;
	default:
		dev_warn_ratelimited(rtk->dev, "RTKit: Unknown kdebug message: %llx\n", msg);
	}
	return;

error:
	dev_err_ratelimited(rtk->dev, "RTKit: kdebug buffer request failed: %d\n", err);
}

static void apple_rtkit_memcpy(struct apple_rtkit *rtk, void *dst,
			       struct apple_rtkit_shmem *bfr, size_t offset,
			       size_t len)
{
	if (bfr->iomem)
		memcpy_fromio(dst, bfr->iomem + offset, len);
	else
		memcpy(dst, bfr->buffer + offset, len);
}

static void apple_rtkit_crashlog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);
	u8 *bfr __free(kfree) = NULL;

	if (type != APPLE_RTKIT_CRASHLOG_CRASH) {
		dev_warn(rtk->dev, "RTKit: Unknown crashlog message: %llx\n",
			 msg);
		return;
	}

	if (!rtk->crashlog_buffer.size) {
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->crashlog_buffer,
						 APPLE_RTKIT_EP_CRASHLOG, msg);
		return;
	}

	dev_err(rtk->dev, "RTKit: co-processor has crashed\n");

	/*
	 * create a shadow copy here to make sure the co-processor isn't able
	 * to change the log while we're dumping it. this also ensures
	 * the buffer is in normal memory and not iomem for e.g. the SMC
	 */
	/* no I/O: the crashed co-processor may be the ANS under the root filesystem */
	bfr = kzalloc(rtk->crashlog_buffer.size, GFP_NOIO);
	if (bfr) {
		apple_rtkit_memcpy(rtk, bfr, &rtk->crashlog_buffer, 0,
				   rtk->crashlog_buffer.size);
		apple_rtkit_crashlog_dump(rtk, bfr, rtk->crashlog_buffer.size);
	} else {
		dev_err(rtk->dev,
			"RTKit: Couldn't allocate crashlog shadow buffer\n");
	}

	rtk->crashed = true;
	if (rtk->ops->crashed)
		rtk->ops->crashed(rtk->cookie, bfr, bfr ? rtk->crashlog_buffer.size : 0);
}

static void apple_rtkit_ioreport_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->ioreport_buffer,
						 APPLE_RTKIT_EP_IOREPORT, msg);
		break;
	/* unknown, must be ACKed or the co-processor will hang */
	case 0x8:
	case 0xc:
		apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_IOREPORT, msg,
					 NULL, false);
		break;
	default:
		dev_warn(rtk->dev, "RTKit: Unknown ioreport message: %llx\n",
			 msg);
	}
}

static void apple_rtkit_syslog_rx_init(struct apple_rtkit *rtk, u64 msg)
{
	rtk->syslog_n_entries = FIELD_GET(APPLE_RTKIT_SYSLOG_N_ENTRIES, msg);
	rtk->syslog_msg_size = FIELD_GET(APPLE_RTKIT_SYSLOG_MSG_SIZE, msg);

	/* a warm restart's init again; no buffer for an empty message size, so its log is refused */
	kfree(rtk->syslog_msg_buffer);
	rtk->syslog_msg_buffer = rtk->syslog_msg_size ? kzalloc(rtk->syslog_msg_size, GFP_KERNEL) : NULL;

	dev_dbg(rtk->dev,
		"RTKit: syslog initialized: entries: %zd, msg_size: %zd\n",
		rtk->syslog_n_entries, rtk->syslog_msg_size);
}

static bool should_crop_syslog_char(char c)
{
	return c == '\n' || c == '\r' || c == ' ' || c == '\0';
}

static void apple_rtkit_syslog_rx_log(struct apple_rtkit *rtk, u64 msg)
{
	u8 idx = msg & 0xff;
	char log_context[24];
	size_t entry_size = 0x20 + rtk->syslog_msg_size;
	int msglen;

	if (!rtk->syslog_msg_buffer) {
		dev_warn(
			rtk->dev,
			"RTKit: received syslog message but no syslog_msg_buffer\n");
		goto done;
	}
	if (!rtk->syslog_buffer.size) {
		dev_warn(
			rtk->dev,
			"RTKit: received syslog message but syslog_buffer.size is zero\n");
		goto done;
	}
	if (!rtk->syslog_buffer.buffer && !rtk->syslog_buffer.iomem) {
		dev_warn(
			rtk->dev,
			"RTKit: received syslog message but no syslog_buffer.buffer or syslog_buffer.iomem\n");
		goto done;
	}
	/* entry idx: 8 bytes, its 24-byte context, then its message, entry_size in all */
	if (idx >= rtk->syslog_n_entries || (idx + 1) * entry_size > rtk->syslog_buffer.size) {
		dev_warn(rtk->dev, "RTKit: syslog index %d out of range\n",
			 idx);
		goto done;
	}

	apple_rtkit_memcpy(rtk, log_context, &rtk->syslog_buffer,
			   idx * entry_size + 8, sizeof(log_context));
	apple_rtkit_memcpy(rtk, rtk->syslog_msg_buffer, &rtk->syslog_buffer,
			   idx * entry_size + 8 + sizeof(log_context),
			   rtk->syslog_msg_size);

	log_context[sizeof(log_context) - 1] = 0;

	msglen = strnlen(rtk->syslog_msg_buffer, rtk->syslog_msg_size - 1);
	while (msglen > 0 &&
		   should_crop_syslog_char(rtk->syslog_msg_buffer[msglen - 1]))
		msglen--;

	rtk->syslog_msg_buffer[msglen] = 0;
	dev_info(rtk->dev, "RTKit: syslog message: %s: %s\n", log_context,
		 rtk->syslog_msg_buffer);

done:
	apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_SYSLOG, msg, NULL, false);
}

static void apple_rtkit_syslog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->syslog_buffer,
						 APPLE_RTKIT_EP_SYSLOG, msg);
		break;
	case APPLE_RTKIT_SYSLOG_INIT:
		apple_rtkit_syslog_rx_init(rtk, msg);
		break;
	case APPLE_RTKIT_SYSLOG_LOG:
		apple_rtkit_syslog_rx_log(rtk, msg);
		break;
	default:
		dev_warn(rtk->dev, "RTKit: Unknown syslog message: %llx\n",
			 msg);
	}
}

static void apple_rtkit_oslog_rx(struct apple_rtkit *rtk, u64 msg)
{
	u8 type = FIELD_GET(APPLE_RTKIT_OSLOG_TYPE, msg);

	switch (type) {
	case APPLE_RTKIT_OSLOG_BUFFER_REQUEST:
		apple_rtkit_common_rx_get_buffer(rtk, &rtk->oslog_buffer,
						 APPLE_RTKIT_EP_OSLOG, msg);
		break;
	case APPLE_RTKIT_OSLOG_FLUSH:
		/*
		 * The co-processor's logger asks for its entries up to OFFSET
		 * to be taken and waits for the answer: 27.2's MTP answered
		 * nothing after one, AP power states included. macOS sends
		 * the request back with the offset it took
		 * (RTBuddyOSLogEndpoint::_handleFlushRequest, RTBuddy_273
		 * 0xfffffe000b7b6b70); the entries are not read here, so all
		 * of them are given back.
		 */
		if (apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_OSLOG,
					     (msg & (APPLE_RTKIT_OSLOG_INDEX | APPLE_RTKIT_OSLOG_OFFSET)) |
					     FIELD_PREP(APPLE_RTKIT_OSLOG_TYPE, APPLE_RTKIT_OSLOG_FLUSH),
					     NULL, false))
			dev_warn(rtk->dev, "RTKit: oslog flush %llx not answered\n", msg);
		break;
	default:
		dev_warn(rtk->dev, "RTKit: Unknown oslog message: %llx\n",
			 msg);
	}
}

static void apple_rtkit_rx_work(struct work_struct *work)
{
	struct apple_rtkit_rx_work *rtk_work =
		container_of(work, struct apple_rtkit_rx_work, work);
	struct apple_rtkit *rtk = rtk_work->rtk;

	switch (rtk_work->ep) {
	case APPLE_RTKIT_EP_MGMT:
		apple_rtkit_management_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_EP_CRASHLOG:
		apple_rtkit_crashlog_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_EP_SYSLOG:
		apple_rtkit_syslog_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_EP_DEBUG:
		apple_rtkit_kdebug_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_EP_IOREPORT:
		apple_rtkit_ioreport_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_EP_OSLOG:
		apple_rtkit_oslog_rx(rtk, rtk_work->msg);
		break;
	case APPLE_RTKIT_APP_ENDPOINT_START ... 0xff:
		if (rtk->ops->recv_message)
			rtk->ops->recv_message(rtk->cookie, rtk_work->ep,
					       rtk_work->msg);
		else
			dev_warn(
				rtk->dev,
				"Received unexpected message to EP%02d: %llx\n",
				rtk_work->ep, rtk_work->msg);
		break;
	default:
		dev_warn(rtk->dev,
			 "RTKit: message to unknown endpoint %02x: %llx\n",
			 rtk_work->ep, rtk_work->msg);
	}

	kfree(rtk_work);
}

static void apple_rtkit_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg,
			   void *cookie)
{
	struct apple_rtkit *rtk = cookie;
	struct apple_rtkit_rx_work *work;
	u8 ep = msg.msg1;

	/*
	 * The message was read from a MMIO FIFO and we have to make
	 * sure all reads from buffers sent with that message happen
	 * afterwards.
	 */
	dma_rmb();

	if (rtk->sync_syslog_ack && ep == APPLE_RTKIT_EP_SYSLOG &&
	    FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg.msg0) ==
		APPLE_RTKIT_SYSLOG_LOG) {
		apple_rtkit_send_message(rtk, ep, msg.msg0, NULL, true);
		return;
	}
	if (rtk->sync_syslog_ack && ep == APPLE_RTKIT_EP_IOREPORT &&
	    (FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg.msg0) == 0x8 ||
	     FIELD_GET(APPLE_RTKIT_SYSLOG_TYPE, msg.msg0) == 0xc)) {
		apple_rtkit_send_message(rtk, ep, msg.msg0, NULL, true);
		return;
	}

	if (ep == APPLE_RTKIT_EP_MGMT && READ_ONCE(rtk->rx_inline_ap_ack) &&
	    FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg.msg0) ==
		    APPLE_RTKIT_MGMT_SET_AP_PWR_STATE_ACK) {
		apple_rtkit_management_rx_ap_pwr_ack(rtk, msg.msg0);
		return;
	}
	if (ep == APPLE_RTKIT_EP_MGMT && READ_ONCE(rtk->rx_inline_iop_ack) &&
	    FIELD_GET(APPLE_RTKIT_MGMT_TYPE, msg.msg0) ==
		    APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE_ACK) {
		apple_rtkit_management_rx_iop_pwr_ack(rtk, msg.msg0);
		return;
	}

	if (!test_bit(ep, rtk->endpoints))
		dev_warn(rtk->dev,
			 "RTKit: Message to undiscovered endpoint 0x%02x\n",
			 ep);

	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    rtk->ops->recv_message_early &&
	    rtk->ops->recv_message_early(rtk->cookie, ep, msg.msg0))
		return;

	work = kzalloc_obj(*work, GFP_ATOMIC);
	if (!work)
		return;

	work->rtk = rtk;
	work->ep = ep;
	work->msg = msg.msg0;
	INIT_WORK(&work->work, apple_rtkit_rx_work);
	queue_work(rtk->wq, &work->work);
}

int apple_rtkit_send_message(struct apple_rtkit *rtk, u8 ep, u64 message,
			     struct completion *completion, bool atomic)
{
	struct apple_mbox_msg msg = {
		.msg0 = message,
		.msg1 = ep,
	};

	if (rtk->crashed) {
		dev_warn(rtk->dev,
			 "RTKit: Device is crashed, cannot send message\n");
		return -EINVAL;
	}

	if (ep >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    !apple_rtkit_is_running(rtk)) {
		dev_warn(rtk->dev,
			 "RTKit: Endpoint 0x%02x is not running, cannot send message\n", ep);
		return -EINVAL;
	}

	/* the mailbox's block may be powered off: no MMIO there */
	if (READ_ONCE(rtk->slept)) {
		dev_warn_ratelimited(rtk->dev,
				     "RTKit: asleep, message to ep 0x%02x dropped\n", ep);
		return -EIO;
	}

	/*
	 * The message will be sent with a MMIO write. We need the barrier
	 * here to ensure any previous writes to buffers are visible to the
	 * device before that MMIO write happens.
	 */
	dma_wmb();

	return apple_mbox_send(rtk->mbox, msg, atomic);
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_message);

int apple_rtkit_poll(struct apple_rtkit *rtk)
{
	if (READ_ONCE(rtk->slept))
		return 0;
	return apple_mbox_poll(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_poll);

bool apple_rtkit_has_endpoint(struct apple_rtkit *rtk, u8 ep)
{
	return test_bit(ep, rtk->endpoints);
}
EXPORT_SYMBOL_GPL(apple_rtkit_has_endpoint);

static int apple_rtkit_send_start_ep(struct apple_rtkit *rtk, u8 endpoint)
{
	u64 msg = FIELD_PREP(APPLE_RTKIT_MGMT_STARTEP_EP, endpoint);

	msg |= APPLE_RTKIT_MGMT_STARTEP_FLAG;
	return apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_STARTEP, msg);
}

int apple_rtkit_start_ep(struct apple_rtkit *rtk, u8 endpoint)
{
	if (!test_bit(endpoint, rtk->endpoints))
		return -EINVAL;
	if (endpoint >= APPLE_RTKIT_APP_ENDPOINT_START &&
	    !apple_rtkit_is_running(rtk))
		return -EINVAL;

	set_bit(endpoint, rtk->started);
	return apple_rtkit_send_start_ep(rtk, endpoint);
}
EXPORT_SYMBOL_GPL(apple_rtkit_start_ep);

struct apple_rtkit *apple_rtkit_init(struct device *dev, void *cookie,
					    const char *mbox_name, int mbox_idx,
					    const struct apple_rtkit_ops *ops)
{
	struct apple_rtkit *rtk;
	int ret;

	if (!ops)
		return ERR_PTR(-EINVAL);

	rtk = kzalloc_obj(*rtk);
	if (!rtk)
		return ERR_PTR(-ENOMEM);

	rtk->dev = dev;
	rtk->cookie = cookie;
	rtk->ops = ops;
	rtk->ack_timeout = APPLE_RTKIT_ACK_TIMEOUT_MS;
	rtk->sync_syslog_ack =
		of_property_read_bool(dev->of_node, "apple,sync-syslog-ack");
	rtk->keep_awake =
		of_property_read_bool(dev->of_node, "apple,rtkit-keep-awake");

	init_completion(&rtk->epmap_completion);
	init_completion(&rtk->iop_pwr_ack_completion);
	init_completion(&rtk->ap_pwr_ack_completion);

	bitmap_zero(rtk->endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	set_bit(APPLE_RTKIT_EP_MGMT, rtk->endpoints);
	bitmap_zero(rtk->started, APPLE_RTKIT_MAX_ENDPOINTS);

	if (mbox_name)
		rtk->mbox = apple_mbox_get_byname(dev, mbox_name);
	else
		rtk->mbox = apple_mbox_get(dev, mbox_idx);

	if (IS_ERR(rtk->mbox)) {
		ret = PTR_ERR(rtk->mbox);
		goto free_rtk;
	}

	rtk->mbox->rx = apple_rtkit_rx;
	rtk->mbox->cookie = rtk;

	rtk->wq = alloc_ordered_workqueue("rtkit-%s", WQ_HIGHPRI | WQ_MEM_RECLAIM,
					  dev_name(rtk->dev));
	if (!rtk->wq) {
		ret = -ENOMEM;
		goto free_rtk;
	}

	ret = apple_mbox_start(rtk->mbox);
	if (ret)
		goto destroy_wq;

	return rtk;

destroy_wq:
	destroy_workqueue(rtk->wq);
free_rtk:
	kfree(rtk);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(apple_rtkit_init);

/*
 * Not interruptible: each wait is a power-state or boot handshake the
 * co-processor completes on its own, bounded at rtk->ack_timeout, 1 s unless
 * apple_rtkit_set_ack_timeout() says otherwise. Given up on for a signal
 * to the calling task (the writer of /sys/power/state, a process whose open
 * wakes the device), it would leave the co-processor half-way, and its next
 * request crashes it ("Invalid AP power").
 */
static int apple_rtkit_wait_for_completion(struct apple_rtkit *rtk,
					   struct completion *c)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(rtk->ack_timeout);
	int ret;

	do {
		ret = apple_rtkit_poll(rtk);
		if (ret < 0)
			return ret;
		if (wait_for_completion_timeout(c, msecs_to_jiffies(10)))
			return 0;
	} while (time_before(jiffies, timeout));

	return -ETIME;
}

int apple_rtkit_reinit(struct apple_rtkit *rtk)
{
	/* make sure we don't handle any messages while reinitializing */
	apple_mbox_stop(rtk->mbox);
	flush_workqueue(rtk->wq);

	apple_rtkit_free_buffer(rtk, &rtk->ioreport_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->crashlog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->oslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->syslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer0);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer1);

	kfree(rtk->syslog_msg_buffer);

	rtk->syslog_msg_buffer = NULL;
	rtk->syslog_n_entries = 0;
	rtk->syslog_msg_size = 0;

	bitmap_zero(rtk->endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	set_bit(APPLE_RTKIT_EP_MGMT, rtk->endpoints);
	bitmap_zero(rtk->started, APPLE_RTKIT_MAX_ENDPOINTS);

	reinit_completion(&rtk->epmap_completion);
	reinit_completion(&rtk->iop_pwr_ack_completion);
	reinit_completion(&rtk->ap_pwr_ack_completion);

	rtk->crashed = false;
	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_OFF;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_OFF;

	return apple_mbox_start(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_reinit);

static int apple_rtkit_send_ap_power_state(struct apple_rtkit *rtk,
					   unsigned int state)
{
	u64 msg;

	reinit_completion(&rtk->ap_pwr_ack_completion);

	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state);
	return apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE,
					   msg);
}

static int apple_rtkit_set_ap_power_state(struct apple_rtkit *rtk,
					  unsigned int state)
{
	int ret;

	ret = apple_rtkit_send_ap_power_state(rtk, state);
	if (ret)
		return ret;

	ret = apple_rtkit_wait_for_completion(rtk, &rtk->ap_pwr_ack_completion);
	if (ret)
		return ret;

	if (rtk->ap_power_state != state) {
		dev_warn(rtk->dev, "RTKit: AP power state 0x%x asked, 0x%x acked\n", state,
			 rtk->ap_power_state);
		return -EINVAL;
	}
	return 0;
}

static int apple_rtkit_set_iop_power_state(struct apple_rtkit *rtk,
					   unsigned int state)
{
	u64 msg;
	int ret;

	reinit_completion(&rtk->iop_pwr_ack_completion);

	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, state);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					  msg);
	if (ret)
		return ret;

	ret = apple_rtkit_wait_for_completion(rtk, &rtk->iop_pwr_ack_completion);
	if (ret)
		return ret;

	if (rtk->iop_power_state != state)
		return -EINVAL;
	return 0;
}

int apple_rtkit_boot(struct apple_rtkit *rtk)
{
	int ret;

	if (apple_rtkit_is_running(rtk))
		return 0;
	if (rtk->crashed)
		return -EINVAL;

	dev_dbg(rtk->dev, "RTKit: waiting for boot to finish\n");
	ret = apple_rtkit_wait_for_completion(rtk, &rtk->epmap_completion);
	if (ret)
		return ret;
	if (rtk->boot_result)
		return rtk->boot_result;

	dev_dbg(rtk->dev, "RTKit: waiting for IOP power state ACK\n");
	ret = apple_rtkit_wait_for_completion(rtk, &rtk->iop_pwr_ack_completion);
	if (ret)
		return ret;

	return apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_ON);
}
EXPORT_SYMBOL_GPL(apple_rtkit_boot);

int apple_rtkit_shutdown(struct apple_rtkit *rtk)
{
	int ret;

	/* if OFF is used here the co-processor will not wake up again */
	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_SLEEP);
	if (ret)
		return ret;

	return apple_rtkit_reinit(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_shutdown);

int apple_rtkit_poweroff(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_set_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_OFF);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_OFF);
	if (ret)
		return ret;

	return apple_rtkit_reinit(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_poweroff);

int apple_rtkit_idle(struct apple_rtkit *rtk)
{
	int ret;

	/* if OFF is used here the co-processor will not wake up again */
	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_IDLE);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_IDLE);
	if (ret)
		return ret;

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_idle);

int apple_rtkit_quiesce(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_set_ap_power_state(rtk,
					     APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_set_iop_power_state(rtk,
					      APPLE_RTKIT_PWR_STATE_QUIESCED);
	if (ret)
		return ret;

	ret = apple_rtkit_reinit(rtk);
	if (ret)
		return ret;

	rtk->iop_power_state = APPLE_RTKIT_PWR_STATE_QUIESCED;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_QUIESCED;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_quiesce);

static int apple_rtkit_set_ap_power_state_echo(struct apple_rtkit *rtk,
					       unsigned int state)
{
	int i, ret;

	ret = apple_rtkit_send_ap_power_state(rtk, state);
	if (ret)
		return ret;

	/*
	 * The echo of an earlier request may still be on its way (one given up
	 * on): it is passed over. The state is written before the completion,
	 * so an echo that lands between the wait and the re-arm is not lost.
	 */
	for (i = 0; i < 3; i++) {
		ret = apple_rtkit_wait_for_completion(rtk, &rtk->ap_pwr_ack_completion);
		if (ret)
			return ret;
		reinit_completion(&rtk->ap_pwr_ack_completion);
		if (READ_ONCE(rtk->ap_power_state) == state)
			return 0;
	}

	return -EINVAL;
}

/*
 * A sleep that failed: the AP's state back to 0x20. The request is always
 * sent, the echo of 0x201 seen or not: the firmware holds the state asked last
 * and panics when it is asked for again ("Invalid AP power", the DCP's 27.3
 * firmware, rda t603xdcp_273 sub_22D0C). The state is then 0x20 here whatever
 * the echo, as it was before, and the endpoints stay usable.
 */
static int apple_rtkit_undo_ap_sleep(struct apple_rtkit *rtk)
{
	int ret = apple_rtkit_set_ap_power_state_echo(rtk, APPLE_RTKIT_PWR_STATE_ON);

	if (ret) {
		dev_err(rtk->dev, "RTKit: AP state not back to 0x20: %d\n", ret);
		rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	}
	return ret;
}

/* RTBuddy takes an ack's low byte 1 or 2 as the sleep's (_handlePowerAck) */
static bool apple_rtkit_iop_asleep(struct apple_rtkit *rtk)
{
	unsigned int ack = rtk->iop_power_state & 0xff;

	return ack == 1 || ack == 2;
}

/*
 * Put a co-processor to sleep before the AP powers its domain off, as macOS's
 * RTBuddy does for a user-power-managed nub at its state 0 (RTBuddy_273):
 * the AP's state 0x201 and its echo, sent only when it changes
 * (RTBuddyManagementEndpoint::_onPowerStateGated 0xfffffe000b7e3f60,
 * _signalApPowerGated 0xfffffe000b7e40f8), then the IOP's 0x201 and its ack
 * (_performPowerStateChangeGated 0xfffffe000b7d10a4). The firmware saves its
 * context and parks; the mailbox stops, its interrupt off, and the received
 * messages are handled, so the caller may stop the CPU and let the domain go.
 * The buffers stay: apple_rtkit_prepare_resume() and apple_rtkit_resume()
 * wake it on them.
 *
 * The firmware echoes the AP's state only once each of its AP-power handlers
 * has returned (rda t603xdcp_273 sub_20868), so the caller first does what
 * they wait for. A failure takes the AP's state back to 0x20: -EBUSY then, and
 * -EIO when that was not echoed either.
 */
int apple_rtkit_sleep(struct apple_rtkit *rtk)
{
	u64 msg;
	int ret;

	if (rtk->crashed)
		return -EINVAL;

	if (rtk->ap_power_state != APPLE_RTKIT_PWR_STATE_IDLE) {
		ret = apple_rtkit_set_ap_power_state_echo(rtk,
							  APPLE_RTKIT_PWR_STATE_IDLE);
		if (ret) {
			dev_err(rtk->dev, "RTKit: AP sleep not echoed: %d (state 0x%x)\n",
				ret, rtk->ap_power_state);
			return apple_rtkit_undo_ap_sleep(rtk) ? -EIO : -EBUSY;
		}
	}

	reinit_completion(&rtk->iop_pwr_ack_completion);
	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					  msg);
	if (!ret)
		ret = apple_rtkit_wait_for_completion(rtk, &rtk->iop_pwr_ack_completion);
	if (!ret && !apple_rtkit_iop_asleep(rtk))
		ret = -EINVAL;
	if (ret) {
		dev_err(rtk->dev, "RTKit: IOP sleep failed: %d (state 0x%x)\n",
			ret, rtk->iop_power_state);
		return apple_rtkit_undo_ap_sleep(rtk) ? -EIO : -EBUSY;
	}

	WRITE_ONCE(rtk->slept, true);
	apple_mbox_stop(rtk->mbox);
	flush_workqueue(rtk->wq);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep);

/*
 * The first half of the wake from apple_rtkit_sleep(), its domain powered on
 * again and before the caller runs the CPU: the IOP's ack armed and the
 * mailbox up, as macOS's AppleA7IOP::startCPUWithOptions has them before RUN
 * (KC_AppleA7IOP_273 0xfffffe0008c25dac: the power, the mapper, the mailboxes,
 * then RUN).
 */
int apple_rtkit_prepare_resume(struct apple_rtkit *rtk)
{
	int ret;

	if (rtk->crashed || !apple_rtkit_iop_asleep(rtk))
		return -EINVAL;

	reinit_completion(&rtk->iop_pwr_ack_completion);
	rtk->warm_hello = false;
	WRITE_ONCE(rtk->warm_restart, true);
	ret = apple_mbox_start(rtk->mbox);
	if (!ret)
		WRITE_ONCE(rtk->slept, false);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_prepare_resume);

/* The application endpoints the AP had started, started again after a hello */
static int apple_rtkit_restart_eps(struct apple_rtkit *rtk)
{
	unsigned int ep = APPLE_RTKIT_APP_ENDPOINT_START;
	int ret;

	for_each_set_bit_from(ep, rtk->started, APPLE_RTKIT_MAX_ENDPOINTS) {
		ret = apple_rtkit_send_start_ep(rtk, ep);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * The second half, once the CPU runs: the firmware resumes on the context it
 * saved at 0x201 and acks the IOP's 0x20 unasked; macOS sends no 0x220 from
 * a sleep (RTBuddyManagementEndpoint::wakeQuiesced 0xfffffe000b7e50b8 runs
 * only from the boot's quiesced state) and waits for that ack (RTBuddy
 * _iopValidate 0xfffffe000b7d1f74), answering a hello and an endpoint map if
 * they come first, as the G15 GPU's 27.2 firmware sends them. Then the AP's
 * 0x20, only if it changes. 1 when the firmware said hello, 0 when it did not,
 * or an error.
 */
int apple_rtkit_resume(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_wait_for_completion(rtk, &rtk->iop_pwr_ack_completion);
	/* the ack ends the restart: the messages before it are handled */
	WRITE_ONCE(rtk->warm_restart, false);
	if (!ret && rtk->crashed)
		ret = -EIO;
	if (!ret && (rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON)
		ret = -EINVAL;
	if (ret)
		goto err_stop;

	/*
	 * A restart through a hello has every endpoint closed: the firmware
	 * clears them at the IOP's 0x201 (rda t603xdcp_273 sub_22B2C,
	 * sub_1ED30), and its sends on one wait until the AP starts it again
	 * (sub_1E934). Their state is kept, so nothing else is set up. Before
	 * the AP's 0x20, whose handlers may send.
	 */
	if (rtk->warm_hello) {
		ret = apple_rtkit_restart_eps(rtk);
		if (ret)
			goto err_stop;
	}

	if (rtk->ap_power_state != APPLE_RTKIT_PWR_STATE_ON) {
		/*
		 * On from here, not from the echo: the firmware's handlers run
		 * before it, and what they send (the DCP's link, open again)
		 * has to be answered for them to return.
		 */
		rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
		ret = apple_rtkit_set_ap_power_state_echo(rtk,
							  APPLE_RTKIT_PWR_STATE_ON);
		if (ret)
			goto err_stop;
	}

	return rtk->warm_hello;

err_stop:
	/* the caller's domain goes off again: no MMIO to the mailbox after it */
	WRITE_ONCE(rtk->slept, true);
	apple_mbox_stop(rtk->mbox);
	/*
	 * The messages are not waited for, as apple_rtkit_sleep() does: a
	 * handler may want a lock the caller holds (the DCP's takes
	 * mode_config.mutex, a wake runs under the CRTC's), and a firmware that
	 * did not wake sends none. What a late one sends is refused above.
	 */
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_resume);

/*
 * A co-processor whose client sleeps it in steps, its own lock dropped
 * between them, as the G15 GPU's: its endpoint handlers take locks that a
 * thread waiting on the client's lock may hold. macOS's RTBuddy sleeps the
 * GPU's IOP with the IOP's 0x201 alone, the AP's state left as it is
 * (RTBuddy::_performPowerStateChangeGated, RTBuddy_272 0xfffffe000b78cab4),
 * and its firmware aborts on a SetAPPower that repeats its state ("Invalid
 * AP power", armfw_g15c_272 0xfffffc000004bcb4), so these send no AP state
 * either way. The firmware saves its core's context in DRAM and acks before
 * its last wfi.
 */
int apple_rtkit_send_iop_sleep(struct apple_rtkit *rtk)
{
	u64 msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE);

	if (rtk->crashed)
		return -EINVAL;
	reinit_completion(&rtk->iop_pwr_ack_completion);
	return apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					   msg);
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_iop_sleep);

/* The mailbox polled: 1 once the ack is a sleep's, 0 before it, or -EINVAL */
int apple_rtkit_iop_sleep_acked(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_poll(rtk);
	if (ret < 0)
		return ret;
	if (!completion_done(&rtk->iop_pwr_ack_completion))
		return 0;
	if (apple_rtkit_iop_asleep(rtk))
		return 1;
	dev_err(rtk->dev, "RTKit: IOP sleep acked with state 0x%x\n",
		rtk->iop_power_state);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_sleep_acked);

/*
 * After the sleep's ack, before the client stops the CPU: the mailbox stopped
 * and every message received handled, as apple_rtkit_sleep() ends. It waits
 * for the endpoint handlers, so the caller holds none of their locks.
 */
void apple_rtkit_rx_stop(struct apple_rtkit *rtk)
{
	WRITE_ONCE(rtk->slept, true);
	apple_mbox_stop(rtk->mbox);
	flush_workqueue(rtk->wq);
}
EXPORT_SYMBOL_GPL(apple_rtkit_rx_stop);

/*
 * The wake's second half for such a client, after apple_rtkit_prepare_resume()
 * and the CPU's start, polled: 0 while the firmware's own 0x20 ack has not
 * come (RTBuddy's _iopValidate waits for it), 1 back in place, 2 back through
 * a hello, its started endpoints started again, or an error. The AP's state
 * is not sent: the firmware kept it.
 */
int apple_rtkit_iop_resumed(struct apple_rtkit *rtk)
{
	int ret;

	ret = apple_rtkit_poll(rtk);
	if (ret < 0)
		return ret;
	if (!completion_done(&rtk->iop_pwr_ack_completion))
		return 0;
	/* the ack ends the restart: the messages before it are handled */
	WRITE_ONCE(rtk->warm_restart, false);
	if (rtk->crashed)
		return -EIO;
	if ((rtk->iop_power_state & 0xff) != APPLE_RTKIT_PWR_STATE_ON) {
		dev_err(rtk->dev, "RTKit: IOP back with state 0x%x\n",
			rtk->iop_power_state);
		return -EINVAL;
	}
	if (!rtk->warm_hello)
		return 1;
	ret = apple_rtkit_restart_eps(rtk);
	return ret ? ret : 2;
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_resumed);

int apple_rtkit_wake(struct apple_rtkit *rtk)
{
	u64 msg;
	int ret;

	if (apple_rtkit_is_running(rtk))
		return -EINVAL;

	reinit_completion(&rtk->iop_pwr_ack_completion);

	/*
	 * Use open-coded apple_rtkit_set_iop_power_state since apple_rtkit_boot
	 * will wait for the completion anyway.
	 */
	msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_INIT);
	ret = apple_rtkit_management_send(rtk, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE,
					  msg);
	if (ret)
		return ret;

	return apple_rtkit_boot(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_wake);

/*
 * Take one RTKit keep-awake reference on the co-processor: management type
 * 0xA with payload 0 (a nonzero payload drops one). While a reference is
 * held, RTKit's power thread does not hibernate the co-processor at idle.
 * Traced on the G15 GPU firmware (its handler adds 1 for payload 0).
 */
int apple_rtkit_hold_awake(struct apple_rtkit *rtk)
{
	return apple_rtkit_management_send(rtk, 0xa, 0);
}
EXPORT_SYMBOL_GPL(apple_rtkit_hold_awake);

/*
 * Drop one keep-awake reference (type 0xA with a nonzero payload), so the
 * co-processor's power thread may nap again once none is left. Traced on
 * the DCP firmware (t603x's 14.8.3 image: its handler subtracts one, down
 * to 0).
 */
int apple_rtkit_release_awake(struct apple_rtkit *rtk)
{
	return apple_rtkit_management_send(rtk, 0xa, 1);
}
EXPORT_SYMBOL_GPL(apple_rtkit_release_awake);

/*
 * The AP's power state as macOS's RTBuddy reports it to a co-processor it
 * does not power-manage, at each system sleep and wake: 0x201 (asleep, state
 * kept) and 0x20 (RTBuddyManagementEndpoint::_signalApPowerGated). The
 * co-processor keeps running.
 */
static unsigned int apple_rtkit_ap_asleep_state(bool asleep)
{
	return asleep ? APPLE_RTKIT_PWR_STATE_IDLE : APPLE_RTKIT_PWR_STATE_ON;
}

int apple_rtkit_set_ap_asleep(struct apple_rtkit *rtk, bool asleep)
{
	return apple_rtkit_set_ap_power_state(rtk, apple_rtkit_ap_asleep_state(asleep));
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_ap_asleep);

/*
 * apple_rtkit_set_ap_asleep() in two halves, for a client whose message
 * handler takes a lock the client holds while it sends: the echo is a
 * management message, handled in order with the endpoints' messages on
 * rtk->wq, so a handler queued ahead of it and waiting for that lock keeps
 * it from ever being seen. The request is sent under the lock, then the
 * echo looked for with the lock dropped between looks.
 */
int apple_rtkit_send_ap_asleep(struct apple_rtkit *rtk, bool asleep)
{
	return apple_rtkit_send_ap_power_state(rtk, apple_rtkit_ap_asleep_state(asleep));
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_ap_asleep);

/*
 * Whether the echo of apple_rtkit_send_ap_asleep()'s request came: 1 once it
 * did with the state asked, 0 while it has not, -EINVAL when it came with
 * another; the mailbox is polled first, as apple_rtkit_set_ap_asleep()'s
 * wait polls it.
 */
int apple_rtkit_ap_asleep_acked(struct apple_rtkit *rtk, bool asleep)
{
	int ret;

	ret = apple_rtkit_poll(rtk);
	if (ret < 0)
		return ret;
	if (!completion_done(&rtk->ap_pwr_ack_completion))
		return 0;
	return rtk->ap_power_state == apple_rtkit_ap_asleep_state(asleep) ? 1 : -EINVAL;
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_asleep_acked);

/*
 * Build 48: the AP asleep (0x201) from a context that can neither sleep nor
 * wait for rtk->wq, the boot CPU's last step of a suspend to RAM with
 * interrupts off, as macOS's SMC sleep action follows the PMGR's quiesce: sent
 * atomically, its echo handled in the mailbox's rx (apple_rtkit_poll()), so
 * apple_rtkit_ap_asleep_acked() sees it. apple_rtkit_ap_ack_inline(rtk, false)
 * once the system is back.
 */
int apple_rtkit_send_ap_asleep_atomic(struct apple_rtkit *rtk)
{
	u64 msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, apple_rtkit_ap_asleep_state(true)) |
		  FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, APPLE_RTKIT_MGMT_SET_AP_PWR_STATE);

	int ret;

	WRITE_ONCE(rtk->rx_inline_ap_ack, true);
	reinit_completion(&rtk->ap_pwr_ack_completion);
	ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_MGMT, msg, NULL, true);
	if (ret < 0)	/* no echo is coming */
		WRITE_ONCE(rtk->rx_inline_ap_ack, false);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_ap_asleep_atomic);

void apple_rtkit_ap_ack_inline(struct apple_rtkit *rtk, bool on)
{
	WRITE_ONCE(rtk->rx_inline_ap_ack, on);
}
EXPORT_SYMBOL_GPL(apple_rtkit_ap_ack_inline);

/*
 * How long each of the co-processor's acks is waited for from now on, in ms;
 * 0: the default, 1 s. For a firmware whose way up is known to take longer.
 */
void apple_rtkit_set_ack_timeout(struct apple_rtkit *rtk, unsigned int ms)
{
	rtk->ack_timeout = ms ?: APPLE_RTKIT_ACK_TIMEOUT_MS;
}
EXPORT_SYMBOL_GPL(apple_rtkit_set_ack_timeout);

/*
 * SetIOPPower(0x201) alone, waiting for its ack, as macOS's RTBuddy sleeps a
 * user-power-managed coprocessor before it stops its CPU and powers it off
 * (docs/hardware/DCP.md): the firmware saves its context and parks.
 */
int apple_rtkit_iop_sleep(struct apple_rtkit *rtk)
{
	return apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_IDLE);
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_sleep);

/*
 * apple_rtkit_iop_sleep() with interrupts off, in the boot CPU's last step
 * before a suspend to RAM: the mailbox polled for the ack, 100 ms at most.
 * Then the mailbox's receive enable goes off, as stopCPU has it before it
 * waits for the CPU to stand still (AppleA7IOP 0xfffffe0008c26110);
 * apple_rtkit_mbox_recv() turns it on again before the CPU runs.
 */
int apple_rtkit_iop_sleep_atomic(struct apple_rtkit *rtk)
{
	u64 msg = FIELD_PREP(APPLE_RTKIT_MGMT_PWR_STATE, APPLE_RTKIT_PWR_STATE_IDLE) |
		  FIELD_PREP(APPLE_RTKIT_MGMT_TYPE, APPLE_RTKIT_MGMT_SET_IOP_PWR_STATE);
	unsigned int i;
	int ret;

	reinit_completion(&rtk->iop_pwr_ack_completion);
	WRITE_ONCE(rtk->rx_inline_iop_ack, true);
	ret = apple_rtkit_send_message(rtk, APPLE_RTKIT_EP_MGMT, msg, NULL, true);
	if (ret >= 0) {
		ret = -ETIME;
		for (i = 0; i < 10000; i++) {
			apple_rtkit_poll(rtk);
			if (completion_done(&rtk->iop_pwr_ack_completion)) {
				ret = rtk->iop_power_state == APPLE_RTKIT_PWR_STATE_IDLE ? 0 : -EINVAL;
				break;
			}
			udelay(10);
		}
	}
	WRITE_ONCE(rtk->rx_inline_iop_ack, false);
	if (!ret)
		apple_mbox_recv_disable(rtk->mbox);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_sleep_atomic);

/*
 * macOS's whole sleep of a co-processor with interrupts off: the AP's 0x201 and
 * its echo, 100 ms at most, then apple_rtkit_iop_sleep_atomic(). A firmware may
 * hang its own sleep and wake on the AP's state alone: the PMP's takes its
 * dashboard down at 0x20 -> 0x201 and brings it up again, its status word last,
 * only at 0x201 -> 0x20 (rda t6031pmp_273 sub_103DCAC, which its power thread
 * sub_104D974 calls before it echoes). What was sent counts, echoed or not:
 * apple_rtkit_send_ap_awake() is due from then on.
 */
int apple_rtkit_sleep_atomic(struct apple_rtkit *rtk)
{
	unsigned int i;
	int ret;

	ret = apple_rtkit_send_ap_asleep_atomic(rtk);
	if (ret < 0)
		return ret;
	for (i = 0, ret = 0; i < 10000 && !ret; i++) {
		ret = apple_rtkit_ap_asleep_acked(rtk, true);
		if (!ret)
			udelay(10);
	}
	apple_rtkit_ap_ack_inline(rtk, false);
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_IDLE;
	if (ret <= 0)
		return ret ? ret : -ETIME;
	return apple_rtkit_iop_sleep_atomic(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_sleep_atomic);

/*
 * The AP's 0x20 after apple_rtkit_sleep_atomic(), once the IOP is on and its
 * endpoints are started, as apple_rtkit_resume() has it, the state on from here
 * and not from the echo; apple_rtkit_ap_asleep_acked(rtk, false) looks for that.
 * Only where the 0x201 was sent: a state sent twice panics the firmware
 * ("Invalid AP power", t6031pmp_273 0x104afa8). 1 sent, 0 not due, or an error.
 */
int apple_rtkit_send_ap_awake(struct apple_rtkit *rtk)
{
	int ret;

	if (rtk->ap_power_state != APPLE_RTKIT_PWR_STATE_IDLE)
		return 0;
	rtk->ap_power_state = APPLE_RTKIT_PWR_STATE_ON;
	ret = apple_rtkit_send_ap_power_state(rtk, APPLE_RTKIT_PWR_STATE_ON);
	return ret < 0 ? ret : 1;
}
EXPORT_SYMBOL_GPL(apple_rtkit_send_ap_awake);

/*
 * The way back from apple_rtkit_iop_sleep() with the CPU left running, as
 * macOS's RTBuddyManagementEndpoint::wakeQuiesced (0xfffffe000b3fa40c) does:
 * SetIOPPower(0x220), and the firmware acks ON (0x20, its state byte). Not
 * apple_rtkit_wake(): that waits for a boot handshake an idled IOP never
 * sends. A firmware parked in a WFI only a CPU restart leaves (the DCP,
 * docs/hardware/DCP.md) does not answer: -ETIME.
 */
int apple_rtkit_iop_wake(struct apple_rtkit *rtk)
{
	int ret;

	/* never slept: a suspend to RAM given up before its last step */
	if (!rtk->crashed && (rtk->iop_power_state & 0xff) == APPLE_RTKIT_PWR_STATE_ON)
		return 0;

	ret = apple_rtkit_set_iop_power_state(rtk, APPLE_RTKIT_PWR_STATE_INIT);
	if (ret)
		return ret;
	return (rtk->iop_power_state & 0xff) == APPLE_RTKIT_PWR_STATE_ON ? 0 : -EINVAL;
}
EXPORT_SYMBOL_GPL(apple_rtkit_iop_wake);

/*
 * The mailbox's receive enable around a coprocessor's sleep, as RTBuddy runs
 * stopCPU after the 0x201 ack (off) and startCPUWithOptions before 0x220
 * (on). Returns the I2A control word read before the write.
 */
u32 apple_rtkit_mbox_recv(struct apple_rtkit *rtk, bool on)
{
	return on ? apple_mbox_recv_enable(rtk->mbox) : apple_mbox_recv_disable(rtk->mbox);
}
EXPORT_SYMBOL_GPL(apple_rtkit_mbox_recv);

void apple_rtkit_free(struct apple_rtkit *rtk)
{
	apple_mbox_stop(rtk->mbox);
	destroy_workqueue(rtk->wq);

	apple_rtkit_free_buffer(rtk, &rtk->ioreport_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->crashlog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->oslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->syslog_buffer);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer0);
	apple_rtkit_free_buffer(rtk, &rtk->kdebug_buffer1);

	kfree(rtk->syslog_msg_buffer);
	kfree(rtk);
}
EXPORT_SYMBOL_GPL(apple_rtkit_free);

static void apple_rtkit_free_wrapper(void *data)
{
	apple_rtkit_free(data);
}

struct apple_rtkit *devm_apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops)
{
	struct apple_rtkit *rtk;
	int ret;

	rtk = apple_rtkit_init(dev, cookie, mbox_name, mbox_idx, ops);
	if (IS_ERR(rtk))
		return rtk;

	ret = devm_add_action_or_reset(dev, apple_rtkit_free_wrapper, rtk);
	if (ret)
		return ERR_PTR(ret);

	return rtk;
}
EXPORT_SYMBOL_GPL(devm_apple_rtkit_init);

void devm_apple_rtkit_free(struct device *dev, struct apple_rtkit *rtk)
{
	devm_release_action(dev, apple_rtkit_free_wrapper, rtk);
}
EXPORT_SYMBOL_GPL(devm_apple_rtkit_free);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Apple RTKit driver");
