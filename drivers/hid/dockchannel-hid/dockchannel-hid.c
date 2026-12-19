/*
 * SPDX-License-Identifier: GPL-2.0 OR MIT
 *
 * Apple DockChannel HID transport driver
 *
 * Copyright The Asahi Linux Contributors
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hid.h>
#include <linux/input.h>
#include <linux/mailbox/apple-dockchannel.h>
#include <linux/mailbox_client.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include "../hid-ids.h"

#define COMMAND_TIMEOUT_MS 1000
#define START_TIMEOUT_MS 2000
/* How long a frame may wait for the TX FIFO to drain */
#define TX_TIMEOUT_MS 1000

#define MAX_INTERFACES 16

/* Data + checksum */
#define MAX_PKT_SIZE (0xffff + 4)

#define DCHID_CHANNEL_CMD 0x11
#define DCHID_CHANNEL_REPORT 0x12

struct dchid_hdr {
	u8 hdr_len;
	u8 channel;
	u16 length;
	u8 seq;
	u8 iface;
	u16 pad;
} __packed;

#define IFACE_COMM 0

#define FLAGS_GROUP GENMASK(7, 6)
#define FLAGS_REQ GENMASK(5, 0)

#define REQ_SET_REPORT 0
#define REQ_GET_REPORT 1

struct dchid_subhdr {
	u8 flags;
	u8 unk;
	u16 length;
	u32 retcode;
} __packed;

#define EVENT_GPIO_CMD	0xa0
#define EVENT_INIT	0xf0
#define EVENT_READY	0xf1
#define EVENT_WAKE	0xf2

struct dchid_init_hdr {
	u8 type;
	u8 unk1;
	u8 unk2;
	u8 iface;
	char name[16];
	u8 more_packets;
	u8 unkpad;
} __packed;

#define INIT_HID_DESCRIPTOR	0
#define INIT_GPIO_REQUEST	1
#define INIT_TERMINATOR		2
#define INIT_PRODUCT_NAME	7

#define CMD_RESET_INTERFACE 0x40
#define CMD_SEND_FIRMWARE 0x95
#define CMD_ENABLE_INTERFACE 0xb4
#define CMD_ACK_GPIO_CMD 0xa1
#define CMD_SYSTEM_POWER 0xc1

/*
 * CMD_RESET_INTERFACE sets an interface's power state (macOS's AHTPowerState:
 * 0 Off, 2 On, 3 Reset, ...) in one of two forms. 3300.x firmware (macOS 14)
 * takes only the atomic one, {0x40, 1, iface, state}; 6300.x and later
 * (macOS 27) only the pair {0x40, 2, iface, state, has, le32 status}, sent
 * before (has = 0) and after (has = 1) the host's own part of the change.
 * Each rejects the other form with kIOReturnBadArgument.
 */
#define IFACE_POWER_WILL_HAS	2

#define IFACE_POWER_OFF		0
#define IFACE_POWER_ON		2

/* How long macOS holds the AFE in reset before an Off is complete */
#define AFE_RESET_HOLD_MS	50

/*
 * The system's power state as macOS reports it to the MTP around a sleep
 * (AppleHIDTransportProtocolSCMFIFO::powerWillChange and powerHasChanged), and
 * the multi-touch interface's host state (AppleMultitouchHIDService's system
 * capability change handler).
 */
#define SYSTEM_POWER_ASLEEP	1
#define SYSTEM_POWER_AWAKE	2

#define MT_REPORT_HOST_STATE	0x71
#define MT_HOST_TOUCH_ON	1
#define MT_HOST_SLEEPING	2

struct dchid_init_block_hdr {
	u16 type;
	u16 length;
} __packed;

#define MAX_GPIO_NAME 32

struct dchid_gpio_request {
	u16 unk;
	u16 id;
	char name[MAX_GPIO_NAME];
} __packed;

struct dchid_gpio_cmd {
	u8 type;
	u8 iface;
	u8 gpio;
	u8 unk;
	u8 cmd;
} __packed;

struct dchid_gpio_ack {
	u8 type;
	u32 retcode;
	u8 cmd[];
} __packed;

#define STM_REPORT_ID		0x10
#define STM_REPORT_SERIAL	0x11
#define STM_REPORT_KEYBTYPE	0x14

struct dchid_stm_id {
	u8 unk;
	u16 vendor_id;
	u16 product_id;
	u16 version_number;
	u8 unk2;
	u8 unk3;
	u8 keyboard_type;
	u8 serial_length;
	/* Serial follows, but we grab it with a different report. */
} __packed;

#define FW_MAGIC 0x46444948
#define FW_VER 1

struct fw_header {
	u32 magic;
	u32 version;
	u32 hdr_length;
	u32 data_length;
	u32 iface_offset;
} __packed;

struct dchid_work {
	struct work_struct work;
	struct dchid_iface *iface;

	struct dchid_hdr hdr;
	/* the packet's arrival, the time its reports carry */
	ktime_t time;
	u8 data[];
};

struct dchid_iface {
	struct dockchannel_hid *dchid;
	struct hid_device *hid;
	struct workqueue_struct *wq;

	bool creating;
	struct work_struct create_work;

	int index;
	const char *name;
	const struct device_node *of_node;

	uint8_t tx_seq;
	bool deferred;
	bool starting;
	bool open;
	struct completion ready;

	void *hid_desc;
	size_t hid_desc_len;

	struct gpio_desc *gpio;
	char gpio_name[MAX_GPIO_NAME];
	int gpio_id;

	struct mutex out_mutex;
	/* the command's state against its ACK, which comes on the mailbox's thread */
	spinlock_t resp_lock;
	u32 out_flags;
	int out_report;
	u32 retcode;
	void *resp_buf;
	size_t resp_size;
	struct completion out_complete;

	u32 keyboard_layout_id;
};

struct dockchannel_hid {
	struct device *dev;
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct device_link *helper_link;

	/*
	 * One frame at a time into the shared TX FIFO, whichever interface sends
	 * it. The frame's buffer and message are the device's, so a send that
	 * timed out and is still queued in the mailbox never reads freed memory.
	 */
	struct mutex tx_mutex;
	u8 *tx_buf;
	struct apple_dockchannel_msg tx_msg;

	bool id_ready;
	struct dchid_stm_id device_id;
	char serial[64];

	struct dchid_iface *comm;
	struct dchid_iface *ifaces[MAX_INTERFACES];

	/*
	 * RX: the FIFO's bytes as the mailbox delivers them, gathered into whole
	 * packets (header, then length + 4 bytes); rx_time is the arrival of the
	 * first packet's first bytes.
	 */
	u8 rx_buf[sizeof(struct dchid_hdr) + MAX_PKT_SIZE];
	size_t rx_len;
	ktime_t rx_time;

	/* Workqueue to asynchronously create HID devices */
	struct workqueue_struct *new_iface_wq;

	bool asleep;
	bool wake_armed;

	/* macOS's handshake: the system's awake state sent once after the first packet */
	bool handshake;
	struct delayed_work handshake_work;
};

static ssize_t apple_layout_id_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct hid_device *hdev = to_hid_device(dev);
	struct dchid_iface *iface = hdev->driver_data;

	return scnprintf(buf, PAGE_SIZE, "%d\n", iface->keyboard_layout_id);
}

static DEVICE_ATTR_RO(apple_layout_id);

static struct dchid_iface *
dchid_get_interface(struct dockchannel_hid *dchid, int index, const char *name)
{
	struct dchid_iface *iface;

	if (index >= MAX_INTERFACES) {
		dev_err(dchid->dev, "Interface index %d out of range\n", index);
		return NULL;
	}

	if (dchid->ifaces[index])
		return dchid->ifaces[index];

	iface = devm_kzalloc(dchid->dev, sizeof(struct dchid_iface), GFP_KERNEL);
	if (!iface)
		return NULL;

	iface->index = index;
	iface->name = devm_kstrdup(dchid->dev, name, GFP_KERNEL);
	iface->dchid = dchid;
	iface->out_report= -1;
	init_completion(&iface->out_complete);
	init_completion(&iface->ready);
	mutex_init(&iface->out_mutex);
	spin_lock_init(&iface->resp_lock);
	iface->wq = alloc_ordered_workqueue("dchid-%s", WQ_MEM_RECLAIM, iface->name);
	if (!iface->wq)
		return NULL;

	/* Comm is not a HID subdevice */
	if (!strcmp(name, "comm")) {
		dchid->ifaces[index] = iface;
		return iface;
	}

	iface->of_node = of_get_child_by_name(dchid->dev->of_node, name);
	if (!iface->of_node) {
		dev_warn(dchid->dev, "No OF node for subdevice %s, ignoring.", name);
		return NULL;
	}

	dchid->ifaces[index] = iface;
	return iface;
}

static u32 dchid_checksum(void *p, size_t length)
{
	u32 sum = 0;

	while (length >= 4) {
		sum += get_unaligned_le32(p);
		p += 4;
		length -= 4;
	}

	WARN_ON_ONCE(length);
	return sum;
}

/* A frame into the FIFO, at most a FIFO's worth per mailbox message */
static int dchid_fifo_send(struct dockchannel_hid *dchid, u8 *buf, size_t len)
{
	while (len) {
		size_t block = min_t(size_t, len, APPLE_DOCKCHANNEL_FIFO_SIZE);
		int ret;

		dchid->tx_msg.data = buf;
		dchid->tx_msg.len = block;
		ret = mbox_send_message(dchid->chan, &dchid->tx_msg);
		if (ret < 0)
			return ret;

		buf += block;
		len -= block;
	}

	return 0;
}

static int dchid_send(struct dchid_iface *iface, u32 flags, void *msg, size_t size)
{
	struct dockchannel_hid *dchid = iface->dchid;
	size_t psize = round_up(size, 4);
	struct dchid_hdr *hdr;
	struct dchid_subhdr *sub;
	u32 checksum;
	u8 *p;

	if (psize + sizeof(*sub) > U16_MAX)
		return -EINVAL;

	guard(mutex)(&dchid->tx_mutex);

	hdr = (struct dchid_hdr *)dchid->tx_buf;
	sub = (struct dchid_subhdr *)(hdr + 1);
	p = (u8 *)(sub + 1);

	memset(hdr, 0, sizeof(*hdr) + sizeof(*sub));
	hdr->hdr_len = sizeof(*hdr);
	hdr->channel = DCHID_CHANNEL_CMD;
	hdr->length = psize + sizeof(*sub);
	hdr->seq = iface->tx_seq;
	hdr->iface = iface->index;
	sub->flags = flags;
	sub->length = size;

	memcpy(p, msg, size);
	memset(p + size, 0, psize - size);

	checksum = 0xffffffff - dchid_checksum(hdr, sizeof(*hdr) + sizeof(*sub) + psize);
	put_unaligned_le32(checksum, p + psize);

	return dchid_fifo_send(dchid, dchid->tx_buf,
			       sizeof(*hdr) + sizeof(*sub) + psize + sizeof(checksum));
}

static int dchid_cmd(struct dchid_iface *iface, u32 type, u32 req,
		     void *data, size_t size, void *resp_buf, size_t resp_size)
{
	int ret;
	int report_id = *(u8*)data;
	unsigned long fl;

	mutex_lock(&iface->out_mutex);

	spin_lock_irqsave(&iface->resp_lock, fl);
	WARN_ON(iface->out_report != -1);
	iface->out_report = report_id;
	iface->out_flags = FIELD_PREP(FLAGS_GROUP, type) | FIELD_PREP(FLAGS_REQ, req);
	iface->resp_buf = resp_buf;
	iface->resp_size = resp_size;
	spin_unlock_irqrestore(&iface->resp_lock, fl);
	reinit_completion(&iface->out_complete);

	ret = dchid_send(iface, iface->out_flags, data, size);
	if (ret < 0)
		goto done;

	if (!wait_for_completion_timeout(&iface->out_complete, msecs_to_jiffies(COMMAND_TIMEOUT_MS))) {
		dev_err(iface->dchid->dev, "output report 0x%x to iface  %d (%s) timed out\n",
			report_id, iface->index, iface->name);
		ret = -ETIMEDOUT;
		goto done;
	}

	ret = iface->resp_size;
	if (iface->retcode) {
		dev_err(iface->dchid->dev,
			"output report 0x%x to iface %d (%s) failed with err 0x%x\n",
			report_id, iface->index, iface->name, iface->retcode);
		ret = -EIO;
	}

done:
	/* an ACK late for its timeout finds nothing to write into once this returns */
	spin_lock_irqsave(&iface->resp_lock, fl);
	iface->tx_seq++;
	iface->out_report = -1;
	iface->out_flags = 0;
	iface->resp_buf = NULL;
	iface->resp_size = 0;
	spin_unlock_irqrestore(&iface->resp_lock, fl);
	mutex_unlock(&iface->out_mutex);
	return ret;
}

static int dchid_comm_cmd(struct dockchannel_hid *dchid, void *cmd, size_t size)
{
	return dchid_cmd(dchid->comm, HID_FEATURE_REPORT, REQ_SET_REPORT, cmd, size, NULL, 0);
}

static int dchid_enable_interface(struct dchid_iface *iface)
{
	u8 msg[] = { CMD_ENABLE_INTERFACE, iface->index };

	return dchid_comm_cmd(iface->dchid, msg, sizeof(msg));
}

static int dchid_reset_interface(struct dchid_iface *iface, int state)
{
	u8 msg[] = { CMD_RESET_INTERFACE, 1, iface->index, state };

	return dchid_comm_cmd(iface->dchid, msg, sizeof(msg));
}

static int dchid_power_report(struct dchid_iface *iface, u8 state, bool has)
{
	struct {
		u8 cmd;
		u8 form;
		u8 iface;
		u8 state;
		u8 has;
		__le32 status;
	} __packed msg = {
		.cmd = CMD_RESET_INTERFACE,
		.form = IFACE_POWER_WILL_HAS,
		.iface = iface->index,
		.state = state,
		.has = has,
		/* The host's part succeeded; the MTP rejects any other status for Off and On */
		.status = 0,
	};

	return dchid_comm_cmd(iface->dchid, &msg, sizeof(msg));
}

static int dchid_send_firmware(struct dchid_iface *iface, void *firmware, size_t size)
{
	struct {
		u8 cmd;
		u8 unk1;
		u8 unk2;
		u8 iface;
		u64 addr;
		u32 size;
	} __packed msg = {
		.cmd = CMD_SEND_FIRMWARE,
		.unk1 = 2,
		.unk2 = 0,
		.iface = iface->index,
		.size = size,
	};
	dma_addr_t addr;
	void *buf = dmam_alloc_coherent(iface->dchid->dev, size, &addr, GFP_KERNEL);

	if (IS_ERR_OR_NULL(buf))
		return buf ? PTR_ERR(buf) : -ENOMEM;

	msg.addr = addr;
	memcpy(buf, firmware, size);
	wmb();

	return dchid_comm_cmd(iface->dchid, &msg, sizeof(msg));
}

static int dchid_get_firmware(struct dchid_iface *iface, void **firmware, size_t *size)
{
	int ret;
	const char *fw_name;
	const struct firmware *fw;
	struct fw_header *hdr;
	u8 *fw_data;

	ret = of_property_read_string(iface->of_node, "firmware-name", &fw_name);
	if (ret) {
		/* Firmware is only for some devices */
		*firmware = NULL;
		*size = 0;
		return 0;
	}

	ret = request_firmware(&fw, fw_name, iface->dchid->dev);
	if (ret)
		return ret;

	hdr = (struct fw_header *)fw->data;

	if (fw->size < sizeof(*hdr) || hdr->magic != FW_MAGIC || hdr->version != FW_VER ||
		hdr->hdr_length < sizeof(*hdr) || hdr->hdr_length > fw->size ||
		(hdr->hdr_length + (size_t)hdr->data_length) > fw->size ||
		hdr->iface_offset >= hdr->data_length) {
		dev_warn(iface->dchid->dev, "%s: invalid firmware header\n",
			 fw_name);
		ret = -EINVAL;
		goto done;
	}

	fw_data = devm_kmemdup(iface->dchid->dev, fw->data + hdr->hdr_length,
			       hdr->data_length, GFP_KERNEL);
	if (!fw_data) {
		ret = -ENOMEM;
		goto done;
	}

	if (hdr->iface_offset)
		fw_data[hdr->iface_offset] = iface->index;

	*firmware = fw_data;
	*size = hdr->data_length;

done:
	release_firmware(fw);
	return ret;
}

static int dchid_request_gpio(struct dchid_iface *iface)
{
	char prop_name[MAX_GPIO_NAME + 16];

	if (iface->gpio)
		return 0;

	dev_info(iface->dchid->dev, "Requesting GPIO %s#%d: %s\n",
		 iface->name, iface->gpio_id, iface->gpio_name);

	snprintf(prop_name, sizeof(prop_name), "apple,%s", iface->gpio_name);

	iface->gpio = devm_gpiod_get_index(iface->dchid->dev, prop_name, 0, GPIOD_OUT_LOW);

	if (IS_ERR_OR_NULL(iface->gpio)) {
		dev_err(iface->dchid->dev, "Failed to request GPIO %s-gpios\n", prop_name);
		iface->gpio = NULL;
		return -1;
	}

	return 0;
}

/*
 * The AFE's reset line when the firmware leaves it to the host: macOS runs the
 * interface's power sequence ("function-afe-reset") between the two power
 * reports, asserting the line for 50 ms on the way Off and releasing it On.
 */
static int dchid_set_afe_reset(struct dchid_iface *iface, int value)
{
	int ret;

	if (iface->gpio) {
		gpiod_set_value_cansleep(iface->gpio, value);
		return 0;
	}

	iface->gpio = devm_gpiod_get(iface->dchid->dev, "apple,afe-reset",
				     value ? GPIOD_OUT_HIGH : GPIOD_OUT_LOW);
	if (IS_ERR(iface->gpio)) {
		ret = PTR_ERR(iface->gpio);
		iface->gpio = NULL;
		dev_err(iface->dchid->dev, "Failed to request GPIO apple,afe-reset-gpios: %d\n",
			ret);
		return ret;
	}

	return 0;
}

/* macOS 27's power change: will-change, the host's part, has-changed; 0 or an error */
static int dchid_set_power_will_has(struct dchid_iface *iface, u8 state)
{
	int ret;

	ret = dchid_power_report(iface, state, false);
	if (ret < 0)
		return ret;

	ret = dchid_set_afe_reset(iface, state == IFACE_POWER_OFF);
	if (ret < 0)
		return ret;
	if (state == IFACE_POWER_OFF)
		msleep(AFE_RESET_HOLD_MS);

	ret = dchid_power_report(iface, state, true);
	return ret < 0 ? ret : 0;
}

static int dchid_start_interface(struct dchid_iface *iface)
{
	void *fw;
	size_t size;
	int ret;

	if (iface->starting) {
		dev_warn(iface->dchid->dev, "Interface %s is already starting", iface->name);
		return -EINPROGRESS;
	}

	dev_info(iface->dchid->dev, "Starting interface %s\n", iface->name);

	iface->starting = true;

	/* Look to see if we need firmware */
	ret = dchid_get_firmware(iface, &fw, &size);
	if (ret < 0)
		goto err;

	/* If we need a GPIO, make sure we have it. */
	if (iface->gpio_id) {
		ret = dchid_request_gpio(iface);
		if (ret < 0)
			goto err;
	}

	/* Only multi-touch has firmware */
	if (fw && size) {

		/* Send firmware to the device */
		dev_info(iface->dchid->dev, "Sending firmware for %s\n", iface->name);
		ret = dchid_send_firmware(iface, fw, size);
		if (ret < 0) {
			dev_err(iface->dchid->dev, "Failed to send %s firmwareS", iface->name);
			goto err;
		}

		/*
		 * After loading firmware, multi-touch needs a power cycle. A
		 * firmware that asks for the reset line in its descriptor (3300.x)
		 * pulses it through EVENT_GPIO_CMD and takes the atomic report. One
		 * that does not (6300.x and later) wants the pair of reports around
		 * the host's own Off and On, and boots the AFE on the last.
		 */
		dev_info(iface->dchid->dev, "Resetting %s\n", iface->name);
		if (iface->gpio_id) {
			dchid_reset_interface(iface, 0);
			dchid_reset_interface(iface, 2);
		} else {
			ret = dchid_set_power_will_has(iface, IFACE_POWER_OFF);
			if (!ret)
				ret = dchid_set_power_will_has(iface, IFACE_POWER_ON);
			if (ret < 0) {
				dev_err(iface->dchid->dev, "Failed to power on %s: %d\n",
					iface->name, ret);
				goto err;
			}
		}
	}

	return 0;

err:
	iface->starting = false;
	return ret;
}

static int dchid_start(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	if (iface->keyboard_layout_id) {
		int ret = device_create_file(&hdev->dev, &dev_attr_apple_layout_id);
		if (ret) {
			dev_warn(iface->dchid->dev, "Failed to create apple_layout_id: %d", ret);
			iface->keyboard_layout_id = 0;
		}
	}

	return 0;
};

static void dchid_stop(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	if (iface->keyboard_layout_id)
		device_remove_file(&hdev->dev, &dev_attr_apple_layout_id);
}

static int dchid_open(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;
	int ret;

	if (!completion_done(&iface->ready)) {
		/* a start an earlier open gave up on may still finish: wait for it again */
		if (!iface->starting) {
			ret = dchid_start_interface(iface);
			if (ret < 0)
				return ret;
		}

		if (!wait_for_completion_timeout(&iface->ready, msecs_to_jiffies(START_TIMEOUT_MS))) {
			dev_err(iface->dchid->dev, "iface %s start timed out\n", iface->name);
			return -ETIMEDOUT;
		}
	}

	iface->open = true;
	return 0;
}

static void dchid_close(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	iface->open = false;
}

static int dchid_parse(struct hid_device *hdev)
{
	struct dchid_iface *iface = hdev->driver_data;

	return hid_parse_report(hdev, iface->hid_desc, iface->hid_desc_len);
}

/* Note: buf excludes report number! For ease of fetching strings/etc. */
static int dchid_get_report_cmd(struct dchid_iface *iface, u8 reportnum, void *buf, size_t len)
{
	int ret = dchid_cmd(iface, HID_FEATURE_REPORT, REQ_GET_REPORT, &reportnum, 1, buf, len);

	return ret <= 0 ? ret : ret - 1;
}

static int dchid_raw_request(struct hid_device *hdev,
				unsigned char reportnum, __u8 *buf, size_t len,
				unsigned char rtype, int reqtype)
{
	struct dchid_iface *iface = hdev->driver_data;

	switch (reqtype) {
	case HID_REQ_GET_REPORT:
		buf[0] = reportnum;
		return dchid_cmd(iface, rtype, REQ_GET_REPORT, &reportnum, 1, buf + 1, len - 1);
	case HID_REQ_SET_REPORT:
		return dchid_cmd(iface, rtype, REQ_SET_REPORT, buf, len, NULL, 0);
	default:
		return -EIO;
	}

	return 0;
}

static struct hid_ll_driver dchid_ll = {
	.start = &dchid_start,
	.stop = &dchid_stop,
	.open = &dchid_open,
	.close = &dchid_close,
	.parse = &dchid_parse,
	.raw_request = &dchid_raw_request,
};

static void dchid_create_interface_work(struct work_struct *ws)
{
	struct dchid_iface *iface = container_of(ws, struct dchid_iface, create_work);
	struct dockchannel_hid *dchid = iface->dchid;
	struct hid_device *hid;
	int ret;

	if (iface->hid) {
		dev_warn(dchid->dev, "Interface %s already created!\n",
			 iface->name);
		return;
	}

	dev_info(dchid->dev, "New interface %s\n", iface->name);

	/* Start the interface. This is not the entire init process, as firmware is loaded later on device open. */
	ret = dchid_enable_interface(iface);
	if (ret < 0) {
		dev_warn(dchid->dev, "Failed to enable %s: %d\n", iface->name, ret);
		return;
	}

	iface->deferred = false;

	hid = hid_allocate_device();
	if (IS_ERR(hid))
		return;

	snprintf(hid->name, sizeof(hid->name), "Apple MTP %s", iface->name);
	snprintf(hid->phys, sizeof(hid->phys), "%s.%d (%s)",
		 dev_name(dchid->dev), iface->index, iface->name);
	strscpy(hid->uniq, dchid->serial, sizeof(hid->uniq));

	hid->ll_driver = &dchid_ll;
	hid->bus = BUS_HOST;
	hid->vendor = dchid->device_id.vendor_id;
	hid->product = dchid->device_id.product_id;
	hid->version = dchid->device_id.version_number;
	hid->type = HID_TYPE_OTHER;
	if (!strcmp(iface->name, "multi-touch")) {
		hid->type = HID_TYPE_SPI_MOUSE;
	} else if (!strcmp(iface->name, "keyboard")) {
		u32 country_code = 0;

		hid->type = HID_TYPE_SPI_KEYBOARD;
		/* hid-apple binds DockChannel keyboards by this group */
		hid->group = HID_GROUP_APPLE_DOCKCHANNEL;

		/*
		 * We have to get the country code from the device tree, since the
		 * device provides no reliable way to get this info.
		 */
		if (!of_property_read_u32(iface->of_node, "hid-country-code", &country_code))
			hid->country = country_code;

		of_property_read_u32(iface->of_node, "apple,keyboard-layout-id",
			&iface->keyboard_layout_id);
	}

	hid->dev.parent = iface->dchid->dev;
	hid->driver_data = iface;

	iface->hid = hid;

	ret = hid_add_device(hid);
	if (ret < 0) {
		iface->hid = NULL;
		hid_destroy_device(hid);
		dev_warn(iface->dchid->dev, "Failed to register hid device %s", iface->name);
	}
}

static int dchid_create_interface(struct dchid_iface *iface)
{
	if (iface->creating)
		return -EBUSY;

	iface->creating = true;
	INIT_WORK(&iface->create_work, dchid_create_interface_work);
	return queue_work(iface->dchid->new_iface_wq, &iface->create_work);
}

static void dchid_handle_descriptor(struct dchid_iface *iface, void *hid_desc, size_t desc_len)
{
	if (iface->hid) {
		dev_warn(iface->dchid->dev, "Tried to initialize already started interface %s!\n",
			 iface->name);
		return;
	}

	iface->hid_desc = devm_kmemdup(iface->dchid->dev, hid_desc, desc_len, GFP_KERNEL);
	if (!iface->hid_desc)
		return;

	iface->hid_desc_len = desc_len;
}

static void dchid_handle_ready(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_iface *iface;
	u8 *pkt = data;
	u8 index;
	int i, ret;

	if (length < 2) {
		dev_err(dchid->dev, "Bad length for ready message: %zu\n", length);
		return;
	}

	index = pkt[1];

	if (index >= MAX_INTERFACES) {
		dev_err(dchid->dev, "Got ready notification for bad iface %d\n", index);
		return;
	}

	iface = dchid->ifaces[index];
	if (!iface) {
		dev_err(dchid->dev, "Got ready notification for unknown iface %d\n", index);
		return;
	}

	dev_info(dchid->dev, "Interface %s is now ready\n", iface->name);
	complete_all(&iface->ready);

	/* When STM is ready, grab global device info */
	if (!strcmp(iface->name, "stm")) {
		ret = dchid_get_report_cmd(iface, STM_REPORT_ID, &dchid->device_id,
					   sizeof(dchid->device_id));
		if (ret < sizeof(dchid->device_id)) {
			dev_warn(iface->dchid->dev, "Failed to get device ID from STM!\n");
			/* Fake it and keep going. Things might still work... */
			memset(&dchid->device_id, 0, sizeof(dchid->device_id));
			dchid->device_id.vendor_id = HOST_VENDOR_ID_APPLE;
		}
		ret = dchid_get_report_cmd(iface, STM_REPORT_SERIAL, dchid->serial,
					   sizeof(dchid->serial) - 1);
		if (ret < 0) {
			dev_warn(iface->dchid->dev, "Failed to get serial from STM!\n");
			dchid->serial[0] = 0;
		}

		dchid->id_ready = true;
		for (i = 0; i < MAX_INTERFACES; i++) {
			if (!dchid->ifaces[i] || !dchid->ifaces[i]->deferred)
				continue;
			dchid_create_interface(dchid->ifaces[i]);
		}
	}
}

static void dchid_handle_init(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_init_hdr *hdr = data;
	struct dchid_iface *iface;
	struct dchid_init_block_hdr *blk;

	if (length < sizeof(*hdr))
		return;

	iface = dchid_get_interface(dchid, hdr->iface, hdr->name);
	if (!iface)
		return;

	data += sizeof(*hdr);
	length -= sizeof(*hdr);

	while (length >= sizeof(*blk)) {
		blk = data;
		data += sizeof(*blk);
		length -= sizeof(*blk);

		if (blk->length > length)
			break;

		switch (blk->type) {
		case INIT_HID_DESCRIPTOR:
			dchid_handle_descriptor(iface, data, blk->length);
			break;

		case INIT_GPIO_REQUEST: {
			struct dchid_gpio_request *req = data;

			if (sizeof(*req) > length)
				break;

			if (iface->gpio_id) {
				dev_err(dchid->dev,
					"Cannot request more than one GPIO per interface!\n");
				break;
			}

			strscpy(iface->gpio_name, req->name, MAX_GPIO_NAME);
			iface->gpio_id = req->id;
			break;
		}

		case INIT_TERMINATOR:
			break;

		case INIT_PRODUCT_NAME: {
			char *product = data;

			if (!blk->length || product[blk->length - 1] != 0) {
				dev_warn(dchid->dev, "Unterminated product name for %s\n",
					 iface->name);
			} else {
				dev_info(dchid->dev, "Product name for %s: %s\n",
					 iface->name, product);
			}
			break;
		}

		default:
			dev_warn(dchid->dev, "Unknown init packet %d for %s\n",
				 blk->type, iface->name);
			break;
		}

		data += blk->length;
		length -= blk->length;

		if (blk->type == INIT_TERMINATOR)
			break;
	}

	if (hdr->more_packets)
		return;

	/* We need to enable STM first, since it'll give us the device IDs */
	if (iface->dchid->id_ready || !strcmp(iface->name, "stm")) {
		dchid_create_interface(iface);
	} else {
		iface->deferred = true;
	}
}

static void dchid_handle_gpio(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_gpio_cmd *cmd = data;
	struct dchid_iface *iface;
	u32 retcode = 0xe000f00d; /* Give it a random Apple-style error code */
	struct dchid_gpio_ack *ack;

	if (length < sizeof(*cmd))
		return;

	if (cmd->iface >= MAX_INTERFACES || !(iface = dchid->ifaces[cmd->iface])) {
		dev_err(dchid->dev, "Got GPIO command for bad inteface %d\n", cmd->iface);
		goto err;
	}

	if (dchid_request_gpio(iface) < 0)
		goto err;

	if (!iface->gpio || cmd->gpio != iface->gpio_id) {
		dev_err(dchid->dev, "Got GPIO command for bad GPIO %s#%d\n",
			iface->name, cmd->gpio);
		goto err;
	}

	dev_info(dchid->dev, "GPIO command: %s#%d: %d\n", iface->name, cmd->gpio, cmd->cmd);

	switch (cmd->cmd) {
	case 3:
		/* Pulse.  */
		gpiod_set_value_cansleep(iface->gpio, 1);
		msleep(10); /* Random guess... */
		gpiod_set_value_cansleep(iface->gpio, 0);
		retcode = 0;
		break;
	default:
		dev_err(dchid->dev, "Unknown GPIO command %d\n", cmd->cmd	);
		break;
	}

err:
	/* Ack it */
	ack = kzalloc(sizeof(*ack) + length, GFP_KERNEL);
	if (!ack)
		return;

	ack->type = CMD_ACK_GPIO_CMD;
	ack->retcode = retcode;
	memcpy(ack->cmd, data, length);

	if (dchid_comm_cmd(dchid, ack, sizeof(*ack) + length) < 0)
		dev_err(dchid->dev, "Failed to ACK GPIO command\n");

	kfree(ack);
}

static void dchid_handle_wake(struct dockchannel_hid *dchid, void *data, size_t length)
{
	struct dchid_iface *iface = NULL;
	u8 *pkt = data;

	if (length >= 2 && pkt[1] < MAX_INTERFACES)
		iface = dchid->ifaces[pkt[1]];

	dev_dbg(dchid->dev, "Wake from %s\n", iface ? iface->name : "an unknown interface");
	pm_wakeup_dev_event(dchid->dev, 0, dchid->asleep);
}

static void dchid_handle_event(struct dockchannel_hid *dchid, void *data, size_t length)
{
	u8 *p = data;

	/* As macOS: the system's awake state 100 ms after the MTP's first message */
	if (!dchid->handshake) {
		dchid->handshake = true;
		schedule_delayed_work(&dchid->handshake_work, msecs_to_jiffies(100));
	}

	/* An event with no payload has no type to read (KASAN, #838: at the MTP's start) */
	if (!length)
		return;

	switch (*p) {
	case EVENT_INIT:
		dchid_handle_init(dchid, data, length);
		break;
	case EVENT_READY:
		dchid_handle_ready(dchid, data, length);
		break;
	case EVENT_GPIO_CMD:
		dchid_handle_gpio(dchid, data, length);
		break;
	case EVENT_WAKE:
		dchid_handle_wake(dchid, data, length);
		break;
	}
}

static void dchid_handle_report(struct dchid_iface *iface, void *data, size_t length,
				ktime_t time)
{
	struct dockchannel_hid *dchid = iface->dchid;
	struct hid_input *hi;

	if (!iface->hid) {
		dev_warn(dchid->dev, "Report received but %s is not initialized!\n", iface->name);
		return;
	}

	if (!iface->open)
		return;

	/*
	 * Stamp the events with the packet's arrival rather than the time the
	 * work runs: the workqueue's delay varies, so the trackpad's 8 ms frames
	 * reached evdev 8.05 ms +- 134 us apart, with gaps to 12 ms; stamped at
	 * the arrival they are 8.03 ms +- 20 us apart (r194, 2026-11-08).
	 */
	list_for_each_entry(hi, &iface->hid->inputs, list)
		input_set_timestamp(hi->input, time);
	hid_input_report(iface->hid, HID_INPUT_REPORT, data, length, 1);
}

static void dchid_packet_work(struct work_struct *ws)
{
	struct dchid_work *work = container_of(ws, struct dchid_work, work);
	struct dchid_subhdr *shdr = (void *)work->data;
	struct dockchannel_hid *dchid = work->iface->dchid;
	int type = FIELD_GET(FLAGS_GROUP, shdr->flags);
	u8 *payload = work->data + sizeof(*shdr);

	if (shdr->length + sizeof(*shdr) > work->hdr.length) {
		dev_err(dchid->dev, "Bad sub header length (%hu > %zu)\n",
			shdr->length, work->hdr.length - sizeof(*shdr));
		goto out;
	}

	switch (type) {
	case HID_INPUT_REPORT:
		if (work->hdr.iface == IFACE_COMM)
			dchid_handle_event(dchid, payload, shdr->length);
		else
			dchid_handle_report(work->iface, payload, shdr->length, work->time);
		break;
	default:
		dev_err(dchid->dev, "Received unknown packet type %d\n", type);
		break;
	}

out:
	kfree(work);
}

static void dchid_handle_ack(struct dchid_iface *iface, struct dchid_hdr *hdr, void *data)
{
	struct dchid_subhdr *shdr = (void *)data;
	u8 *payload = data + sizeof(*shdr);
	unsigned long fl;
	size_t n;

	if (shdr->length + sizeof(*shdr) > hdr->length) {
		dev_err(iface->dchid->dev, "Bad sub header length (%hu > %zu)\n",
			shdr->length, hdr->length - sizeof(*shdr));
		return;
	}
	if (shdr->length < 1) {
		dev_err(iface->dchid->dev, "Received length 0 output report ack\n");
		return;
	}

	spin_lock_irqsave(&iface->resp_lock, fl);
	if (shdr->flags != iface->out_flags) {
		dev_err(iface->dchid->dev,
			"Received unexpected flags 0x%x on ACK channel (expected 0x%x)\n",
			shdr->flags, iface->out_flags);
		goto out;
	}
	if (iface->tx_seq != hdr->seq) {
		dev_err(iface->dchid->dev, "Received ACK with bad seq (expected %d, got %d)\n",
			iface->tx_seq, hdr->seq);
		goto out;
	}
	if (iface->out_report != payload[0]) {
		dev_err(iface->dchid->dev, "Received ACK with bad report (expected %d, got %d)\n",
			iface->out_report, payload[0]);
		goto out;
	}

	if (iface->resp_buf) {
		/* the report's ID and as much of its data as was asked for, its size what was stored */
		n = min((size_t)shdr->length - 1, iface->resp_size);
		memcpy(iface->resp_buf, payload + 1, n);
		iface->resp_size = n + 1;
	} else {
		iface->resp_size = shdr->length;
	}
	iface->out_report = -1;
	iface->retcode = shdr->retcode;
	complete(&iface->out_complete);
out:
	spin_unlock_irqrestore(&iface->resp_lock, fl);
}

/* A whole packet: hdr, then hdr->length bytes and the checksum at body */
static void dchid_handle_packet(struct dockchannel_hid *dchid, struct dchid_hdr *hdr,
				u8 *body, ktime_t time)
{
	struct dchid_work *work;
	struct dchid_iface *iface;
	u32 checksum;

	checksum = dchid_checksum(hdr, sizeof(*hdr));
	checksum += dchid_checksum(body, hdr->length + 4);

	if (checksum != 0xffffffff) {
		dev_err(dchid->dev, "Checksum mismatch (iface %d): 0x%08x != 0xffffffff\n",
			hdr->iface, checksum);
		return;
	}

	if (hdr->iface >= MAX_INTERFACES) {
		dev_err(dchid->dev, "Bad iface %d\n", hdr->iface);
		return;
	}

	/* every channel's body opens with its sub-header */
	if (hdr->length < sizeof(struct dchid_subhdr)) {
		dev_err(dchid->dev, "Packet too short (%hu) for iface %d\n", hdr->length, hdr->iface);
		return;
	}

	iface = dchid->ifaces[hdr->iface];

	if (!iface) {
		dev_err(dchid->dev, "Received packet for uninitialized iface %d\n", hdr->iface);
		return;
	}

	switch (hdr->channel) {
		case DCHID_CHANNEL_CMD:
			dchid_handle_ack(iface, hdr, body);
			return;
		case DCHID_CHANNEL_REPORT:
			break;
		default:
			dev_warn(dchid->dev, "Unknown channel 0x%x, treating as report...\n",
				 hdr->channel);
			break;
	}

	/* The mailbox's RX callback is atomic */
	work = kzalloc(sizeof(*work) + hdr->length, GFP_ATOMIC);
	if (!work)
		return;

	work->hdr = *hdr;
	work->iface = iface;
	work->time = time;
	memcpy(work->data, body, hdr->length);
	INIT_WORK(&work->work, dchid_packet_work);

	queue_work(iface->wq, &work->work);
}

/*
 * The mailbox delivers the FIFO's bytes in chunks of what it held, from the
 * controller's IRQ thread: gather them and hand each whole packet on.
 */
static void dchid_rx(struct mbox_client *cl, void *mssg)
{
	struct dockchannel_hid *dchid = container_of(cl, struct dockchannel_hid, cl);
	struct apple_dockchannel_msg *msg = mssg;
	ktime_t time = ktime_get();
	size_t off = 0;

	if (!msg || !msg->len)
		return;

	/* A key press or a touch woke the system */
	if (msg->wake)
		pm_wakeup_dev_event(dchid->dev, 0, true);

	if (msg->len > sizeof(dchid->rx_buf) - dchid->rx_len) {
		dev_err(dchid->dev, "RX overflow, %zu bytes dropped\n", dchid->rx_len + msg->len);
		dchid->rx_len = 0;
		return;
	}

	if (!dchid->rx_len)
		dchid->rx_time = time;

	memcpy(dchid->rx_buf + dchid->rx_len, msg->data, msg->len);
	dchid->rx_len += msg->len;

	while (dchid->rx_len - off >= sizeof(struct dchid_hdr)) {
		struct dchid_hdr *hdr = (struct dchid_hdr *)(dchid->rx_buf + off);
		size_t len;

		if (hdr->hdr_len != sizeof(*hdr)) {
			/* Out of step with the stream: drop what is buffered */
			dev_err(dchid->dev, "Bad header length %d\n", hdr->hdr_len);
			dchid->rx_len = 0;
			return;
		}

		len = sizeof(*hdr) + hdr->length + 4;
		if (dchid->rx_len - off < len)
			break;

		dchid_handle_packet(dchid, hdr, (u8 *)(hdr + 1), dchid->rx_time);
		off += len;
		/* What follows came in this chunk */
		dchid->rx_time = time;
	}

	if (off) {
		dchid->rx_len -= off;
		memmove(dchid->rx_buf, dchid->rx_buf + off, dchid->rx_len);
	}
}

static void dchid_free_tx_buf(void *buf)
{
	kvfree(buf);
}

static void dchid_handshake_work(struct work_struct *ws);

static int dockchannel_hid_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dockchannel_hid *dchid;
	struct device_node *child, *helper;
	struct fwnode_handle *stm;
	struct platform_device *helper_pdev;
	struct property *prop;
	int ret;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;

	dchid = devm_kzalloc(dev, sizeof(*dchid), GFP_KERNEL);
	if (!dchid) {
		return -ENOMEM;
	}

	dchid->dev = dev;
	mutex_init(&dchid->tx_mutex);
	platform_set_drvdata(pdev, dchid);
	stm = device_get_named_child_node(dev, "stm");
	dchid->id_ready = !stm || !fwnode_device_is_available(stm);
	fwnode_handle_put(stm);

	/*
	 * First make sure all the GPIOs are available, in cased we need to defer.
	 * This is necessary because MTP will request them by name later, and by then
	 * it's too late to defer the probe.
	 */

	for_each_child_of_node(dev->of_node, child) {
		for_each_property_of_node(child, prop) {
			size_t len = strlen(prop->name);
			struct gpio_desc *gpio;

			if (len < 12 || strncmp("apple,", prop->name, 6) ||
			    strcmp("-gpios", prop->name + len - 6))
				continue;

			gpio = fwnode_gpiod_get_index(&child->fwnode, prop->name, 0, GPIOD_ASIS,
						      prop->name);
			if (IS_ERR_OR_NULL(gpio)) {
				if (PTR_ERR(gpio) == -EPROBE_DEFER) {
					of_node_put(child);
					return -EPROBE_DEFER;
				}
			} else {
				gpiod_put(gpio);
			}
		}
	}

	/*
	 * Make sure we also have the MTP coprocessor available, and
	 * defer probe if the helper hasn't probed yet.
	 */
	helper = of_parse_phandle(dev->of_node, "apple,helper-cpu", 0);
	if (!helper) {
		dev_err(dev, "Missing apple,helper-cpu property");
		return -EINVAL;
	}

	helper_pdev = of_find_device_by_node(helper);
	of_node_put(helper);
	if (!helper_pdev) {
		dev_err(dev, "Failed to find helper device");
		return -EINVAL;
	}

	dchid->helper_link = device_link_add(dev, &helper_pdev->dev,
					     DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&helper_pdev->dev);
	if (!dchid->helper_link) {
		dev_err(dev, "Failed to link to helper device");
		return -EINVAL;
	}

	if (dchid->helper_link->supplier->links.status != DL_DEV_DRIVER_BOUND)
		return -EPROBE_DEFER;

	/* Now it is safe to begin initializing */
	dchid->tx_buf = kvmalloc(sizeof(struct dchid_hdr) + MAX_PKT_SIZE, GFP_KERNEL);
	if (!dchid->tx_buf)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dchid_free_tx_buf, dchid->tx_buf);
	if (ret)
		return ret;

	dchid->new_iface_wq = alloc_ordered_workqueue("dchid-new", 0);
	if (!dchid->new_iface_wq)
		return -ENOMEM;

	INIT_DELAYED_WORK(&dchid->handshake_work, dchid_handshake_work);

	dchid->comm = dchid_get_interface(dchid, IFACE_COMM, "comm");
	if (!dchid->comm) {
		dev_err(dchid->dev, "Failed to initialize comm interface");
		return -EIO;
	}

	device_init_wakeup(dev, true);

	dev_info(dchid->dev, "Initialized, awaiting packets\n");

	/*
	 * The channel's startup enables RX: the packets come from here on, and
	 * the work they queue may send before the channel is stored, so hold
	 * the TX lock until it is.
	 */
	dchid->cl.dev = dev;
	dchid->cl.rx_callback = dchid_rx;
	dchid->cl.tx_block = true;
	dchid->cl.tx_tout = TX_TIMEOUT_MS;
	scoped_guard(mutex, &dchid->tx_mutex)
		dchid->chan = mbox_request_channel(&dchid->cl, 0);
	if (IS_ERR(dchid->chan)) {
		ret = PTR_ERR(dchid->chan);
		device_init_wakeup(dev, false);
		destroy_workqueue(dchid->comm->wq);
		destroy_workqueue(dchid->new_iface_wq);
		return dev_err_probe(dev, ret, "Failed to get the DockChannel mailbox\n");
	}

	return 0;
}

static void dchid_set_mt_host_state(struct dockchannel_hid *dchid, u8 state)
{
	u8 msg[] = { MT_REPORT_HOST_STATE, state };
	int i, ret;

	for (i = 0; i < MAX_INTERFACES; i++) {
		struct dchid_iface *iface = dchid->ifaces[i];

		if (!iface || strcmp(iface->name, "multi-touch") ||
		    !completion_done(&iface->ready))
			continue;

		ret = dchid_cmd(iface, HID_FEATURE_REPORT, REQ_SET_REPORT, msg, sizeof(msg),
				NULL, 0);
		if (ret < 0)
			dev_warn(dchid->dev, "Failed to set the multi-touch host state %u: %d\n",
				 state, ret);
	}
}

static void dchid_set_system_power(struct dockchannel_hid *dchid, u8 state)
{
	u8 msg[] = { CMD_SYSTEM_POWER, state };
	int ret;

	ret = dchid_comm_cmd(dchid, msg, sizeof(msg));
	if (ret < 0)
		dev_warn(dchid->dev, "Failed to report the system power state %u: %d\n",
			 state, ret);
}

static void dchid_handshake_work(struct work_struct *ws)
{
	struct dockchannel_hid *dchid = container_of(to_delayed_work(ws), struct dockchannel_hid,
						     handshake_work);

	dchid_set_system_power(dchid, SYSTEM_POWER_AWAKE);
}

/*
 * macOS's sleep: the multi-touch interface told the host sleeps, then the MTP;
 * a key press then sends EVENT_WAKE through the FIFO, whose interrupt wakes
 * the system.
 */
static int dockchannel_hid_suspend(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);
	int ret;

	dchid_set_mt_host_state(dchid, MT_HOST_SLEEPING);
	dchid_set_system_power(dchid, SYSTEM_POWER_ASLEEP);
	dchid->asleep = true;

	if (device_may_wakeup(dev)) {
		ret = apple_dockchannel_set_wake(dchid->chan, true);
		if (ret)
			dev_warn(dev, "Failed to arm the wake interrupt: %d\n", ret);
		dchid->wake_armed = !ret;
	}

	return 0;
}

static int dockchannel_hid_resume(struct device *dev)
{
	struct dockchannel_hid *dchid = dev_get_drvdata(dev);

	if (dchid->wake_armed) {
		apple_dockchannel_set_wake(dchid->chan, false);
		dchid->wake_armed = false;
	}

	dchid->asleep = false;
	dchid_set_system_power(dchid, SYSTEM_POWER_AWAKE);
	dchid_set_mt_host_state(dchid, MT_HOST_TOUCH_ON);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dockchannel_hid_pm_ops, dockchannel_hid_suspend,
				dockchannel_hid_resume);

static const struct of_device_id dockchannel_hid_of_match[] = {
	{ .compatible = "apple,dockchannel-hid" },
	{},
};
MODULE_DEVICE_TABLE(of, dockchannel_hid_of_match);
MODULE_FIRMWARE("apple/tpmtfw-*.bin");

static struct platform_driver dockchannel_hid_driver = {
	.driver = {
		.name = "dockchannel-hid",
		.of_match_table = dockchannel_hid_of_match,
		.pm = pm_sleep_ptr(&dockchannel_hid_pm_ops),
		/* nothing tears its interfaces down: the device stays bound */
		.suppress_bind_attrs = true,
	},
	.probe = dockchannel_hid_probe,
};

/* no exit: the module stays loaded, as its device stays bound */
static int __init dockchannel_hid_init(void)
{
	return platform_driver_register(&dockchannel_hid_driver);
}
module_init(dockchannel_hid_init);

MODULE_DESCRIPTION("Apple DockChannel HID transport driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_LICENSE("Dual MIT/GPL");
