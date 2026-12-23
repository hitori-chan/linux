// SPDX-License-Identifier: GPL-2.0-only
/*
 * The xART store's disk side for sep/disk.rs: the iBoot System Container on the Mac's internal disk.
 *
 * macOS writes the gigalocker's slots through the `.gl` file's raw device with IO_SYNC, then flushes the disk's cache
 * (AppleSEPManager_273 gl_write, _block_dev_read_write: VNOP_WRITE, then DKIOCSYNCHRONIZE). The file is preallocated
 * and its size never changes, so its data blocks are written in place and APFS's metadata is never touched. disk.rs
 * finds the file's extents with a read-only APFS reader (apfs.rs), maps a byte range of the file to the partition and
 * calls these:
 * - apple_sep_disk_find(): the partition, the one 500 MB GPT partition named "iBootSystemContainer" on the internal
 *   disk, among the block devices (the block class is not exported: the driver is built in);
 * - apple_sep_disk_wait(): the probe's wait for it;
 * - apple_sep_disk_open(): it, by its device number, read-only or read and write, checked again, and for writing only
 *   once a flush to the flash has gone through;
 * - apple_sep_disk_read() and apple_sep_disk_write(): a byte range of it, through its page cache;
 * - apple_sep_disk_sync(): its dirty pages written and the disk's cache written out to the flash (apple_nvme_flush(),
 *   as macOS's DKIOCSYNCHRONIZECACHE after each gl_write; a file system's fsync may only order the writes), then its
 *   clean pages dropped, so a read-back comes from the disk;
 * - apple_sep_disk_close().
 * One partition at a time, under a mutex. Nothing else is read or written: sep.rs checks each range against the
 * extents and the disk's bytes against what it holds in memory before it writes.
 *
 * No other source of the store exists: the SEP shown an old copy of it rebuilds its records, which macOS's key store
 * then does not take. So a partition that only looks like the container (an image on a loop device, a clone of the
 * disk on another one) is never opened.
 */

#include <linux/blkdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/property.h>
#include <linux/soc/apple/nvme.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "disk.h"

#define ISC_SIZE 524288000ULL
#define ISC_NAME "iBootSystemContainer"
/* What the drive writes whole or not at all: xart.rs's HEAD, a slot's first block, must be one */
#define ISC_BLOCK 4096

static DEFINE_MUTEX(disk_lock);
static struct file *disk_file;

/*
 * The internal disk's iBoot System Container. The disk's parent is its NVMe controller's class device, whose own is
 * the platform device of Apple's controller: a disk behind any other (PCIe's, a fabric's) or a loop device is not it.
 */
static bool is_isc(struct block_device *bdev)
{
	struct device *ctrl = disk_to_dev(bdev->bd_disk)->parent;

	return bdev_is_partition(bdev) && bdev_nr_bytes(bdev) == ISC_SIZE && bdev->bd_meta_info &&
	       !strcmp((const char *)bdev->bd_meta_info->volname, ISC_NAME) &&
	       ctrl && ctrl->parent && device_is_compatible(ctrl->parent, "apple,t8103-nvme-ans2");
}

/*
 * The container's device number: -ENOENT while the internal disk has none (it may come up after the SEP: the caller
 * waits, apple_sep_disk_wait()), -EEXIST with more than one (not guessed).
 */
int apple_sep_disk_find(u32 *major, u32 *minor)
{
	struct class_dev_iter iter;
	struct device *dev;
	int n = 0;

	class_dev_iter_init(&iter, &block_class, NULL, &part_type);
	while ((dev = class_dev_iter_next(&iter))) {
		if (!is_isc(dev_to_bdev(dev)))
			continue;
		if (!n++) {
			*major = MAJOR(dev->devt);
			*minor = MINOR(dev->devt);
		}
	}
	class_dev_iter_exit(&iter);
	if (n > 1)
		pr_err("[sep2] xART disk: %d partitions named %s on the internal disk: none chosen\n", n, ISC_NAME);
	return n == 1 ? 0 : n ? -EEXIST : -ENOENT;
}

/*
 * The wait for the iBoot System Container. The driver is built in and may probe before the disk is up: it defers, and a
 * block class interface attaches the SEP's device again from a work item once a partition that is the ISC appears (the
 * interface replays the partitions already there when it is registered, so one that came between the probe's look and
 * the wait is seen too). device_attach() leaves a device already bound alone: the driver core's own retry of deferred
 * probes may come first.
 */
static DEFINE_MUTEX(wait_lock);
static struct device *waiter;
static bool watching;

static void isc_attach(struct work_struct *work)
{
	struct device *dev;
	int ret;

	mutex_lock(&wait_lock);
	dev = waiter;
	waiter = NULL;
	mutex_unlock(&wait_lock);
	if (!dev)
		return;
	ret = device_attach(dev);
	if (ret < 0)
		dev_err(dev, "[sep2] attaching after the iBoot System Container came: %d\n", ret);
	put_device(dev);
}
static DECLARE_WORK(isc_work, isc_attach);

static int isc_add_dev(struct device *dev)
{
	if (dev->type == &part_type && is_isc(dev_to_bdev(dev)))
		queue_work(system_long_wq, &isc_work);
	return 0;
}

static struct class_interface isc_intf = {
	.class = &block_class,
	.add_dev = isc_add_dev,
};

/*
 * For the probe of the SEP's device `dev`: 0 when the iBoot System Container is found (or cannot be, which the probe
 * then reports), -EPROBE_DEFER when the internal disk has none yet, with `dev` attached again when it comes.
 */
int apple_sep_disk_wait(struct device *dev)
{
	u32 major, minor;
	int ret = 0;

	if (apple_sep_disk_find(&major, &minor) != -ENOENT)
		return 0;
	mutex_lock(&wait_lock);
	if (!waiter)
		waiter = get_device(dev);
	if (!watching) {
		ret = class_interface_register(&isc_intf);
		watching = !ret;
	} else if (apple_sep_disk_find(&major, &minor) != -ENOENT) {
		queue_work(system_long_wq, &isc_work);
	}
	mutex_unlock(&wait_lock);
	if (ret) {
		dev_err(dev, "[sep2] the block class interface: %d: not waiting for the iBoot System Container\n", ret);
		return 0;
	}
	return -EPROBE_DEFER;
}

int apple_sep_disk_open(u32 major, u32 minor, bool write)
{
	struct block_device *bdev;
	struct file *f;
	int ret = 0;

	mutex_lock(&disk_lock);
	if (disk_file) {
		ret = -EBUSY;
		goto out;
	}
	f = bdev_file_open_by_dev(MKDEV(major, minor), BLK_OPEN_READ | (write ? BLK_OPEN_WRITE : 0), &disk_file, NULL);
	if (IS_ERR(f)) {
		ret = PTR_ERR(f);
		goto out;
	}
	bdev = file_bdev(f);
	if (!is_isc(bdev)) {
		pr_err("[sep2] xART disk: %u:%u is not the internal disk's %s: not opened\n", major, minor, ISC_NAME);
		fput(f);
		ret = -ENODEV;
		goto out;
	}
	if (bdev_logical_block_size(bdev) != ISC_BLOCK) {
		pr_err("[sep2] xART disk: blocks of %u bytes, not %u: not opened\n", bdev_logical_block_size(bdev),
		       ISC_BLOCK);
		fput(f);
		ret = -EINVAL;
		goto out;
	}
	if (write)
		ret = apple_nvme_flush(bdev);
	if (ret) {
		pr_err("[sep2] xART disk: the disk's flush: %d: not opened\n", ret);
		fput(f);
		goto out;
	}
	/* what an earlier reader left goes, so the reads that follow come from the disk */
	invalidate_bdev(bdev);
	disk_file = f;
	pr_info("[sep2] xART disk: %u:%u, %s, opened %s\n", major, minor, ISC_NAME, write ? "read and write" : "read-only");
out:
	mutex_unlock(&disk_lock);
	return ret;
}

static int disk_rw(u64 off, u8 *buf, size_t len, bool write)
{
	loff_t pos = off;
	ssize_t n;
	int ret = 0;

	if (!len || off + len < off || off + len > ISC_SIZE)
		return -EINVAL;
	mutex_lock(&disk_lock);
	if (!disk_file) {
		ret = -ENODEV;
		goto out;
	}
	n = write ? kernel_write(disk_file, buf, len, &pos) : kernel_read(disk_file, buf, len, &pos);
	if (n != len)
		ret = n < 0 ? n : -EIO;
out:
	mutex_unlock(&disk_lock);
	return ret;
}

int apple_sep_disk_read(u64 off, u8 *buf, size_t len)
{
	return disk_rw(off, buf, len, false);
}

int apple_sep_disk_write(u64 off, const u8 *buf, size_t len)
{
	return disk_rw(off, (u8 *)buf, len, true);
}

int apple_sep_disk_sync(void)
{
	int ret;

	mutex_lock(&disk_lock);
	ret = disk_file ? vfs_fsync(disk_file, 0) : -ENODEV;
	/* its flush may be a barrier, and a power cut then take back what the SEP was told is written */
	if (!ret)
		ret = apple_nvme_flush(file_bdev(disk_file));
	/* clean now: dropped, so the read-back that follows comes from the disk, not the page cache */
	if (!ret)
		invalidate_bdev(file_bdev(disk_file));
	mutex_unlock(&disk_lock);
	return ret;
}

void apple_sep_disk_close(void)
{
	mutex_lock(&disk_lock);
	if (disk_file) {
		fput(disk_file);
		disk_file = NULL;
	}
	mutex_unlock(&disk_lock);
}
