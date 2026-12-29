// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mirror the kernel log to a raw partition while the system boots.
 *
 * Bring-up aid for boot loops that leave no pstore record. A kernel thread
 * waits for the partition whose GPT label is bootlog_rawdump.partition
 * ("kpan" by default), then rewrites the whole log buffer into one slot of
 * that partition whenever new records arrive, and once more from a reboot
 * notifier, before the storage is shut down. Each boot takes the next of
 * BOOTLOG_SLOTS slots, so the last boots of a loop are all kept.
 *
 * Every slot is plain text: a "RTWOBLOG seq=..." header line, the log, then
 * an end marker followed by NUL bytes. From recovery:
 *   adb exec-out dd if=/dev/block/by-name/kpan bs=1048576 count=8 > bootlog.bin
 *
 * "kpan" is the 8 MiB Motorola kernel panic partition. The Motorola SM8550
 * phones have no "rawdump" partition.
 */

#define pr_fmt(fmt) "bootlog_rawdump: " fmt

#include <linux/blkdev.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kmsg_dump.h>
#include <linux/kthread.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/reboot.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/utsname.h>
#include <linux/vmalloc.h>

#define BOOTLOG_MAGIC		"RTWOBLOG"
#define BOOTLOG_SLOTS		8
#define BOOTLOG_SLOT_SIZE	SZ_1M
#define BOOTLOG_HDR_MAX		256
#define BOOTLOG_END		"--- end of log ---\n"

static bool enable = true;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Mirror the kernel log to the partition");

static char partition[32] = "kpan";
module_param_string(partition, partition, sizeof(partition), 0444);
MODULE_PARM_DESC(partition, "GPT label of the partition to write");

static unsigned int interval_ms = 500;
module_param(interval_ms, uint, 0644);
MODULE_PARM_DESC(interval_ms, "Delay between two copies of the log");

static unsigned int duration_s = 600;
module_param(duration_s, uint, 0644);
MODULE_PARM_DESC(duration_s, "Seconds after boot during which the log is copied");

static DEFINE_MUTEX(bootlog_lock);
static struct file *bootlog_file;
static char *bootlog_buf;
static loff_t bootlog_off;
static unsigned int bootlog_slot;
static u64 bootlog_seq;
static u64 bootlog_last_seq = U64_MAX;
static unsigned int bootlog_writes;

static int bootlog_match_label(struct device *dev, const void *data)
{
	struct block_device *bdev = dev_to_bdev(dev);

	return bdev->bd_meta_info &&
	       !strcmp((const char *)bdev->bd_meta_info->volname, data);
}

/* Called with bootlog_lock held. */
static void bootlog_write(const char *reason, bool force)
{
	struct kmsg_dump_iter iter;
	size_t hdr, len = 0, total, padded;
	loff_t pos = bootlog_off;
	u64 end_seq;
	ssize_t ret;

	kmsg_dump_rewind(&iter);
	end_seq = iter.next_seq;
	if (!force && end_seq == bootlog_last_seq)
		return;

	hdr = scnprintf(bootlog_buf, BOOTLOG_HDR_MAX,
			BOOTLOG_MAGIC " seq=%llu slot=%u write=%u uptime_ms=%llu reason=%s release=%s\n",
			bootlog_seq, bootlog_slot, ++bootlog_writes,
			(unsigned long long)ktime_to_ms(ktime_get_boottime()), reason,
			init_utsname()->release);

	kmsg_dump_get_buffer(&iter, false, bootlog_buf + hdr,
			     BOOTLOG_SLOT_SIZE - hdr - sizeof(BOOTLOG_END) - 1, &len);
	total = hdr + len;
	memcpy(bootlog_buf + total, BOOTLOG_END, sizeof(BOOTLOG_END) - 1);
	total += sizeof(BOOTLOG_END) - 1;

	/* NUL-terminate and pad to whole 4 KiB blocks. */
	padded = min_t(size_t, round_up(total + 1, SZ_4K), BOOTLOG_SLOT_SIZE);
	memset(bootlog_buf + total, 0, padded - total);

	ret = kernel_write(bootlog_file, bootlog_buf, padded, &pos);
	if (ret != padded) {
		pr_err_ratelimited("write failed: %zd\n", ret);
		return;
	}
	vfs_fsync(bootlog_file, 1);
	bootlog_last_seq = end_seq;
}

static int bootlog_reboot(struct notifier_block *nb, unsigned long action,
			  void *data)
{
	char reason[64];

	scnprintf(reason, sizeof(reason), "%s%s%s",
		  action == SYS_RESTART ? "restart" :
		  action == SYS_HALT ? "halt" : "power_off",
		  data ? ":" : "", data ? (const char *)data : "");

	mutex_lock(&bootlog_lock);
	bootlog_write(reason, true);
	mutex_unlock(&bootlog_lock);

	return NOTIFY_DONE;
}

static struct notifier_block bootlog_reboot_nb = {
	.notifier_call = bootlog_reboot,
	/* Run before the other reboot notifiers touch the hardware. */
	.priority = INT_MAX,
};

/* Return the next boot sequence number and the slot it goes to. */
static void bootlog_pick_slot(unsigned int slots)
{
	char hdr[64];
	u64 seq, max_seq = 0;
	unsigned int i;
	loff_t pos;

	for (i = 0; i < slots; i++) {
		pos = (loff_t)i * BOOTLOG_SLOT_SIZE;
		memset(hdr, 0, sizeof(hdr));
		if (kernel_read(bootlog_file, hdr, sizeof(hdr) - 1, &pos) <= 0)
			continue;
		if (strncmp(hdr, BOOTLOG_MAGIC " seq=", sizeof(BOOTLOG_MAGIC " seq=") - 1))
			continue;
		if (sscanf(hdr + sizeof(BOOTLOG_MAGIC " seq=") - 1, "%llu", &seq) == 1 &&
		    seq > max_seq)
			max_seq = seq;
	}

	bootlog_seq = max_seq + 1;
	bootlog_slot = bootlog_seq % slots;
	bootlog_off = (loff_t)bootlog_slot * BOOTLOG_SLOT_SIZE;
}

static int bootlog_thread(void *unused)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(duration_s * MSEC_PER_SEC);
	struct device *dev = NULL;
	struct file *file;
	unsigned int slots;
	dev_t devt;

	while (time_before(jiffies, deadline)) {
		dev = class_find_device(&block_class, NULL, partition,
					bootlog_match_label);
		if (dev)
			break;
		msleep(100);
	}
	if (!dev) {
		pr_info("no partition labelled \"%s\"\n", partition);
		goto out_free;
	}
	devt = dev->devt;
	put_device(dev);

	file = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE,
				     NULL, NULL);
	if (IS_ERR(file)) {
		pr_err("cannot open %s: %ld\n", partition, PTR_ERR(file));
		goto out_free;
	}

	slots = min_t(u64, BOOTLOG_SLOTS,
		      bdev_nr_bytes(file_bdev(file)) / BOOTLOG_SLOT_SIZE);
	if (!slots) {
		pr_err("%s is smaller than one slot\n", partition);
		fput(file);
		goto out_free;
	}

	mutex_lock(&bootlog_lock);
	bootlog_file = file;
	bootlog_pick_slot(slots);
	pr_info("boot %llu logged to %s, slot %u of %u\n",
		bootlog_seq, partition, bootlog_slot, slots);
	bootlog_write("boot", true);
	mutex_unlock(&bootlog_lock);

	/* The file stays open: the reboot notifier writes the final copy. */
	register_reboot_notifier(&bootlog_reboot_nb);

	while (time_before(jiffies, deadline)) {
		msleep(interval_ms);
		mutex_lock(&bootlog_lock);
		bootlog_write("running", false);
		mutex_unlock(&bootlog_lock);
	}

	mutex_lock(&bootlog_lock);
	bootlog_write("window_end", true);
	mutex_unlock(&bootlog_lock);
	return 0;

out_free:
	vfree(bootlog_buf);
	bootlog_buf = NULL;
	return 0;
}

static int __init bootlog_init(void)
{
	struct task_struct *task;

	if (!enable)
		return 0;

	bootlog_buf = vmalloc(BOOTLOG_SLOT_SIZE);
	if (!bootlog_buf)
		return -ENOMEM;

	task = kthread_run(bootlog_thread, NULL, "bootlog_rawdump");
	if (IS_ERR(task)) {
		vfree(bootlog_buf);
		bootlog_buf = NULL;
		return PTR_ERR(task);
	}
	return 0;
}
late_initcall(bootlog_init);
