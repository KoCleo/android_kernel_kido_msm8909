/* SPDX-License-Identifier: GPL-2.0-only */
/* Grover bring-up: bounded kernel printk snapshots on the stock blank pad. */
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/fs.h>
#include <linux/genhd.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kmsg_dump.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define PAD_BYTES (1024 * 1024)
#define SLOT_BYTES (64 * 1024)
#define PAD_MAGIC "GROVER-PADLOG-V1\n"

static bool enabled;
static bool claimed;
static unsigned int attempt;
static const unsigned int delay_s[] = { 0, 1, 2, 4, 8, 15, 30, 30 };

static int __init grover_padlog_enable(char *value)
{
	enabled = value && !strcmp(value, "1");
	return 0;
}
early_param("grover.padlog", grover_padlog_enable);

static int pad_io(struct block_device *bdev, struct page *page,
		  unsigned int offset, int rw)
{
	struct bio *bio = bio_alloc(GFP_NOIO, 1);
	int ret;

	if (!bio)
		return -ENOMEM;
	bio->bi_bdev = bdev;
	bio->bi_sector = offset >> 9;
	if (bio_add_page(bio, page, PAGE_SIZE, 0) != PAGE_SIZE)
		ret = -EIO;
	else
		ret = submit_bio_wait(rw, bio);
	bio_put(bio);
	return ret;
}

static int pad_claim(struct block_device *bdev, struct page *page)
{
	void *data = page_address(page);
	unsigned int off;
	bool ours = false;
	int ret;

	for (off = 0; off < PAD_BYTES; off += PAGE_SIZE) {
		ret = pad_io(bdev, page, off, READ);
		if (ret)
			return ret;
		if (!off)
			ours = !memcmp(data, PAD_MAGIC, sizeof(PAD_MAGIC) - 1);
		if ((!ours || off >= SLOT_BYTES) && memchr_inv(data, 0, PAGE_SIZE))
			return -EUCLEAN;
	}
	return 0;
}

static int pad_snapshot(void)
{
	const fmode_t mode = FMODE_READ | FMODE_WRITE | FMODE_EXCL;
	struct kmsg_dumper dump = { .active = true };
	struct block_device *bdev;
	struct page *page;
	char *log;
	unsigned int off;
	size_t bytes = 0;
	int ret = -ENODEV;
	dev_t dev = blk_lookup_devt("mmcblk0", 10);

	if (!dev)
		return ret;
	bdev = blkdev_get_by_dev(dev, mode, &enabled);
	if (IS_ERR(bdev))
		return PTR_ERR(bdev);
	if (!bdev->bd_part || bdev->bd_part->partno != 10 ||
	    !bdev->bd_part->info ||
	    strcmp((const char *)bdev->bd_part->info->volname, "pad") ||
	    i_size_read(bdev->bd_inode) != PAD_BYTES ||
	    bdev_logical_block_size(bdev) > PAGE_SIZE) {
		ret = -EINVAL;
		goto out;
	}
	page = alloc_page(GFP_KERNEL);
	if (!page) {
		ret = -ENOMEM;
		goto out;
	}
	if (!claimed) {
		ret = pad_claim(bdev, page);
		if (ret)
			goto free_page;
		claimed = true;
	}
	log = vzalloc(SLOT_BYTES);
	if (!log) {
		ret = -ENOMEM;
		goto free_page;
	}
	kmsg_dump_rewind(&dump);
	if (!kmsg_dump_get_buffer(&dump, false, log + PAGE_SIZE,
				  SLOT_BYTES - PAGE_SIZE, &bytes)) {
		ret = -ENODATA;
		goto free_log;
	}
	scnprintf(log, PAGE_SIZE, PAD_MAGIC "bytes=%zu\nstep=%u\ncrc32=%08x\n",
		  bytes, attempt, crc32_le(~0U, log + PAGE_SIZE, bytes) ^ ~0U);
	/* Write payload before its header; keep all I/O in process context. */
	for (off = PAGE_SIZE; off < SLOT_BYTES; off += PAGE_SIZE) {
		memcpy(page_address(page), log + off, PAGE_SIZE);
		ret = pad_io(bdev, page, off, WRITE_SYNC);
		if (ret)
			goto free_log;
	}
	memcpy(page_address(page), log, PAGE_SIZE);
	ret = pad_io(bdev, page, 0, WRITE_SYNC);
	if (!ret)
		ret = blkdev_issue_flush(bdev, GFP_NOIO, NULL);
free_log:
	vfree(log);
free_page:
	__free_page(page);
out:
	blkdev_put(bdev, mode);
	return ret;
}

static void grover_padlog_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(padlog_work, grover_padlog_work);

static void grover_padlog_work(struct work_struct *work)
{
	int ret;

	ret = pad_snapshot();
	if (ret == -EUCLEAN || ret == -EINVAL) {
		pr_warn("grover-padlog: refusing to write pad: %d\n", ret);
		return;
	}
	if (ret && ret != -ENODEV && ret != -ENXIO)
		pr_warn("grover-padlog: snapshot %u failed: %d\n", attempt, ret);
	else if (!ret)
		pr_info("grover-padlog: snapshot %u saved\n", attempt);
	if (++attempt < ARRAY_SIZE(delay_s))
		schedule_delayed_work(&padlog_work, delay_s[attempt] * HZ);
}

static int __init grover_padlog_init(void)
{
	BUILD_BUG_ON(PAGE_SIZE != 4096);
	if (enabled && of_machine_is_compatible("zeusis,grover")) {
		pr_info("grover-padlog: armed for stock GPT pad\n");
		schedule_delayed_work(&padlog_work, delay_s[0] * HZ);
	}
	return 0;
}
device_initcall_sync(grover_padlog_init);
