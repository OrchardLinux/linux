// SPDX-License-Identifier: GPL-2.0-only
/* Block frontend for Apple's VFL/SwissPPNFTL logical medium. */
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/debugfs.h>
#include <linux/highmem.h>
#include <linux/idr.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn-access.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sched/debug.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/vmalloc.h>

#include "apple-sftl.h"
#include "apple-sftl-provider.h"
#include "apple-sftl-lwvm.h"
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
#include "apple-n42-lwvm-alloc.h"
#endif

#define SFTL_BLOCK_NAME "apple-sftl"
#define SFTL_DISK_MINORS 16
#define SFTL_LOGICAL_BYTES 4096U
#define SFTL_IO_TIMEOUT (600U * HZ)

struct sftl_view;

struct sftl_disk {
	struct apple_sftl *ftl;
	struct apple_ppn *provider;
	struct blk_mq_tag_set tags;
	struct gendisk *disk;
	struct mutex io_lock; /* serializes requests using buffer */
	u8 *buffer;
	struct page *write_source[APPLE_SFTL_WRITE_MAX];
	unsigned int id;
	bool dead;
	bool writable;
	struct sftl_view *view;
	bool n42_writable;
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
	struct dentry *ctl_dir;
	unsigned int checkpoints;
	char ctl_status[384];
#endif
};

/*
 * The LwVM partitions that iOS stored in scattered chunks, which the
 * partition parser cannot add to the main disk. The view disk reads the
 * parent's pages through the chunk map, under the parent's lock and with
 * its buffer. There is no write path.
 */
struct sftl_view {
	struct sftl_disk *parent;
	struct blk_mq_tag_set tags;
	struct gendisk *disk;
	struct apple_sftl_lwvm_view map;
};

static DEFINE_IDA(sftl_disk_ids);
static int sftl_major;

/*
 * A write that covers a 4 KiB logical page whole has nothing to preserve:
 * with write_whole_skip_read the page is not read first (counted in
 * write_reads_skipped / write_reads).
 */
static bool write_whole_skip_read = true;
module_param(write_whole_skip_read, bool, 0644);
MODULE_PARM_DESC(write_whole_skip_read,
		 "Do not read a 4 KiB logical page before a write that replaces it whole");
static ulong write_reads, write_reads_skipped;
module_param(write_reads, ulong, 0644);
module_param(write_reads_skipped, ulong, 0644);

#define SFTL_WRITE_SECTORS (APPLE_SFTL_WRITE_MAX * (SFTL_LOGICAL_BYTES >> SECTOR_SHIFT))
/* Two full N42 bus commands, 2 MiB per bus. */
#define SFTL_READ_SECTORS (2U * APPLE_PPN_READ_MAX_PER_BUS * (APPLE_PPN_PAGE_SIZE / SECTOR_SIZE))
#define SFTL_MAX_SECTORS ((SFTL_READ_SECTORS > SFTL_WRITE_SECTORS) ? \
			  SFTL_READ_SECTORS : SFTL_WRITE_SECTORS)
static unsigned int max_sectors = SFTL_MAX_SECTORS;
module_param(max_sectors, uint, 0444);
MODULE_PARM_DESC(max_sectors, "Largest request in 512-byte sectors (128..8192)");

static void sftl_set_limits(struct queue_limits *limits, bool discard)
{
	unsigned int sectors = clamp(max_sectors, 128U, SFTL_MAX_SECTORS);

	if (discard) {
		/* A request holds one contiguous range in a native trim record. */
		limits->max_hw_discard_sectors = round_down(UINT_MAX >> SECTOR_SHIFT,
							SFTL_LOGICAL_BYTES >> SECTOR_SHIFT);
		limits->discard_granularity = SFTL_LOGICAL_BYTES;
	}
	limits->max_hw_sectors = sectors;
	/* Allow adjacent bios to merge up to both bus queues even with the
	 * small readahead hint below. Otherwise blk_validate_limits()
	 * applies the generic 1280 KiB request cap.
	 */
	limits->max_user_sectors = sectors;
	/* 4 KiB segments: enough of them to fill a whole request. */
	limits->max_segments = max_t(unsigned int, BLK_MAX_SEGMENTS,
				     sectors / (SFTL_LOGICAL_BYTES >> SECTOR_SHIFT));
	/*
	 * blk_apply_bdi_limits derives readahead from twice io_opt. One stripe
	 * (four 16 KiB NAND pages, 64 KiB) gives 128 KiB of readahead: io_opt at
	 * the request size gave 8 MiB, so every file access read 8 MiB from NAND
	 * and Omarchy-A on the iPhone 5 crawled and drained its battery
	 * (2026-11-30). Large requests still go whole up to max_hw_sectors.
	 */
	limits->io_opt = 4 * 16384;
}

/*
 * The blocking queue and this lock keep the preallocated buffer exclusive.
 * The view passes its map: each 4 KiB page is looked up in it, so a request
 * can cross chunks in any order.
 */
static int sftl_read_view_request(struct sftl_disk *sftl, struct request *request,
			     const struct apple_sftl_lwvm_view *view)
{
	struct req_iterator iterator;
	struct bio_vec bvec;
	u64 position = (u64)blk_rq_pos(request) << SECTOR_SHIFT;
	u32 cached = U32_MAX;

	rq_for_each_segment(bvec, request, iterator) {
		unsigned int done = 0;

		while (done < bvec.bv_len) {
			enum apple_sftl_lwvm_page page = APPLE_SFTL_LWVM_PAGE_DISK;
			unsigned int offset = position & (SFTL_LOGICAL_BYTES - 1);
			unsigned int length = min(bvec.bv_len - done,
						  SFTL_LOGICAL_BYTES - offset);
			u64 source = position;
			const u8 *from;
			void *mapped;
			u32 logical;
			int ret;

			if (view)
				page = apple_sftl_lwvm_view_map(view, position, &source);
			if (page == APPLE_SFTL_LWVM_PAGE_HEADER) {
				from = view->header + offset;
			} else if (page == APPLE_SFTL_LWVM_PAGE_ZERO) {
				from = NULL;
			} else {
				logical = source >> 12;
				if (logical != cached) {
					ret = apple_sftl_read(sftl->ftl, logical, sftl->buffer);
					if (ret)
						return ret;
					cached = logical;
				}
				from = sftl->buffer + offset;
			}
			mapped = kmap_local_page(bvec.bv_page);
			if (from)
				memcpy(mapped + bvec.bv_offset + done, from, length);
			else
				memset(mapped + bvec.bv_offset + done, 0, length);
			kunmap_local(mapped);
			done += length;
			position += length;
		}
	}
	return 0;
}

/* Save a cursor at each logical page boundary. Rows may finish out of
 * request order, and even a single 4 KiB chunk can span multiple bios.
 */
struct sftl_read_target {
	struct bio *bio;
	struct page *direct;
	struct bvec_iter iter;
	unsigned int offset, length;
};

static struct page *sftl_direct_page(void *priv, unsigned int index)
{
	struct sftl_read_target *targets = priv;

	return targets[index].direct;
}

/* A bio can refer to the same physical page more than once. Keep all
 * aliases on the bounce path, including aliases of a partial segment.
 */
static void sftl_read_destinations(struct request *rq, struct sftl_read_target *targets,
				   unsigned int n)
{
	DEFINE_XARRAY(seen);
	struct req_iterator ri;
	struct bio_vec bv;
	unsigned int i;

	rq_for_each_segment(bv, rq, ri) {
		unsigned long pfn = page_to_pfn(bv.bv_page);
		void *entry = xa_mk_value(xa_load(&seen, pfn) ? 2 : 1);

		if (xa_is_err(xa_store(&seen, pfn, entry, GFP_NOIO)))
			goto out;
	}
	for (i = 0; i < n; i++) {
		struct sftl_read_target *t = &targets[i];

		if (t->offset || t->length != 4096 || PAGE_SIZE != 4096)
			continue;
		bv = bio_iter_iovec(t->bio, t->iter);
		if (!bv.bv_offset && bv.bv_len == 4096 &&
		    xa_load(&seen, page_to_pfn(bv.bv_page)) == xa_mk_value(1))
			t->direct = bv.bv_page;
	}
out:
	xa_destroy(&seen);
}

static void sftl_copy_read_chunk(void *priv, unsigned int index, const u8 *data)
{
	const struct sftl_read_target *target = (struct sftl_read_target *)priv + index;
	struct bvec_iter iter = target->iter;
	struct bio *bio = target->bio;
	unsigned int left = target->length, offset = target->offset;

	while (left) {
		struct bio_vec bv;
		unsigned int n;
		void *mapped;

		while (!iter.bi_size) {
			bio = bio->bi_next;
			iter = bio->bi_iter;
		}
		bv = bio_iter_iovec(bio, iter);
		n = min(left, bv.bv_len);
		mapped = kmap_local_page(bv.bv_page);
		if (data)
			memcpy(mapped + bv.bv_offset, data + offset, n);
		else
			memset(mapped + bv.bv_offset, 0, n);
		kunmap_local(mapped);
		bio_advance_iter_single(bio, &iter, n);
		left -= n;
		offset += n;
	}
}

static int sftl_read_request(struct sftl_disk *sftl, struct request *request)
{
	u64 pos = (u64)blk_rq_pos(request) << SECTOR_SHIFT;
	unsigned int offset = pos & (SFTL_LOGICAL_BYTES - 1);
	unsigned int left = blk_rq_bytes(request), n = DIV_ROUND_UP(offset + left,
								    SFTL_LOGICAL_BYTES);
	struct sftl_read_target *targets;
	struct bio *bio = request->bio;
	struct bvec_iter iter;
	unsigned int i;
	u32 *logical;
	int ret = -ENOMEM;

	if (n <= 1 || !apple_sftl_provider_can_batch(sftl->provider))
		return sftl_read_view_request(sftl, request, NULL);
	targets = kvmalloc_array(n, sizeof(*targets), GFP_NOIO);
	logical = kvmalloc_array(n, sizeof(*logical), GFP_NOIO);
	if (!targets || !logical)
		goto out;
	iter = bio->bi_iter;
	for (i = 0; i < n; i++) {
		unsigned int length = min(left, SFTL_LOGICAL_BYTES - offset);
		unsigned int advance = length;

		logical[i] = pos >> 12;
		targets[i] = (struct sftl_read_target) {
			.bio = bio, .iter = iter, .offset = offset, .length = length,
		};
		while (advance) {
			unsigned int bytes = min(advance, iter.bi_size);

			if (!bytes && !bio->bi_next) {
				ret = -EIO;
				goto out;
			}
			bio_advance_iter(bio, &iter, bytes);
			advance -= bytes;
			if (!iter.bi_size && bio->bi_next) {
				bio = bio->bi_next;
				iter = bio->bi_iter;
			}
		}
		pos += length;
		left -= length;
		offset = 0;
	}
	if (sftl->provider->ops->read_pages_overlap)
		sftl_read_destinations(request, targets, n);
	ret = apple_sftl_read_targets(sftl->ftl, logical, n, sftl_copy_read_chunk,
				      sftl_direct_page, targets);
out:
	kvfree(logical);
	kvfree(targets);
	if (ret == -EOPNOTSUPP || ret == -ENOMEM)
		return sftl_read_view_request(sftl, request, NULL);
	return ret;
}

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
/*
 * N42 install: Orchard's USB receiver writes the host's new LwVM header
 * through this disk, the copy at LBA 4095 first, then the primary at LBA 0.
 * The write fence never covers those pages; such a write passes only when
 * n42_lwvm_header_write_ok() takes it, behind a one-page fence of its own.
 * After the primary the fence becomes the entries of the new header.
 */
/*
 * The size Data's own HFS+/HFSX volume header gives (block size times total
 * blocks), read from the flash through LWVM's map of Data (entry 2): what a
 * tail release must keep. 0 when it can't be read or isn't HFS.
 */
static u64 sftl_n42_data_fs_bytes(struct sftl_disk *sftl, const struct apple_sftl_lwvm *lw)
{
	u64 disk;
	u8 *page;
	u64 bytes = 0;
	const u8 *v;

	if (lw->nr_parts < 2 || apple_sftl_lwvm_map(&lw->parts[1], 1024, &disk))
		return 0;
	page = kmalloc(SFTL_LOGICAL_BYTES, GFP_NOIO);
	if (!page)
		return 0;
	if (!apple_sftl_read(sftl->ftl, disk / SFTL_LOGICAL_BYTES, page)) {
		v = page + disk % SFTL_LOGICAL_BYTES;
		if (disk % SFTL_LOGICAL_BYTES + 512 <= SFTL_LOGICAL_BYTES &&
		    (get_unaligned_be16(v) == 0x4858 || get_unaligned_be16(v) == 0x482b))
			bytes = (u64)get_unaligned_be32(v + 40) * get_unaligned_be32(v + 44);
	}
	kfree(page);
	return bytes;
}

static int sftl_n42_header_write(struct sftl_disk *sftl, u32 lba)
{
	struct device *dev = disk_to_dev(sftl->disk);
	u32 ranges[N42_INSTALL_MAX_RANGES][2], slots[N42_INSTALL_MAX_RANGES], nr, keep[4][2], nr_keep, i;
	struct apple_sftl_lwvm *lw;
	struct apple_sftl_info info;
	u8 *p, *b, *released = NULL;
	bool release_only = false;
	u64 media;
	int ret;

	apple_sftl_get_info(sftl->ftl, &info);
	media = (u64)info.disk_pages * SFTL_LOGICAL_BYTES;
	lw = kvzalloc(sizeof(*lw), GFP_NOIO);
	p = kmalloc(SFTL_LOGICAL_BYTES, GFP_NOIO);
	b = kmalloc(SFTL_LOGICAL_BYTES, GFP_NOIO);
	ret = lw && p && b ? 0 : -ENOMEM;
	if (!ret)
		ret = apple_sftl_read(sftl->ftl, N42_LWVM_PRIMARY_LBA, p);
	if (!ret)
		ret = apple_sftl_read(sftl->ftl, N42_LWVM_BACKUP_LBA, b);
	/*
	 * iOS shrank Data to 3 GiB (resize-hfs-n42) and left the LwVM table as
	 * the restore wrote it: the host releases Data's tail here, in the same
	 * header as its Linux entries or alone. The header must start from
	 * iOS's own release of the table on the flash (n42_lwvm_release), and
	 * Data's filesystem, read from the flash, must fit the released size.
	 */
	if (!ret && n42_lwvm_data_end(p) == N42_LWVM_DATA_ORIGINAL_END &&
	    n42_lwvm_data_end(sftl->buffer) == N42_LWVM_DATA_END) {
		u64 fs;

		released = kmalloc(N42_LWVM_BYTES, GFP_NOIO);
		ret = released ? n42_lwvm_release(p, released, media, lw) : -ENOMEM;
		/*
		 * iOS encrypts Data block by block (its key is in the effaceable
		 * storage), so its HFSX header is usually unreadable here: then
		 * iOS's own check before the install (resize-hfs-n42
		 * verify-shrink, which the installer requires) is the gate. A
		 * readable header must fit.
		 */
		fs = ret ? 0 : sftl_n42_data_fs_bytes(sftl, lw);
		if (!ret && fs > N42_LWVM_DATA_END - lw->parts[1].begin) {
			dev_warn(dev, "N42 install: Data's filesystem (%llu bytes) does not fit the released 3 GiB\n", fs);
			ret = -EPERM;
		}
		release_only = !ret && !memcmp(sftl->buffer, released, N42_LWVM_BYTES);
		if (!ret)
			dev_info(dev, "N42 install: releasing Data's LwVM tail (filesystem %s)%s\n",
				 fs ? "readable, fits" : "encrypted, checked by iOS",
				 release_only ? ", no Linux entries yet" : "");
	}
	if (!ret && release_only)
		/* The copy first over an unchanged pair, then the primary over that copy. */
		ret = !memcmp(lba ? p : b, lba ? b : sftl->buffer, N42_LWVM_BYTES) ? 0 : -EPERM;
	else if (!ret)
		/*
		 * With a release, the pair on the flash counts as iOS's release:
		 * for the copy both halves are; for the primary the copy just
		 * written stands as it is.
		 */
		ret = n42_lwvm_header_write_ok(released ?: p,
					       released && lba ? released : b,
					       sftl->buffer, lba, media, lw);
	if (ret) {
		dev_warn(dev, "N42 install: LwVM header write to LBA %u refused (%d)\n", lba, ret);
		ret = -EPERM;
		goto out;
	}
	nr_keep = apple_sftl_get_write_fences(sftl->ftl, keep);
	apple_sftl_set_write_fence(sftl->ftl, lba, lba + 1);
	ret = apple_sftl_write(sftl->ftl, lba, sftl->buffer, 1);
	apple_sftl_set_write_fences(sftl->ftl, (const u32 (*)[2])keep, nr_keep);
	dev_info(dev, "N42 install: LwVM header %s (LBA %u) written: %d\n",
		 lba ? "copy" : "primary", lba, ret);
	if (ret || lba)
		goto out;
	if (release_only) {
		/* Released and nothing added: the fence stays empty. */
		apple_sftl_set_write_fence(sftl->ftl, 0, 0);
		goto out;
	}
	ret = n42_lwvm_install_ranges(sftl->buffer, media, lw, ranges, slots, &nr);
	if (!ret)
		ret = apple_sftl_set_write_fences(sftl->ftl, (const u32 (*)[2])ranges, nr);
	for (i = 0; !ret && i < nr; i++)
		dev_info(dev, "N42: write fence [%u,%u) = LwVM partition %u\n",
			 ranges[i][0], ranges[i][1], slots[i]);
out:
	kfree(released);
	kfree(b);
	kfree(p);
	kvfree(lw);
	return ret;
}
#endif

static struct page *sftl_buffer_page(void *addr)
{
	return is_vmalloc_addr(addr) ? vmalloc_to_page(addr) : virt_to_page(addr);
}

static int sftl_write_pages(struct sftl_disk *sftl, u32 first, unsigned int count)
{
	struct page **pages = sftl->write_source;
	const u8 *data = sftl->buffer;
	void *mapped = NULL;
	unsigned int i;
	int ret;

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
	if (sftl->n42_writable && (first == 0 || (first <= 4095 && first + count > 4095))) {
		if (count != 1)
			return -EPERM;
		if (pages[0])
			memcpy_from_page(sftl->buffer, pages[0], 0, SFTL_LOGICAL_BYTES);
		return sftl_n42_header_write(sftl, first);
	}
#endif
	/* The bios own these pages until request completion. Present whole
	 * pages to the synchronous writer without copying the batch into the
	 * block bounce buffer before it is packed into the two bus DMAs.
	 */
	if (count >= APPLE_PPN_PAGE_SIZE / SFTL_LOGICAL_BYTES) {
		for (i = 0; i < count; i++) {
			if (pages[i])
				continue;
			if (PAGE_SIZE != SFTL_LOGICAL_BYTES || !PAGE_ALIGNED(sftl->buffer))
				break;
			/* RMW and split chunks already live in the bounce buffer. */
			pages[i] = sftl_buffer_page(sftl->buffer + i * SFTL_LOGICAL_BYTES);
		}
		if (i == count)
			mapped = vm_map_ram(pages, count, NUMA_NO_NODE);
	}
	if (mapped) {
		data = mapped;
	} else {
		for (i = 0; i < count; i++)
			if (pages[i] && pages[i] != sftl_buffer_page(sftl->buffer + i * SFTL_LOGICAL_BYTES))
				memcpy_from_page(sftl->buffer + i * SFTL_LOGICAL_BYTES,
						 pages[i], 0, SFTL_LOGICAL_BYTES);
	}
	ret = apple_sftl_write_multi(sftl->ftl, first, data, count);
	if (mapped)
		vm_unmap_ram(mapped, count);
	return ret;
}

/* Preserve untouched sectors at both ends and collect up to one
 * 4 MiB request (256 physical programs) per call. Request segments can
 * split a logical page.
 */
static int sftl_write_request(struct sftl_disk *sftl, struct request *request)
{
	struct req_iterator iterator;
	struct bio_vec bvec;
	u64 position = (u64)blk_rq_pos(request) << SECTOR_SHIFT;
	u64 end = position + blk_rq_bytes(request);
	u32 cached = U32_MAX, first = 0;
	unsigned int count = 0;
	int ret;

	if (request->cmd_flags & REQ_PREFLUSH) {
		ret = apple_sftl_flush(sftl->ftl);
		if (ret)
			return ret;
	}
	rq_for_each_segment(bvec, request, iterator) {
		unsigned int done = 0;

		while (done < bvec.bv_len) {
			u32 logical = position >> 12;
			unsigned int offset = position & (SFTL_LOGICAL_BYTES - 1);
			unsigned int length = min(bvec.bv_len - done,
						  SFTL_LOGICAL_BYTES - offset);
			void *mapped;

			if (logical != cached) {
				if (count == APPLE_SFTL_WRITE_MAX) {
					ret = sftl_write_pages(sftl, first, count);
					if (ret)
						return ret;
					count = 0;
				}
				if (!count)
					first = logical;
				/* The request is contiguous: a page lying wholly
				 * inside it is replaced whole, however its
				 * segments split it. */
				if (READ_ONCE(write_whole_skip_read) && !offset &&
				    end - position >= SFTL_LOGICAL_BYTES) {
					write_reads_skipped++;
				} else {
					ret = apple_sftl_read(sftl->ftl, logical,
							      sftl->buffer + count * SFTL_LOGICAL_BYTES);
					if (ret)
						return ret;
					write_reads++;
				}
				sftl->write_source[count++] = NULL;
				cached = logical;
			}
			if (PAGE_SIZE == SFTL_LOGICAL_BYTES && length == PAGE_SIZE &&
			    !bvec.bv_offset && !done) {
				sftl->write_source[count - 1] = bvec.bv_page;
			} else {
				mapped = kmap_local_page(bvec.bv_page);
				memcpy(sftl->buffer + (count - 1) * SFTL_LOGICAL_BYTES + offset,
				       mapped + bvec.bv_offset + done, length);
				kunmap_local(mapped);
			}
			done += length;
			position += length;
		}
	}
	if (count) {
		ret = sftl_write_pages(sftl, first, count);
		if (ret)
			return ret;
	}
	/* Every completed write is already verified on media. FUA shares that
	 * completion rule and never acknowledges a volatile cached page.
	 */
	return request->cmd_flags & REQ_FUA ? apple_sftl_flush(sftl->ftl) : 0;
}

static blk_status_t sftl_queue_rq(struct blk_mq_hw_ctx *hctx,
				  const struct blk_mq_queue_data *data)
{
	struct request *request = data->rq;
	struct sftl_disk *sftl = request->q->queuedata;
	sector_t capacity = get_capacity(sftl->disk);
	unsigned int noio_flags;
	blk_status_t status;
	int ret = 0;

	mutex_lock(&sftl->io_lock);
	/* Map and provider buffers may allocate while the root disk is busy. */
	noio_flags = memalloc_noio_save();
	blk_mq_start_request(request);
	if (sftl->dead) {
		ret = -ENODEV;
	} else if (req_op(request) == REQ_OP_FLUSH) {
		ret = apple_sftl_flush(sftl->ftl);
	} else if (blk_rq_pos(request) > capacity ||
		   blk_rq_sectors(request) > capacity - blk_rq_pos(request)) {
		ret = -EIO;
	} else if (req_op(request) == REQ_OP_WRITE) {
		ret = sftl->writable ? sftl_write_request(sftl, request) : -EROFS;
	} else if (req_op(request) == REQ_OP_DISCARD) {
		unsigned int sectors_per_page = SFTL_LOGICAL_BYTES >> SECTOR_SHIFT;

		if (!sftl->writable)
			ret = -EROFS;
		else if (!IS_ALIGNED(blk_rq_pos(request) | blk_rq_sectors(request),
				     sectors_per_page))
			ret = -EINVAL;
		else
			ret = apple_sftl_trim(sftl->ftl, blk_rq_pos(request) / sectors_per_page,
					      blk_rq_sectors(request) / sectors_per_page);
	} else if (req_op(request) == REQ_OP_READ) {
		ret = sftl_read_request(sftl, request);
	} else {
		ret = -EOPNOTSUPP;
	}
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	status = errno_to_blk_status(ret);
	blk_mq_end_request(request, status);
	return BLK_STS_OK;
}

/* Reads only: anything else ends here and never reaches the FTL. */
static blk_status_t sftl_view_queue_rq(struct blk_mq_hw_ctx *hctx,
				       const struct blk_mq_queue_data *data)
{
	struct request *request = data->rq;
	struct sftl_view *view = request->q->queuedata;
	struct sftl_disk *sftl = view->parent;
	sector_t capacity = get_capacity(view->disk);
	unsigned int noio_flags;
	int ret;

	if (req_op(request) != REQ_OP_READ) {
		blk_mq_start_request(request);
		ret = req_op(request) == REQ_OP_WRITE ? -EROFS : -EOPNOTSUPP;
		blk_mq_end_request(request, errno_to_blk_status(ret));
		return BLK_STS_OK;
	}
	mutex_lock(&sftl->io_lock);
	noio_flags = memalloc_noio_save();
	blk_mq_start_request(request);
	if (sftl->dead)
		ret = -ENODEV;
	else if (blk_rq_pos(request) > capacity ||
		 blk_rq_sectors(request) > capacity - blk_rq_pos(request))
		ret = -EIO;
	else
		ret = sftl_read_view_request(sftl, request, &view->map);
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	blk_mq_end_request(request, errno_to_blk_status(ret));
	return BLK_STS_OK;
}

static const struct blk_mq_ops sftl_mq_ops = {
	.queue_rq = sftl_queue_rq,
};

static const struct blk_mq_ops sftl_view_mq_ops = {
	.queue_rq = sftl_view_queue_rq,
};

static ssize_t btoc_audit_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gendisk *disk = dev_to_disk(dev);
	struct sftl_disk *s = disk->private_data;
	struct apple_sftl_btoc_audit audit;
	int ret;

	mutex_lock(&s->io_lock);
	ret = s->dead ? -ENODEV : apple_sftl_btoc_audit(s->ftl, &audit);
	if (!ret && audit.flagged) {
		s->writable = false;
		set_disk_ro(disk, true);
	}
	mutex_unlock(&s->io_lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "listed=%u closed=%u flagged=%u\n",
			  audit.listed, audit.closed, audit.flagged);
}
static DEVICE_ATTR_RO(btoc_audit);

static struct attribute *sftl_n42_attrs[] = {
	&dev_attr_btoc_audit.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sftl_n42);

static const struct block_device_operations sftl_block_ops = {
	.owner = THIS_MODULE,
};

/*
 * Read the LwVM header (or its copy in the last page of the first chunk if
 * it fails its CRC, as the partition parser does) and build the view of
 * the partitions the parser skips because they are scattered. NULL when
 * there are none or the header is not usable; the parser reports that.
 */
static struct sftl_view *sftl_view_alloc(struct platform_device *pdev,
					 struct sftl_disk *sftl, u64 media)
{
	struct apple_sftl_lwvm *lwvm;
	struct sftl_view *view;
	unsigned int noio_flags, i;
	u8 *header;
	int ret = -ENOMEM;

	view = kzalloc(sizeof(*view), GFP_KERNEL);
	lwvm = kzalloc(sizeof(*lwvm), GFP_KERNEL);
	header = kmalloc(SFTL_LOGICAL_BYTES, GFP_KERNEL);
	if (!view || !lwvm || !header)
		goto out;
	mutex_lock(&sftl->io_lock);
	noio_flags = memalloc_noio_save();
	ret = apple_sftl_read(sftl->ftl, 0, header);
	if (!ret)
		ret = apple_sftl_lwvm_decode(header, media, lwvm);
	if (ret == -EBADMSG) {
		u32 copy = (1U << (apple_sftl_lwvm_chunk_shift(media) - 12)) - 1;

		ret = apple_sftl_read(sftl->ftl, copy, header);
		if (!ret)
			ret = apple_sftl_lwvm_decode(header, media, lwvm);
	}
	memalloc_noio_restore(noio_flags);
	mutex_unlock(&sftl->io_lock);
	if (ret)
		goto out;
	/* Empty or oversized entries are skipped silently, as by the parser. */
	for (i = 0; i < lwvm->nr_parts; i++)
		if (lwvm->parts[i].error && lwvm->parts[i].error != -EINVAL &&
		    lwvm->parts[i].error != -EFBIG)
			dev_warn(&pdev->dev, "LwVM partition %u \"%s\" has a broken chunk map (%d), not added\n",
				 i + 1, lwvm->parts[i].name, lwvm->parts[i].error);
	if (apple_sftl_lwvm_view(header, lwvm, &view->map))
		goto out;
	ret = -ENOENT;
out:
	if (ret && ret != -ENOENT)
		dev_warn(&pdev->dev, "LwVM header not read (%d), no scattered partitions\n", ret);
	kfree(header);
	kfree(lwvm);
	if (ret) {
		kfree(view);
		return NULL;
	}
	return view;
}

/*
 * Give the scattered LwVM partitions a disk of their own, applesftlNlwvm,
 * whose partitions keep their LwVM number, PARTUUID and name. It is
 * read-only on every medium. On a read-write medium a write through the
 * main disk into one of its chunks leaves its page cache stale, as a write
 * to a whole disk does for a partition. Every failure here leaves the main
 * disk as it is.
 */
static void sftl_add_view(struct platform_device *pdev, struct sftl_disk *sftl,
			  const struct apple_sftl_info *info)
{
	struct queue_limits limits = {
		.logical_block_size = SECTOR_SIZE,
		.physical_block_size = SFTL_LOGICAL_BYTES,
		.max_hw_sectors = 128,
	};
	u64 media = (u64)info->disk_pages * SFTL_LOGICAL_BYTES;
	struct sftl_view *view;
	struct gendisk *disk;
	int ret;

	view = sftl_view_alloc(pdev, sftl, media);
	if (!view)
		return;
	view->parent = sftl;
	ret = blk_mq_alloc_sq_tag_set(&view->tags, &sftl_view_mq_ops, 8,
				      BLK_MQ_F_SHOULD_MERGE | BLK_MQ_F_BLOCKING);
	if (ret)
		goto free_view;
	/* Its reads can wait behind a write of the main disk. */
	view->tags.timeout = sftl->tags.timeout;
	disk = blk_mq_alloc_disk(&view->tags, &limits, view);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto free_tags;
	}
	view->disk = disk;
	/* No major and no minors: dynamic device numbers for it and its partitions. */
	disk->fops = &sftl_block_ops;
	disk->private_data = view;
	snprintf(disk->disk_name, DISK_NAME_LEN, "applesftl%ulwvm", sftl->id);
	set_capacity(disk, media >> SECTOR_SHIFT);
	set_disk_ro(disk, true);
	ret = device_add_disk(&pdev->dev, disk, NULL);
	if (ret)
		goto put_disk;
	sftl->view = view;
	dev_info(&pdev->dev, "%s: %u scattered LwVM partitions, read-only\n",
		 disk->disk_name, view->map.nr_parts);
	return;

put_disk:
	put_disk(disk);
free_tags:
	blk_mq_free_tag_set(&view->tags);
free_view:
	kfree(view);
	dev_warn(&pdev->dev, "scattered LwVM partitions not added: %d\n", ret);
}

/* Before the parent: its reads take the parent's lock, buffer and FTL. */
static void sftl_remove_view(struct sftl_disk *sftl)
{
	struct sftl_view *view = sftl->view;

	if (!view)
		return;
	del_gendisk(view->disk);
	put_disk(view->disk);
	blk_mq_free_tag_set(&view->tags);
	kfree(view);
	sftl->view = NULL;
}
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
static ssize_t install_ctl_read(struct file *file, char __user *out, size_t count,
				loff_t *pos)
{
	struct sftl_disk *disk = file->private_data;
	ssize_t ret;

	mutex_lock(&disk->io_lock);
	ret = simple_read_from_buffer(out, count, pos, disk->ctl_status,
				      strlen(disk->ctl_status));
	mutex_unlock(&disk->io_lock);
	return ret;
}

static ssize_t install_ctl_write(struct file *file, const char __user *in, size_t count,
				 loff_t *pos)
{
	struct sftl_disk *disk = file->private_data;
	struct apple_sftl_checkpoint_report rep = {};
	struct apple_sftl_info info;
	char input[128], *cmd;
	u32 lba = 0, pages = 0;
	bool pad;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(input))
		return -EINVAL;
	if (copy_from_user(input, in, count))
		return -EFAULT;
	if (memchr(input, 0, count))
		return -EINVAL;
	input[count] = 0;
	cmd = strim(input);
	pad = str_has_prefix(cmd, "pad ");
	if (pad) {
		if (kstrtou32(skip_spaces(cmd + 4), 0, &lba))
			return -EINVAL;
	} else if (strcmp(cmd, "checkpoint")) {
		return -EINVAL;
	}

	mutex_lock(&disk->io_lock);
	apple_sftl_get_info(disk->ftl, &info);
	if (disk->dead || !disk->n42_writable || info.read_only)
		ret = -EROFS;
	else if (pad)
		ret = apple_sftl_pad_open_block(disk->ftl, lba, disk->buffer, &pages);
	else if (info.tolerated)
		ret = -EPERM;
	else if (disk->checkpoints >= 8)
		ret = -EMLINK;
	else {
		ret = apple_sftl_write_checkpoint(disk->ftl, &rep);
		if (!ret)
			disk->checkpoints++;
	}
	apple_sftl_get_info(disk->ftl, &info);
	if (pad)
		scnprintf(disk->ctl_status, sizeof(disk->ctl_status),
			  "pad: from %u rewrote %u pages, closed=%d ret=%d\n",
			  lba, pages, !ret || ret == -EALREADY, ret);
	else
		scnprintf(disk->ctl_status, sizeof(disk->ctl_status),
			  "checkpoint: ret=%d ctx %u -> %u records=%u pages=%u runs=%u reconciled closed=%u open=%u ckpt %llu -> %llu (#%u this boot)\n",
			  ret, rep.old_ctx, rep.new_ctx, rep.nr_records, rep.nr_pages,
			  rep.nr_runs, rep.reconciled_closed, rep.reconciled_open,
			  rep.old_ckpt_seq, rep.new_ckpt_seq, disk->checkpoints);
	{
		size_t len = strlen(disk->ctl_status);

		scnprintf(disk->ctl_status + len, sizeof(disk->ctl_status) - len,
			  "RESULT: %s (%s %d) seq=%llu ckpt=%llu\n",
			  ret ? "FAIL" : "PASS", pad ? "pad" : "checkpoint", ret,
			  info.sequence, info.checkpoint_sequence);
	}
	mutex_unlock(&disk->io_lock);
	return ret ? ret : count;
}

static const struct file_operations install_ctl_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = install_ctl_read,
	.write = install_ctl_write,
	.llseek = default_llseek,
};

/*
 * N42 write tests: the block device is writable, and the SFTL hard LBA
 * fence is every Linux or XBOOTLDR LwVM entry inside the install windows,
 * chunks 144..179 and 372..952 (the rung-4 test partition, Orchard's boot
 * and root). None yet: the fence stays empty and every write fails. Torn
 * blocks would be evacuated outside the fence, so they keep the disk
 * read-only. With the rung-5 reclaim test the writer reuses blank
 * dirty-free blocks and leaves the native clean pool to iOS.
 */
static bool sftl_n42_fs_writable(struct platform_device *pdev, struct sftl_disk *sftl,
				 const struct apple_sftl_info *info)
{
	struct apple_sftl_inspect *insp;
	struct apple_sftl_lwvm *lw;
	u8 *header;
	u32 ranges[N42_INSTALL_MAX_RANGES][2], slots[N42_INSTALL_MAX_RANGES], nr = 0, i;
	bool ok = false;
	int ret;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	lw = kvzalloc(sizeof(*lw), GFP_KERNEL);
	header = kmalloc(APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	if (!insp || !lw || !header)
		goto out;
	if (apple_sftl_inspect(sftl->ftl, 0, insp, NULL) || (insp->nr_torn && !insp->torn_in_place) ||
	    insp->vfl_degraded || insp->context_degraded) {
		dev_warn(&pdev->dev, "N42: torn or degraded media, read-only\n");
		goto out;
	}
	ok = true;
	ret = apple_sftl_read(sftl->ftl, N42_LWVM_PRIMARY_LBA, header);
	if (!ret)
		ret = n42_lwvm_install_ranges(header, (u64)info->disk_pages * SFTL_LOGICAL_BYTES,
					      lw, ranges, slots, &nr);
	if (ret) {
		apple_sftl_set_write_fence(sftl->ftl, 0, 0);
		dev_info(&pdev->dev, "N42: no Linux LwVM entry in chunks 144..179 or 372..952 (%d), write fence empty\n",
			 ret);
		goto out;
	}
	apple_sftl_set_write_fences(sftl->ftl, (const u32 (*)[2])ranges, nr);
	for (i = 0; i < nr; i++)
		dev_info(&pdev->dev, "N42: write fence [%u,%u) = LwVM partition %u\n",
			 ranges[i][0], ranges[i][1], slots[i]);
	ret = apple_sftl_set_reuse_dirty(sftl->ftl, true);
	dev_info(&pdev->dev, "N42: dirty-free reuse %s (%d)\n", ret ? "off" : "on", ret);
out:
	kfree(header);
	kvfree(lw);
	kvfree(insp);
	return ok;
}
#endif

static int sftl_disk_probe(struct platform_device *pdev)
{
	struct queue_limits limits = {
		.logical_block_size = SECTOR_SIZE,
		.physical_block_size = SFTL_LOGICAL_BYTES,
	};
	struct apple_ppn *provider = dev_get_platdata(&pdev->dev);
	struct apple_sftl_info info;
	struct sftl_disk *sftl;
	struct gendisk *disk;
	int ret, id;

	if (!provider || !provider->ops || !provider->ops->read_page)
		return -EINVAL;
	/* A read-only disk also needs its recovered map to stay current. */
	if (provider->access) {
		ret = apple_ppn_claim_sftl(provider->access);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(&pdev->dev, apple_ppn_release_sftl,
					       provider->access);
		if (ret)
			return ret;
	}
	sftl = kzalloc(sizeof(*sftl), GFP_KERNEL);
	if (!sftl)
		return -ENOMEM;
	mutex_init(&sftl->io_lock);
	sftl->provider = provider;
	/* The provider accepts virtually contiguous page data. */
	sftl->buffer = kvmalloc(APPLE_SFTL_WRITE_MAX * SFTL_LOGICAL_BYTES, GFP_KERNEL);
	if (!sftl->buffer) {
		ret = -ENOMEM;
		goto free_state;
	}
	ret = apple_sftl_load_disk(provider, &sftl->ftl);
	if (ret)
		goto free_buffer;
	apple_sftl_get_info(sftl->ftl, &info);
	if (!info.disk_pages || info.disk_pages > info.logical_pages) {
		ret = -EINVAL;
		goto free_ftl;
	}
	/* Appending continues the journal; it must end where the map does. */
	sftl->writable = provider->ops->program_page && !info.read_only &&
			 info.sequence == info.journal_sequence;
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
	if (info.n42_install && sftl->writable)
		sftl->writable = sftl_n42_fs_writable(pdev, sftl, &info);
#endif
	if (info.read_only)
		dev_warn(&pdev->dev, "incomplete metadata publication, read-only\n");
	else if (provider->ops->program_page && !sftl->writable &&
		 !(IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) && info.n42_install))
		dev_warn(&pdev->dev, "journal ends before the allocation floor, read-only\n");
	if (sftl->writable)
		limits.features |= BLK_FEAT_FUA;
	id = ida_alloc_range(&sftl_disk_ids, 0, MINORMASK / SFTL_DISK_MINORS,
			     GFP_KERNEL);
	if (id < 0) {
		ret = id;
		goto free_ftl;
	}
	sftl->id = id;
	ret = blk_mq_alloc_sq_tag_set(&sftl->tags, &sftl_mq_ops, 8,
				      BLK_MQ_F_SHOULD_MERGE | BLK_MQ_F_BLOCKING);
	if (ret)
		goto free_id;
	/* First use verifies every page in a candidate block. Leave time for
	 * the bounded 500-second scan and synchronous data/footer programs.
	 */
	if (sftl->writable)
		sftl->tags.timeout = SFTL_IO_TIMEOUT;
	sftl->n42_writable = sftl->writable && info.n42_install &&
			     IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE);
	sftl_set_limits(&limits, sftl->n42_writable);
	disk = blk_mq_alloc_disk(&sftl->tags, &limits, sftl);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto free_tags;
	}
	sftl->disk = disk;
	disk->major = sftl_major;
	disk->first_minor = id * SFTL_DISK_MINORS;
	disk->minors = SFTL_DISK_MINORS;
	disk->fops = &sftl_block_ops;
	disk->private_data = sftl;
	snprintf(disk->disk_name, DISK_NAME_LEN, "applesftl%d", id);
	set_capacity(disk, (sector_t)info.disk_pages * (SFTL_LOGICAL_BYTES / SECTOR_SIZE));
	set_disk_ro(disk, !sftl->writable);
	platform_set_drvdata(pdev, sftl);
	ret = device_add_disk(&pdev->dev, disk, info.n42_install ? sftl_n42_groups : NULL);
	if (ret)
		goto put_disk;
	dev_info(&pdev->dev, "%s: %s, %u logical pages, sequence %llu\n",
		 disk->disk_name, sftl->writable ? "read-write" : "read-only",
		 info.disk_pages, info.sequence);
	if (sftl->writable)
		apple_sftl_start_gc(sftl->ftl, &sftl->io_lock);
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
	if (info.n42_install) {
		sftl->ctl_dir = debugfs_create_dir("n42_sftl", NULL);
		debugfs_create_file("install_ctl", 0600, sftl->ctl_dir, sftl, &install_ctl_fops);
	}
#endif
	sftl_add_view(pdev, sftl, &info);
	return 0;

put_disk:
	platform_set_drvdata(pdev, NULL);
	put_disk(disk);
free_tags:
	blk_mq_free_tag_set(&sftl->tags);
free_id:
	ida_free(&sftl_disk_ids, sftl->id);
free_ftl:
	apple_sftl_free(sftl->ftl);
free_buffer:
	kvfree(sftl->buffer);
free_state:
	kfree(sftl);
	return ret;
}

static void sftl_disk_remove(struct platform_device *pdev)
{
	struct sftl_disk *sftl = platform_get_drvdata(pdev);

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE)
	debugfs_remove_recursive(sftl->ctl_dir);
#endif
	mutex_lock(&sftl->io_lock);
	sftl->dead = true;
	mutex_unlock(&sftl->io_lock);
	sftl_remove_view(sftl);
	/* del_gendisk freezes and drains the queue before the provider is freed. */
	del_gendisk(sftl->disk);
	put_disk(sftl->disk);
	blk_mq_free_tag_set(&sftl->tags);
	ida_free(&sftl_disk_ids, sftl->id);
	apple_sftl_free(sftl->ftl);
	kvfree(sftl->buffer);
	kfree(sftl);
}



static struct platform_driver sftl_driver = {
	.probe = sftl_disk_probe,
	.remove = sftl_disk_remove,
	.driver = {
		.name = SFTL_BLOCK_NAME,
	},
};

static int __init sftl_init(void)
{
	int ret;

	sftl_major = register_blkdev(0, SFTL_BLOCK_NAME);
	if (sftl_major < 0)
		return sftl_major;
	ret = platform_driver_register(&sftl_driver);
	if (ret)
		unregister_blkdev(sftl_major, SFTL_BLOCK_NAME);
	return ret;
}
module_init(sftl_init);

static void __exit sftl_exit(void)
{
	platform_driver_unregister(&sftl_driver);
	unregister_blkdev(sftl_major, SFTL_BLOCK_NAME);
	ida_destroy(&sftl_disk_ids);
}
module_exit(sftl_exit);

MODULE_DESCRIPTION("Apple VFL/SwissPPNFTL block driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" SFTL_BLOCK_NAME);
