/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_APPLE_ANS_H
#define _LINUX_APPLE_ANS_H

#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;

#define APPLE_ANS_NVMMU_MAX_REQS	36
/*
 * Request slots after the normal ones, for reads that the NVMMU decrypts and
 * writes that it encrypts with a key from the request. Normal I/O never uses
 * them, so that it can't inherit what the NVMMU may have cached of a key.
 */
#define APPLE_ANS_NVMMU_CRYPT_TAGS	2
#define APPLE_ANS_NVMMU_TAGS \
	(APPLE_ANS_NVMMU_MAX_REQS + APPLE_ANS_NVMMU_CRYPT_TAGS)
#define APPLE_ANS_NVMMU_MAX_PAGES	256
#define APPLE_ANS_NVMMU_PAGE_SIZE	4096

/**
 * struct apple_ans_crypt - key of a request that the NVMMU decrypts or encrypts
 * @iv: IV of the first 4 KiB page; the NVMMU counts up from it
 * @key: the key as the SEP wrapped it (64 bytes) or a raw key (32 bytes)
 * @key_len: bytes of @key in use
 * @wrapped: @key is SEP wrapped
 * @write: the request is a write, which the NVMMU encrypts
 */
struct apple_ans_crypt {
	u64 iv;
	u8 key[64];
	u8 key_len;
	bool wrapped;
	bool write;
};

/*
 * Map @npages pages for FlatDMA request @tag, or retire the tag if @npages is
 * zero. @to_memory: the controller writes the pages (an NVMe read).
 *
 * apple_ans_nvmmu_map_crypt() also takes the tags from
 * APPLE_ANS_NVMMU_MAX_REQS on, which are the only ones that may carry a
 * @crypt. With a @crypt, @to_memory must be the opposite of @crypt->write;
 * without one, those tags only read. apple_ans_nvmmu_crypt_status() is
 * -EIO once the NVMMU has reported an error, after which it maps no @crypt
 * any more.
 */
#if IS_REACHABLE(CONFIG_PCIE_APPLE_H9P)
int apple_ans_nvmmu_map(struct device *dev, unsigned int tag,
			const u64 *pages, unsigned int npages,
			bool to_memory, dma_addr_t *iova);
int apple_ans_nvmmu_map_crypt(struct device *dev, unsigned int tag,
			      const u64 *pages, unsigned int npages,
			      bool to_memory,
			      const struct apple_ans_crypt *crypt,
			      dma_addr_t *iova);
int apple_ans_nvmmu_crypt_status(struct device *dev);
/*
 * System sleep, in which the storage port loses power.
 * apple_ans_nvmmu_drain(): no request is mapped and the NVMMU has no
 * invalidation left to do. apple_ans_stopped(): the controller is disabled
 * and off the bus and its translations are retired, so the host may power
 * the port off.
 */
int apple_ans_nvmmu_drain(struct device *dev);
int apple_ans_stopped(struct device *dev);
#else
static inline int apple_ans_nvmmu_drain(struct device *dev)
{
	return -ENODEV;
}

static inline int apple_ans_stopped(struct device *dev)
{
	return -ENODEV;
}

static inline int apple_ans_nvmmu_map(struct device *dev, unsigned int tag,
				      const u64 *pages, unsigned int npages,
				      bool to_memory, dma_addr_t *iova)
{
	return -EOPNOTSUPP;
}

static inline int
apple_ans_nvmmu_map_crypt(struct device *dev, unsigned int tag,
			  const u64 *pages, unsigned int npages,
			  bool to_memory, const struct apple_ans_crypt *crypt,
			  dma_addr_t *iova)
{
	return -EOPNOTSUPP;
}

static inline int apple_ans_nvmmu_crypt_status(struct device *dev)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_APPLE_ANS_H */
