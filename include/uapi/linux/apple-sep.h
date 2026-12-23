/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note OR MIT */
/* Copyright 2026 Dj */
/*
 * Userspace interface for the SEP biometric device.
 *
 * The enclave does the matching. Nothing biometric crosses this interface: only
 * an operation, a stage, a status, an opaque identity UUID, and an opaque host
 * label userspace chooses.
 */

#ifndef _UAPI_LINUX_APPLE_SEP_H
#define _UAPI_LINUX_APPLE_SEP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define SEP_BIO_IFACE_VERSION  4

#define SEP_BIO_UUID_LEN       16
#define SEP_BIO_LABEL_LEN      128
#define SEP_BIO_NONCE_LEN      32
#define SEP_BIO_TOKEN_LEN      32
#define SEP_BIO_MAX_IDENTITIES 32
#define SEP_BIO_CHALLENGE_LEN  32
#define SEP_BIO_ATTEST_PUB_LEN 65
#define SEP_BIO_ATTEST_SIG_MAX 72

enum {
	SEP_BIO_STATE_IDLE     = 0,
	SEP_BIO_STATE_PENDING  = 1,
	SEP_BIO_STATE_PROGRESS = 2,
	SEP_BIO_STATE_DONE     = 3,
	SEP_BIO_STATE_FAILED   = 4,
};

enum {
	SEP_BIO_NO_MATCH = 0,
	SEP_BIO_MATCH    = 1,
	SEP_BIO_NOT_COMPARED = 2,
};

struct sep_bio_identity {
	__u8 uuid[SEP_BIO_UUID_LEN];
	__u8 label[SEP_BIO_LABEL_LEN];
};

struct sep_bio_info {
	__u32 version;
	__u32 sensor_present;
	__u32 enrolled;
	__u32 capacity; /* usable slots in this SEP user context, not ABI list size */
	__u32 enroll_stages;
	__u32 reserved[3];
};

/* reserved[0] flags; reserved[1] is a live SEP identity count only when valid. */
#define SEP_BIO_INFO_LIVE_COUNT_VALID 1u
/* Enrol and delete are refused: the templates belong to another system. */
#define SEP_BIO_INFO_ENROL_UNSUPPORTED 2u

struct sep_bio_list {
	__u32 count;
	__u32 reserved;
	struct sep_bio_identity id[SEP_BIO_MAX_IDENTITIES];
};

struct sep_bio_enrol_start {
	__u32 flags;
	__u32 reserved;
	__u8  label[SEP_BIO_LABEL_LEN];
};

#define SEP_BIO_GUIDANCE_NONE          0
#define SEP_BIO_GUIDANCE_PLACE         1
#define SEP_BIO_GUIDANCE_LIFT_AND_MOVE 2
#define SEP_BIO_GUIDANCE_HOLD_STILL    3

struct sep_bio_enrol_poll {
	__u32 state;
	__u32 stage;
	__u32 stages_total;
	__u32 status;
	__u8  uuid[SEP_BIO_UUID_LEN];
	__u32 guidance;
	__u32 progress_percent;
};

struct sep_bio_verify_start {
	__u32 flags;
	__u32 reserved;
	__u8  nonce[SEP_BIO_NONCE_LEN];
};

struct sep_bio_verify_poll {
	__u32 state;
	__u32 result;
	__u32 status;
	__u32 guidance; /* SEP_BIO_GUIDANCE_*; status only, no capture side effect */
	__u8  uuid[SEP_BIO_UUID_LEN];
	__u8  token[SEP_BIO_TOKEN_LEN];  /* single use, bound to the nonce */
	__u64 deadline_ns;      /* CLOCK_MONOTONIC; past this the token is void */
};

struct sep_bio_delete {
	__u8 uuid[SEP_BIO_UUID_LEN];
};

/*
 * Device attestation of key possession: the enclave signs 'challenge' with the
 * machine ref-key (ECDSA-P256 over the challenge as the pre-computed digest) and
 * returns the DER signature and public point. The private key never leaves the
 * enclave.
 */
struct sep_bio_attest {
	__u32 sig_len;                              /* out: DER signature length */
	__u8  challenge[SEP_BIO_CHALLENGE_LEN];  /* in */
	__u8  public_key[SEP_BIO_ATTEST_PUB_LEN]; /* out: P-256 point, 04||X||Y */
	__u8  signature[SEP_BIO_ATTEST_SIG_MAX]; /* out: DER SEQUENCE{r,s} */
	__u8  reserved[3];
};

#define SEP_BIO_IOC_MAGIC 0xB1

#define SEP_BIO_GET_INFO     _IOR(SEP_BIO_IOC_MAGIC, 0x01, struct sep_bio_info)
#define SEP_BIO_LIST         _IOR(SEP_BIO_IOC_MAGIC, 0x02, struct sep_bio_list)
#define SEP_BIO_ENROL_START  _IOW(SEP_BIO_IOC_MAGIC, 0x03, struct sep_bio_enrol_start)
#define SEP_BIO_ENROL_POLL   _IOR(SEP_BIO_IOC_MAGIC, 0x04, struct sep_bio_enrol_poll)
#define SEP_BIO_VERIFY_START _IOW(SEP_BIO_IOC_MAGIC, 0x05, struct sep_bio_verify_start)
#define SEP_BIO_VERIFY_POLL  _IOR(SEP_BIO_IOC_MAGIC, 0x06, struct sep_bio_verify_poll)
#define SEP_BIO_CANCEL       _IO(SEP_BIO_IOC_MAGIC, 0x07)
#define SEP_BIO_DELETE       _IOW(SEP_BIO_IOC_MAGIC, 0x08, struct sep_bio_delete)
#define SEP_BIO_DELETE_ALL   _IO(SEP_BIO_IOC_MAGIC, 0x09)
#define SEP_BIO_ATTEST       _IOWR(SEP_BIO_IOC_MAGIC, 0x0a, struct sep_bio_attest)

/* A9 extension. The fixed-width pointer keeps a 64 KiB blob out of _IOC_SIZE. */
#define SEP_BIO_A9_BLOB_MAX    65536U
/* A catacomb to load may be one that iOS saved, with five fingers. */
#define SEP_BIO_A9_LOAD_MAX    131072U
/* The token that the keystore gives for the passcode of a keybag. */
#define SEP_BIO_A9_AUTH_TOKEN_LEN 16
#define SEP_BIO_A9_USER        0U
#define SEP_BIO_A9_GLOBAL      1U
#define SEP_BIO_A9_CAPACITY    3U
/* Identities of one user in the SEP: the enclave holds five templates. */
#define SEP_BIO_A9_CAPACITY5   5U

struct sep_bio_a9_blob {
	__u32 kind;		/* PREPARE selector, zero for LOAD */
	__u32 length;		/* output on PREPARE, input on LOAD (up to LOAD_MAX) */
	__aligned_u64 data;	/* userspace buffer, BLOB_MAX bytes for PREPARE */
};

struct sep_bio_a9_enrol_start {
	__u32 flags;
	__u32 reserved;
	__u8  label[SEP_BIO_LABEL_LEN];
	__u8  token[SEP_BIO_A9_AUTH_TOKEN_LEN];
};

struct sep_bio_a9_identities {
	__u32 count;
	__u32 reserved;
	struct sep_bio_identity id[SEP_BIO_A9_CAPACITY];
};

/*
 * The table of a catacomb that iOS saved, which may hold five fingers.  The
 * ioctls of the three-slot table above keep working for a table of at most
 * three identities; its GET fails with EOVERFLOW for more.
 */
struct sep_bio_a9_identities5 {
	__u32 count;
	__u32 reserved;
	struct sep_bio_identity id[SEP_BIO_A9_CAPACITY5];
};

#define SEP_BIO_A9_CATACOMB_PREPARE _IOWR(SEP_BIO_IOC_MAGIC, 0x40, struct sep_bio_a9_blob)
#define SEP_BIO_A9_CATACOMB_CONFIRM _IOW(SEP_BIO_IOC_MAGIC, 0x41, __u32)
#define SEP_BIO_A9_CATACOMB_LOAD    _IOW(SEP_BIO_IOC_MAGIC, 0x42, struct sep_bio_a9_blob)
#define SEP_BIO_A9_IDENTITIES_GET   _IOR(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities)
#define SEP_BIO_A9_IDENTITIES_SET   _IOW(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities)
#define SEP_BIO_A9_IDENTITIES_GET5  _IOR(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities5)
#define SEP_BIO_A9_IDENTITIES_SET5  _IOW(SEP_BIO_IOC_MAGIC, 0x43, struct sep_bio_a9_identities5)
/*
 * Shared mode only, CAP_SYS_ADMIN: 1 lets this open file delete identities
 * and save the catacomb so that the caller can write the two files of iOS;
 * 0 or closing the file ends it.  The order is fixed and anything else gets
 * EBADFD: DELETE (one or more), PREPARE user, CONFIRM user, PREPARE global,
 * CONFIRM global.  The last one ends it and is refused with EROFS when the
 * store of iOS can no longer be written.  Enrolling and DELETE_ALL stay
 * refused.  ENXIO outside shared mode, EROFS without a writable store.
 *
 * 2 is the same for one enrolment: DELETE (none or more), A9_ENROL_START
 * until its poll reports that it is done, then the two PREPAREs and CONFIRMs
 * as above.  Here the first request that fails, or an enrolment that does,
 * ends the mode; EBUSY alone, after which nothing was sent, does not.
 */
#define SEP_BIO_A9_SHARED_WRITEBACK _IOW(SEP_BIO_IOC_MAGIC, 0x44, __u32)
/*
 * ENROL_START for the fingers of iOS, whose keybag has a passcode: the token
 * is what the keystore gave for it.  Only at its step of
 * SEP_BIO_A9_SHARED_WRITEBACK 2 (EPERM without, EBADFD out of order), with
 * both catacombs of iOS loaded and a finger in them (ENODATA).  ENXIO outside
 * shared mode.  ENROL_POLL and CANCEL work as for ENROL_START.
 */
#define SEP_BIO_A9_ENROL_START \
	_IOW(SEP_BIO_IOC_MAGIC, 0x45, struct sep_bio_a9_enrol_start)
/*
 * CATACOMB_PREPARE into a buffer of 'length' bytes, BLOB_MAX to LOAD_MAX:
 * a catacomb with more than three used fingers is longer than BLOB_MAX.
 */
#define SEP_BIO_A9_CATACOMB_PREPARE_SIZED \
	_IOWR(SEP_BIO_IOC_MAGIC, 0x46, struct sep_bio_a9_blob)

/*
 * Userspace control interface for the Apple A8/A9/A10 Secure Enclave
 * (/dev/sep-a9). All operations require CAP_SYS_RAWIO.
 *
 * The sepOS image is loaded by the kernel via the standard firmware loader
 * ("apple/sep/sepos.img4") during SEP_A9_BOOT.
 */

#define SEP_A9_IFACE_VERSION   1U
#define SEP_A9_IOC_MAGIC       0xB2

#define SEP_A9_MAX_ENDPOINTS   32U
#define SEP_A9_ART_MAX         4096U
#define SEP_A9_IM4M_MAX        16384U
#define SEP_A9_SKS_MAX         65536U
#define SEP_A9_XART_STORE_MAX  (1024U * 1024U)
#define SEP_A9_NO_IOS_CONFIRM  "this-device-has-no-ios"
#define SEP_A9_NO_IOS_LEN      22U

/* struct sep_a9_status.flags */
#define SEP_A9_ST_RUNNING           (1U << 0)
#define SEP_A9_ST_BOOT_ATTEMPTED    (1U << 1)
#define SEP_A9_ST_BOOT_OK           (1U << 2)
#define SEP_A9_ST_SBIO_READY        (1U << 3)
#define SEP_A9_ST_XART_NO_IOS       (1U << 4)
#define SEP_A9_ST_ARTS_MANIFEST_OK  (1U << 5)
#define SEP_A9_ST_ARTS_LOADED       (1U << 6)
#define SEP_A9_ST_SAVE_PENDING      (1U << 7)
#define SEP_A9_ST_SAVE_ABORTED      (1U << 8)
#define SEP_A9_ST_SAVE_OVERFLOW     (1U << 9)
#define SEP_A9_ST_SAVE_VALID        (1U << 10)
#define SEP_A9_ST_SAVE_EXPORTED     (1U << 11)
#define SEP_A9_ST_SAVE_REPLY_SENT   (1U << 12)
#define SEP_A9_ST_SAVE_REPLY_TRIED  (1U << 13)
/* This boot serves the anti-replay store of an installed iOS. */
#define SEP_A9_ST_XART_SHARED       (1U << 14)
/* That store is also written; cleared when a write error ends the writing. */
#define SEP_A9_ST_XART_SHARED_RW    (1U << 15)
/*
 * sepOS was told that a record was not saved.  For the rest of the boot
 * every request to a service of sepOS fails with EPERM: a further request
 * could make sepOS replace the record of iOS.  Reboot to leave the state.
 */
#define SEP_A9_ST_XART_SAVE_REFUSED (1U << 16)
/* The xART responder answers sepOS: capability given and not stopped. */
#define SEP_A9_ST_XART_SERVING      (1U << 17)

struct sep_a9_status {
	__u32 version;
	__u32 flags;
	__s32 boot_result;
	__u32 endpoint_count;
	__u32 save_count;
	__u32 save_stored;
	__u32 save_faults;
	__u32 save_der_len;
	__u32 save_raw_len;
	__s32 save_reply_ret;
	__u32 reserved[6];
};

struct sep_a9_endpoint_info {
	__u32 ep;
	__u8  name[4];
	__u32 published;
	__u32 reserved;
};

struct sep_a9_endpoints {
	__u32 count;
	__u32 reserved;
	struct sep_a9_endpoint_info ep[SEP_A9_MAX_ENDPOINTS];
};

struct sep_a9_boot {
	__u32 art_len;
	__u32 flags;
	__aligned_u64 art_data;
};

/*
 * struct sep_a9_blob.flags for SEP_A9_ARTS_INIT.  Without a flag the call
 * sends the ticket and then loads the ART that SEP_A9_BOOT was given, and
 * fails with ENODATA after an accepted ticket when none was given.  With
 * SEP_A9_ARTS_MANIFEST_ONLY it sends the ticket alone and returns its
 * verdict: 0 when sepOS accepted it.  That is the request for a boot
 * without an ART, where sepOS loads its record through the xART store.  A
 * second call with the flag returns EALREADY.
 */
#define SEP_A9_ARTS_MANIFEST_ONLY (1U << 0)

struct sep_a9_blob {
	__u32 length;
	__u32 flags;
	__aligned_u64 data;
};

struct sep_a9_no_ios {
	__u8 confirm[SEP_A9_NO_IOS_LEN];
	__u8 reserved[2];
};

struct sep_a9_sks_xfer {
	__u32 tag;
	__u32 in_len;
	__u32 out_len;		/* in: out_data capacity; out: actual reply len */
	__s32 result;		/* out: 0 on success (errors returned via errno) */
	__u64 reply_msg;	/* out: 64-bit SEP mailbox reply word */
	__aligned_u64 in_data;
	__aligned_u64 out_data;
};

struct sep_a9_art_save {
	__u32 generation;	/* out: SAVE request counter */
	__u32 stored;		/* out: number of 16384-byte SAVE slots */
	__u32 der_len;		/* out: validated DER length of newest slot */
	__u32 raw_len;		/* out: raw length of newest slot */
	__u32 valid;		/* out: 1 if newest slot has valid DER */
	__u32 data_len;		/* in: buffer capacity; out: bytes written */
	__aligned_u64 data;
};

enum {
	SEP_A9_ART_REPLY_SAVED  = 1,
	SEP_A9_ART_REPLY_REJECT = 2,
	SEP_A9_ART_REPLY_ABORT  = 3,
};

struct sep_a9_art_reply {
	__u32 action;
	__u32 generation;	/* > 0 for SAVED; optional expected gen for ABORT */
};

struct sep_a9_xart_start {
	__u32 tag;
	__u32 flags;
	__u64 cap_query;	/* optional pre-captured capability query (0 = kernel-captured) */
};

/*
 * SEP_A9_XART_SHARED_SELECT: serve sepOS the anti-replay store of the iOS
 * that is installed on this device, in place of a Linux-owned one.  @path
 * names the block device, @start_sector (512-byte units from the start of
 * that device) and @bytes the one extent of iOS's gigalocker file on it.
 * A9 and A10 only: EOPNOTSUPP on A8.
 * The store is chosen once per boot: EALREADY for a second call, EBUSY once
 * SEP_A9_SET_NO_IOS or a Linux-owned store is in use, EUCLEAN when the store
 * is not one that iOS would accept unchanged.  With SEP_A9_XART_SHARED_RW
 * the device is claimed exclusively and the records that sepOS saves are
 * written to the file, each read back and flushed before sepOS is answered;
 * that needs a writable partition with 4 KiB logical blocks and a write
 * cache (EROFS, EINVAL, EOPNOTSUPP otherwise).  SEP_A9_XART_START then gives
 * sepOS the capability; SEP_A9_SET_NO_IOS and SEP_A9_XART_STORE_LOAD are
 * refused for the rest of the boot.
 */
#define SEP_A9_XART_PATH_LEN    64U
#define SEP_A9_XART_SHARED_RW   (1U << 0)	/* flags: also write the store */

struct sep_a9_xart_shared {
	__u32 flags;
	__u32 reserved;
	__aligned_u64 start_sector;
	__aligned_u64 bytes;
	char  path[SEP_A9_XART_PATH_LEN];	/* NUL-terminated */
};

/*
 * SEP_A9_XART_GET_INFO: the anti-replay store of this boot.  Read-only: it
 * changes nothing and sends nothing to sepOS.
 *
 * @size is the size of the structure the kernel filled; a later kernel may
 * use the reserved words, never move a field.
 *
 * @cap_tag and @cap_ep are valid with SEP_A9_XART_INFO_CAP_QUERY: sepOS has
 * asked for storage once and the kernel holds that query; @cap_tag is the
 * tag to give to SEP_A9_XART_START.  The flag goes away when the query was
 * answered.  SEP_A9_XART_INFO_CAP_AMBIGUOUS: more than one query was seen
 * and SEP_A9_XART_START will refuse.
 *
 * The counters are those of the store of iOS (zero in the other modes).
 * @writes counts records written to the store, @wipes the old copies erased
 * after a write, @deletes lockers removed and @deletes_absent removals of a
 * locker that was not there.  While all four keep their values nothing has
 * been changed in the store of iOS.
 */
enum {
	SEP_A9_XART_MODE_NONE      = 0,	/* no store: sepOS gets capability 0 */
	SEP_A9_XART_MODE_LINUX     = 1,	/* SEP_A9_SET_NO_IOS: a store Linux owns */
	SEP_A9_XART_MODE_SHARED_RO = 2,	/* the store of iOS, not written */
	SEP_A9_XART_MODE_SHARED_RW = 3,	/* the store of iOS, written */
};

enum {
	SEP_A9_XART_STATE_IDLE    = 0,	/* SEP_A9_XART_START has not run */
	SEP_A9_XART_STATE_SERVING = 1,	/* capability given, requests answered */
	SEP_A9_XART_STATE_STOPPED = 2,	/* stopped for this boot */
};

#define SEP_A9_XART_INFO_SAVE_REFUSED  (1U << 0)	/* as SEP_A9_ST_XART_SAVE_REFUSED */
#define SEP_A9_XART_INFO_DEMOTED       (1U << 1)	/* a write error ended the writing */
#define SEP_A9_XART_INFO_CAP_QUERY     (1U << 2)	/* cap_tag and cap_ep are valid */
#define SEP_A9_XART_INFO_CAP_AMBIGUOUS (1U << 3)
#define SEP_A9_XART_INFO_WRITE_CACHE   (1U << 4)	/* the device has a write cache */
#define SEP_A9_XART_INFO_FUA           (1U << 5)	/* the device takes FUA writes */

struct sep_a9_xart_info {
	__u32 size;
	__u32 mode;		/* SEP_A9_XART_MODE_* */
	__u32 state;		/* SEP_A9_XART_STATE_* */
	__u32 flags;		/* SEP_A9_XART_INFO_* */
	__u32 cap_tag;
	__u32 cap_ep;
	__u32 slots;		/* slots of the store of iOS */
	__u32 used;		/* of them in use */
	__aligned_u64 max_generation;
	__u32 gets_served;
	__u32 refused_saves;
	__u32 writes;
	__u32 wipes;
	__u32 deletes;
	__u32 deletes_absent;
	__u32 write_errors;
	__u32 flush_errors;
	__u32 verify_errors;
	__u32 crc_refused;
	__u32 reserved[10];
};

#define SEP_A9_GET_STATUS       _IOR(SEP_A9_IOC_MAGIC, 0x01, struct sep_a9_status)
#define SEP_A9_GET_ENDPOINTS    _IOR(SEP_A9_IOC_MAGIC, 0x02, struct sep_a9_endpoints)
#define SEP_A9_BOOT             _IOW(SEP_A9_IOC_MAGIC, 0x03, struct sep_a9_boot)
#define SEP_A9_START            _IO(SEP_A9_IOC_MAGIC,  0x04)
#define SEP_A9_ARTS_INIT        _IOW(SEP_A9_IOC_MAGIC, 0x05, struct sep_a9_blob)
#define SEP_A9_SBIO_INIT        _IO(SEP_A9_IOC_MAGIC,  0x06)
#define SEP_A9_SET_NO_IOS       _IOW(SEP_A9_IOC_MAGIC, 0x07, struct sep_a9_no_ios)
#define SEP_A9_SKS_XFER         _IOWR(SEP_A9_IOC_MAGIC, 0x08, struct sep_a9_sks_xfer)
#define SEP_A9_ART_SAVE_READ    _IOWR(SEP_A9_IOC_MAGIC, 0x09, struct sep_a9_art_save)
#define SEP_A9_ART_SAVE_REPLY   _IOW(SEP_A9_IOC_MAGIC, 0x0a, struct sep_a9_art_reply)
#define SEP_A9_XART_START       _IOW(SEP_A9_IOC_MAGIC, 0x0b, struct sep_a9_xart_start)
#define SEP_A9_XART_STORE_LOAD  _IOW(SEP_A9_IOC_MAGIC, 0x0c, struct sep_a9_blob)
#define SEP_A9_XART_STORE_SAVE  _IOWR(SEP_A9_IOC_MAGIC, 0x0d, struct sep_a9_blob)
#define SEP_A9_XART_SHARED_SELECT _IOW(SEP_A9_IOC_MAGIC, 0x0e, struct sep_a9_xart_shared)
#define SEP_A9_XART_GET_INFO      _IOR(SEP_A9_IOC_MAGIC, 0x0f, struct sep_a9_xart_info)

#endif /* _UAPI_LINUX_APPLE_SEP_H */
