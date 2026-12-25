/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SEP_A9_INTERNAL_H
#define _APPLE_SEP_A9_INTERNAL_H

#include <linux/types.h>
#include <linux/wait.h>
#include <uapi/linux/apple-sep.h>

/*
 * In-kernel SBIO bridge used by the A9 Mesa sensor driver.  The caller never
 * sees endpoint IDs, OOL buffers or mailbox tags: those remain owned by
 * sep-a9 and the same cfg_lock/GenericTransfer engine as debugfs xfer.
 */
/* True once userspace wrote "this-device-has-no-ios" to xart-no-ios. */
bool apple_sep_a9_no_ios_consented(void);

int apple_sep_a9_sbio_transfer(u8 command, const void *input, size_t input_len,
			       void *output, size_t output_capacity,
			       size_t *output_len, u32 *sep_status);
int apple_sep_a9_sbio_transfer_ex(u8 command, const void *input,
				  size_t input_len, void *output,
				  size_t output_capacity, size_t *output_len,
				  u32 *sep_status, bool *submitted);

/*
 * One unsolicited SBIO service word.  The SEP transport owns the queue; Mesa
 * may pop it only from process context, after SBIO has been selected.  There
 * is no payload pointer: the service word itself carries the complete event.
 * Only consume a tag whose bit is set in accepted_tags. Both readiness
 * queries (check_notifications) and active reads discard malformed or
 * unrecognized head notifications with a rate-limited warning and continue,
 * so unexpected words cannot wedge the biometric service. Readiness queries
 * are non-blocking and return -EBUSY if a lock or pending ART SAVE would block.
 */
/* Tag 4 is recognised only as the initial empty device-list notice. */
#define APPLE_SEP_A9_NOTIFY_DEVICE_LIST 4

struct apple_sep_a9_notification {
	u64 sequence;
	u32 data;
	u16 value;
	u8 tag;
};

/* Check service readiness non-blockingly, discarding invalid head events. */
int apple_sep_a9_sbio_check_notifications(u32 accepted_tags);
int apple_sep_a9_sbio_next_notification(
	struct apple_sep_a9_notification *notification, u32 accepted_tags);

/* File operations serialize callers. The engine separately protects worker
 * snapshots. Acknowledge their generation only after a successful user copy.
 */
struct apple_sep_a9_bio_ops {
	void (*info)(void *priv, struct sep_bio_info *out);
	void (*list)(void *priv, struct sep_bio_list *out);
	int (*enrol)(void *priv, const struct sep_bio_enrol_start *req);
	int (*verify)(void *priv, const struct sep_bio_verify_start *req);
	int (*snapshot)(void *priv, unsigned int cmd, void *out, u64 *generation);
	void (*ack)(void *priv, u64 generation);
	bool (*ready)(void *priv);
	void (*cancel)(void *priv, bool closing);
	int (*delete)(void *priv, const struct sep_bio_delete *req); /* NULL = all */
	/* PREPARE: *len comes in as the size of @data */
	int (*blob)(void *priv, unsigned int cmd, u32 kind, void *data, u32 *len);
	int (*identities)(void *priv, struct sep_bio_a9_identities5 *ids, bool set);
	int (*enrol_token)(void *priv, const struct sep_bio_a9_enrol_start *req);
};

int apple_sep_a9_bio_register(const struct apple_sep_a9_bio_ops *ops, void *priv,
			      wait_queue_head_t **wq);
void apple_sep_a9_bio_unregister(void *priv);
void apple_sep_a9_bio_dirty(void);
void apple_sep_a9_bio_sensor_ready(void);

/*
 * Shared mode: this boot serves the xART store of an installed iOS, so the
 * templates in the SEP are iOS's.  Enrolling, deleting or saving one would
 * seal them to keys iOS does not have.
 */
bool apple_sep_a9_xart_shared(void);
/* True while the open sep-bio file may delete and save in shared mode. */
bool apple_sep_a9_bio_writeback(void);
/* True while the enrolment that the open sep-bio file started may run. */
bool apple_sep_a9_bio_enrolling(void);
/* That enrolment ended; @stored: the enclave holds the new template. */
void apple_sep_a9_bio_enrol_done(bool stored);

/* The SBIO commands that enrol, delete or save a template. */
static inline bool apple_sep_a9_sbio_changes_templates(u8 command)
{
	switch (command) {
	case 0x03:
	case 0x08:
	case 0x2d:
	case 0x37:
	case 0x3c:
	case 0x55:
	case 0x57:
	case 0x6c:
		return true;
	default:
		return false;
	}
}

#endif /* _APPLE_SEP_A9_INTERNAL_H */
