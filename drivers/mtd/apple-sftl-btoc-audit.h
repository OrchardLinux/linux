// SPDX-License-Identifier: GPL-2.0-only
/* This scan follows physical publication (the last chunk), independently
 * of the selected checkpoint, the first data page and the journal cutoff.
 */
static int sftl_btoc_read_row(struct apple_sftl *s, u32 addr, u8 *status)
{
	unsigned int bus, cau, block, page, chunk;
	int ret = sftl_translate(s, addr, &bus, &cau, &block, &page, &chunk);

	if (ret)
		return ret;
	*status = 0;
	ret = s->ppn->ops->read_page(s->ppn->priv, bus, cau, block, page, false,
				     s->page, s->oob, status);
	if (ret)
		return ret;
	if (*status != 0x40 && *status != 0x42 && *status != 0x49)
		return -EBADMSG;
	return 0;
}

static int sftl_audit_footer(struct apple_sftl *s, u32 block, u32 *closed)
{
	u32 slots = sftl_slots(s, s->lanes[block]), start = block * sftl_stride(s);
	u32 width, pos, span, used = 0, end = 0, i;
	u8 tail[SFTL_META], status;
	bool terminated = false;
	int ret;

	ret = sftl_btoc_read_row(s, start + slots - 4, &status);
	if (ret)
		return ret;
	memcpy(tail, s->oob + 3 * SFTL_META, sizeof(tail));
	if (status == 0x49 || tail[0] != 0x1c)
		return 0;

	(*closed)++;
	width = get_unaligned_le16(tail + 12);
	if (width == U16_MAX)
		width = tail[1] >> 1;
	span = get_unaligned_le32(tail + 8);
	if (!width || width % 4 || width > SFTL_FOOTER_CHUNKS || width >= slots ||
	    width != tail[1] >> 1 || get_unaligned_le16(tail + 14) != U16_MAX ||
	    !span || sftl_sequence(tail) + span > SFTL_SEQUENCE + 1)
		return -EBADMSG;

	for (pos = slots - width; pos < slots; pos += 4) {
		if (width != 4) {
			ret = sftl_btoc_read_row(s, start + pos, &status);
			if (ret)
				return ret;
		}
		if (status == 0x49)
			return -EBADMSG;
		for (i = 0; i < 4; i++)
			if (memcmp(tail, s->oob + i * SFTL_META, sizeof(tail)))
				return -EBADMSG;
		if (pos == slots - width && get_unaligned_le32(s->page)) {
			__set_bit(block, s->btoc_bad_first);
			pr_err("apple-sftl: BAD_FIRST_REL block=%u base=%llu rel=%u\n",
			       block, sftl_sequence(tail), get_unaligned_le32(s->page));
			return -EBADMSG;
		}
		for (i = 0; !terminated && i < APPLE_PPN_PAGE_SIZE; i += SFTL_META) {
			const u8 *entry = s->page + i;
			u32 rel = get_unaligned_le32(entry);
			u32 key = get_unaligned_le32(entry + 8);
			u32 count = get_unaligned_le32(entry + 12);

			if (!count) {
				terminated = true;
				break;
			}
			if (rel < end || rel >= span || count > span - rel ||
			    count > slots - width - used ||
			    (key < SFTL_PAD && (key >= s->geo->lpages ||
						count > s->geo->lpages - key)))
				return -EBADMSG;
			used += count;
			end = rel + count;
		}
	}
	return terminated ? 0 : -EBADMSG;
}

static void sftl_btoc_audit_locked(struct apple_sftl *s, struct apple_sftl_btoc_audit *audit)
{
	u32 b;

	memset(audit, 0, sizeof(*audit));
	for (b = 1; b < s->geo->subblocks; b++) {
		int ret;

		if (!s->lanes[b])
			continue;
		audit->listed++;
		ret = sftl_audit_footer(s, b, &audit->closed);
		if (ret) {
			audit->flagged++;
			s->btoc_read_only = true;
			pr_err("apple-sftl: BTOC audit block=%u rc=%d; writes disabled\n", b, ret);
		}
		cond_resched();
	}
}

int apple_sftl_btoc_audit(struct apple_sftl *s, struct apple_sftl_btoc_audit *audit)
{
	if (!s || !s->geo->n42_install)
		return -EOPNOTSUPP;
	mutex_lock(&s->lock);
	sftl_btoc_audit_locked(s, audit);
	mutex_unlock(&s->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_btoc_audit);
