/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * D211, orientation 1. The caller owns the bus segment and event latch
 * throughout, supplies cold_online() and a sample() accepting a0 and a3,
 * and rechecks the live supply before any powered operation. A read-to-
 * clear latch cannot prove continuity if another reader consumes an edge.
 */
#ifndef D211_LIGHTNING_COLD_START_H
#define D211_LIGHTNING_COLD_START_H

extern char __dtbo_lightning_bus_begin[];
extern char __dtbo_lightning_bus_end[];

static const u8 witness_id[] = { 0x75, 0x10, 0x09, 0x08, 0, 0, 0, 0xa8 };

static int __init witness_pair(struct i2c_client *c, u8 status)
{
	u8 pair[2];
	int ret = cached_read(c, 0x0c, pair, sizeof(pair));

	if (ret)
		return ret;
	return pair[0] == status && !pair[1] ? 0 : -ESTALE;
}

static int __init witness_power(u32 expected)
{
	u32 value;
	int ret = cold_online(&value);

	if (ret)
		return ret;
	return value == expected ? 0 : -ESTALE;
}

static int __init witness_link(struct i2c_client *c, u8 status, const u8 *frame, u16 n)
{
	struct cable p = {};
	int ret = sample(c, &p);

	if (!ret && (p.rev != 0x89 || p.status != status || p.ctrl || p.dx ||
		     p.acc || p.dcp || p.misc || p.reg07 || p.dig != witness_id[1] ||
		     memcmp(p.cache, frame, n)))
		ret = -ESTALE;
	memzero_explicit(&p, sizeof(p));
	if (!ret)
		ret = witness_power(status == 0xa3);
	return ret ?: witness_pair(c, status);
}

static int __init witness_tx(struct i2c_client *c, u8 *data, u16 len)
{
	struct i2c_msg m = { .addr = c->addr, .buf = data, .len = len };
	int ret = __i2c_transfer(c->adapter, &m, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

/* Same reversed FIFO format and D211 system ID as the cold probe.
 * Each reply becomes the cache expected immediately before the next GO.
 */
static int __init witness_frame(struct i2c_client *c, bool state, u8 *rx, u16 previous)
{
	u8 id[] = { 0x5d, 0xb5, 0x00, 0x74, 0x0c };
	u8 get_state[] = { 0x5f, 0x72, 0x08 };
	u8 prepare[] = { 0x60, 1 };
	u8 go[] = { 0x61, state ? 1 : 5 };
	u8 *packet = state ? get_state : id;
	u16 len = state ? sizeof(get_state) : sizeof(id);
	u16 size = state ? 6 : sizeof(witness_id);
	u8 check[4], pair[2];
	int i, ret;

	ret = witness_link(c, 0xa0, rx, previous);
	if (!ret)
		ret = witness_pair(c, 0xa0);
	if (!ret)
		ret = witness_tx(c, prepare, sizeof(prepare));
	if (!ret)
		ret = witness_tx(c, packet, len);
	if (!ret)
		ret = cached_read(c, packet[0], check, len - 1);
	if (ret || memcmp(check, packet + 1, len - 1))
		return ret ?: -EREMOTEIO;
	ret = witness_power(0);
	if (!ret)
		ret = witness_pair(c, 0xa0);
	if (!ret)
		ret = witness_tx(c, go, sizeof(go));
	if (ret)
		return ret;
	for (i = 0; ; i++) {
		ret = cached_read(c, 0x0c, pair, sizeof(pair));
		if (ret || pair[0] != 0xa0)
			return ret ?: -ESTALE;
		if (pair[1])
			break;
		if (i == 10)
			return -ETIMEDOUT;
		usleep_range(10000, 11000);
	}
	if (pair[1] != 0x10 && (state || (pair[1] != 0x08 && pair[1] != 0x18)))
		return -EPROTO;
	ret = cached_read(c, 0x20, rx, size);
	if (ret)
		return ret;
	if (rx[0] != (state ? 0x73 : 0x75) ||
	    tristar_idbus_crc8(rx, size - 1) != rx[size - 1])
		return -EBADMSG;
	if (state) {
		if (!(rx[3] & 8) || (rx[1] & 0x48))
			return -EPROTO;
	} else if (memcmp(rx, witness_id, sizeof(witness_id))) {
		return -ESTALE;
	}
	return witness_link(c, 0xa0, rx, size);
}

static int __init witness_wait(struct i2c_client *c, bool host)
{
	ktime_t begin = ktime_get();
	bool risen = false;
	u8 pair[2];
	u32 online;
	int ret;

	/* Only the host wait may accommodate a delayed CHIS rise. The
	 * original deadline covers the edge, CHIS and the final recheck.
	 */
	for (;;) {
		msleep(20);
		if (ktime_ms_delta(ktime_get(), begin) >= 30000)
			return -ETIMEDOUT;
		ret = cached_read(c, 0x0c, pair, sizeof(pair));
		if (ret)
			return ret;
		if (!host) {
			if (pair[0] == 0xa0 && pair[1] == 0x1c)
				break;
			if (pair[0] != 0x24 || pair[1])
				return -ESTALE;
			continue;
		}
		if (!risen && pair[0] == 0xa0 && !pair[1])
			continue;
		if (pair[0] != 0xa3 || pair[1] != (risen ? 0 : 1))
			return -ESTALE;
		risen = true;
		ret = cold_online(&online);
		if (ret || online > 1)
			return ret ?: -ESTALE;
		if (online) {
			ret = witness_link(c, 0xa3, witness_id, sizeof(witness_id));
			if (ret)
				return ret;
			break;
		}
	}
	return ktime_ms_delta(ktime_get(), begin) >= 30000 ? -ETIMEDOUT : 0;
}

static int __init witness_cold(struct i2c_client *client)
{
	u8 rx[sizeof(witness_id)], pair[2];
	int i, ret;

	/* Only this initial read may consume an earlier removal edge. */
	ret = cached_read(client, 0x0c, pair, sizeof(pair));
	if (ret || pair[0] != 0x24 ||
	    (pair[1] && pair[1] != 0x04 && pair[1] != 0x05))
		return ret ?: -ESTALE;
	for (i = 0; i < 2; i++) {
		msleep(20);
		ret = witness_power(0);
		if (!ret)
			ret = witness_pair(client, 0x24);
		if (ret)
			return ret;
	}
	pr_info("lightning: waiting for unpowered Lightning insertion\n");
	ret = witness_wait(client, false);
	if (ret)
		return ret;
	msleep(100);
	memcpy(rx, witness_id, sizeof(rx));
	ret = witness_frame(client, false, rx, sizeof(rx));
	if (!ret)
		ret = witness_frame(client, true, rx, sizeof(rx));
	if (!ret)
		ret = witness_frame(client, false, rx, 6);
	memzero_explicit(rx, sizeof(rx));
	if (ret)
		return ret;
	pr_info("lightning: unpowered cable verified, waiting for host power\n");
	return witness_wait(client, true);
}

#endif
