/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * D211 lab transport, based on Orchard's apple_tristar_idbus.c CBTL1612
 * transaction format. Only GetID and GetState are expressible. No BREAK,
 * retry, power request, mux write, fault acknowledgment or controller reset.
 * All callers hold the bus segment. A failed transaction ends the test.
 */

enum query { CABLE_ID, CABLE_STATE };

struct frame_result {
	int error;
	u8 step, stale, event, stage;
	u8 events[3], payload[4];
	bool id, state, restored, supported, busy;
};
static struct frame_result exchange = { .error = -ECANCELED };

static const u8 cable_id[] = { 0x75, 0x10, 0x09, 0x08, 0, 0, 0, 0xa8 };

/* DIGITAL_ID and DONE can be latched together on D211. Only GetID
 * permits DIGITAL_ID. Reject fault, reset and any unknown bit.
 */
static bool __init completion(enum query q, u8 ev)
{
	return ev == 0x10 || (q == CABLE_ID && (ev == 0x08 || ev == 0x18));
}

static bool __init quiet(const struct cable *p)
{
	return p->rev == 0x89 && p->status == 0xa3 && !p->ctrl && !p->dx &&
	       !p->acc && !p->dcp && !p->misc && !p->reg07 && p->dig == cable_id[1];
}

static int __init tx_buffer(struct i2c_client *c, u8 *bytes, u16 len)
{
	struct i2c_msg tx = { .addr = c->addr, .buf = bytes, .len = len };
	int ret = __i2c_transfer(c->adapter, &tx, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

static int __init verify_link(struct i2c_client *c, const u8 *expected, u16 len)
{
	struct cable a = {};
	int ret = sample(c, &a);

	if (!ret && (!quiet(&a) || memcmp(a.cache, expected, len)))
		ret = -ESTALE;
	memzero_explicit(&a, sizeof(a));
	return ret;
}

static int __init request_frame(struct i2c_client *c, enum query q, u8 *rx)
{
	/* D211 system ID 181. The controller consumes data in reverse order. */
	u8 get_id[] = { 0x5d, 0xb5, 0x00, 0x74, 0x0c };
	u8 get_state[] = { 0x5f, 0x72, 0x08 };
	u8 prepare[] = { 0x60, 0x01 };
	u8 go[] = { 0x61, q == CABLE_ID ? 5 : 1 };
	u8 *packet = q == CABLE_ID ? get_id : get_state;
	u16 len = q == CABLE_ID ? sizeof(get_id) : sizeof(get_state);
	u16 size = q == CABLE_ID ? 8 : 6;
	u8 check[4], extra;
	int i, ret;

	if ((q != CABLE_ID && q != CABLE_STATE) || exchange.step < 1 || exchange.step > 3)
		return -EINVAL;
	exchange.stage = 1;
	exchange.event = 0;
	/* rx still contains the last valid response until the new GO completes. */
	ret = exchange.step == 3 ? verify_link(c, rx, 6) :
				  verify_link(c, cable_id, sizeof(cable_id));
	if (ret)
		return ret;
	/* Read-to-clear pending events. Do not clear the fault register. */
	exchange.stage = 2;
	ret = cached_read(c, 0x0d, &extra, 1);
	if (ret)
		return ret;
	if (exchange.step == 1)
		exchange.stale = extra;
	if (extra && (exchange.step != 1 || !completion(CABLE_ID, extra)))
		return -EBUSY;
	ret = cached_read(c, 0x0d, &extra, 1);
	if (ret || extra)
		return ret ?: -EAGAIN;
	exchange.stage = 3;
	ret = tx_buffer(c, prepare, sizeof(prepare));
	if (!ret)
		ret = tx_buffer(c, packet, len);
	if (!ret)
		ret = cached_read(c, packet[0], check, len - 1);
	if (ret || memcmp(check, packet + 1, len - 1))
		return ret ?: -EREMOTEIO;
	exchange.stage = 4;
	ret = cached_read(c, 0x0c, &extra, 1);
	if (ret || extra != 0xa3)
		return ret ?: -ESTALE;
	ret = cached_read(c, 0x0d, &extra, 1);
	if (ret || extra)
		return ret ?: -EAGAIN;
	ret = tx_buffer(c, go, sizeof(go));
	if (ret)
		return ret;
	exchange.stage = 5;
	for (i = 0; i <= 10; i++) {
		ret = cached_read(c, 0x0d, &exchange.event, 1);
		if (ret)
			return ret;
		if (exchange.event)
			break;
		if (i == 10)
			return -ETIMEDOUT;
		usleep_range(10000, 11000);
	}
	exchange.events[exchange.step - 1] = exchange.event;
	if (!completion(q, exchange.event))
		return -EPROTO;
	exchange.stage = 6;
	ret = cached_read(c, 0x20, rx, size);
	if (ret)
		return ret;
	if (rx[0] != (q == CABLE_ID ? 0x75 : 0x73) ||
	    tristar_idbus_crc8(rx, size - 1) != rx[size - 1])
		return -EBADMSG;
	exchange.stage = 7;
	return verify_link(c, rx, size);
}

static int __init query_cable(struct i2c_client *c, const struct cable *p)
{
	u8 rx[8] = {};
	int ret;

	if (!quiet(p) || memcmp(p->cache, cable_id, sizeof(cable_id)))
		return -ENODEV;
	exchange.step = 1;
	ret = request_frame(c, CABLE_ID, rx);
	if (ret)
		goto out;
	if (memcmp(rx, cable_id, sizeof(cable_id))) {
		ret = -ESTALE;
		goto out;
	}
	exchange.id = true;
	exchange.step = 2;
	ret = request_frame(c, CABLE_STATE, rx);
	if (ret)
		goto out;
	exchange.state = true;
	memcpy(exchange.payload, &rx[1], sizeof(exchange.payload));
	exchange.supported = !!(rx[3] & 0x08);
	exchange.busy = !!(rx[1] & 0x48);
	/* A fresh ID reply also returns the receive window to ID format. */
	exchange.step = 3;
	ret = request_frame(c, CABLE_ID, rx);
	if (!ret && memcmp(rx, cable_id, sizeof(cable_id)))
		ret = -ESTALE;
	exchange.restored = !ret;
out:
	memzero_explicit(rx, sizeof(rx));
	return ret;
}

/* Only emit the two nonidentifying power control fields if the
 * complete cable state and ID survived a second exchange.
 */
static struct {
	int first, second;
	bool same;
	u8 flags[2];
	u32 interval;
} compare = { .first = -ECANCELED, .second = -ECANCELED };

static int __init compare_queries(struct i2c_client *c, const struct cable *p)
{
	u8 save[4];
	ktime_t start;
	int ret;

	ret = query_cable(c, p);
	compare.first = ret;
	if (ret)
		goto out;
	if (exchange.stale) {
		ret = -EAGAIN;
		goto out;
	}
	memcpy(save, exchange.payload, sizeof(save));
	start = ktime_get();
	msleep(200);
	exchange = (struct frame_result){};
	ret = query_cable(c, p);
	compare.interval = ktime_ms_delta(ktime_get(), start);
	compare.second = ret;
	if (!ret && (exchange.stale || memcmp(save, exchange.payload, sizeof(save))))
		ret = -ESTALE;
	if (!ret) {
		compare.same = true;
		memcpy(compare.flags, save, sizeof(compare.flags));
	}
out:
	memzero_explicit(save, sizeof(save));
	memzero_explicit(exchange.payload, sizeof(exchange.payload));
	return ret;
}
