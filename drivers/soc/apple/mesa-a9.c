// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A9 Mesa (Touch ID) sensor: AP-side power, patch and capture transport.
 *
 * The normal iOS path was recovered from libBKDM1, AppleMesa and
 * AppleMesaSEPDriver.  biometrickitd's initSensor first resets the sensor:
 * reset type 2, the sensor's 16-byte status record as SBIO 0x17, then for
 * command mode 1 / sensor type 0x6e the paired session 0x15 -> sensor 0x72 ->
 * 0x16 and 0x42 -> sensor 0x73 -> 0x18, the SensorID-0x3350 patch from 0x5f,
 * the two encrypted parameter records 0x5d/0x5c, 0x01 and 0x1f.  Only then
 * does it load this unit's signed FDR calibration: 0x5b, the 28-byte 0x63
 * reply, the parameters again, and the 12-byte platform serial with 0x48
 * last.  One prepare write runs that order as a single state machine (the
 * flow core below) and stops at the first failure it does not recognize.
 * This driver keeps calibration and session material volatile, uploads the
 * patch as one SPI transfer, and can then acquire one volatile 19,668-byte
 * frame with the proven StartCapture/readSensorData/Pause sequence.  A
 * normal match continues through Apple's 0x09 result fetch, 0x1f
 * operation-state query and observed asynchronous SBIO notifications before
 * the bounded cancel. The frame and all opaque result buffers are never
 * exposed by debugfs, logged, hashed or retained after the transfer.
 *
 * No provisioning, persistent-key, sensor-NVM write, reset or HV-boost command
 * exists here. Calibration, session material and patch bytes remain in kernel
 * memory and are explicitly erased. The calibration input must be the signed
 * blob pulled read-only from this same unit's iOS FDR service.
 *
 * The driver is inert unless loaded with mesa_a9.enable=1. Even then probe
 * only acquires resources: it does not enable a rail, request a transfer or
 * touch the bus. The SPI prepare_sensor attribute performs a single
 * calibrated startup. Individual research controls in debugfs:
 *
 *   arm        write 1 once per boot, or 0 for a safe disarm
 *   power      write "on" or "off"
 *   status     read one legacy status poll (requires arm and power)
 *   calibration write the same-unit signed FDR blob (binary, write-only)
 *              while the sensor is off; it is sent only from inside prepare
 *   prepare    write "session" once for the same order up to the commit and
 *              the operating state, without a calibration (the patch stays
 *              loaded and the sensor powered), or
 *              write "run" once: reset/status/0x17 -> session -> patch ->
 *              parameters -> commit -> calibration
 *   patch-hex  write the hex reply bytes from SBIO 0x5f
 *   patch      write "apply" once, keeping power on after success
 *   capture    write "once"; acquire and immediately erase one frame
 *   state      read-only snapshot
 *   irq-count  read-only interrupt counter
 *
 * Every mutating operation requires CAP_SYS_RAWIO; status does too, because
 * it is the only operation that transacts with the sensor. The IRQ handler
 * never transacts and never takes the driver mutex.
 *
 * Device tree (apple,s8000-mesa): a "vdd-1v8" and a "vdd-3v0" supply, an
 * optional interrupt whose trigger comes from firmware, spi-max-frequency and
 * an optional apple,power-off-delay-ms.
 */

#include <linux/atomic.h>
#include <linux/capability.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/sched/task_stack.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include <linux/apple-sep-a9.h>

/* >>> MESA_A9_STATUS_CORE_BEGIN (host-testable block) */
/*
 * Host-testable half of the driver: the sensor's status frame and its
 * parser. This block can be lifted out of the file and compiled on a host
 * with a small prelude, so tests drive this code and not a copy of it.
 * Nothing here may use a kernel API, or the block stops compiling on the host.
 */
#define MESA_A9_STATUS_XFER_LEN	23
#define MESA_A9_STATUS_ECHO_LEN	7
#define MESA_A9_STATUS_DATA_LEN	16

/* Response header at rx[7..10]; rx[9] is the one "??" byte. */
#define MESA_A9_STATUS_HDR0	0x80
#define MESA_A9_STATUS_HDR1	0x20
#define MESA_A9_STATUS_HDR3	0x10

/* Volatile session-transform sizes and the proven j71t sensor class. */
#define MESA_A9_KX_LEN			40
#define MESA_A9_COUNTER_RESPONSE_LEN	64
#define MESA_A9_SENSOR_REPLY_OVERHEAD	11
#define MESA_A9_SENSOR_PAYLOAD_OFFSET	9
#define MESA_A9_MODE1_SENSOR_TYPE	0x6e

/* Status payload offsets, relative to rx[7]. */
#define MESA_A9_STATUS_ST_STATE		7
#define MESA_A9_STATUS_ST_STATUS	8
#define MESA_A9_STATUS_ST_FLAGS9	9
#define MESA_A9_STATUS_ST_FLAGS11	11
#define MESA_A9_STATUS_ST_CONTEXT	12

/*
 * The whole request: tx[0..6] = 80 10 00 07 00 00 00 (opcode 0x10, total
 * length 7 as a little-endian u32, then three zero bytes). Bytes 7..22 are
 * 0xff, as in AppleSamsungSPI PIO: the sensor answers with 16 status bytes
 * after seven echo/dummy bytes.
 */
static const u8 mesa_a9_status_tx[MESA_A9_STATUS_XFER_LEN] = {
	0x80, 0x10, 0x00, 0x07, 0x00, 0x00, 0x00,
	/* AppleSamsungSPI PIO pads the 7-byte TX to 23 clocks with 0xff. */
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

struct mesa_a9_status {
	u8 raw[MESA_A9_STATUS_DATA_LEN];	/* rx[7..22], untouched */
	u8 state;				/* raw[7] */
	u8 status;				/* raw[8], state-machine status */
	u8 flags9;				/* raw[9] */
	u8 flags11;				/* raw[11] */
	u32 context;				/* raw[12..15], LE */
};

#define MESA_A9_IMAGE_RESULT_LEN	192

/* Scalar fields AppleMesaSEPDriver consumes from SBIO 0x07's 192-byte reply. */
struct mesa_a9_image_result {
	u16 error_raw;
	u32 assessment;
	u8 image_for_enroll;
	u8 image_for_match;
	u8 result_flags;
	u32 purpose;
	u32 feedback;
	u32 contrast_bits;
	u32 brightness_bits;
	u32 feature_strength_bits;
	u32 pixel_outliers;
	u8 dirt_on_sensor;
	u8 notification_selector;
	u64 processing_start;
	u64 processing_end;
};

static inline u32 mesa_a9_le32(const u8 *p)
{
	return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 |
	       (u32)p[3] << 24;
}

static inline u64 mesa_a9_le64(const u8 *p)
{
	return (u64)mesa_a9_le32(p) | (u64)mesa_a9_le32(p + 4) << 32;
}

static inline int mesa_a9_image_result_parse(const u8 *raw, size_t len,
					      struct mesa_a9_image_result *result)
{
	if (!raw || !result || len != MESA_A9_IMAGE_RESULT_LEN)
		return -EPROTO;

	memset(result, 0, sizeof(*result));
	result->error_raw = (u16)raw[0] | (u16)raw[1] << 8;
	result->assessment = mesa_a9_le32(raw + 2);
	result->image_for_enroll = raw[6];
	result->image_for_match = raw[7];
	result->result_flags = raw[8];
	result->purpose = mesa_a9_le32(raw + 0x0e);
	result->feedback = mesa_a9_le32(raw + 0x12);
	result->contrast_bits = mesa_a9_le32(raw + 0x18);
	result->brightness_bits = mesa_a9_le32(raw + 0x1c);
	result->feature_strength_bits = mesa_a9_le32(raw + 0x20);
	result->pixel_outliers = mesa_a9_le32(raw + 0x24);
	result->dirt_on_sensor = raw[0x40];
	result->notification_selector = raw[0x51];
	result->processing_start = mesa_a9_le64(raw + 0x75);
	result->processing_end = mesa_a9_le64(raw + 0x7d);
	return 0;
}

static inline bool mesa_status_valid_mask(const u8 *rx, size_t len, u8 mask)
{
	if (len != MESA_A9_STATUS_XFER_LEN)
		return false;

	return rx[MESA_A9_STATUS_ECHO_LEN + 0] == MESA_A9_STATUS_HDR0 &&
	       (rx[MESA_A9_STATUS_ECHO_LEN + 1] & mask) == MESA_A9_STATUS_HDR1 &&
	       rx[MESA_A9_STATUS_ECHO_LEN + 3] == MESA_A9_STATUS_HDR3;
}

/*
 * Validate first, then copy. On failure the caller's structure is not touched,
 * so a stale status can never be mistaken for a fresh one.
 */
static inline int mesa_status_parse(const u8 *rx, size_t len,
				       struct mesa_a9_status *st, u8 mask)
{
	const u8 *raw;

	if (!mesa_status_valid_mask(rx, len, mask))
		return -EPROTO;

	raw = rx + MESA_A9_STATUS_ECHO_LEN;
	memcpy(st->raw, raw, MESA_A9_STATUS_DATA_LEN);
	st->state = raw[MESA_A9_STATUS_ST_STATE];
	st->status = raw[MESA_A9_STATUS_ST_STATUS];
	st->flags9 = raw[MESA_A9_STATUS_ST_FLAGS9];
	st->flags11 = raw[MESA_A9_STATUS_ST_FLAGS11];
	st->context = (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 0] |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 1] << 8 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 2] << 16 |
		      (u32)raw[MESA_A9_STATUS_ST_CONTEXT + 3] << 24;

	return 0;
}

static inline bool mesa_a9_status_valid(const u8 *rx, size_t len)
{
	return mesa_status_valid_mask(rx, len, 0xff);
}

static inline int mesa_a9_status_parse(const u8 *rx, size_t len,
				       struct mesa_a9_status *st)
{
	return mesa_status_parse(rx, len, st, 0xff);
}

/*
 * Reset reason, status byte 11 bits 4..6.  AppleMesa accepts the completion
 * of reset type 2 only for 0x10, 0x20 or 0x40; 0x30 is the separate ESD
 * reason.  The same three values seen without a reset command are a sensor
 * self-reset.
 */
#define MESA_A9_STATUS_RESET_MASK	0x70
#define MESA_A9_STATUS_RESET_ESD	0x30

static inline bool mesa_a9_status_reset_reason(u8 flags11)
{
	switch (flags11 & MESA_A9_STATUS_RESET_MASK) {
	case 0x10:
	case 0x20:
	case 0x40:
		return true;
	default:
		return false;
	}
}

/* Reflected CRC-16/IBM, polynomial 0xa001 and initial value zero. */
static inline u16 mesa_a9_crc16(const u8 *data, size_t len)
{
	u16 crc = 0;
	size_t i;
	unsigned int bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
	}

	return crc;
}

/*
 * AppleMesa accepts a transform reply only after validating the trailing
 * little-endian CRC over every preceding byte.  The 40 or 64 opaque result
 * bytes are copied verbatim from offset nine; no word swap or other transform
 * occurs between the sensor and SBIO.
 */
static inline int mesa_a9_sensor_response_extract(const u8 *rx, size_t len,
						   u8 *output,
						   size_t output_len)
{
	u16 expected;

	if (!rx || !output || !output_len ||
	    len != output_len + MESA_A9_SENSOR_REPLY_OVERHEAD)
		return -EPROTO;

	expected = (u16)rx[len - 2] | (u16)rx[len - 1] << 8;
	if (mesa_a9_crc16(rx, len - 2) != expected)
		return -EBADMSG;

	memcpy(output, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, output_len);
	return 0;
}

/* <<< MESA_A9_STATUS_CORE_END */

/* >>> MESA_A9_FLOW_CORE_BEGIN (host-testable block) */
/*
 * Apple's cold command-mode-1 order as one deterministic state machine.  The
 * kernel runs one step at a time and reports only its errno, the command that
 * failed and the SEP application status; this block picks the next step.  It
 * never sees a payload, so sanitized transcripts can be replayed on a host
 * against the code that ships.  No kernel API may appear here.
 *
 * biometrickitd initSensor (libBKDM1 0x20a1dbbc0):
 *   cachePatch         no user command unless MesaCustomPatch.binary exists
 *   resetSensor        user cmd 2 -> resetSensorAndCheckProvisioning:
 *                      reset type 2, status, 0x17, type-1 0x15/0x72/0x16,
 *                      0x42/0x73/0x18, 0x5f + patch, 0x5d/0x5c, 0x01, 0x1f
 *   cacheSensorInfo    user cmd 0x35, a local copy
 *   loadCalibrationData -> setCalibrationData(setSensorParams=1, FDR):
 *                      0x5b, 0x63 (28 bytes), 0x5d/0x5c, 0x48 last
 *
 * initSensor reaches loadCalibrationData even when all three resetSensor
 * calls failed.  This port makes one reset attempt.  It continues to the
 * calibration only after the one session failure already observed on this
 * unit, the type-1 0x16 rejected with SEP status 0x16 (Apple's failcode 8).
 * Apple's failcode-8 type-3 retry and the two further resetSensor calls are
 * not run: on this unit that branch failed with 0x2d and 0x16.  Any other
 * failure stops before 0x5b.  j71t has no modulation-ratio, so no 0x61.
 *
 * The runtime flow is the same order without the calibration: once the SEP
 * holds a completed calibration object, a recovery rebuilds only the
 * volatile session and patch and ends after 0x1f.  Only a restartable
 * sensor has the teardown step and the runtime flow.
 */
#define MESA_A9_FAILCODE_COLD		4
#define MESA_A9_FAILCODE_TYPE1		8
#define MESA_A9_SEP_RELOAD_REQUIRED	0x12d
#define MESA_A9_SEP_CAL_SIGNATURE	0x12e
#define MESA_A9_SEP_CAL_SERIAL		0x12f

enum mesa_a9_step {
	MESA_A9_STEP_NONE,
	MESA_A9_STEP_RESET,		/* reset type 2: full rail cycle */
	MESA_A9_STEP_STATUS,		/* physical status: generation, type */
	MESA_A9_STEP_TEARDOWN,		/* reset callback: conditional SBIO 0x19 */
	MESA_A9_STEP_REPORT,		/* SBIO 0x17 */
	MESA_A9_STEP_PAIR,		/* 0x15(type 1), sensor 0x72, 0x16 */
	MESA_A9_STEP_COUNTER,		/* 0x42, sensor 0x73, 0x18 */
	MESA_A9_STEP_PATCH_FETCH,	/* SBIO 0x5f(type 2) */
	MESA_A9_STEP_PATCH_LOAD,	/* sensor 0x60, raw upload, 0x29 */
	MESA_A9_STEP_PARAMS,		/* 0x5d/0x5c, sensor 0x50 carriers */
	MESA_A9_STEP_COMMIT,		/* SBIO 0x01 */
	MESA_A9_STEP_OPSTATE,		/* SBIO 0x1f */
	MESA_A9_STEP_CAL_LOAD,		/* SBIO 0x5b */
	MESA_A9_STEP_CAL_INFO,		/* SBIO 0x63 */
	MESA_A9_STEP_CAL_PARAMS,	/* 0x5d/0x5c, sensor 0x50 carriers */
	MESA_A9_STEP_CAL_SERIAL,	/* SBIO 0x48 */
	MESA_A9_STEP_DONE,
	MESA_A9_STEP_STOP,
	MESA_A9_STEP_COUNT,
};

enum mesa_a9_stop {
	MESA_A9_STOP_NONE,
	MESA_A9_STOP_TRANSPORT,		/* SPI, rail or GenericTransfer failure */
	MESA_A9_STOP_PROTOCOL,		/* length, CRC or sensor invariant */
	MESA_A9_STOP_SEP_STATUS,	/* unrecognized SEP application status */
	MESA_A9_STOP_UNSUPPORTED,	/* not generation 1 / type 0x6e */
	MESA_A9_STOP_RELOAD,		/* 0x12d: Apple reloads; not implemented */
	MESA_A9_STOP_CAL_SIGNATURE,	/* 0x5b -> 0x12e */
	MESA_A9_STOP_CAL_SERIAL,	/* 0x5b -> 0x12f */
	MESA_A9_STOP_SESSION_FAILED,	/* calibrated after the recognized failure */
	MESA_A9_STOP_GATE,		/* a step was requested before its gate */
	MESA_A9_STOP_COUNT,
};

static const char *const mesa_a9_step_names[MESA_A9_STEP_COUNT] = {
	"none", "reset", "status", "teardown", "report", "pair", "counter",
	"patch_fetch", "patch_load", "params", "commit", "opstate",
	"cal_load", "cal_info", "cal_params", "cal_serial", "done", "stop",
};

static const char *const mesa_a9_stop_names[MESA_A9_STOP_COUNT] = {
	"none", "transport", "protocol", "sep_status", "unsupported",
	"reload_branch", "cal_signature", "cal_serial", "session_failed",
	"gate",
};

struct mesa_a9_flow_result {
	int ret;			/* 0 or a negative errno */
	u8 failed_cmd;			/* SBIO or sensor command, else 0 */
	u32 sep_status;			/* SEP application status, else 0 */
	u8 command_mode;		/* STATUS: 1..4 from status byte 12 */
	u8 sensor_type;			/* STATUS: composite sensor type */
	bool sensor_reset;		/* STATUS: Apple rejected reset state */
};

struct mesa_a9_flow {
	bool sanddollar;
	u8 pair_failcode;
	enum mesa_a9_step step;		/* issued, result pending; or terminal */
	enum mesa_a9_step stop_step;
	enum mesa_a9_stop stop_reason;
	int stop_ret;
	u8 stop_cmd;
	u32 stop_sep_status;
	unsigned int steps;		/* steps issued, terminal excluded */
	u32 failcode;			/* AppleMesaSEPDriver this+0x1f4 */
	bool restartable;		/* IRQ-completed reset, teardown step */
	bool runtime;			/* recovery: no calibration step */
	bool sensor_reset;		/* reset callback saw a reset state */
	bool status_parsed;		/* handleSensorStatus set generation */
	bool status_reported;		/* 0x17 accepted */
	bool session_complete;		/* 0x1f accepted */
	bool session_failed;		/* the recognized type-1 failure */
	bool calibration_loaded;	/* 0x5b accepted */
	bool calibration_complete;	/* 0x48 sent, rejected or skipped */
	bool serial_rejected;		/* 0x48 answered with an SEP status */
};

static inline const char *mesa_a9_step_name(enum mesa_a9_step step)
{
	return step < MESA_A9_STEP_COUNT ? mesa_a9_step_names[step] : "invalid";
}

static inline const char *mesa_a9_stop_name(enum mesa_a9_stop stop)
{
	return stop < MESA_A9_STOP_COUNT ? mesa_a9_stop_names[stop] : "invalid";
}

/* The only (command, SEP status) pair after which calibration may follow. */
static inline bool mesa_a9_flow_recognized_failure(
		const struct mesa_a9_flow_result *r)
{
	return r->failed_cmd == 0x16 && r->ret == -EIO &&
	       r->sep_status == 0x16;
}

/*
 * setCalibrationData refuses without a parsed generation (this+0x204), and
 * initSensor reaches it only after resetSensor has returned: with the session
 * complete or, here, after the one recognized failure.  0x5b is sent once.
 */
static inline bool mesa_a9_flow_calibration_gate(const struct mesa_a9_flow *flow)
{
	return !flow->runtime && flow->status_parsed && flow->status_reported &&
	       (flow->session_complete || flow->session_failed) &&
	       !flow->calibration_loaded;
}

/* Defence in depth for the executor: may this step be run now? */
static inline bool mesa_a9_flow_step_allowed(const struct mesa_a9_flow *flow,
					     enum mesa_a9_step step)
{
	if (flow->step != step)
		return false;
	switch (step) {
	case MESA_A9_STEP_RESET:
		return flow->steps == 1;
	case MESA_A9_STEP_CAL_LOAD:
		return mesa_a9_flow_calibration_gate(flow);
	case MESA_A9_STEP_CAL_INFO:
	case MESA_A9_STEP_CAL_PARAMS:
	case MESA_A9_STEP_CAL_SERIAL:
		return flow->calibration_loaded;
	case MESA_A9_STEP_NONE:
	case MESA_A9_STEP_DONE:
	case MESA_A9_STEP_STOP:
	case MESA_A9_STEP_COUNT:
		return false;
	default:
		return flow->status_parsed || step == MESA_A9_STEP_STATUS;
	}
}

static inline enum mesa_a9_stop mesa_a9_flow_classify(
		const struct mesa_a9_flow_result *r)
{
	if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_RELOAD_REQUIRED)
		return MESA_A9_STOP_RELOAD;
	if (r->ret == -EIO && r->sep_status)
		return MESA_A9_STOP_SEP_STATUS;
	if (r->ret == -EPROTO || r->ret == -EBADMSG || r->ret == -ENODEV)
		return MESA_A9_STOP_PROTOCOL;
	if (r->ret == -EOPNOTSUPP)
		return MESA_A9_STOP_UNSUPPORTED;
	if (r->ret == -EPERM)
		return MESA_A9_STOP_GATE;
	return MESA_A9_STOP_TRANSPORT;
}

static inline enum mesa_a9_step mesa_a9_flow_stop(
		struct mesa_a9_flow *flow, enum mesa_a9_stop reason,
		const struct mesa_a9_flow_result *r)
{
	flow->stop_step = flow->step;
	flow->stop_reason = reason;
	flow->stop_ret = r ? r->ret : 0;
	flow->stop_cmd = r ? r->failed_cmd : 0;
	flow->stop_sep_status = r ? r->sep_status : 0;
	flow->step = MESA_A9_STEP_STOP;
	return flow->step;
}

static inline enum mesa_a9_step mesa_a9_flow_begin(struct mesa_a9_flow *flow)
{
	memset(flow, 0, sizeof(*flow));
	/* resetSensorAndCheckProvisioning stores failcode 4 before the reset. */
	flow->failcode = MESA_A9_FAILCODE_COLD;
	flow->step = MESA_A9_STEP_RESET;
	flow->steps = 1;
	return flow->step;
}

/*
 * The runtime rebuild after a recovery: the same reset, status, 0x17,
 * session, counter, fresh patch, parameters, 0x01 and 0x1f, and nothing
 * after them.  The SEP keeps the calibration it accepted earlier, so no
 * calibration step can be issued, and a type-1 failure has nothing to fall
 * back to.
 */
static inline enum mesa_a9_step mesa_a9_flow_begin_runtime(
		struct mesa_a9_flow *flow)
{
	enum mesa_a9_step step = mesa_a9_flow_begin(flow);

	flow->runtime = true;
	return step;
}

/* Consume the pending step's result and issue the next step exactly once. */
static inline enum mesa_a9_step mesa_a9_flow_next(
		struct mesa_a9_flow *flow, const struct mesa_a9_flow_result *r)
{
	enum mesa_a9_step next;

	if (flow->step == MESA_A9_STEP_DONE || flow->step == MESA_A9_STEP_STOP)
		return flow->step;	/* terminal: no retry */
	if (flow->step == MESA_A9_STEP_NONE || flow->step >= MESA_A9_STEP_COUNT ||
	    flow->steps >= MESA_A9_STEP_COUNT)
		return mesa_a9_flow_stop(flow, MESA_A9_STOP_GATE, r);

	switch (flow->step) {
	case MESA_A9_STEP_STATUS:
		if (r->ret) {
			flow->sensor_reset = r->sensor_reset;
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		}
		if (r->command_mode < 1 || r->command_mode > 4)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_PROTOCOL, r);
		flow->status_parsed = true;
		if (!flow->sanddollar && (r->command_mode != 1 ||
		    r->sensor_type != MESA_A9_MODE1_SENSOR_TYPE))
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_UNSUPPORTED, r);
		/* Only a restartable sensor has a session to tear down. */
		next = flow->restartable ? MESA_A9_STEP_TEARDOWN :
					   MESA_A9_STEP_REPORT;
		break;
	case MESA_A9_STEP_PAIR:
		if (!r->ret) {
			next = MESA_A9_STEP_COUNTER;
			break;
		}
		if (flow->sanddollar) {
			if (r->failed_cmd == 0x16 && r->sep_status && flow->pair_failcode)
				flow->failcode = flow->pair_failcode;
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		}
		if (flow->runtime || !mesa_a9_flow_recognized_failure(r))
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		/* performKeyExchange: mode 1, type 0x6e, session type 1. */
		flow->failcode = MESA_A9_FAILCODE_TYPE1;
		flow->session_failed = true;
		next = MESA_A9_STEP_CAL_LOAD;
		break;
	case MESA_A9_STEP_CAL_LOAD:
		if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_CAL_SIGNATURE)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_CAL_SIGNATURE, r);
		if (r->ret == -EIO && r->sep_status == MESA_A9_SEP_CAL_SERIAL)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_CAL_SERIAL, r);
		if (r->ret)
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		flow->calibration_loaded = true;
		next = MESA_A9_STEP_CAL_INFO;
		break;
	case MESA_A9_STEP_CAL_SERIAL:
		/*
		 * Apple logs and ignores a rejected 0x48.  An SEP application
		 * status is that case; any other failure means the mailbox is
		 * no longer trustworthy and the flow stops.
		 */
		if (r->ret && !(r->ret == -EIO && r->sep_status))
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		flow->serial_rejected = r->ret != 0;
		flow->calibration_complete = true;
		if (flow->session_failed)
			return mesa_a9_flow_stop(flow, MESA_A9_STOP_SESSION_FAILED,
						 NULL);
		flow->step = MESA_A9_STEP_DONE;
		return flow->step;
	default:
		if (r->ret)
			return mesa_a9_flow_stop(flow, mesa_a9_flow_classify(r), r);
		if (flow->step == MESA_A9_STEP_REPORT)
			flow->status_reported = true;
		if (flow->step == MESA_A9_STEP_OPSTATE) {
			flow->session_complete = true;
			if (flow->runtime) {
				flow->step = MESA_A9_STEP_DONE;
				return flow->step;
			}
		}
		next = flow->step + 1;
		break;
	}

	if (next == MESA_A9_STEP_CAL_LOAD && !mesa_a9_flow_calibration_gate(flow))
		return mesa_a9_flow_stop(flow, MESA_A9_STOP_GATE, NULL);
	flow->step = next;
	flow->steps++;
	return next;
}
/* <<< MESA_A9_FLOW_CORE_END */

/* >>> MESA_A9_LOCK_CORE_BEGIN (host-testable block) */
/*
 * Kind-1 lock-state bits for the T7000 sensor session. The decoder renders
 * the latest push for debugfs state and dmesg; unknown bits are named bit<n>
 * (0-based bit index) so a future SEP release cannot hide behind a silent mask.
 */
static const char *const mesa_a9_lock_state_names[10] = {
	"DeviceLocked",		/* 0x001 */
	"PasscodeLockout",	/* 0x002 */
	"BioLockout",		/* 0x004 */
	"UnlockTokenPresent",	/* 0x008 */
	"BeforeFirstUnlock",	/* 0x010 */
	"PasscodeValidated",	/* 0x020 */
	"IdentificationLockout",	/* 0x040 */
	"CatacombCorrupted",	/* 0x080 */
	NULL,			/* 0x100: not observed on T7000 */
	"ApplePayTokenPresent",	/* 0x200 */
};

/*
 * Write "name1|name2|..." of the set bits into out, always NUL-terminating
 * and truncating to size. Returns the bytes written, excluding the
 * terminator.
 */
static int mesa_a9_lock_state_decode(u16 state, char *out, size_t size)
{
	size_t off = 0;
	unsigned int i;
	u16 bits = state;

	if (!size)
		return 0;
	out[0] = '\0';
	for (i = 0; i < 16 && bits; i++, bits >>= 1) {
		const char *name = i < ARRAY_SIZE(mesa_a9_lock_state_names) ?
				      mesa_a9_lock_state_names[i] : NULL;
		char tmp[16];

		if (!(bits & 1))
			continue;
		if (!name) {
			snprintf(tmp, sizeof(tmp), "bit%u", i);
			name = tmp;
		}
		if (off + 1 >= size)
			break;
		off += scnprintf(out + off, size - off, "%s%s",
				 off ? "|" : "", name);
	}
	return (int)off;
}
/* <<< MESA_A9_LOCK_CORE_END */

/* >>> MESA_A9_FRESH_CORE_BEGIN (host-testable block) */
/*
 * The T7000 fresh-provisioning opt-in is a one-way-per-boot state machine:
 * granting spends the boot's only window, clearing the flag never restores
 * a spent window, and a re-grant of a still-open window is a no-op. The
 * write handler adds the capability gate, the WRITE_ONCE stores and the
 * audit logs around this.
 */
static int mesa_a9_fresh_optin_next(bool allowed, bool used, bool on,
				    bool *next_allowed, bool *next_used)
{
	if (!on) {
		*next_allowed = false;
		*next_used = used;
		return 0;
	}
	if (allowed) {
		*next_allowed = true;
		*next_used = used;
		return 0;
	}
	if (used)
		return -EPERM;
	*next_allowed = true;
	*next_used = true;
	return 0;
}
/* <<< MESA_A9_FRESH_CORE_END */

/* Never ask the bus for more than the ADT's spi-frequency. */
#define MESA_A9_XFER_HZ_MAX	8000000

/* Apple startup allows three sanity checks; this experiment takes only one. */
#define MESA_A9_STATUS_MAX_ATTEMPTS 1

/*
 * AppleMesa completes a physical command on the sensor IRQ, with a 500 ms
 * response watchdog inside a 1000 ms command deadline, both counted from the
 * command transfer; for reset type 2, from the end of its rail sequence.  The
 * watchdog ends the attempt: a later edge never completes it.  The deadline
 * only bounds the accounting of those late edges.  Accepted recovery starts
 * are at least 1000 ms apart.
 */
#define MESA_A9_CMD_WATCHDOG_MS		500
#define MESA_A9_CMD_DEADLINE_MS		1000
/* AppleMesa's status helper for lastCmd 0x18 (reset): two reads, no delay. */
#define MESA_A9_RESET_STATUS_READS	2
#define MESA_A9_RECOVERY_SPACING_MS	1000
/* An explicit restart waits this long for its own recovery pass. */
#define MESA_A9_RESTART_WAIT_MS		60000
/* How long a system sleep waits for a recovery pass and the sensor lock. */
#define MESA_A9_PM_WAIT_MS		2000
/*
 * SBIO teardown of the volatile AP session after reset status.  It keeps the
 * calibration, sensor identity, catacomb configuration, identities and
 * templates, including an active enrolment engine.
 */
#define MESA_A9_SBIO_TEARDOWN_RESET	0x19

/* Proven AppleMesa command frames and bounds. */
#define MESA_A9_PATCH_MAX		(64 * 1024)
#define MESA_A9_PATCH_POLL_MS		1000
#define MESA_A9_CAPTURE_WAIT_MS		600000
#define MESA_A9_POLL_INTERVAL_MS	10
#define MESA_A9_FRAME_LEN		19668
#define MESA_A9_SENSOR_ID		0x3350
#define MESA_A9_PATCH_DONE_STATUS	0x29
#define MESA_A9_MATCH_FLAGS		9
#define MESA_A9_USER_ID			501
#define MESA_A9_MATCH_MODE_LEN		68
#define MESA_A9_IMAGE_INIT_LEN		151
#define MESA_A9_MATCH_RESULT_LEN		3234
#define MESA_A9_BACKGROUND_RESULT_LEN	3214
#define MESA_A9_OPERATION_STATE_LEN	2
#define MESA_A9_NOTIFY_SETTLE_MS	50
#define MESA_A9_SESSION_WAIT_MS		1000
#define MESA_A9_COUNTER_CHALLENGE_LEN	12
#define MESA_A9_ENCRYPTED_PARAM_MAX	54
#define MESA_A9_ENCRYPTED_FRAME_LEN	64
#define MESA_A9_ENCRYPTED_CRC_OFFSET	62
#define MESA_A9_CALIBRATION_MAX		0xfffc
#define MESA_A9_CALIBRATION_INFO_LEN	28
#define MESA_A9_CALIBRATION_SOURCE_FDR	3

static const u8 mesa_a9_patch_setup_tx[] = {
	/* AppleMesa handleCMD case 7 builds LE16 0x6080: bytes 80 60. */
	0x80, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00,
};

static const u8 mesa_a9_capture_start_tx[] = {
	0x80, 0x40, 0x00, 0x07, 0x00, 0x00, 0x00,
};

static const u8 mesa_a9_capture_pause_tx[] = {
	0x80, 0x41, 0x00, 0x07, 0x00, 0x00, 0x00,
};

/* Power sequencing delays from AppleMesa_setSensorPower (static analysis). */
#define MESA_A9_OFF_DEFAULT_MS	1000
#define MESA_A9_OFF_MAX_MS	5000

#define MESA_A9_BIO_STAGES 16
#define MESA_A9_STATUS_RETRY 5

/* Why a recovery was asked for.  NONE as a retry verdict means "terminal". */
enum mesa_a9_rec_reason {
	MESA_A9_REC_NONE,
	MESA_A9_REC_EXPLICIT,		/* sysfs restart */
	MESA_A9_REC_BAD_STATUS,		/* malformed or invalid sensor status */
	MESA_A9_REC_SETUP_TIMEOUT,	/* SetupPatchEnable: no IRQ by deadline */
	MESA_A9_REC_UPLOAD_TIMEOUT,	/* raw patch: no IRQ by deadline */
	MESA_A9_REC_PATCH_STATUS,	/* raw patch: status byte 8 not 0x29 */
	MESA_A9_REC_CAPTURE,		/* capture status or cancel failure */
	MESA_A9_REC_SENSOR_RESET,	/* sensor self-reset indication */
	MESA_A9_REC_SEP_RELOAD,		/* SEP application status 0x12d */
	MESA_A9_REC_SESSION_STEP,	/* another sensor-side bring-up failure */
	MESA_A9_REC_RESET_TIMEOUT,	/* reset type 2: no IRQ by the watchdog */
	MESA_A9_REC_RESET_STATUS,	/* reset reason not 0x10/0x20/0x40 */
	MESA_A9_REC_RESET_ESD,		/* reset reason 0x30 */
	MESA_A9_REC_COUNT,
};

static const char *const mesa_a9_rec_names[MESA_A9_REC_COUNT] = {
	"none", "explicit", "bad_status", "setup_timeout", "upload_timeout",
	"patch_status", "capture", "sensor_reset", "sep_reload",
	"session_step", "reset_timeout", "reset_status", "reset_esd",
};

/* The one physical sensor command that may be in flight. */
enum mesa_a9_cmd_phase {
	MESA_A9_CMD_IDLE,
	MESA_A9_CMD_RESET_WAIT,		/* rails cycled, waiting for the IRQ */
	MESA_A9_CMD_RESET_STATUS,	/* reading the reset-completion status */
	MESA_A9_CMD_SETUP_WAIT,		/* 0x60 sent, waiting for the IRQ */
	MESA_A9_CMD_SETUP_STATUS,	/* reading the setup status */
	MESA_A9_CMD_UPLOAD_WAIT,	/* raw patch sent, waiting for the IRQ */
	MESA_A9_CMD_UPLOAD_STATUS,	/* reading the upload status */
	MESA_A9_CMD_DONE,
	MESA_A9_CMD_FAILED,
	MESA_A9_CMD_PHASE_COUNT,
};

static const char *const mesa_a9_cmd_names[MESA_A9_CMD_PHASE_COUNT] = {
	"idle", "reset_wait", "reset_status", "setup_wait", "setup_status",
	"upload_wait", "upload_status", "done", "failed",
};

static const char *mesa_a9_rec_name(enum mesa_a9_rec_reason reason)
{
	return reason < MESA_A9_REC_COUNT ? mesa_a9_rec_names[reason] :
					    "invalid";
}

static const char *mesa_a9_cmd_name(enum mesa_a9_cmd_phase phase)
{
	return phase < MESA_A9_CMD_PHASE_COUNT ? mesa_a9_cmd_names[phase] :
						 "invalid";
}

struct mesa_a9_bio {
	struct workqueue_struct *queue;
	struct work_struct work;
	wait_queue_head_t *wq;
	/* Snapshots never take the hardware lock, which spans the finger wait. */
	struct mutex lock;
	struct sep_bio_a9_identities5 ids;
	struct sep_bio_enrol_poll enrol;
	struct sep_bio_verify_poll verify;
	u8 label[SEP_BIO_LABEL_LEN];
	u8 nonce[SEP_BIO_NONCE_LEN];
	u8 token_nonce[SEP_BIO_NONCE_LEN];
	u8 token_identity[SEP_BIO_UUID_LEN];
	/* Shared mode: what the keystore gave for the passcode, until it is sent */
	u8 enrol_token[SEP_BIO_A9_AUTH_TOKEN_LEN];
	bool enrol_shared;
	bool enrol_engine_preserved;
	u64 minted_mono, minted_boot;
	u64 generation;
	bool news;
	bool active;
	bool testing;		/* debugfs owns the sensor */
	bool cancel;
	bool capturing;		/* under the hardware lock, false for debugfs */
	bool global_loaded;
	bool user_loaded;
	bool restoring;
	bool restore_failed;
	bool needs_recovery;
};

enum mesa_catacomb_proto {
	MESA_CATACOMB_S8000 = 0,
	MESA_CATACOMB_T8010,
	MESA_CATACOMB_T7000,
};

struct mesa_variant {
	u16 id_min, id_max;
	u8 status_mask, patch_state, flagged_state;
	u8 counter_len, param_opcode, param_max, pair_failcode;
	u8 extra_param_len, module_serial_len;
	u32 frame_len, fallback_len, subarray_len;
	u32 on_gap_ms, on_delay_ms, off_gap_ms, off_delay_ms;
	enum mesa_catacomb_proto catacomb;
	bool sanddollar;
	bool vdd_1v8_optional;
	bool requires_restored_store;
	/*
	 * The sensor is rebuilt within one boot: its reset and patch load
	 * complete on the IRQ, a fault schedules a recovery, and the start
	 * can be repeated.  Without it nothing of that code runs.
	 */
	bool restartable;
};

static const struct mesa_variant mesa_t7000 = {
	.id_min = MESA_A9_SENSOR_ID, .id_max = MESA_A9_SENSOR_ID,
	.status_mask = 0xff, .patch_state = MESA_A9_MODE1_SENSOR_TYPE,
	.counter_len = MESA_A9_COUNTER_CHALLENGE_LEN, .param_opcode = 0x50,
	.param_max = MESA_A9_ENCRYPTED_PARAM_MAX, .pair_failcode = MESA_A9_FAILCODE_TYPE1,
	.frame_len = MESA_A9_FRAME_LEN, .on_gap_ms = 0, .on_delay_ms = 100,
	.off_gap_ms = 0, .off_delay_ms = 100,
	.catacomb = MESA_CATACOMB_T7000,
	.vdd_1v8_optional = true,
	/* T7000 requires either a restored store or no-iOS fresh-enrol opt-in. */
	.requires_restored_store = true,
};

static const struct mesa_variant mesa_s8000 = {
	.id_min = MESA_A9_SENSOR_ID, .id_max = MESA_A9_SENSOR_ID,
	.status_mask = 0xff, .patch_state = MESA_A9_MODE1_SENSOR_TYPE,
	.counter_len = MESA_A9_COUNTER_CHALLENGE_LEN, .param_opcode = 0x50,
	.param_max = MESA_A9_ENCRYPTED_PARAM_MAX, .pair_failcode = MESA_A9_FAILCODE_TYPE1,
	.frame_len = MESA_A9_FRAME_LEN, .on_gap_ms = 1, .on_delay_ms = 100,
	.off_gap_ms = 1, .off_delay_ms = MESA_A9_OFF_DEFAULT_MS,
	.catacomb = MESA_CATACOMB_S8000,
	.restartable = true,
};

static const struct mesa_variant mesa_t8010 = {
	.id_min = 0x3351, .id_max = 0x3352, .status_mask = 0x3f,
	.patch_state = 0x20, .flagged_state = 0x1d,
	.counter_len = 64, .param_opcode = 0x55, .param_max = 55, .pair_failcode = 9,
	.extra_param_len = 77, .module_serial_len = 73,
	.frame_len = 29184, .fallback_len = 18432, .subarray_len = 2432,
	.on_gap_ms = 3, .on_delay_ms = 7, .off_gap_ms = 4, .off_delay_ms = 6,
	.catacomb = MESA_CATACOMB_T8010,
	.sanddollar = true,
};

struct mesa_a9 {
	const struct mesa_variant *variant;
	u32 on_gap_us, off_gap_us, on_delay_ms;
	atomic_t irq_pending;
	struct mesa_a9_bio bio;
	struct device *dev;
	struct spi_device *spi;
	struct regulator *vdd_1v8;
	struct regulator *vdd_3v0;

	/*
	 * One mutex for power sequencing and the status transfer. The IRQ
	 * handler does not take it, so disable_irq() under this lock cannot
	 * deadlock against the handler.
	 */
	struct mutex lock;

	/*
	 * Recovery engine.  rec_lock is a short state lock for the fields
	 * below; it is never held across a sleep and never taken around
	 * mesa->lock or bio.lock.  ctl_lock orders starts and disarms.  The work runs
	 * on its own ordered queue and takes mesa->lock only after the
	 * userspace operation has been cancelled and flushed.
	 */
	struct dentry *dbg;		/* read-only state dump */
	spinlock_t rec_lock;
	spinlock_t cmd_lock;		/* IRQ completion epoch */
	struct mutex ctl_lock;		/* orders starts and disarms */
	struct workqueue_struct *rec_queue;
	struct delayed_work rec_work;
	wait_queue_head_t rec_wait;
	bool stopping;			/* remove/shutdown: nothing requeues */
	bool rec_enabled;		/* armed and not stopping */
	bool rec_auto;			/* sysfs recovery: a fault queues a pass */
	/*
	 * System sleep, under rec_lock: rec_enabled is clear from
	 * PM_SUSPEND_PREPARE to PM_POST_SUSPEND and comes back as
	 * rec_was_enabled.  Unlike a disarm the request that waits is kept,
	 * and a pass that the sleep cut short is asked for again
	 * (rec_pause_cut).
	 */
	bool rec_paused;
	bool rec_was_enabled;
	bool rec_pause_cut;
	bool pm_irq_off;		/* under mesa->lock: the sleep disabled the IRQ */
	struct notifier_block pm_nb;
	bool bringup_running;		/* a start from sysfs is in the flow */
	struct work_struct state_work;	/* sysfs_notify of sensor_state */
	bool rec_pending;
	bool rec_running;
	bool rec_flushing;		/* the running pass still cancels the op */
	bool rec_explicit_pending;
	bool rec_restart_owned;		/* one restart writer at a time */
	enum mesa_a9_rec_reason rec_reason;
	enum mesa_a9_rec_reason rec_last_reason;
	enum mesa_a9_rec_reason rec_last_request;
	int rec_last_ret;
	int rec_explicit_ret;
	u64 rec_generation;		/* last accepted start */
	u64 rec_done_generation;
	u64 rec_explicit_done;
	unsigned long rec_last_start;	/* jiffies of the last accepted start */
	unsigned int rec_requests;
	unsigned int rec_attempts;
	unsigned int rec_successes;
	unsigned int rec_failures;

	/*
	 * Physical command engine, under mesa->lock.  The epoch fields are
	 * also under cmd_lock: the IRQ handler records the first edge that
	 * completes the armed command in time, or counts a late edge.
	 */
	enum mesa_a9_cmd_phase cmd_phase;
	bool cmd_waiting;
	bool cmd_timed;			/* response timer running */
	bool cmd_late_open;		/* after a watchdog end, until the next arm */
	bool cmd_late_in_deadline;	/* a late edge came by the deadline */
	u32 cmd_seq;			/* one per armed command */
	u32 cmd_irq_seq;		/* the command cmd_irq_complete belongs to */
	int cmd_irq_start;
	int cmd_irq_complete;		/* 0 until an edge completes it */
	unsigned long cmd_irq_at;	/* jiffies of that edge */
	unsigned long cmd_watchdog_at;
	unsigned long cmd_deadline_at;
	int cmd_late_irq_last;
	unsigned int cmd_late_irqs;	/* edges after the watchdog, rejected */
	int cmd_last_ret;
	u8 cmd_last_state;
	u8 cmd_last_status;
	unsigned int cmd_watchdog_expired;
	unsigned int cmd_deadline_expired;
	unsigned int cmd_quarantine_refused;

	/* Reset type 2 as one IRQ-completed command; metadata only. */
	bool reset_irq_ready;		/* IRQ accepted, status still to read */
	int reset_result;
	enum mesa_a9_rec_reason reset_fail_reason;
	unsigned int reset_commands;
	int reset_irq_start;
	int reset_irq_complete;
	unsigned int reset_irqs;	/* edges since the reset was armed */
	unsigned int reset_irq_ms;	/* 3V0 on to the accepted edge */
	unsigned int reset_status_reads;
	u8 reset_mask;			/* status[11] & 0x70 of the last read */
	unsigned long reset_rail_on;	/* jiffies of the 3V0 enable */

	/* prepareSession entered and no reset-status teardown has closed it. */
	bool sep_session_active;

	bool armed;
	bool arm_used;			/* arm is one-way per boot */
	bool enroll_fresh_allowed;	/* opt-in: release the store gate this boot */
	bool enroll_fresh_used;		/* opt-in window spent; one-way per boot */
	bool powered;
	bool vdd_1v8_on;
	bool vdd_3v0_on;
	bool irq_requested;
	bool irq_enabled;
	bool mode_supported;
	bool configured;		/* spi_setup() done at first transfer */

	u32 bus_hz;			/* DT spi-max-frequency */
	u32 xfer_hz;			/* clamped to MESA_A9_XFER_HZ_MAX */
	u32 power_off_ms;

	atomic_t irq_count;
	wait_queue_head_t irq_wait;
	unsigned long last_irq;

	unsigned int status_attempts;
	int last_status_err;
	bool last_status_valid;
	u8 last_rx[MESA_A9_STATUS_XFER_LEN];
	struct mesa_a9_status last_status;

	/*
	 * Formatted output of the last status poll. A read that starts at
	 * offset 0 performs exactly one poll and fills this; later chunks of
	 * the same read sequence are served from here, so a short userspace
	 * buffer cannot turn one read into several transfers.
	 */
	char status_text[768];
	size_t status_text_len;

	u8 *patch_buf;
	size_t patch_len;
	int patch_half;
	bool patch_attempted;
	bool patch_loaded;
	u16 patch_version;
	int patch_result;
	enum mesa_a9_rec_reason patch_fail_reason;
	unsigned int patch_setup_irqs;	/* edges during the setup wait */
	unsigned int patch_upload_irqs;	/* edges during the upload wait */
	int patch_setup_irq_start;	/* IRQ generations of the two commands */
	int patch_setup_irq_complete;
	int patch_upload_irq_start;
	int patch_upload_irq_complete;
	u8 *calibration_buf;
	size_t calibration_len;
	bool calibration_attempted;
	bool calibration_accepted;	/* the SEP holds this unit's calibration */
	bool calibration_applied;
	int calibration_result;
	u32 calibration_sep_status;
	size_t calibration_info_len;
	bool calibration_device_serial_sent;
	bool calibration_device_serial_skipped;
	bool calibration_gate_met;
	bool calibration_params_complete;
	struct mesa_a9_flow flow;
	bool session_attempted;
	bool session_ready;
	bool session_exchange_complete;
	bool session_counter_complete;
	bool session_pairing_skipped;
	bool session_params_complete;
	bool session_commit_complete;
	bool session_fallback_attempted;
	bool session_fallback_complete;
	bool session_teardown_attempted;
	bool session_teardown_complete;
	u8 session_teardown_cmd;
	int session_result;
	u8 session_failed_cmd;
	u32 session_sep_status;
	u32 session_initial_sep_status;
	u32 session_teardown_sep_status;
	u32 session_exchange_type;
	u32 session_prepare_failcode;
	unsigned int session_sensor_crc_ok;
	unsigned int session_status_reports;
	unsigned int session_status_samples;
	unsigned int session_sensor_power_cycles;
	size_t session_patch_len;
	u8 session_command_mode;
	u8 session_sensor_type;
	u16 session_commit_value;

	bool capture_attempted;
	bool capture_complete;
	size_t capture_len;
	int capture_result;
	unsigned int capture_polls;

	/* First enrolment (debugfs enroll), under lock. */
	bool enroll_attempted;
	bool enroll_complete;
	bool enroll_no_catacomb_sent;
	u8 enroll_image_eligible;
	int enroll_image_error;
	int enroll_result;
	unsigned int enroll_touches;
	u32 enroll_stored;
	u32 enroll_sep_status;
	u16 enroll_step_status;
	u16 enroll_progress;
	u8 enroll_failed_cmd;
	u8 enroll_identity[20];
	bool relay_attempted;
	bool relay_complete;
	int relay_result;
	u8 relay_failed_cmd;
	u32 relay_sep_status;
	size_t relay_reply_len;
	unsigned long last_match_frame;	/* jiffies of the last frame a verify consumed, 0 = none */
	bool match_result_fetched;
	bool match_identity_found;
	u8 match_identity[20];
	u16 match_operation_state;
	u16 match_processing_error;
	u32 match_assessment;
	u32 match_feedback;
	u32 match_purpose;
	u8 match_image_eligible;
	u8 match_dirt_on_sensor;
	unsigned int match_notifications;
	unsigned int match_background_fetches;
	unsigned int lockstate_pushes;	/* kind-1 pushes drained this boot */
	u32 lockstate_last_user;	/* info field of the latest kind-1 push */
	u16 lockstate_last_value;	/* lock-state bits of the latest push */
};

/*
 * Every debugfs write and the status read pass through these two helpers.
 * Both run with mesa->lock held. The mutating entry points (arm, power) are
 * additionally write-only debugfs files (0200); state and irq-count are pure
 * memory reads and need no capability.
 */
/* Capture bring-up knobs, changeable at runtime under /sys/module/mesa_a9/parameters. */
/*
 * 250 ms: with a 10 ms status poll the sensor never reached state 7 (frame ready); at 250 ms every touch
 * produced a frame (measured on a j71t).  Apple does not poll at all, it waits for the interrupt.
 */
static unsigned int capture_poll_ms = 250;
static unsigned int capture_wait_ms = MESA_A9_CAPTURE_WAIT_MS;

static int mesa_a9_may_mutate(void)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	return 0;
}

static int mesa_a9_guard(struct mesa_a9 *mesa, bool require_power)
{
	int ret = mesa_a9_may_mutate();

	if (ret)
		return ret;
	if (!mesa->armed)
		return -EACCES;
	if (require_power && !mesa->powered)
		return -ENODEV;

	return 0;
}

/*
 * A bring-up step loop or a command wait gives up at its next check once
 * a disarm, remove or shutdown has begun.  Whoever clears rec_enabled or sets
 * stopping wakes irq_wait afterwards.
 */
static bool mesa_a9_run_aborted(struct mesa_a9 *mesa)
{
	/* Only a restartable sensor can be disarmed under a running step. */
	if (!mesa->variant->restartable)
		return false;
	return READ_ONCE(mesa->stopping) || !READ_ONCE(mesa->rec_enabled);
}

/* sensor_state may have changed: tell its pollers, from any context. */
static void mesa_a9_state_changed(struct mesa_a9 *mesa)
{
	if (mesa->variant->restartable && !READ_ONCE(mesa->stopping))
		schedule_work(&mesa->state_work);
}

static bool mesa_a9_rec_busy(struct mesa_a9 *mesa)
{
	bool busy;

	spin_lock(&mesa->rec_lock);
	busy = mesa->rec_pending || mesa->rec_running;
	spin_unlock(&mesa->rec_lock);
	return busy;
}

/* Delay that keeps accepted recovery starts at least 1000 ms apart. */
static unsigned long mesa_a9_rec_delay_locked(struct mesa_a9 *mesa)
{
	unsigned long next;

	lockdep_assert_held(&mesa->rec_lock);
	if (!mesa->rec_attempts)
		return 0;
	next = mesa->rec_last_start +
	       msecs_to_jiffies(MESA_A9_RECOVERY_SPACING_MS);
	return time_before(jiffies, next) ? next - jiffies : 0;
}

/*
 * rec_lock held: queue the pass at the earliest allowed start.  Over a system
 * sleep the request is only kept; mesa_a9_pm_resume() queues it.
 */
static void mesa_a9_rec_queue_locked(struct mesa_a9 *mesa)
{
	lockdep_assert_held(&mesa->rec_lock);
	mesa->rec_pending = true;
	if (mesa->rec_paused)
		return;
	queue_delayed_work(mesa->rec_queue, &mesa->rec_work,
			   mesa_a9_rec_delay_locked(mesa));
}

/*
 * Ask for one automatic recovery while armed and recovery is "auto".  Requests coalesce: a pending
 * request takes the newest reason (an explicit one keeps its place), and a
 * pass that is still cancelling the userspace operation absorbs the
 * request, so concurrent reasons cause at most one later pass.  Never
 * sleeps; callable with mesa->lock held.
 */
static void mesa_a9_recovery_request(struct mesa_a9 *mesa,
				     enum mesa_a9_rec_reason reason)
{
	bool accepted = false, held = false, armed;

	if (!mesa->variant->restartable)
		return;
	spin_lock(&mesa->rec_lock);
	/* Over a system sleep an armed sensor keeps the request for the resume. */
	armed = mesa->rec_enabled || (mesa->rec_paused && mesa->rec_was_enabled);
	if (armed && !mesa->rec_auto) {
		/* recovery=off: the sensor stays failed until a restart. */
		held = true;
		mesa->rec_requests++;
		mesa->rec_last_request = reason;
	} else if (armed) {
		accepted = true;
		mesa->rec_requests++;
		mesa->rec_last_request = reason;
		if (!(mesa->rec_running && mesa->rec_flushing)) {
			if (!mesa->rec_explicit_pending)
				mesa->rec_reason = reason;
			mesa_a9_rec_queue_locked(mesa);
		}
	}
	spin_unlock(&mesa->rec_lock);
	dev_info_ratelimited(mesa->dev, "recovery request: reason=%s accepted=%u\n",
			     mesa_a9_rec_name(reason), accepted);
	/* No new operation starts on this sensor until it has been rebuilt. */
	if (accepted || held) {
		WRITE_ONCE(mesa->bio.needs_recovery, true);
		mesa_a9_state_changed(mesa);
	}
}

/*
 * Stop automatic recovery and explicit restarts: nothing new is queued, a
 * queued pass exits without running, a restart writer stops waiting, and a
 * running pass or command wait gives up at its next check.  Never sleeps.
 * @stopping (remove, shutdown) is final.
 */
static void mesa_a9_rec_disable(struct mesa_a9 *mesa, bool stopping)
{
	spin_lock(&mesa->rec_lock);
	WRITE_ONCE(mesa->rec_enabled, false);
	mesa->rec_was_enabled = false;	/* a system sleep does not re-arm */
	if (stopping)
		WRITE_ONCE(mesa->stopping, true);
	mesa->rec_pending = false;
	mesa->rec_explicit_pending = false;
	spin_unlock(&mesa->rec_lock);
	wake_up_all(&mesa->rec_wait);
	wake_up_all(&mesa->irq_wait);
}

static void mesa_a9_irq_enable_locked(struct mesa_a9 *mesa);
static void mesa_a9_irq_disable_locked(struct mesa_a9 *mesa);
static void mesa_a9_patch_clear_locked(struct mesa_a9 *mesa);

/*
 * Power on: 1V8, 1 ms, 3V0, 100 ms. If 3V0 fails, 1V8 goes back off before
 * the error is returned. The per-rail flags make a partial state explicit and
 * keep regulator_disable() balanced (the regulator core warns on unbalanced
 * disables).
 */
static int mesa_a9_power_on_locked(struct mesa_a9 *mesa)
{
	bool enabled_1v8 = false;
	int ret;

	if (mesa->powered) {
		mesa_a9_irq_enable_locked(mesa);
		return 0;
	}

	if (mesa->vdd_1v8 && !mesa->vdd_1v8_on) {
		ret = regulator_enable(mesa->vdd_1v8);
		if (ret) {
			dev_err(mesa->dev, "1v8 enable failed: %d\n", ret);
			return ret;
		}
		mesa->vdd_1v8_on = true;
		enabled_1v8 = true;
	}

	if (mesa->vdd_1v8 && mesa->on_gap_us)
		usleep_range(mesa->on_gap_us, mesa->on_gap_us + 250);

	if (!mesa->vdd_3v0_on) {
		ret = regulator_enable(mesa->vdd_3v0);
		if (ret) {
			dev_err(mesa->dev,
				"3v0 enable failed: %d%s\n",
				ret, enabled_1v8 ? "; rolling 1v8 back off" : "");
			if (enabled_1v8 && !regulator_disable(mesa->vdd_1v8))
				mesa->vdd_1v8_on = false;
			return ret;
		}
		mesa->vdd_3v0_on = true;
	}

	msleep(mesa->on_delay_ms);
	WRITE_ONCE(mesa->powered, true);
	/* Keep a potentially floating sensor IRQ disabled until supplies have
	 * settled. Firmware owns its trigger type; this only controls delivery.
	 */
	mesa_a9_irq_enable_locked(mesa);
	dev_info(mesa->dev, "power on: %s (%u ms settle)\n",
		 mesa->vdd_1v8 ? "1v8 then 3v0" : "3v0 only",
		 mesa->on_delay_ms);

	return 0;
}

/*
 * Power off: 3V0, 1 ms, 1V8, configured delay (default 1000 ms). Handles a
 * partial state: each rail is only disabled if this driver enabled it.
 */
static void mesa_a9_power_off_locked(struct mesa_a9 *mesa)
{
	bool any = mesa->vdd_1v8_on || mesa->vdd_3v0_on;

	/* Stop new sensor events before removing either rail. */
	mesa_a9_irq_disable_locked(mesa);

	if (mesa->vdd_3v0_on) {
		if (regulator_disable(mesa->vdd_3v0))
			dev_err(mesa->dev, "3v0 disable failed\n");
		else
			mesa->vdd_3v0_on = false;
	}

	if (any && mesa->vdd_1v8 && mesa->off_gap_us)
		usleep_range(mesa->off_gap_us, mesa->off_gap_us + 250);

	if (mesa->vdd_1v8 && mesa->vdd_1v8_on) {
		if (regulator_disable(mesa->vdd_1v8))
			dev_err(mesa->dev, "1v8 disable failed\n");
		else
			mesa->vdd_1v8_on = false;
	}

	WRITE_ONCE(mesa->powered, false);
	mesa->last_status_valid = false;
	/* The Mesa patch is RAM-only and disappears with either rail. */
	WRITE_ONCE(mesa->patch_loaded, false);
	mesa->patch_version = 0;
	/* A staged copy is stale with it: the next session fetches a fresh one. */
	if (mesa->variant->restartable)
		mesa_a9_patch_clear_locked(mesa);

	if (any) {
		msleep(mesa->power_off_ms);
		dev_info(mesa->dev, "power off: %s (%u ms)\n",
			 mesa->vdd_1v8 ? "3v0 then 1v8" : "3v0 only",
			 mesa->power_off_ms);
	}
}

/*
 * AppleMesaSEPDriver::resetSensor always asks the physical Mesa provider for
 * reset type 2 before resetSensorAndLoadPatch/prepareSession.  AppleMesa maps
 * that selector to command 0x15, "Power cycle the sensor": on j71t this is a
 * complete 3V0/1V8 rail cycle using the board delays above, not the short
 * 0x14 SPI reset.  A failed UID exchange is retried only after this boundary.
 */
static int mesa_a9_session_power_cycle_locked(struct mesa_a9 *mesa)
{
	int ret;

	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		return -EIO;

	ret = mesa_a9_power_on_locked(mesa);
	if (!ret)
		mesa->session_sensor_power_cycles++;

	return ret;
}

static void mesa_a9_irq_enable_locked(struct mesa_a9 *mesa)
{
	if (mesa->irq_requested && !mesa->irq_enabled) {
		enable_irq(mesa->spi->irq);
		mesa->irq_enabled = true;
	}
}

static void mesa_a9_irq_disable_locked(struct mesa_a9 *mesa)
{
	if (mesa->irq_enabled) {
		disable_irq(mesa->spi->irq);
		if (atomic_xchg(&mesa->irq_pending, 0))
			enable_irq(mesa->spi->irq);
		mesa->irq_enabled = false;
	}
}

/*
 * The handler counts and times the edge. It never powers a rail, never talks
 * to the sensor, never logs per interrupt and never takes mesa->lock, so it
 * cannot deadlock with disable_irq() or with the status path. Trigger type is
 * whatever firmware put on the interrupt; no IRQF_TRIGGER_* flag is passed.
 *
 * On a restartable sensor the count is the IRQ generation.  While a physical
 * command waits, the first edge after it was armed, and no later than its
 * 500 ms response watchdog, is recorded as the one that completes it; the
 * waiter itself runs in process context under mesa->lock and reads the
 * completion status after the wake-up.  An edge after the watchdog is counted
 * as late and completes nothing, until the next command is armed.  No work is
 * queued from here: the waiter may be the recovery work, and a completion
 * queued behind it on the same ordered queue could only run after it had
 * timed out.
 */
static irqreturn_t mesa_a9_irq(int irq, void *data)
{
	struct mesa_a9 *mesa = data;
	unsigned long flags, now = jiffies;
	bool in_time;
	int generation;

	if (mesa->variant->sanddollar && !atomic_xchg(&mesa->irq_pending, 1))
		disable_irq_nosync(irq);
	if (!mesa->variant->restartable) {
		atomic_inc(&mesa->irq_count);
		WRITE_ONCE(mesa->last_irq, now);
		wake_up(&mesa->irq_wait);
		return IRQ_HANDLED;
	}

	WRITE_ONCE(mesa->last_irq, now);
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	generation = atomic_inc_return(&mesa->irq_count);
	/* The response window is half-open: an edge at 500 ms is late. */
	in_time = !mesa->cmd_timed || time_before(now, mesa->cmd_watchdog_at);
	if (mesa->cmd_waiting && !mesa->cmd_irq_complete && in_time) {
		mesa->cmd_irq_complete = generation;
		mesa->cmd_irq_seq = mesa->cmd_seq;
		mesa->cmd_irq_at = now;
	} else if ((mesa->cmd_waiting && !mesa->cmd_irq_complete) ||
		   mesa->cmd_late_open) {
		mesa->cmd_late_irqs++;
		mesa->cmd_late_irq_last = generation;
		if (time_before(now, mesa->cmd_deadline_at))
			mesa->cmd_late_in_deadline = true;
	}
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	wake_up(&mesa->irq_wait);

	return IRQ_HANDLED;
}

static int mesa_a9_configure_locked(struct mesa_a9 *mesa)
{
	int ret;

	if (!mesa->powered)
		return -ENODEV;
	if (!mesa->mode_supported)
		return -EOPNOTSUPP;
	if (mesa->configured)
		return 0;

	mesa->spi->max_speed_hz = mesa->xfer_hz;
	mesa->spi->bits_per_word = 8;
	ret = spi_setup(mesa->spi);
	if (!ret)
		mesa->configured = true;
	return ret;
}

static int mesa_a9_spi_locked(struct mesa_a9 *mesa, const void *tx,
			      void *rx, size_t len)
{
	void *tx_dma = NULL, *rx_dma = NULL;
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
		.speed_hz = mesa->xfer_hz,
		.bits_per_word = 8,
	};
	int ret;

	ret = mesa_a9_configure_locked(mesa);
	if (ret)
		return ret;
	if (!len || len > spi_max_transfer_size(mesa->spi))
		return -EMSGSIZE;

	/* Bounce stack, rodata or vmalloc buffers into DMA-safe kmalloc memory. */
	if (tx && (!virt_addr_valid(tx) || object_is_on_stack(tx))) {
		tx_dma = kmemdup(tx, len, GFP_KERNEL);
		if (!tx_dma)
			return -ENOMEM;
		xfer.tx_buf = tx_dma;
	}
	if (rx && (!virt_addr_valid(rx) || object_is_on_stack(rx))) {
		rx_dma = kzalloc(len, GFP_KERNEL);
		if (!rx_dma) {
			kfree_sensitive(tx_dma);
			return -ENOMEM;
		}
		xfer.rx_buf = rx_dma;
	}

	ret = spi_sync_transfer(mesa->spi, &xfer, 1);
	if (!ret && rx_dma)
		memcpy(rx, rx_dma, len);
	kfree_sensitive(tx_dma);
	kfree_sensitive(rx_dma);
	if (!ret && tx == mesa_a9_status_tx && atomic_xchg(&mesa->irq_pending, 0))
		enable_irq(mesa->spi->irq);
	return ret;
}

/* Internal status polls are not constrained by the legacy one-shot counter. */
static int mesa_a9_status_once_locked(struct mesa_a9 *mesa,
				      struct mesa_a9_status *status)
{
	u8 rx[MESA_A9_STATUS_XFER_LEN] = { 0 };
	unsigned int try;
	int ret;

	/*
	 * A status read changes nothing in the sensor, so a reply that does not parse is read again
	 * (twice at most).  On 2026-11-30 one such reply during the patch load stopped the whole
	 * session bring-up for that boot.
	 */
	for (try = 0; try < 3; try++) {
		memset(rx, 0, sizeof(rx));
		ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx, rx, sizeof(rx));
		if (ret)
			return ret;
		ret = mesa_status_parse(rx, sizeof(rx), status, mesa->variant->status_mask);
		if (ret != -EPROTO)
			return ret;
		dev_warn(mesa->dev, "status reply did not parse (try %u): %*ph\n", try + 1,
			 (int)sizeof(rx), rx);
		usleep_range(2000, 3000);
	}
	return ret;
}

/*
 * The completion read of an IRQ-driven command: exactly one 23-byte status
 * transfer, parsed strictly.  A malformed or all-zero reply is -EPROTO, an
 * error and a recovery trigger, never "not ready yet": nothing here reads
 * again.  The caller owns the count, as Apple's status helper does: one read
 * after SetupPatchEnable and after the raw patch, at most two back to back
 * after reset type 2.  Only the state and status bytes are kept, as metadata.
 */
static int mesa_a9_status_strict_locked(struct mesa_a9 *mesa,
					struct mesa_a9_status *status)
{
	u8 rx[MESA_A9_STATUS_XFER_LEN] = { 0 };
	int ret;

	ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx, rx, sizeof(rx));
	if (!ret)
		ret = mesa_a9_status_parse(rx, sizeof(rx), status);
	if (!ret) {
		mesa->cmd_last_state = status->state;
		mesa->cmd_last_status = status->status;
	}
	memzero_explicit(rx, sizeof(rx));
	return ret;
}

/*
 * Arm one physical command: a new sequence number and IRQ generation.  A
 * command that timed out at 500 ms leaves the engine quarantined until its
 * 1000 ms outer deadline.  Refuse a new command before then: merely sampling
 * a new IRQ generation cannot identify a delayed edge from the old physical
 * command.  At the deadline, release the quarantine and sample the current
 * generation, making every old edge stale.  The response timer starts
 * separately after the physical command has actually begun.
 */
static int mesa_a9_cmd_arm_locked(struct mesa_a9 *mesa,
				  enum mesa_a9_cmd_phase phase)
{
	unsigned long flags;
	unsigned int left_ms = 0;
	bool released = false;
	int ret = 0;

	if (mesa->irq_requested)
		synchronize_irq(mesa->spi->irq);
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	if (mesa->cmd_late_open) {
		if (time_before(jiffies, mesa->cmd_deadline_at)) {
			left_ms = jiffies_to_msecs(mesa->cmd_deadline_at -
						    jiffies);
			mesa->cmd_quarantine_refused++;
			ret = -EAGAIN;
			goto out;
		}
		mesa->cmd_deadline_expired++;
		mesa->cmd_late_open = false;
		mesa->cmd_late_in_deadline = false;
		released = true;
	}
	mesa->cmd_seq++;
	mesa->cmd_irq_complete = 0;
	mesa->cmd_irq_at = 0;
	mesa->cmd_irq_start = atomic_read(&mesa->irq_count);
	mesa->cmd_phase = phase;
	mesa->cmd_timed = false;
	mesa->cmd_waiting = true;
out:
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	if (ret)
		dev_info_ratelimited(mesa->dev,
				     "command %s: old response quarantine has %u ms left; refusing new command\n",
				     mesa_a9_cmd_name(phase), left_ms);
	else if (released)
		dev_info(mesa->dev,
			 "command %s: old response quarantine ended at the outer deadline\n",
			 mesa_a9_cmd_name(phase));
	return ret;
}

/* Start the armed command's 500 ms watchdog and 1000 ms deadline now. */
static void mesa_a9_cmd_start_timer_locked(struct mesa_a9 *mesa)
{
	unsigned long flags, now;

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	now = jiffies;
	mesa->cmd_watchdog_at = now + msecs_to_jiffies(MESA_A9_CMD_WATCHDOG_MS);
	mesa->cmd_deadline_at = now + msecs_to_jiffies(MESA_A9_CMD_DEADLINE_MS);
	mesa->cmd_timed = true;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
}

/* Arm a command, start its timer and send it, as one transfer. */
static int mesa_a9_cmd_send_locked(struct mesa_a9 *mesa,
				   enum mesa_a9_cmd_phase phase,
				   const void *tx, size_t len)
{
	unsigned long flags;
	int ret;

	ret = mesa_a9_cmd_arm_locked(mesa, phase);
	if (ret)
		return ret;
	mesa_a9_cmd_start_timer_locked(mesa);
	ret = mesa_a9_spi_locked(mesa, tx, NULL, len);
	if (ret) {
		spin_lock_irqsave(&mesa->cmd_lock, flags);
		mesa->cmd_waiting = false;
		spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	}
	return ret;
}

/*
 * Wait for the edge that completes the armed command.  The 500 ms response
 * watchdog ends the attempt with -ETIMEDOUT: there is no status polling and
 * no grace period up to the 1000 ms deadline.  The outcome is decided under
 * cmd_lock, where the handler recorded the edge against the watchdog, so a
 * late wake-up cannot turn a 501 ms edge into a success; the edge must also
 * belong to this command and phase.  A disarm, remove and shutdown end the wait
 * early.
 */
static int mesa_a9_cmd_wait_locked(struct mesa_a9 *mesa,
				   enum mesa_a9_cmd_phase phase)
{
	unsigned long flags, watchdog;
	bool expired = false;
	u32 seq;
	int ret;

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	seq = mesa->cmd_seq;
	watchdog = mesa->cmd_watchdog_at;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);

	for (;;) {
		unsigned long now = jiffies;

		if (READ_ONCE(mesa->cmd_irq_complete) ||
		    mesa_a9_run_aborted(mesa) || !time_before(now, watchdog))
			break;
		wait_event_timeout(mesa->irq_wait,
				   READ_ONCE(mesa->cmd_irq_complete) != 0 ||
				   mesa_a9_run_aborted(mesa),
				   watchdog - now);
	}

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	if (mesa->cmd_irq_complete) {
		ret = mesa->cmd_irq_seq == seq && mesa->cmd_phase == phase ?
		      0 : -EPROTO;
	} else if (mesa_a9_run_aborted(mesa)) {
		ret = -ECANCELED;
	} else {
		/* Later edges are late: counted, never a completion. */
		expired = true;
		mesa->cmd_watchdog_expired++;
		mesa->cmd_late_open = true;
		ret = -ETIMEDOUT;
	}
	mesa->cmd_waiting = false;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	if (expired)
		dev_warn(mesa->dev,
			 "command %s seq %u: no IRQ by the %d ms response watchdog; attempt ended and is quarantined to %d ms\n",
			 mesa_a9_cmd_name(phase), seq, MESA_A9_CMD_WATCHDOG_MS,
			 MESA_A9_CMD_DEADLINE_MS);
	return ret;
}

/* Edges seen since the command started (wrap-safe). */
static unsigned int mesa_a9_cmd_irqs(struct mesa_a9 *mesa)
{
	unsigned long flags;
	unsigned int irqs;

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	irqs = (unsigned int)atomic_read(&mesa->irq_count) -
	       (unsigned int)mesa->cmd_irq_start;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	return irqs;
}

/* The armed command's IRQ generation and the edge that completed it, if any. */
static void mesa_a9_cmd_generations(struct mesa_a9 *mesa, int *start,
				    int *complete, unsigned long *at)
{
	unsigned long flags;

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	*start = mesa->cmd_irq_start;
	*complete = mesa->cmd_irq_complete;
	if (at)
		*at = mesa->cmd_irq_at;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
}

/* Close the open command: no edge completes it from here on. */
static void mesa_a9_cmd_close_locked(struct mesa_a9 *mesa, int ret)
{
	unsigned long flags;

	spin_lock_irqsave(&mesa->cmd_lock, flags);
	mesa->cmd_waiting = false;
	mesa->cmd_phase = ret ? MESA_A9_CMD_FAILED : MESA_A9_CMD_DONE;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	mesa->cmd_last_ret = ret;
}

/*
 * The power-on half of reset type 2: the rails and delays of
 * mesa_a9_power_on_locked(), but the IRQ, which completes the reset, cannot
 * wait for the 100 ms settle.  It goes on once 1V8 is up and the line is
 * driven, not while it floats with both rails off.  The pin is masked while
 * disabled (IRQ_DISABLE_UNLAZY), so nothing from the power-off half or an
 * earlier command is resent.  Establish the command epoch while the IRQ and
 * both rails are still off, enable delivery after 1V8 is stable enough to
 * drive the line, then raise 3V0.  Thus a 1V8-ramp edge is dropped, while the
 * physical reset-completion edge produced after 3V0 belongs to this epoch.
 */
static int mesa_a9_reset_power_on_locked(struct mesa_a9 *mesa)
{
	int ret;

	if (mesa->powered || mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		return -EIO;
	ret = mesa_a9_cmd_arm_locked(mesa, MESA_A9_CMD_RESET_WAIT);
	if (ret)
		return ret;

	ret = regulator_enable(mesa->vdd_1v8);
	if (ret) {
		dev_err(mesa->dev, "1v8 enable failed: %d\n", ret);
		return ret;
	}
	mesa->vdd_1v8_on = true;

	usleep_range(mesa->on_gap_us, mesa->on_gap_us + 250);
	/* 1V8 is stable now; unmask before 3V0 can release reset. */
	mesa_a9_irq_enable_locked(mesa);

	mesa->reset_rail_on = jiffies;
	ret = regulator_enable(mesa->vdd_3v0);
	if (ret) {
		dev_err(mesa->dev,
			"3v0 enable failed: %d; rolling 1v8 back off\n", ret);
		mesa_a9_power_off_locked(mesa);
		return ret;
	}
	mesa->vdd_3v0_on = true;

	msleep(mesa->on_delay_ms);
	WRITE_ONCE(mesa->powered, true);
	dev_info(mesa->dev, "power on: 1v8 then 3v0 (%u ms settle)\n",
		 mesa->on_delay_ms);
	return 0;
}

/*
 * AppleMesaSEPDriver::resetSensor always asks the physical Mesa provider for
 * reset type 2 before resetSensorAndLoadPatch/prepareSession.  AppleMesa maps
 * that selector to command 0x15, "Power cycle the sensor": on j71t this is a
 * complete 3V0/1V8 rail cycle using the board delays above, not the short
 * 0x14 SPI reset.  A failed UID exchange is retried only after this boundary.
 *
 * The rail cycle is not the completion: the reset stays pending until the
 * sensor IRQ, under the 500 ms response watchdog counted from the end of the
 * rail sequence.  The command stays open for mesa_a9_reset_status_locked(),
 * which reads and validates the completion status.  Without an IRQ line the
 * reset cannot complete and is refused.
 */
static int mesa_a9_reset_locked(struct mesa_a9 *mesa)
{
	enum mesa_a9_rec_reason reason = MESA_A9_REC_NONE;
	unsigned long irq_at = 0;
	int ret;

	mesa->reset_commands++;
	mesa->reset_irq_ready = false;
	mesa->reset_result = -EINPROGRESS;
	mesa->reset_fail_reason = MESA_A9_REC_NONE;
	mesa->reset_irq_start = 0;
	mesa->reset_irq_complete = 0;
	mesa->reset_irqs = 0;
	mesa->reset_irq_ms = 0;
	mesa->reset_status_reads = 0;
	mesa->reset_mask = 0;

	if (!mesa->irq_requested) {
		ret = -ENXIO;
		goto done;
	}
	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on) {
		ret = -EIO;
		goto done;
	}
	ret = mesa_a9_reset_power_on_locked(mesa);
	if (ret)
		goto done;
	mesa->session_sensor_power_cycles++;

	mesa_a9_cmd_start_timer_locked(mesa);
	ret = mesa_a9_cmd_wait_locked(mesa, MESA_A9_CMD_RESET_WAIT);
	mesa->reset_irqs = mesa_a9_cmd_irqs(mesa);
	mesa_a9_cmd_generations(mesa, &mesa->reset_irq_start,
				&mesa->reset_irq_complete, &irq_at);
	if (ret) {
		if (ret == -ETIMEDOUT)
			reason = MESA_A9_REC_RESET_TIMEOUT;
		goto done;
	}
	if (time_after(irq_at, mesa->reset_rail_on))
		mesa->reset_irq_ms = jiffies_to_msecs(irq_at -
						      mesa->reset_rail_on);
	WRITE_ONCE(mesa->cmd_phase, MESA_A9_CMD_RESET_STATUS);
	mesa->reset_irq_ready = true;
	return 0;

done:
	mesa_a9_cmd_close_locked(mesa, ret);
	mesa->reset_result = ret;
	mesa->reset_fail_reason = reason;
	dev_warn(mesa->dev,
		 "reset: failed %d reason=%s irq_start=%d irq_complete=%d irqs=%u\n",
		 ret, mesa_a9_rec_name(reason), mesa->reset_irq_start,
		 mesa->reset_irq_complete, mesa->reset_irqs);
	return ret;
}

/*
 * The provider's reset-completion status, after the accepted IRQ.  Apple's
 * status helper for lastCmd 0x18 reads again, immediately, only when the
 * first strict read failed.  The reset is complete only for reset reason
 * 0x10, 0x20 or 0x40 in status[11] & 0x70; 0x30 (ESD) and every other value
 * end the command, and nothing of handleSensorStatus runs.
 */
static int mesa_a9_reset_status_locked(struct mesa_a9 *mesa,
				       struct mesa_a9_status *st)
{
	enum mesa_a9_rec_reason reason = MESA_A9_REC_NONE;
	int ret;

	if (!mesa->reset_irq_ready ||
	    READ_ONCE(mesa->cmd_phase) != MESA_A9_CMD_RESET_STATUS)
		return -EPERM;
	mesa->reset_irq_ready = false;

	do {
		mesa->reset_status_reads++;
		ret = mesa_a9_status_strict_locked(mesa, st);
	} while (ret && mesa->reset_status_reads < MESA_A9_RESET_STATUS_READS);
	if (ret) {
		reason = ret == -EPROTO ? MESA_A9_REC_BAD_STATUS :
					  MESA_A9_REC_SESSION_STEP;
		goto done;
	}
	mesa->reset_mask = st->flags11 & MESA_A9_STATUS_RESET_MASK;
	if (!mesa_a9_status_reset_reason(st->flags11)) {
		ret = -EIO;
		reason = mesa->reset_mask == MESA_A9_STATUS_RESET_ESD ?
			 MESA_A9_REC_RESET_ESD : MESA_A9_REC_RESET_STATUS;
	}

done:
	mesa_a9_cmd_close_locked(mesa, ret);
	mesa->reset_result = ret;
	mesa->reset_fail_reason = reason;
	if (ret)
		dev_warn(mesa->dev,
			 "reset: failed %d reason=%s irq_start=%d irq_complete=%d irq_after_3v0_ms=%u status_reads=%u mask=%#x\n",
			 ret, mesa_a9_rec_name(reason), mesa->reset_irq_start,
			 mesa->reset_irq_complete, mesa->reset_irq_ms,
			 mesa->reset_status_reads, mesa->reset_mask);
	else
		dev_info(mesa->dev,
			 "reset: complete irq_start=%d irq_complete=%d irqs=%u irq_after_3v0_ms=%u status_reads=%u mask=%#x\n",
			 mesa->reset_irq_start, mesa->reset_irq_complete,
			 mesa->reset_irqs, mesa->reset_irq_ms,
			 mesa->reset_status_reads, mesa->reset_mask);
	return ret;
}

/*
 * Apple completes patch setup asynchronously and reads sensor status from
 * the IRQ path.  Until that edge, Mesa may return an all-zero frame.  Poll a
 * malformed reply as "not ready" for the same bounded interval already used
 * by the patch state machine; a bus error remains terminal.  This helper is
 * deliberately patch-only so other status callers retain their stricter
 * three-read contract.
 */
static int mesa_a9_patch_status_locked(struct mesa_a9 *mesa,
				       struct mesa_a9_status *status)
{
	u8 rx[MESA_A9_STATUS_XFER_LEN] = { 0 };
	int ret;

	/* Seen on the S8000 sensor only; the others keep the strict read. */
	if (mesa->variant->catacomb != MESA_CATACOMB_S8000)
		return mesa_a9_status_once_locked(mesa, status);
	ret = mesa_a9_spi_locked(mesa, mesa_a9_status_tx, rx, sizeof(rx));
	if (ret)
		return ret;
	return mesa_status_parse(rx, sizeof(rx), status,
				 mesa->variant->status_mask);
}
/* An invalid frame during the patch load means "not ready" on S8000 only. */
static bool mesa_a9_patch_not_ready(const struct mesa_a9 *mesa, int ret)
{
	return ret == -EPROTO &&
	       mesa->variant->catacomb == MESA_CATACOMB_S8000;
}

static void mesa_a9_patch_clear_locked(struct mesa_a9 *mesa)
{
	if (mesa->patch_buf) {
		memzero_explicit(mesa->patch_buf, MESA_A9_PATCH_MAX);
		kvfree(mesa->patch_buf);
	}
	mesa->patch_buf = NULL;
	mesa->patch_len = 0;
	mesa->patch_half = -1;
}

static void mesa_a9_calibration_clear_locked(struct mesa_a9 *mesa)
{
	if (mesa->calibration_buf) {
		memzero_explicit(mesa->calibration_buf, MESA_A9_CALIBRATION_MAX);
		kvfree(mesa->calibration_buf);
	}
	mesa->calibration_buf = NULL;
	mesa->calibration_len = 0;
}

static bool mesa_id_matches(struct mesa_a9 *mesa, const struct mesa_a9_status *st)
{
	u16 id = st->context;

	return !st->state && id >= mesa->variant->id_min && id <= mesa->variant->id_max;
}

static int mesa_a9_apply_patch_locked(struct mesa_a9 *mesa)
{
	struct mesa_a9_status st = { };
	unsigned int polls, max_polls;
	int ret;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (mesa->patch_attempted)
		return -EALREADY;
	if (!mesa->patch_buf || !mesa->patch_len || mesa->patch_half >= 0)
		return -EINVAL;

	mesa->patch_attempted = true;
	mesa->patch_result = -EINPROGRESS;

	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_patch_status_locked(mesa, &st);
		if (ret && !mesa_a9_patch_not_ready(mesa, ret))
			goto done;
		if (!ret)
			break;
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls) {
		ret = -ETIMEDOUT;
		goto done;
	}
	if (!mesa_id_matches(mesa, &st)) {
		ret = -ENODEV;
		goto done;
	}

	ret = mesa_a9_spi_locked(mesa, mesa_a9_patch_setup_tx, NULL,
				 sizeof(mesa_a9_patch_setup_tx));
	if (ret)
		goto done;

	/* Apple waits up to one second for kCMDSetupPatchEnable to reach idle. */
	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_patch_status_locked(mesa, &st);
		if (ret && !mesa_a9_patch_not_ready(mesa, ret))
			goto done;
		if (!ret && st.state == 0)
			break;
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls) {
		ret = -ETIMEDOUT;
		goto done;
	}

	/* The SEP-provided blob is the exact raw transfer used by AppleMesa. */
	ret = mesa_a9_spi_locked(mesa, mesa->patch_buf, NULL,
				 mesa->patch_len);
	if (ret)
		goto done;

	max_polls = DIV_ROUND_UP(MESA_A9_PATCH_POLL_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_patch_status_locked(mesa, &st);
		if (ret && !mesa_a9_patch_not_ready(mesa, ret))
			goto done;
		/* AppleMesa case 0x19 gates completion only on status 0x29. */
		if (!ret && st.raw[MESA_A9_STATUS_ST_STATUS] ==
					MESA_A9_PATCH_DONE_STATUS) {
			WRITE_ONCE(mesa->patch_loaded, true);
			mesa->patch_version = st.raw[15] |
				((st.flags9 & BIT(1)) ? BIT(8) : 0);
			ret = 0;
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls)
		ret = -ETIMEDOUT;

done:
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	mesa->patch_result = ret;
	mesa_a9_patch_clear_locked(mesa);
	return ret;
}

/*
 * AppleMesa's patch load, as one IRQ-driven handshake, for a restartable
 * sensor.  SetupPatchEnable
 * (80 60 00 07 00 00 00) goes out at once, with no status read before it.
 * Its IRQ is followed by one strict status read, whose state byte must be
 * zero.  The raw patch then goes out in one transfer, and its IRQ is
 * followed by one strict status read, whose status byte must be 0x29
 * (AppleMesa case 0x19).  Any other answer fails at once; nothing is polled
 * into a timeout.  Each failure names the recovery reason it maps to.  The
 * patch is wiped whatever the outcome.
 */
static int mesa_a9_apply_patch_irq_locked(struct mesa_a9 *mesa)
{
	enum mesa_a9_rec_reason reason = MESA_A9_REC_NONE;
	struct mesa_a9_status st = { };
	int ret;

	/* A refusal below names no recovery reason of an earlier attempt. */
	mesa->patch_fail_reason = MESA_A9_REC_NONE;
	if (!mesa->powered)
		return -ENODEV;
	if (!mesa->patch_buf || !mesa->patch_len || mesa->patch_half >= 0)
		return -EINVAL;
	if (mesa->cmd_phase != MESA_A9_CMD_IDLE &&
	    mesa->cmd_phase != MESA_A9_CMD_DONE &&
	    mesa->cmd_phase != MESA_A9_CMD_FAILED)
		return -EBUSY;
	/* Completion is the sensor IRQ; without one the handshake cannot run. */
	if (!mesa->irq_requested || !mesa->irq_enabled) {
		ret = -ENXIO;
		goto done;
	}

	mesa->patch_attempted = true;
	mesa->patch_result = -EINPROGRESS;
	mesa->patch_fail_reason = MESA_A9_REC_NONE;
	mesa->patch_setup_irqs = 0;
	mesa->patch_upload_irqs = 0;
	mesa->patch_setup_irq_start = 0;
	mesa->patch_setup_irq_complete = 0;
	mesa->patch_upload_irq_start = 0;
	mesa->patch_upload_irq_complete = 0;

	ret = mesa_a9_cmd_send_locked(mesa, MESA_A9_CMD_SETUP_WAIT,
				      mesa_a9_patch_setup_tx,
				      sizeof(mesa_a9_patch_setup_tx));
	if (ret) {
		reason = MESA_A9_REC_SESSION_STEP;
		goto done;
	}
	ret = mesa_a9_cmd_wait_locked(mesa, MESA_A9_CMD_SETUP_WAIT);
	mesa->patch_setup_irqs = mesa_a9_cmd_irqs(mesa);
	mesa_a9_cmd_generations(mesa, &mesa->patch_setup_irq_start,
				&mesa->patch_setup_irq_complete, NULL);
	if (ret) {
		if (ret == -ETIMEDOUT)
			reason = MESA_A9_REC_SETUP_TIMEOUT;
		goto done;
	}
	WRITE_ONCE(mesa->cmd_phase, MESA_A9_CMD_SETUP_STATUS);
	ret = mesa_a9_status_strict_locked(mesa, &st);
	if (ret) {
		reason = ret == -EPROTO ? MESA_A9_REC_BAD_STATUS :
					  MESA_A9_REC_SESSION_STEP;
		goto done;
	}
	if (st.state != 0) {
		ret = -EIO;
		reason = MESA_A9_REC_BAD_STATUS;
		goto done;
	}

	/* The SEP-provided blob is the exact raw transfer used by AppleMesa. */
	ret = mesa_a9_cmd_send_locked(mesa, MESA_A9_CMD_UPLOAD_WAIT,
				      mesa->patch_buf, mesa->patch_len);
	if (ret) {
		reason = MESA_A9_REC_SESSION_STEP;
		goto done;
	}
	ret = mesa_a9_cmd_wait_locked(mesa, MESA_A9_CMD_UPLOAD_WAIT);
	mesa->patch_upload_irqs = mesa_a9_cmd_irqs(mesa);
	mesa_a9_cmd_generations(mesa, &mesa->patch_upload_irq_start,
				&mesa->patch_upload_irq_complete, NULL);
	if (ret) {
		if (ret == -ETIMEDOUT)
			reason = MESA_A9_REC_UPLOAD_TIMEOUT;
		goto done;
	}
	WRITE_ONCE(mesa->cmd_phase, MESA_A9_CMD_UPLOAD_STATUS);
	ret = mesa_a9_status_strict_locked(mesa, &st);
	if (ret) {
		reason = ret == -EPROTO ? MESA_A9_REC_BAD_STATUS :
					  MESA_A9_REC_SESSION_STEP;
		goto done;
	}
	if (st.status != MESA_A9_PATCH_DONE_STATUS) {
		ret = -EIO;
		reason = MESA_A9_REC_PATCH_STATUS;
		goto done;
	}
	WRITE_ONCE(mesa->patch_loaded, true);
	mesa->patch_version = st.raw[15] | ((st.flags9 & BIT(1)) ? BIT(8) : 0);

done:
	mesa_a9_cmd_close_locked(mesa, ret);
	mesa->patch_fail_reason = reason;
	if (ret)
		dev_warn(mesa->dev,
			 "patch: failed %d reason=%s state=%#x status=%#x setup_irqs=%u upload_irqs=%u setup_irq=%d/%d upload_irq=%d/%d\n",
			 ret, mesa_a9_rec_name(reason), mesa->cmd_last_state,
			 mesa->cmd_last_status, mesa->patch_setup_irqs,
			 mesa->patch_upload_irqs, mesa->patch_setup_irq_start,
			 mesa->patch_setup_irq_complete,
			 mesa->patch_upload_irq_start,
			 mesa->patch_upload_irq_complete);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	mesa->patch_result = ret;
	mesa_a9_patch_clear_locked(mesa);
	memzero_explicit(&st, sizeof(st));
	return ret;
}

static int mesa_a9_sbio_xfer(u8 command, const void *input, size_t input_len,
			     void *output, size_t output_capacity,
			     size_t *output_len, u32 *sep_status)
{
	int ret;

	ret = apple_sep_a9_sbio_transfer(command, input, input_len, output,
					 output_capacity, output_len, sep_status);
	return ret;
}

/*
 * sendDeviceSerialNumberToSbio (0xfffffff0066ad7a4) sends
 * IOPlatformSerialNumber only when it is exactly 12 characters; otherwise it
 * skips 0x48 and returns success.  The device tree property may be a bare 12
 * bytes, a NUL-terminated 13 or zero padded; the string length decides, not
 * the property length.  Returns 1 with the serial copied, 0 when Apple would
 * skip the command.  The value never leaves this function except as the
 * 0x48 payload.
 */
static int mesa_a9_platform_serial(u8 serial[12])
{
	struct device_node *root;
	const char *property;
	int len, ret = 0;

	root = of_find_node_by_path("/");
	if (!root)
		return 0;
	property = of_get_property(root, "serial-number", &len);
	if (property && len >= 12 && strnlen(property, len) == 12) {
		memcpy(serial, property, 12);
		ret = 1;
	}
	of_node_put(root);
	return ret;
}

/*
 * AppleMesaSEPDriver::setCalibrationData (0xfffffff0066aa548) prefixes the
 * signed blob with a little-endian u32 source and sends the whole record as
 * SBIO 0x5b; 0x12e is "signature is not valid", 0x12f "serial number in
 * calibration doesn't match sensor serial number".  The live registry names
 * this unit's accepted source as FDR (3).  Only the flow may issue this step,
 * and the single-use staging is wiped whatever the outcome.
 */
static int mesa_a9_calibration_load_locked(struct mesa_a9 *mesa,
					   struct mesa_a9_flow_result *r)
{
	u8 *request = NULL;
	size_t request_len, out_len = 0;
	int ret;

	r->failed_cmd = 0x5b;
	if (!mesa_a9_flow_step_allowed(&mesa->flow, MESA_A9_STEP_CAL_LOAD) ||
	    !mesa->powered || mesa->calibration_attempted ||
	    mesa->calibration_accepted) {
		ret = -EPERM;
		goto done;
	}
	if (!mesa->calibration_buf || !mesa->calibration_len) {
		ret = -ENODATA;
		goto done;
	}
	if (check_add_overflow(mesa->calibration_len, sizeof(u32),
			       &request_len)) {
		ret = -EOVERFLOW;
		goto done;
	}

	mesa->calibration_gate_met = true;
	mesa->calibration_attempted = true;
	mesa->calibration_result = -EINPROGRESS;
	request = kvzalloc(request_len, GFP_KERNEL);
	if (!request) {
		ret = -ENOMEM;
		goto done;
	}
	put_unaligned_le32(MESA_A9_CALIBRATION_SOURCE_FDR, request);
	memcpy(request + sizeof(u32), mesa->calibration_buf,
	       mesa->calibration_len);

	ret = mesa_a9_sbio_xfer(0x5b, request, request_len, NULL, 0,
				&out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
	/* Once accepted, the calibration lives in the SEP: never sent again. */
	if (!ret)
		mesa->calibration_accepted = true;
done:
	if (request) {
		memzero_explicit(request, request_len);
		kvfree(request);
	}
	/* The same-unit FDR blob is single-use staging, even on failure. */
	mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

/* 0x63 takes no input and must return exactly the 28-byte info record. */
static int mesa_a9_calibration_info_locked(struct mesa_a9 *mesa,
					   struct mesa_a9_flow_result *r)
{
	u8 info[MESA_A9_CALIBRATION_INFO_LEN] = { };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x63;
	ret = mesa_a9_sbio_xfer(0x63, NULL, 0, info, sizeof(info),
				&out_len, &r->sep_status);
	if (!ret && out_len != sizeof(info))
		ret = -EPROTO;
	if (!ret)
		mesa->calibration_info_len = out_len;
	memzero_explicit(info, sizeof(info));
	return ret;
}

/*
 * Last step of setCalibrationData.  Apple logs and ignores a 0x48 failure,
 * and so does the flow for an SEP application status; a transport or
 * protocol failure leaves the mailbox unusable and stops it.  An absent or
 * non-12-character serial is Apple's skip, not a failure.
 */
static int mesa_a9_calibration_serial_locked(struct mesa_a9 *mesa,
					     struct mesa_a9_flow_result *r)
{
	u8 device_serial[12] = { };
	size_t out_len = 0;
	int ret = 0;

	r->failed_cmd = 0x48;
	if (!mesa_a9_platform_serial(device_serial)) {
		mesa->calibration_device_serial_skipped = true;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x48, device_serial, sizeof(device_serial),
				NULL, 0, &out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret)
		mesa->calibration_device_serial_sent = true;
done:
	memzero_explicit(device_serial, sizeof(device_serial));
	return ret;
}

/*
 * Carry one opaque SEP parameter record to Mesa exactly as AppleMesa's
 * command 0x16 does: fixed 64-byte 0x50 frame, payload at byte seven, zero
 * fill and a little-endian CRC over bytes 0..61.  The reply is asynchronous;
 * Apple accepts sensor status byte 8 equal to either zero or 0x29.
 */
#define MESA_T8010_PARAM2_LEN	77
#define MESA_CONTAINER_OVERHEAD	9

static int mesa_send_container(struct mesa_a9 *mesa, const u8 *payload,
			       size_t payload_len, size_t frame_len)
{
	u8 frame[MESA_T8010_PARAM2_LEN] = {};
	int irqs = atomic_read(&mesa->irq_count);
	int ret;

	if (!payload_len || frame_len < MESA_CONTAINER_OVERHEAD ||
	    frame_len > sizeof(frame) || payload_len > frame_len - MESA_CONTAINER_OVERHEAD)
		return -EINVAL;
	frame[0] = 0x80;
	frame[1] = mesa->variant->param_opcode;
	put_unaligned_le16(frame_len, frame + 3);
	memcpy(frame + 7, payload, payload_len);
	put_unaligned_le16(mesa_a9_crc16(frame, frame_len - 2), frame + frame_len - 2);
	ret = mesa_a9_spi_locked(mesa, frame, NULL, frame_len);
	memzero_explicit(frame, sizeof(frame));
	if (ret || !mesa->variant->sanddollar)
		return ret;
	if (!wait_event_timeout(mesa->irq_wait, atomic_read(&mesa->irq_count) != irqs,
				msecs_to_jiffies(MESA_A9_SESSION_WAIT_MS)))
		return -ETIMEDOUT;
	return 0;
}

static int mesa_a9_send_encrypted_params_locked(struct mesa_a9 *mesa,
						const u8 *payload, size_t payload_len,
						size_t frame_len)
{
	struct mesa_a9_status st = {};
	unsigned int max_polls, polls;
	int ret;

	ret = mesa_send_container(mesa, payload, payload_len, frame_len);
	if (ret)
		return ret;
	if (!mesa->variant->sanddollar)
		msleep(MESA_A9_SESSION_WAIT_MS);
	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			return ret;
		if (st.state == 0 &&
		    (st.status == 0 || st.status == MESA_A9_PATCH_DONE_STATUS))
			return 0;
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	return -ETIMEDOUT;
}

/*
 * AppleMesaSEPDriver::applySensorParams(coverageParamsOnly=0) for command
 * mode 1 on this j71t sensor applies exactly two encrypted records: SBIO 0x5d
 * with the LE32 signal-quality level, then SBIO 0x5c with four zero bytes.
 * The level ivar (this+0x1d28) is written only by the "SignalQuality"
 * property setter, which libBKDM1 never calls, so it is zero on this cold
 * path.  Each non-empty reply goes to the physical sensor in the 0x50
 * carrier above.  idleSensor first has no physical effect from session
 * state 2.  Apple answers SEP status 0x12d with a full reload, which this
 * port does not implement; the flow stops on it.  The same routine runs after
 * the patch and again inside setCalibrationData after 0x63.
 */
static int mesa_a9_apply_sensor_params_locked(struct mesa_a9 *mesa,
					       struct mesa_a9_flow_result *r)
{
	u8 input[4] = { };
	u8 output[MESA_T8010_PARAM2_LEN - MESA_CONTAINER_OVERHEAD] = { };
	const u8 commands[] = { 0x5d, 0x5c, 0x6a };
	size_t output_len;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < (mesa->variant->sanddollar ? ARRAY_SIZE(commands) : 2); i++) {
		bool extra = commands[i] == 0x6a;
		size_t frame_len = extra ? mesa->variant->extra_param_len : MESA_A9_ENCRYPTED_FRAME_LEN;
		size_t cap = extra ? sizeof(output) : mesa->variant->param_max;

		output_len = 0;
		r->sep_status = 0;
		r->failed_cmd = commands[i];
		ret = mesa_a9_sbio_xfer(commands[i], extra ? NULL : input,
					extra ? 0 : sizeof(input),
					output, cap, &output_len,
					&r->sep_status);
		if (!ret && extra && !output_len)
			continue;
		if (ret || !output_len || output_len > cap) {
			if (!ret)
				ret = -EPROTO;
			goto done;
		}

		r->failed_cmd = mesa->variant->param_opcode;
		ret = mesa_a9_send_encrypted_params_locked(mesa, output,
							 output_len, frame_len);
		memzero_explicit(output, sizeof(output));
		if (ret)
			goto done;
	}
	/* Type 3 can also use 0x6f; its enabling flag is unread. */
	r->failed_cmd = 0;
done:
	memzero_explicit(input, sizeof(input));
	memzero_explicit(output, sizeof(output));
	return ret;
}

/*
 * The rest of Apple's loadPatch path.  The 20-byte module-serial read is
 * intentionally omitted: it is a read-only cache population in XNU and no
 * byte from it is consumed by the SEP.  0x01 and 0x1f are unconditional in
 * Apple's path; the two-byte 0x1f value is kept only as non-secret
 * state-machine metadata.
 */
static int mesa_a9_commit_locked(struct mesa_a9_flow_result *r)
{
	size_t output_len = 0;
	int ret;

	r->failed_cmd = 0x01;
	ret = mesa_a9_sbio_xfer(0x01, NULL, 0, NULL, 0, &output_len,
				&r->sep_status);
	if (!ret && output_len)
		ret = -EPROTO;
	return ret;
}

static int mesa_a9_operation_state_locked(struct mesa_a9 *mesa,
					  struct mesa_a9_flow_result *r)
{
	u8 commit_reply[2] = { };
	size_t output_len = 0;
	int ret;

	r->failed_cmd = 0x1f;
	ret = mesa_a9_sbio_xfer(0x1f, NULL, 0, commit_reply,
				sizeof(commit_reply), &output_len,
				&r->sep_status);
	if (!ret && output_len != sizeof(commit_reply))
		ret = -EPROTO;
	if (!ret) {
		mesa->session_commit_value = get_unaligned_le16(commit_reply);
		mesa->session_commit_complete = true;
	}
	memzero_explicit(commit_reply, sizeof(commit_reply));
	return ret;
}

/*
 * AppleMesa's command-mode-1 sensor transforms used during session setup.
 * The request is one 0x80-framed command (0x72 or 0x73).  The sensor then
 * reports state 7 and the complete response length in the normal status
 * record.  Apple follows with readSensorData (0x13), clocks the response, and
 * takes the transform bytes at offset 9.  Both exchanges are volatile: they
 * neither address nor write sensor NVM.
 */
static int mesa_read_transform(struct mesa_a9 *mesa, u8 *output, size_t output_len,
			       bool final_status, bool check_crc)
{
	struct mesa_a9_status st = {};
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b, 0, 0, 0 };
	u8 rx[MESA_A9_SENSOR_REPLY_OVERHEAD +
	      MESA_A9_COUNTER_RESPONSE_LEN] = { };
	u8 zeros[sizeof(rx)] = { };
	const size_t rx_len = MESA_A9_SENSOR_REPLY_OVERHEAD + output_len;
	unsigned int max_polls, polls;
	int ret;

	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			goto done;
		if (st.state == 7) {
			if (st.context != rx_len) {
				ret = -EPROTO;
				goto done;
			}
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls) {
		ret = -ETIMEDOUT;
		goto done;
	}

	put_unaligned_le32(rx_len, read_cmd + 7);
	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret)
		goto done;
	ret = mesa_a9_spi_locked(mesa, zeros, rx, rx_len);
	if (ret)
		goto done;
	if (check_crc) {
		ret = mesa_a9_sensor_response_extract(rx, rx_len, output, output_len);
		if (ret)
			goto done;
		mesa->session_sensor_crc_ok++;
	} else {
		memcpy(output, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, output_len);
	}

	if (final_status)
		ret = mesa_a9_status_once_locked(mesa, &st);
done:
	memzero_explicit(rx, sizeof(rx));
	memzero_explicit(zeros, sizeof(zeros));
	return ret;
}

static int mesa_a9_sensor_transform_locked(struct mesa_a9 *mesa, u8 command,
					   const u8 *input, size_t input_len,
					   u8 *output, size_t output_len)
{
	u8 tx[7 + MESA_A9_COUNTER_RESPONSE_LEN] = {};
	const size_t tx_len = 7 + input_len;
	int ret;

	if ((command != 0x72 && command != 0x73) || !input || !output ||
	    !input_len || input_len > sizeof(tx) - 7 ||
	    !output_len || output_len > MESA_A9_COUNTER_RESPONSE_LEN)
		return -EINVAL;

	tx[0] = 0x80;
	tx[1] = command;
	put_unaligned_le32(tx_len, tx + 3);
	memcpy(tx + 7, input, input_len);
	ret = mesa_a9_spi_locked(mesa, tx, NULL, tx_len);
	memzero_explicit(tx, sizeof(tx));
	if (ret)
		return ret;
	return mesa_read_transform(mesa, output, output_len, true,
				   command != 0x72 || !mesa->variant->sanddollar);
}

static int mesa_t8010_module_serial(struct mesa_a9 *mesa, struct mesa_a9_flow_result *r)
{
	struct mesa_a9_status st;
	u8 request[64] = {}, response[64] = {}, serial[20] = {};
	size_t len;
	int ret;

	ret = mesa_a9_status_once_locked(mesa, &st);
	if (ret)
		return ret;
	r->failed_cmd = 0x31;
	ret = mesa_a9_sbio_xfer(0x31, NULL, 0, request, sizeof(request), &len, &r->sep_status);
	if (!ret && len != sizeof(request))
		ret = -EPROTO;
	if (ret)
		goto out;
	r->failed_cmd = mesa->variant->param_opcode;
	ret = mesa_send_container(mesa, request, sizeof(request),
				  mesa->variant->module_serial_len);
	if (ret)
		goto out;
	ret = mesa_read_transform(mesa, response, sizeof(response), false, true);
	if (ret)
		goto out;
	r->failed_cmd = 0x32;
	ret = mesa_a9_sbio_xfer(0x32, response, sizeof(response), serial, sizeof(serial),
				&len, &r->sep_status);
	if (!ret && len != 18 && len != 20)
		ret = -EPROTO;
out:
	memzero_explicit(request, sizeof(request));
	memzero_explicit(response, sizeof(response));
	memzero_explicit(serial, sizeof(serial));
	return ret;
}

/* One complete, volatile 0x15 -> sensor 0x72 -> 0x16 exchange. */
static int mesa_a9_key_exchange_locked(struct mesa_a9 *mesa, u32 session_type,
					       u8 *failed_cmd,
					       u32 *last_sep_status)
{
	u8 request[4] = { };
	u8 challenge[MESA_A9_KX_LEN] = { };
	u8 response[MESA_A9_KX_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	*failed_cmd = 0;
	*last_sep_status = 0;
	put_unaligned_le32(session_type, request);

	ret = mesa_a9_sbio_xfer(0x15, request, sizeof(request), challenge,
				sizeof(challenge), &out_len, &status);
	*last_sep_status = status;
	if (ret || out_len != sizeof(challenge)) {
		if (!ret)
			ret = -EPROTO;
		*failed_cmd = 0x15;
		goto done;
	}

	ret = mesa_a9_sensor_transform_locked(mesa, 0x72, challenge,
					      sizeof(challenge), response,
					      sizeof(response));
	if (ret) {
		*failed_cmd = 0x72;
		goto done;
	}

	out_len = 0;
	status = 0;
	ret = mesa_a9_sbio_xfer(0x16, response, sizeof(response), NULL, 0,
				&out_len, &status);
	*last_sep_status = status;
	if (ret || out_len) {
		if (!ret)
			ret = -EPROTO;
		*failed_cmd = 0x16;
	}

done:
	memzero_explicit(request, sizeof(request));
	memzero_explicit(challenge, sizeof(challenge));
	memzero_explicit(response, sizeof(response));
	return ret;
}

/*
 * The physical half of handleSensorStatus after reset type 2: one fresh
 * status, SensorID 0x3350 in state 0, command mode from status byte 12 and
 * the composite sensor type from bytes 8 and 10.  With no AP session yet
 * there is no 0x19/0x1a teardown.  The record is kept for 0x17.
 */
static int mesa_a9_session_status_locked(struct mesa_a9 *mesa,
					 struct mesa_a9_status *st,
					 struct mesa_a9_flow_result *r)
{
	int ret;

	if (mesa->variant->restartable) {
		/* The accepted reset-completion status, read once or twice. */
		ret = mesa_a9_reset_status_locked(mesa, st);
		if (ret)
			return ret;
		/*
		 * AppleMesaSEPDriver::handleSensorStatus returns without
		 * updating the AP session or sending 0x19 when raw byte 8 is
		 * 0x00, 0x29 or 0x3d.  They are physical reset states, not a
		 * valid reset-completion callback.
		 */
		if (st->raw[8] == 0x00 || st->raw[8] == 0x29 ||
		    st->raw[8] == 0x3d) {
			r->sensor_reset = true;
			return -EPROTO;
		}
	} else {
		ret = mesa_a9_status_once_locked(mesa, st);
		if (ret)
			return ret;
	}
	if (!mesa_id_matches(mesa, st))
		return -ENODEV;
	mesa->session_status_samples++;
	switch (st->raw[12]) {
	case 0x50:
		r->command_mode = 1;
		break;
	case 0x51:
		r->command_mode = 2;
		break;
	case 0x52:
		r->command_mode = 3;
		break;
	case 0x54:
		r->command_mode = 4;
		break;
	default:
		return -EPROTO;
	}
	r->sensor_type = (st->raw[8] & 0x3f) | st->raw[10];
	mesa->session_command_mode = r->command_mode;
	mesa->session_sensor_type = r->sensor_type;
	return 0;
}

/*
 * kCMDGetSerialNum (AppleMesa command 0): header 80 70 00 07 00 00 00, then
 * the usual data-available status (state 7, 27 bytes), readSensorData and a
 * 27-byte reply whose bytes 9..24 are the 16-byte sensor serial.  Apple checks
 * only the length (0x1b; 0x0b is the error reply), not the CRC.
 */
#define MESA_A9_SERIAL_LEN		16
#define MESA_A9_SERIAL_REPLY_LEN	27

static int mesa_a9_sensor_serial_locked(struct mesa_a9 *mesa,
					u8 serial[MESA_A9_SERIAL_LEN])
{
	static const u8 tx[7] = { 0x80, 0x70, 0x00, 0x07, 0x00, 0x00, 0x00 };
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b, 0, 0, 0 };
	u8 rx[MESA_A9_SERIAL_REPLY_LEN] = { };
	u8 zeros[MESA_A9_SERIAL_REPLY_LEN] = { };
	struct mesa_a9_status st = { };
	unsigned int max_polls, polls;
	u16 crc;
	int ret;

	ret = mesa_a9_spi_locked(mesa, tx, NULL, sizeof(tx));
	if (ret)
		return ret;

	max_polls = DIV_ROUND_UP(MESA_A9_SESSION_WAIT_MS,
				 MESA_A9_POLL_INTERVAL_MS);
	for (polls = 0; polls < max_polls; polls++) {
		ret = mesa_a9_status_once_locked(mesa, &st);
		if (ret)
			return ret;
		if (st.state == 7) {
			if (st.context != sizeof(rx)) {
				dev_err(&mesa->spi->dev,
					"serial: data-available length %u, want %zu\n",
					st.context, sizeof(rx));
				return -EPROTO;
			}
			break;
		}
		msleep(MESA_A9_POLL_INTERVAL_MS);
	}
	if (polls == max_polls)
		return -ETIMEDOUT;

	put_unaligned_le32(sizeof(rx), read_cmd + 7);
	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret)
		return ret;
	ret = mesa_a9_spi_locked(mesa, zeros, rx, sizeof(rx));
	if (ret)
		return ret;

	crc = (u16)rx[sizeof(rx) - 2] | (u16)rx[sizeof(rx) - 1] << 8;
	dev_info(&mesa->spi->dev, "serial: read 27 bytes, crc_ok=%u\n",
		 mesa_a9_crc16(rx, sizeof(rx) - 2) == crc);
	memcpy(serial, rx + MESA_A9_SENSOR_PAYLOAD_OFFSET, MESA_A9_SERIAL_LEN);

	/* Same trailing validity poll as the other data replies. */
	return mesa_a9_status_once_locked(mesa, &st);
}

/* The CALB payload contains the sensor serial at offset 0x1c. */
static const u8 *mesa_a9_calibration_serial(const struct mesa_a9 *mesa)
{
	const u8 *buf = mesa->calibration_buf;
	size_t i;

	if (!buf || mesa->calibration_len < 0x200)
		return NULL;
	for (i = 0x10; i < 0x200; i++) {
		if (i + 0x0c + MESA_A9_SERIAL_LEN > mesa->calibration_len)
			break;
		if (!memcmp(buf + i, "CALB", 4))
			return buf + i + 0x0c;
	}
	return NULL;
}

/*
 * prepareSession: AppleMesa command 0 (kCMDGetSerialNum), then SBIO 0x17 with
 * the 16-byte sensor serial.  Not the status record: sepOS stores these bytes,
 * derives the type-1 pairing key from them and checks the calibration serial
 * against them (from reverse engineering of sepOS for this device).
 */
static int mesa_a9_session_report_locked(struct mesa_a9 *mesa,
					 const struct mesa_a9_status *st,
					 struct mesa_a9_flow_result *r)
{
	u8 serial[MESA_A9_SERIAL_LEN] = { };
	const u8 *expected = mesa_a9_calibration_serial(mesa);
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x70;
	ret = mesa_a9_sensor_serial_locked(mesa, serial);
	if (ret) {
		dev_err(&mesa->spi->dev, "serial: GetSerialNum failed %d\n", ret);
		return ret;
	}
	/*
	 * Session-only diagnostics have no calibration. Sanddollar uses
	 * another record layout. On T7000 reject a mismatch before reporting
	 * the serial or submitting calibration; keep S8000 diagnostic-only.
	 */
	if (mesa->calibration_len && !mesa->variant->sanddollar) {
		int match = expected ? !memcmp(expected, serial, sizeof(serial)) : -1;

		if (mesa->variant->catacomb == MESA_CATACOMB_T7000) {
			if (match != 1) {
				memzero_explicit(serial, sizeof(serial));
				return -EINVAL;
			}
		} else {
			dev_info(&mesa->spi->dev, "serial: matches_calibration=%d\n",
				 match);
		}
	}

	r->failed_cmd = 0x17;
	ret = mesa_a9_sbio_xfer(0x17, serial, sizeof(serial), NULL, 0,
				&out_len, &r->sep_status);
	memzero_explicit(serial, sizeof(serial));
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret) {
		mesa->session_status_reports++;
		r->failed_cmd = 0;
	}
	return ret;
}

/* initializeSequenceCounter: 0x42 -> sensor 0x73 -> 0x18, all volatile. */
static int mesa_a9_session_counter_locked(struct mesa_a9 *mesa,
					  struct mesa_a9_flow_result *r)
{
	u8 counter_challenge[MESA_A9_COUNTER_RESPONSE_LEN] = { };
	u8 counter_response[MESA_A9_COUNTER_RESPONSE_LEN] = { };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x42;
	ret = mesa_a9_sbio_xfer(0x42, NULL, 0, counter_challenge,
				mesa->variant->counter_len, &out_len,
				&r->sep_status);
	if (!ret && out_len != mesa->variant->counter_len)
		ret = -EPROTO;
	if (ret)
		goto done;
	r->failed_cmd = 0x73;
	ret = mesa_a9_sensor_transform_locked(mesa, 0x73, counter_challenge,
					      mesa->variant->counter_len,
					      counter_response,
					      sizeof(counter_response));
	if (ret)
		goto done;
	out_len = 0;
	r->failed_cmd = 0x18;
	ret = mesa_a9_sbio_xfer(0x18, counter_response,
				sizeof(counter_response), NULL, 0,
				&out_len, &r->sep_status);
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret) {
		mesa->session_counter_complete = true;
		r->failed_cmd = 0;
	}
done:
	memzero_explicit(counter_challenge, sizeof(counter_challenge));
	memzero_explicit(counter_response, sizeof(counter_response));
	return ret;
}

/* loadPatch normalizes automatic type 4 to LE16 2 for the 0x6e sensor. */
static int mesa_a9_patch_fetch_locked(struct mesa_a9 *mesa,
				      struct mesa_a9_flow_result *r)
{
	u8 patch_type[2] = { 2, 0 };
	size_t out_len = 0;
	int ret;

	r->failed_cmd = 0x5f;
	mesa_a9_patch_clear_locked(mesa);
	mesa->patch_buf = kvzalloc(MESA_A9_PATCH_MAX, GFP_KERNEL);
	if (!mesa->patch_buf)
		return -ENOMEM;
	ret = mesa_a9_sbio_xfer(0x5f, patch_type, sizeof(patch_type),
				mesa->patch_buf, MESA_A9_PATCH_MAX,
				&out_len, &r->sep_status);
	if (!ret && (!out_len || out_len > MESA_A9_PATCH_MAX))
		ret = -EPROTO;
	if (ret) {
		mesa_a9_patch_clear_locked(mesa);
		return ret;
	}
	mesa->patch_len = out_len;
	mesa->session_patch_len = out_len;
	mesa->patch_half = -1;
	return 0;
}

static int mesa_a9_reset_status_callback_locked(struct mesa_a9 *mesa);

/* Run exactly one flow step; every payload stays inside these helpers. */
static int mesa_a9_flow_run_step_locked(struct mesa_a9 *mesa,
					enum mesa_a9_step step,
					struct mesa_a9_status *st,
					struct mesa_a9_flow_result *r)
{
	int ret;

	if (!mesa_a9_flow_step_allowed(&mesa->flow, step))
		return -EPERM;

	switch (step) {
	case MESA_A9_STEP_RESET:
		mesa->flow.sanddollar = mesa->variant->sanddollar;
		mesa->flow.pair_failcode = mesa->variant->pair_failcode;
		/* With apple,aop-mesa the owner sends the AOP's reset notices. */
		mesa->flow.restartable = mesa->variant->restartable;
		/* resetSensorAndLoadPatch: reset type 2 is a full rail cycle. */
		if (mesa->variant->restartable)
			return mesa_a9_reset_locked(mesa);	/* IRQ-completed */
		return mesa_a9_session_power_cycle_locked(mesa);
	case MESA_A9_STEP_STATUS:
		return mesa_a9_session_status_locked(mesa, st, r);
	case MESA_A9_STEP_TEARDOWN:
		r->failed_cmd = MESA_A9_SBIO_TEARDOWN_RESET;
		ret = mesa_a9_reset_status_callback_locked(mesa);
		if (!ret)
			r->failed_cmd = 0;
		return ret;
	case MESA_A9_STEP_REPORT:
		return mesa_a9_session_report_locked(mesa, st, r);
	case MESA_A9_STEP_PAIR:
		if (mesa->variant->sanddollar &&
		    mesa->session_sensor_type != mesa->variant->patch_state &&
		    mesa->session_sensor_type != mesa->variant->flagged_state)
			mesa->flow.pair_failcode = 0;
		/*
		 * prepareNotPairedSession leaves outEstablishPaired=true for
		 * generation 1, type 0x6e and failcode 4, so prepareSession runs
		 * performKeyExchange(type 1).
		 */
		mesa->session_exchange_type = 1;
		ret = mesa_a9_key_exchange_locked(mesa, 1, &r->failed_cmd,
						  &r->sep_status);
		if (!ret)
			mesa->session_exchange_complete = true;
		return ret;
	case MESA_A9_STEP_COUNTER:
		return mesa_a9_session_counter_locked(mesa, r);
	case MESA_A9_STEP_PATCH_FETCH:
		if (mesa->variant->sanddollar &&
		    (st->status == 0 || st->status == 0x1d || st->status == 0x3d ||
		     (mesa->session_sensor_type != mesa->variant->patch_state &&
		      !(mesa->session_sensor_type == mesa->variant->flagged_state &&
			(st->status & BIT(7)))))) {
			dev_warn(mesa->dev, "state %#x (raw %#x): patch type 1 selection is not implemented (condition unread)\n",
				 mesa->session_sensor_type, st->status);
			return -EOPNOTSUPP;
		}
		return mesa_a9_patch_fetch_locked(mesa, r);
	case MESA_A9_STEP_PATCH_LOAD:
		r->failed_cmd = 0x06;
		if (mesa->variant->restartable)
			return mesa_a9_apply_patch_irq_locked(mesa);
		return mesa_a9_apply_patch_locked(mesa);
	case MESA_A9_STEP_PARAMS:
		ret = mesa_a9_apply_sensor_params_locked(mesa, r);
		if (!ret)
			mesa->session_params_complete = true;
		return ret;
	case MESA_A9_STEP_COMMIT:
		if (mesa->variant->sanddollar) {
			ret = mesa_t8010_module_serial(mesa, r);
			if (ret)
				return ret;
		}
		return mesa_a9_commit_locked(r);
	case MESA_A9_STEP_OPSTATE:
		return mesa_a9_operation_state_locked(mesa, r);
	case MESA_A9_STEP_CAL_LOAD:
		return mesa_a9_calibration_load_locked(mesa, r);
	case MESA_A9_STEP_CAL_INFO:
		return mesa_a9_calibration_info_locked(mesa, r);
	case MESA_A9_STEP_CAL_PARAMS:
		ret = mesa_a9_apply_sensor_params_locked(mesa, r);
		if (!ret)
			mesa->calibration_params_complete = true;
		return ret;
	case MESA_A9_STEP_CAL_SERIAL:
		return mesa_a9_calibration_serial_locked(mesa, r);
	default:
		return -EPERM;
	}
}

#define MESA_A9_NOTIFY_TAGS (BIT(1) | BIT(2) | BIT(3) | BIT(APPLE_SEP_A9_NOTIFY_DEVICE_LIST))

static bool mesa_bio_present(struct mesa_a9 *mesa)
{
	return READ_ONCE(mesa->session_ready) && READ_ONCE(mesa->powered) &&
	       READ_ONCE(mesa->patch_loaded);
}

/* Keep the readiness event, discovery and request admission consistent. */
static int mesa_bio_check_ready(struct mesa_a9 *mesa)
{
	if (!mesa_bio_present(mesa) || READ_ONCE(mesa->bio.needs_recovery))
		return -ENODEV;

	return apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
}

/*
 * SBIO 0x19 closes the AP session that an earlier run opened.  Apple sends
 * it from the valid reset-completion status callback before the next
 * prepareSession.  Linux does not model Apple's active-provider predicate
 * for selecting 0x1a, so 0x19 is the only parity-safe command here.  It
 * takes no input and must return no output and SEP status zero; any failure
 * leaves the session marked open.
 */
static int mesa_a9_session_teardown_locked(struct mesa_a9 *mesa)
{
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	mesa->session_teardown_attempted = true;
	mesa->session_teardown_complete = false;
	mesa->session_teardown_cmd = MESA_A9_SBIO_TEARDOWN_RESET;
	ret = mesa_a9_sbio_xfer(MESA_A9_SBIO_TEARDOWN_RESET, NULL, 0,
				NULL, 0, &out_len, &status);
	mesa->session_teardown_sep_status = status;
	if (!ret && status)
		ret = -EIO;
	if (!ret && out_len)
		ret = -EPROTO;
	if (!ret) {
		mesa->session_teardown_complete = true;
		mesa->sep_session_active = false;
	}
	dev_info(mesa->dev, "teardown %#x: ret=%d sep_status=%#x\n",
		 MESA_A9_SBIO_TEARDOWN_RESET, ret, status);
	return ret;
}

/*
 * Apple calls this after reset produced one valid physical status and before
 * prepareSession asks the sensor for its serial.  Tear down an old session
 * exactly once, then mark the new AP session open before GetSerialNum/0x17:
 * a failure anywhere in prepareSession must be torn down on the next reset.
 */
static int mesa_a9_reset_status_callback_locked(struct mesa_a9 *mesa)
{
	int ret = 0;

	if (mesa->sep_session_active)
		ret = mesa_a9_session_teardown_locked(mesa);
	if (!ret)
		mesa->sep_session_active = true;
	return ret;
}

/*
 * Start a run from clean AP-local state: no session, no patch, no open
 * command.  @cold also restarts the record of the calibration the run will
 * send.  The accepted calibration, the catacomb and the identities live in
 * the SEP and are not touched.
 */
static void mesa_a9_run_reset_locked(struct mesa_a9 *mesa, bool cold)
{
	unsigned long flags;

	WRITE_ONCE(mesa->session_ready, false);
	WRITE_ONCE(mesa->patch_loaded, false);
	mesa->patch_version = 0;
	mesa_a9_patch_clear_locked(mesa);
	mesa->patch_attempted = false;
	mesa->patch_result = -ENODATA;
	mesa->patch_fail_reason = MESA_A9_REC_NONE;
	mesa->patch_setup_irqs = 0;
	mesa->patch_upload_irqs = 0;
	mesa->patch_setup_irq_start = 0;
	mesa->patch_setup_irq_complete = 0;
	mesa->patch_upload_irq_start = 0;
	mesa->patch_upload_irq_complete = 0;
	mesa->reset_irq_ready = false;
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	mesa->cmd_waiting = false;
	mesa->cmd_phase = MESA_A9_CMD_IDLE;
	mesa->cmd_irq_start = atomic_read(&mesa->irq_count);
	mesa->cmd_irq_complete = 0;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	mesa->cmd_last_ret = -ENODATA;
	mesa->cmd_last_state = 0;
	mesa->cmd_last_status = 0;
	mesa->capture_attempted = false;
	mesa->calibration_attempted = false;
	mesa->session_teardown_attempted = false;
	mesa->session_teardown_complete = false;
	mesa->session_teardown_cmd = 0;
	mesa->session_teardown_sep_status = 0;

	mesa->session_attempted = true;
	mesa->session_exchange_complete = false;
	mesa->session_counter_complete = false;
	mesa->session_pairing_skipped = false;
	mesa->session_params_complete = false;
	mesa->session_commit_complete = false;
	mesa->session_fallback_attempted = false;
	mesa->session_fallback_complete = false;
	mesa->session_result = -EINPROGRESS;
	mesa->session_failed_cmd = 0;
	mesa->session_sep_status = 0;
	mesa->session_initial_sep_status = 0;
	mesa->session_exchange_type = 0;
	mesa->session_prepare_failcode = 4;
	mesa->session_sensor_crc_ok = 0;
	mesa->session_status_reports = 0;
	mesa->session_status_samples = 0;
	mesa->session_sensor_power_cycles = 0;
	mesa->session_patch_len = 0;
	mesa->session_command_mode = 0;
	mesa->session_sensor_type = 0;
	mesa->session_commit_value = 0;
	if (!cold)
		return;
	mesa->calibration_applied = false;
	mesa->calibration_sep_status = 0;
	mesa->calibration_info_len = 0;
	mesa->calibration_device_serial_sent = false;
	mesa->calibration_device_serial_skipped = false;
	mesa->calibration_gate_met = false;
	mesa->calibration_params_complete = false;
}

/*
 * May an automatic recovery fix what stopped this run?  A transport or
 * protocol failure on the sensor side, a malformed status, a missing IRQ
 * edge and the SEP's own reload request (0x12d) may.  An SEP verdict, an
 * unsupported sensor, a calibration the SEP refuses (0x12e, 0x12f), a gate,
 * a missing IRQ line and a cancelled run do not change with a rail cycle:
 * those return NONE and are not retried.  Neither is a stop inside
 * setCalibrationData: transport or protocol corruption there is terminal
 * (Apple ignores only an SEP status from 0x48), and a retry could not send
 * those steps again.
 */
static enum mesa_a9_rec_reason mesa_a9_flow_retry_reason(
		const struct mesa_a9 *mesa)
{
	const struct mesa_a9_flow *flow = &mesa->flow;

	if (flow->sensor_reset)
		return MESA_A9_REC_SENSOR_RESET;
	if (flow->stop_step >= MESA_A9_STEP_CAL_LOAD &&
	    flow->stop_step <= MESA_A9_STEP_CAL_SERIAL)
		return MESA_A9_REC_NONE;
	switch (flow->stop_reason) {
	case MESA_A9_STOP_RELOAD:
		return MESA_A9_REC_SEP_RELOAD;
	case MESA_A9_STOP_TRANSPORT:
	case MESA_A9_STOP_PROTOCOL:
		break;
	default:
		return MESA_A9_REC_NONE;
	}
	if (flow->stop_ret == -ECANCELED || flow->stop_ret == -ENXIO)
		return MESA_A9_REC_NONE;
	if (flow->stop_step == MESA_A9_STEP_PATCH_LOAD &&
	    mesa->patch_fail_reason != MESA_A9_REC_NONE)
		return mesa->patch_fail_reason;
	/* The reset command: its watchdog, status reads and reset reason. */
	if ((flow->stop_step == MESA_A9_STEP_RESET ||
	     flow->stop_step == MESA_A9_STEP_STATUS) &&
	    mesa->reset_fail_reason != MESA_A9_REC_NONE)
		return mesa->reset_fail_reason;
	if (flow->stop_step == MESA_A9_STEP_STATUS && flow->stop_ret == -EPROTO)
		return MESA_A9_REC_BAD_STATUS;
	return MESA_A9_REC_SESSION_STEP;
}

/*
 * One bring-up under mesa->lock: Apple's resetSensor and, while the SEP
 * holds no completed calibration, setCalibrationData. A prior AP session is
 * closed by the validated reset-status callback, before prepareSession. The
 * flow core decides every transition; this loop only executes and records,
 * and gives up between steps on a disarm, remove or shutdown.
 *
 * Without a completed calibration this is the cold flow, which needs the
 * staged same-unit blob and fails closed without it.  With one it is the
 * runtime flow, which never sends 0x5b, 0x63 or 0x48.  A stop powers the
 * sensor down and wipes the patch; the staged calibration is kept only for
 * a retry that still has to send it.  @retry says whether an automatic
 * recovery may fix the failure.
 *
 * Keep the complete transaction in kernel memory.  Neither the status-derived
 * session material, the calibration nor the proprietary patch blob is
 * exported or logged.
 */
static int mesa_a9_bringup_locked(struct mesa_a9 *mesa,
				  enum mesa_a9_rec_reason *retry)
{
	struct mesa_a9_status st = { };
	struct mesa_a9_flow_result r = { };
	const bool runtime = mesa->calibration_applied;
	enum mesa_a9_step step, ran;
	int ret;

	*retry = MESA_A9_REC_NONE;
	if (!runtime && (!mesa->calibration_buf || !mesa->calibration_len))
		return -ENOKEY;

	mesa_a9_run_reset_locked(mesa, !runtime);
	for (step = runtime ? mesa_a9_flow_begin_runtime(&mesa->flow) :
			      mesa_a9_flow_begin(&mesa->flow);
	     step != MESA_A9_STEP_DONE && step != MESA_A9_STEP_STOP;
	     step = mesa_a9_flow_next(&mesa->flow, &r)) {
		memset(&r, 0, sizeof(r));
		if (mesa_a9_run_aborted(mesa)) {
			r.ret = -ECANCELED;
			step = mesa_a9_flow_stop(&mesa->flow,
						 MESA_A9_STOP_TRANSPORT, &r);
			break;
		}
		ran = step;
		r.ret = mesa_a9_flow_run_step_locked(mesa, step, &st, &r);
		if (ran <= MESA_A9_STEP_OPSTATE) {
			if (r.ret) {
				mesa->session_result = r.ret;
				mesa->session_failed_cmd = r.failed_cmd;
				mesa->session_sep_status = r.sep_status;
			} else if (ran == MESA_A9_STEP_OPSTATE) {
				mesa->session_result = 0;
			}
		} else {
			mesa->calibration_sep_status = r.sep_status;
			if (r.ret)
				mesa->calibration_result = r.ret;
		}
		if (ran == MESA_A9_STEP_PAIR &&
		    mesa_a9_flow_recognized_failure(&r))
			mesa->session_prepare_failcode = MESA_A9_FAILCODE_TYPE1;
	}

	if (!runtime) {
		/* A rejected 0x48 is ignored by Apple: the calibration still counts. */
		mesa->calibration_applied = mesa->flow.calibration_complete;
		if (mesa->flow.calibration_complete)
			mesa->calibration_result = 0;
	}
	WRITE_ONCE(mesa->session_ready, step == MESA_A9_STEP_DONE);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	memzero_explicit(&st, sizeof(st));
	memzero_explicit(&r, sizeof(r));

	dev_info(mesa->dev,
		 "flow %s: stop_step=%s reason=%s ret=%d cmd=%#x sep_status=%#x steps=%u\n",
		 mesa_a9_step_name(step),
		 mesa_a9_step_name(mesa->flow.stop_step),
		 mesa_a9_stop_name(mesa->flow.stop_reason),
		 mesa->flow.stop_ret, mesa->flow.stop_cmd,
		 mesa->flow.stop_sep_status, mesa->flow.steps);
	if (mesa->session_ready) {
		/* Anything still staged was not needed: the SEP has it. */
		mesa_a9_calibration_clear_locked(mesa);
		WRITE_ONCE(mesa->bio.needs_recovery, false);
		apple_sep_a9_bio_sensor_ready();
		return 0;
	}

	*retry = mesa_a9_flow_retry_reason(mesa);
	ret = mesa->flow.stop_ret ? mesa->flow.stop_ret : -ECANCELED;
	/* Rails off, patch gone; the blob stays only for a retry that needs it. */
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_power_off_locked(mesa);
	if (*retry == MESA_A9_REC_NONE || mesa->calibration_accepted)
		mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

/*
 * One recovery pass in Apple's order: the sensor is marked not ready and the
 * userspace operation is cancelled and allowed to finish, not replayed. An
 * automatic reset preserves an enrol engine for 0x19; an explicit restart
 * may abort a previously preserved engine first. That happens outside
 * mesa->lock, which the operation needs to finish. Then, under mesa->lock,
 * reset/status conditionally tears down the old AP session and rebuilds the
 * volatile session and patch.
 */
static int mesa_a9_recover(struct mesa_a9 *mesa, bool explicit,
			   enum mesa_a9_rec_reason *retry)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	size_t out_len;
	u32 status;
	int ret = 0;

	*retry = MESA_A9_REC_NONE;
	WRITE_ONCE(mesa->session_ready, false);
	mutex_lock(&bio->lock);
	WRITE_ONCE(bio->needs_recovery, true);
	if (bio->active) {
		/* Automatic 0x19 recovery preserves Apple's live enrol engine. */
		if (!explicit && bio->enrol.state != SEP_BIO_STATE_IDLE)
			WRITE_ONCE(bio->enrol_engine_preserved, true);
		WRITE_ONCE(bio->cancel, true);
	}
	mutex_unlock(&bio->lock);
	wake_up_all(&mesa->irq_wait);
	flush_work(&bio->work);

	spin_lock(&mesa->rec_lock);
	mesa->rec_flushing = false;
	spin_unlock(&mesa->rec_lock);

	mutex_lock(&mesa->lock);
	if (mesa_a9_run_aborted(mesa)) {
		ret = -ECANCELED;
	} else if (explicit && READ_ONCE(bio->enrol_engine_preserved)) {
		/* A manual restart may end the engine before the reset callback. */
		out_len = 0;
		status = 0;
		ret = mesa_a9_sbio_xfer(0x05, NULL, 0, NULL, 0,
					&out_len, &status);
		if (!ret && (status || out_len))
			ret = status ? -EIO : -EPROTO;
		if (!ret)
			WRITE_ONCE(bio->enrol_engine_preserved, false);
	}
	if (!ret)
		ret = mesa_a9_bringup_locked(mesa, retry);
	mutex_unlock(&mesa->lock);
	return ret;
}

/*
 * The recovery work.  One pass at a time on an ordered queue; accepted
 * starts are at least 1000 ms apart.  A failure that a rail cycle may fix is
 * queued again while armed, without a fixed attempt cap; a disarm, remove and
 * shutdown clear rec_enabled first and then cancel this synchronously.
 */
static void mesa_a9_recovery_work(struct work_struct *work)
{
	struct mesa_a9 *mesa = container_of(to_delayed_work(work),
					    struct mesa_a9, rec_work);
	enum mesa_a9_rec_reason reason, retry;
	u64 generation;
	bool explicit;
	int ret;

	spin_lock(&mesa->rec_lock);
	if (mesa->rec_paused) {
		/* The request stays for mesa_a9_pm_resume(). */
		spin_unlock(&mesa->rec_lock);
		return;
	}
	if (!mesa->rec_pending || !mesa->rec_enabled) {
		mesa->rec_pending = false;
		mesa->rec_explicit_pending = false;
		spin_unlock(&mesa->rec_lock);
		wake_up_all(&mesa->rec_wait);
		return;
	}
	if (mesa_a9_rec_delay_locked(mesa)) {
		mesa_a9_rec_queue_locked(mesa);
		spin_unlock(&mesa->rec_lock);
		return;
	}
	reason = mesa->rec_reason;
	explicit = mesa->rec_explicit_pending;
	mesa->rec_reason = MESA_A9_REC_NONE;
	mesa->rec_pending = false;
	mesa->rec_explicit_pending = false;
	mesa->rec_running = true;
	mesa->rec_flushing = true;
	mesa->rec_pause_cut = false;
	generation = ++mesa->rec_generation;
	mesa->rec_last_start = jiffies;
	mesa->rec_attempts++;
	spin_unlock(&mesa->rec_lock);
	mesa_a9_state_changed(mesa);

	dev_info_ratelimited(mesa->dev, "recovery %llu: reason=%s explicit=%u\n",
			     (unsigned long long)generation,
			     mesa_a9_rec_name(reason), explicit);
	ret = mesa_a9_recover(mesa, explicit, &retry);
	dev_info_ratelimited(mesa->dev, "recovery %llu: ret=%d retry=%s\n",
			     (unsigned long long)generation, ret,
			     mesa_a9_rec_name(retry));

	spin_lock(&mesa->rec_lock);
	mesa->rec_running = false;
	mesa->rec_flushing = false;
	mesa->rec_last_reason = reason;
	mesa->rec_last_ret = ret;
	mesa->rec_done_generation = generation;
	if (explicit) {
		mesa->rec_explicit_done = generation;
		mesa->rec_explicit_ret = ret;
	}
	if (ret)
		mesa->rec_failures++;
	else
		mesa->rec_successes++;
	if (mesa->rec_pause_cut && ret) {
		/*
		 * A system sleep stopped this pass and left the sensor cold.
		 * Ask for it again, also if the sleep was refused meanwhile.
		 */
		if (!mesa->rec_pending) {
			mesa->rec_reason = retry != MESA_A9_REC_NONE ? retry :
									reason;
			mesa->rec_pending = true;
		}
	} else if (mesa->rec_paused) {
		/* What was asked for during the pass waits for the resume. */
	} else if (!mesa->rec_enabled) {
		mesa->rec_pending = false;
		mesa->rec_explicit_pending = false;
	} else if (ret && retry != MESA_A9_REC_NONE && !mesa->rec_pending &&
		   mesa->rec_auto) {
		mesa->rec_reason = retry;
		mesa->rec_pending = true;
	}
	mesa->rec_pause_cut = false;
	if (mesa->rec_pending)
		mesa_a9_rec_queue_locked(mesa);
	spin_unlock(&mesa->rec_lock);
	wake_up_all(&mesa->rec_wait);
	mesa_a9_state_changed(mesa);
}

/*
 * a disarm, remove and shutdown: disable recovery, refuse a new operation,
 * cancel the running one and wait for it, then cancel the recovery work
 * synchronously.  No driver lock may be held: both workers take
 * mesa->lock.
 */
static void mesa_a9_quiesce(struct mesa_a9 *mesa, bool stopping)
{
	struct mesa_a9_bio *bio = &mesa->bio;

	mesa_a9_rec_disable(mesa, stopping);
	WRITE_ONCE(mesa->session_ready, false);
	mutex_lock(&bio->lock);
	if (bio->active)
		WRITE_ONCE(bio->cancel, true);
	mutex_unlock(&bio->lock);
	wake_up_all(&mesa->irq_wait);
	flush_work(&bio->work);
	cancel_delayed_work_sync(&mesa->rec_work);
}

static bool mesa_a9_rec_running(struct mesa_a9 *mesa)
{
	bool running;

	spin_lock(&mesa->rec_lock);
	running = mesa->rec_running;
	spin_unlock(&mesa->rec_lock);
	return running;
}

/*
 * The resume half, and the undo of a refused sleep: the IRQ comes back if the
 * sensor still has its rails, recovery is enabled again unless the sensor was
 * disarmed meanwhile, and a request that was kept is queued.  Returns whether
 * a pass was queued.
 */
static bool mesa_a9_pm_resume(struct mesa_a9 *mesa)
{
	bool queued = false;

	mutex_lock(&mesa->lock);
	if (mesa->pm_irq_off) {
		mesa->pm_irq_off = false;
		if (mesa->powered)
			mesa_a9_irq_enable_locked(mesa);
	}
	mutex_unlock(&mesa->lock);

	spin_lock(&mesa->rec_lock);
	if (mesa->rec_paused) {
		mesa->rec_paused = false;
		WRITE_ONCE(mesa->rec_enabled,
			   mesa->rec_was_enabled && !mesa->stopping);
		if (!mesa->rec_enabled) {
			mesa->rec_pending = false;
			mesa->rec_explicit_pending = false;
		} else if (mesa->rec_pending) {
			mesa_a9_rec_queue_locked(mesa);
			queued = true;
		}
	}
	spin_unlock(&mesa->rec_lock);
	wake_up_all(&mesa->rec_wait);
	return queued;
}

/*
 * Before a system sleep, and before the freezer: no recovery pass, no sensor
 * command and no sensor interrupt may run into the suspend of the SPI
 * controller, the SEP mailbox or the disk.  Both workers are not freezable.
 *
 * Recovery is paused like a disarm pauses it, so a running pass gives up at its
 * next check and leaves the sensor cold, but the request that waits is kept
 * and a pass that was cut short is asked for again at the resume.  A match or
 * an enrolment that runs is not cancelled: the sleep is refused.
 */
static int mesa_a9_pm_prepare(struct mesa_a9 *mesa)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(MESA_A9_PM_WAIT_MS);
	const char *why;

	/* As mesa_bio_lock_idle(): never wait behind a finger wait. */
	if (READ_ONCE(mesa->bio.active)) {
		dev_warn(mesa->dev, "sleep refused: sensor operation running\n");
		return -EBUSY;
	}

	spin_lock(&mesa->rec_lock);
	if (mesa->stopping) {
		spin_unlock(&mesa->rec_lock);
		return 0;
	}
	mesa->rec_was_enabled = mesa->rec_enabled;
	mesa->rec_paused = true;
	WRITE_ONCE(mesa->rec_enabled, false);
	if (mesa->rec_running)
		mesa->rec_pause_cut = true;
	spin_unlock(&mesa->rec_lock);
	/* A command wait of the running pass gives up; a restart writer waits on. */
	wake_up_all(&mesa->irq_wait);

	why = "recovery pass running";
	if (!wait_event_timeout(mesa->rec_wait, !mesa_a9_rec_running(mesa),
				msecs_to_jiffies(MESA_A9_PM_WAIT_MS)))
		goto refuse;
	/* Not running, so this only takes a queued pass off its timer. */
	cancel_delayed_work_sync(&mesa->rec_work);

	why = "sensor busy";
	while (!mutex_trylock(&mesa->lock)) {
		if (!time_before(jiffies, deadline))
			goto refuse;
		msleep(20);
	}
	if (READ_ONCE(mesa->bio.active)) {
		mutex_unlock(&mesa->lock);
		why = "sensor operation running";
		goto refuse;
	}
	mesa->pm_irq_off = mesa->irq_enabled;
	mesa_a9_irq_disable_locked(mesa);
	mutex_unlock(&mesa->lock);
	return 0;

refuse:
	mesa_a9_pm_resume(mesa);
	dev_warn(mesa->dev, "sleep refused: %s\n", why);
	return -EBUSY;
}

/* A notifier that refuses gets no PM_POST_SUSPEND: the refusal undoes itself. */
static int mesa_a9_pm_notify(struct notifier_block *nb, unsigned long action,
			     void *data)
{
	struct mesa_a9 *mesa = container_of(nb, struct mesa_a9, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		return notifier_from_errno(mesa_a9_pm_prepare(mesa));
	case PM_POST_SUSPEND:
		dev_info(mesa->dev, "resumed, recovery queued=%d\n",
			 mesa_a9_pm_resume(mesa));
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

/* After mesa_a9_quiesce(), with mesa->lock held: leave the sensor cold. */
static void mesa_a9_disarm_locked(struct mesa_a9 *mesa)
{
	unsigned long flags;

	mesa_a9_irq_disable_locked(mesa);
	mesa_a9_power_off_locked(mesa);
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	mesa->cmd_waiting = false;
	mesa->cmd_phase = MESA_A9_CMD_IDLE;
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	WRITE_ONCE(mesa->session_ready, false);
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_calibration_clear_locked(mesa);
	mesa->armed = false;
	mesa_a9_state_changed(mesa);
}

/*
 * One prepare write is Apple's initSensor up to AppleMesa initSensor: the
 * first resetSensorAndCheckProvisioning, then setCalibrationData.  The flow
 * core decides every transition; this loop only executes and records.  The
 * calibration blob must already be staged so that 0x5b cannot be sent from
 * anywhere else.  Any stop powers the sensor down and wipes all staging.
 *
 * Keep the complete transaction in kernel memory.  Neither the status-derived
 * session material, the calibration nor the proprietary patch blob is
 * exported or logged.
 */
static int mesa_a9_prepare_session_locked(struct mesa_a9 *mesa, bool session_only)
{
	struct mesa_a9_status st = { };
	struct mesa_a9_flow_result r = { };
	enum mesa_a9_step step, ran;
	int ret;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	/* A second session would need reset notice 0x19 or 0x1a on T8010.
	 * Their selecting condition is unread. Keep the one-attempt limit.
	 */
	if (mesa->session_attempted && mesa->variant->sanddollar)
		dev_warn(mesa->dev, "second session refused: reset notice selector unknown\n");
	if (mesa->session_attempted || mesa->patch_attempted ||
	    mesa->calibration_attempted)
		return -EALREADY;
	if (!session_only && (!mesa->calibration_buf || !mesa->calibration_len))
		return -ENOKEY;
	/* Without the calibration steps nothing may be staged for them. */
	if (session_only && mesa->calibration_buf)
		return -EBUSY;

	mesa->session_attempted = true;
	WRITE_ONCE(mesa->session_ready, false);
	mesa->session_exchange_complete = false;
	mesa->session_counter_complete = false;
	mesa->session_pairing_skipped = false;
	mesa->session_params_complete = false;
	mesa->session_commit_complete = false;
	mesa->session_fallback_attempted = false;
	mesa->session_fallback_complete = false;
	mesa->session_teardown_attempted = false;
	mesa->session_teardown_complete = false;
	mesa->session_result = -EINPROGRESS;
	mesa->session_failed_cmd = 0;
	mesa->session_sep_status = 0;
	mesa->session_initial_sep_status = 0;
	mesa->session_teardown_sep_status = 0;
	mesa->session_exchange_type = 0;
	mesa->session_prepare_failcode = 4;
	mesa->session_sensor_crc_ok = 0;
	mesa->session_status_reports = 0;
	mesa->session_status_samples = 0;
	mesa->session_sensor_power_cycles = 0;
	mesa->session_patch_len = 0;
	mesa->session_command_mode = 0;
	mesa->session_sensor_type = 0;
	mesa->session_commit_value = 0;
	mesa->calibration_applied = false;
	mesa->calibration_sep_status = 0;
	mesa->calibration_info_len = 0;
	mesa->calibration_device_serial_sent = false;
	mesa->calibration_device_serial_skipped = false;
	mesa->calibration_gate_met = false;
	mesa->calibration_params_complete = false;

	for (step = mesa_a9_flow_begin(&mesa->flow);
	     step != MESA_A9_STEP_DONE && step != MESA_A9_STEP_STOP;
	     step = mesa_a9_flow_next(&mesa->flow, &r)) {
		memset(&r, 0, sizeof(r));
		ran = step;
		r.ret = mesa_a9_flow_run_step_locked(mesa, step, &st, &r);
		if (ran <= MESA_A9_STEP_OPSTATE) {
			if (r.ret) {
				mesa->session_result = r.ret;
				mesa->session_failed_cmd = r.failed_cmd;
				mesa->session_sep_status = r.sep_status;
			} else if (ran == MESA_A9_STEP_OPSTATE) {
				mesa->session_result = 0;
			}
		} else {
			mesa->calibration_sep_status = r.sep_status;
			if (r.ret)
				mesa->calibration_result = r.ret;
		}
		if (ran == MESA_A9_STEP_PAIR && mesa->flow.pair_failcode &&
		    (mesa_a9_flow_recognized_failure(&r) ||
		     (mesa->variant->sanddollar && r.failed_cmd == 0x16 && r.sep_status)))
			mesa->session_prepare_failcode = mesa->variant->pair_failcode;
		/*
		 * The session alone: stop once the commit and the operating
		 * state went through. The sensor keeps its patch and stays
		 * powered; no calibration is sent and no match can start.
		 */
		if (session_only && ran == MESA_A9_STEP_OPSTATE && !r.ret) {
			mesa->last_status = st;
			mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
			memzero_explicit(&st, sizeof(st));
			memzero_explicit(&r, sizeof(r));
			dev_info(mesa->dev,
				 "flow session-only: done through commit, steps=%u\n",
				 mesa->flow.steps);
			return 0;
		}
	}

	/* A rejected 0x48 is ignored by Apple: the calibration still counts. */
	mesa->calibration_applied = mesa->flow.calibration_complete;
	if (mesa->flow.calibration_complete)
		mesa->calibration_result = 0;
	WRITE_ONCE(mesa->session_ready, step == MESA_A9_STEP_DONE);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	memzero_explicit(&st, sizeof(st));
	memzero_explicit(&r, sizeof(r));
	mesa_a9_calibration_clear_locked(mesa);

	dev_info(mesa->dev,
		 "flow %s: stop_step=%s reason=%s ret=%d cmd=%#x sep_status=%#x steps=%u\n",
		 mesa_a9_step_name(step),
		 mesa_a9_step_name(mesa->flow.stop_step),
		 mesa_a9_stop_name(mesa->flow.stop_reason),
		 mesa->flow.stop_ret, mesa->flow.stop_cmd,
		 mesa->flow.stop_sep_status, mesa->flow.steps);
	if (mesa->session_ready) {
		/* Preparation succeeded even if a service event blocks capture. */
		ret = mesa_bio_check_ready(mesa);
		if (!ret)
			apple_sep_a9_bio_sensor_ready();
		else
			dev_warn(mesa->dev, "sensor prepared, biometric service unavailable (%d)\n",
				 ret);
		return 0;
	}

	/* One attempt per boot: no retry, rails off, nothing left staged. */
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_power_off_locked(mesa);
	return mesa->flow.stop_ret ? mesa->flow.stop_ret : -ECANCELED;
}

/*
 * The per-image record is the 151-byte base form recovered from
 * AppleMesaSEPDriver.  The frame and the 192-byte result remain in kernel
 * memory and are explicitly erased.
 */
static int mesa_a9_relay_frame_locked(struct mesa_a9 *mesa, const u8 *frame,
				      struct mesa_a9_image_result *decoded,
				      bool enroll, bool first,
				      bool *bracket_open)
{
	u8 image[MESA_A9_IMAGE_INIT_LEN] = { };
	u8 result[MESA_A9_IMAGE_RESULT_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	bool submitted = false;
	int ret;

	*bracket_open = false;
	ret = apple_sep_a9_sbio_transfer_ex(0x23, NULL, 0, NULL, 0, &out_len,
					    &status, &submitted);
	if (ret) {
		/*
		 * An ambiguous transport failure after 0x23 was posted on the
		 * wire may still have opened the SEP frame bracket.
		 */
		if (submitted && !status)
			*bracket_open = true;
		mesa->relay_failed_cmd = 0x23;
		goto done;
	}
	*bracket_open = true;

	put_unaligned_le32(enroll ? 0 : MESA_A9_MATCH_FLAGS, image + 0x00);
	image[0x07] = first;			/* firstImage */
	image[0x12] = !enroll;			/* mode == match */
	image[0x13] = enroll;			/* mode == enrollment */
	put_unaligned_le64(ktime_get_ns(), image + 0x40);
	put_unaligned_le32(1, image + 0x48);	/* Mesa image type */
	/*
	 * +0x4d is the Home button state of the image, which AppleMesa fills for every image on this
	 * sensor generation (handleCaptureData): 1 = no button event since the previous image and the
	 * button is up.  sepOS takes a no-match on any other value as provisional (the AP is expected
	 * to replay a passive image) and counts it; after two it answers 0x09 with status 1 until the
	 * next match.  Linux relays one passive image per touch, so the value is always 1.  Seen on
	 * 2026-12-01 with 0 here: three matches in a row failed after two no-match touches.
	 */
	image[0x4d] = 1;
	put_unaligned_le32(1, image + 0x4f);	/* local Mesa image */
	put_unaligned_le32(MESA_A9_USER_ID, image + 0x67);
	/* +0x53 UUID, +0x83 identity, +0x93 count stay zero. */

	ret = mesa_a9_sbio_xfer(0x06, image, sizeof(image), NULL, 0,
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x06;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x65, frame, mesa->variant->frame_len, NULL, 0,
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x65;
		goto done;
	}
	ret = mesa_a9_sbio_xfer(0x07, NULL, 0, result, sizeof(result),
				&out_len, &status);
	if (ret) {
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	if (out_len != sizeof(result)) {
		ret = -EPROTO;
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	ret = mesa_a9_image_result_parse(result, out_len, decoded);
	if (ret) {
		mesa->relay_failed_cmd = 0x07;
		goto done;
	}
	mesa->relay_reply_len = out_len;
done:
	mesa->relay_sep_status = status;
	mesa->relay_result = ret;
	memzero_explicit(image, sizeof(image));
	memzero_explicit(result, sizeof(result));
	return ret;
}

/*
 * Kind-1 lock-state pushes are the session's unlock evidence: log every one
 * with its decoded bits and keep the latest in debugfs state.
 */
static void mesa_a9_log_lock_state(struct device *dev, u32 user, u16 state)
{
	char names[192];

	mesa_a9_lock_state_decode(state, names, sizeof(names));
	dev_info(dev, "kind-1 lock-state push: user %u, state %#06x [%s]\n",
		 user, state, names);
}

/*
 * Drain the self-contained SBIO service words already captured by sep-a9.
 * Kinds 1 and 2 update Apple's per-user caches and require no wire reply;
 * kind 1 is the lock-state push, logged and remembered in debugfs state.
 * Kind 3 is the only observed notification that causes an immediate transfer:
 * Apple fetches one 3214-byte background result with command 0x21.
 */
static int mesa_a9_drain_notifications_locked(struct mesa_a9 *mesa,
					       bool fetch_background)
{
	struct apple_sep_a9_notification notification;
	u8 *background = NULL;
	size_t out_len;
	u32 status;
	unsigned int drained = 0;
	int ret;

	while (drained++ < 64) {
		ret = apple_sep_a9_sbio_next_notification(&notification,
							  MESA_A9_NOTIFY_TAGS);
		if (ret == -EAGAIN) {
			ret = 0;
			break;
		}
		if (ret)
			break;

		mesa->match_notifications++;
		switch (notification.tag) {
		case APPLE_SEP_A9_NOTIFY_DEVICE_LIST:
			/* Validated by the queue. No response or identity change. */
			dev_info(mesa->dev, "biometric device list announced during startup\n");
			break;
		case 1:
			mesa->lockstate_pushes++;
			mesa->lockstate_last_user = notification.data;
			mesa->lockstate_last_value = notification.value;
			mesa_a9_log_lock_state(mesa->dev, notification.data,
					       notification.value);
			break;
		case 2:
			break;
		case 3:
			if (!fetch_background)
				break;
			if (!background) {
				background = kvzalloc(MESA_A9_BACKGROUND_RESULT_LEN,
						       GFP_KERNEL);
				if (!background) {
					ret = -ENOMEM;
					goto done;
				}
			}
			out_len = 0;
			status = 0;
			ret = mesa_a9_sbio_xfer(0x21, NULL, 0, background,
						MESA_A9_BACKGROUND_RESULT_LEN,
						&out_len, &status);
			if (ret || out_len != MESA_A9_BACKGROUND_RESULT_LEN) {
				if (!ret)
					ret = -EPROTO;
				mesa->relay_failed_cmd = 0x21;
				mesa->relay_sep_status = status;
				goto done;
			}
			mesa->match_background_fetches++;
			memzero_explicit(background,
					 MESA_A9_BACKGROUND_RESULT_LEN);
			break;
		default:
			ret = -EPROTO;
			goto done;
		}
	}
	if (drained > 64)
		ret = -EOVERFLOW;
done:
	if (background)
		memzero_explicit(background, MESA_A9_BACKGROUND_RESULT_LEN);
	kvfree(background);
	memzero_explicit(&notification, sizeof(notification));
	return ret;
}

/* Complete Apple's normal-match result path after a successful 0x07 reply. */
static int mesa_a9_match_result_locked(struct mesa_a9 *mesa,
				       const struct mesa_a9_image_result *image)
{
	u8 operation_state[MESA_A9_OPERATION_STATE_LEN] = { };
	u8 *match = NULL;
	size_t out_len = 0;
	u32 status = 0;
	int ret = 0;

	mesa->match_processing_error = image->error_raw;
	mesa->match_assessment = image->assessment;
	mesa->match_feedback = image->feedback;
	mesa->match_purpose = image->purpose;
	mesa->match_image_eligible = image->image_for_match;
	mesa->match_dirt_on_sensor = image->dirt_on_sensor;

	/* Apple does not fabricate a 0x09 result for an ineligible image. */
	if (!image->image_for_match)
		return 0;

	match = kvzalloc(MESA_A9_MATCH_RESULT_LEN, GFP_KERNEL);
	if (!match)
		return -ENOMEM;
	ret = mesa_a9_sbio_xfer(0x09, NULL, 0, match,
				MESA_A9_MATCH_RESULT_LEN, &out_len, &status);
	if (ret || out_len != MESA_A9_MATCH_RESULT_LEN) {
		if (!ret)
			ret = -EPROTO;
		mesa->relay_failed_cmd = 0x09;
		goto done;
	}
	mesa->match_result_fetched = true;
	/* Apple treats -1 in the first result word as no matched identity. */
	mesa->match_identity_found = get_unaligned_le32(match) != U32_MAX;
	dev_info(&mesa->spi->dev, "match: identity %s, provisional=%u\n",
		 mesa->match_identity_found ? "found" : "not found", match[0x14]);
	if (mesa->match_identity_found)
		memcpy(mesa->match_identity, match, sizeof(mesa->match_identity));

	out_len = 0;
	status = 0;
	/* The iOS trace has 0x1f after only some matches: best effort. */
	if (!mesa_a9_sbio_xfer(0x1f, NULL, 0, operation_state,
			       MESA_A9_OPERATION_STATE_LEN, &out_len, &status) &&
	    out_len == MESA_A9_OPERATION_STATE_LEN)
		mesa->match_operation_state = get_unaligned_le16(operation_state);
	status = 0;

done:
	mesa->relay_sep_status = status;
	if (match)
		memzero_explicit(match, MESA_A9_MATCH_RESULT_LEN);
	kvfree(match);
	memzero_explicit(operation_state, sizeof(operation_state));
	return ret;
}

/*
 * One enrolment touch, after 0x07: an image the SEP accepts for enrolment is
 * followed by 0x08, whose 3224-byte reply says whether the template is
 * complete. The caller closes the 0x23/0x22 per-frame bracket.
 */
#define MESA_A9_ENROLL_RESULT_LEN	3224

static int mesa_a9_enroll_result_locked(struct mesa_a9 *mesa,
					const struct mesa_a9_image_result *image)
{
	size_t out_len = 0;
	u32 status = 0;
	u8 *reply = NULL;
	int ret = 0;

	mesa->enroll_image_eligible = image->image_for_enroll;
	mesa->enroll_image_error = image->error_raw;
	if (image->image_for_enroll) {
		reply = kvzalloc(MESA_A9_ENROLL_RESULT_LEN, GFP_KERNEL);
		if (!reply)
			return -ENOMEM;
		ret = mesa_a9_sbio_xfer(0x08, NULL, 0, reply,
					MESA_A9_ENROLL_RESULT_LEN, &out_len,
					&status);
		if (!ret && out_len != MESA_A9_ENROLL_RESULT_LEN)
			ret = -EPROTO;
		if (ret) {
			mesa->enroll_failed_cmd = 0x08;
			mesa->enroll_sep_status = status;
		} else {
			mesa->enroll_step_status = get_unaligned_le16(reply + 2);
			mesa->enroll_progress = get_unaligned_le16(reply + 4);
			mesa->enroll_stored = get_unaligned_le32(reply + 0xbfe);
			mesa->enroll_complete =
				get_unaligned_le16(reply) == 1 &&
				mesa->enroll_stored == 1;
			if (mesa->enroll_complete)
				memcpy(mesa->enroll_identity, reply + 0xc02,
				       sizeof(mesa->enroll_identity));
		}
		memzero_explicit(reply, MESA_A9_ENROLL_RESULT_LEN);
		kvfree(reply);
	}
	return ret;
}

static int mesa_a9_match_cancel_locked(struct mesa_a9 *mesa)
{
	size_t out_len = 0;
	u32 status = 0;
	int ret;

	ret = mesa_a9_sbio_xfer(0x0b, NULL, 0, NULL, 0, &out_len, &status);
	if (ret) {
		mesa->relay_complete = false;
		mesa->relay_failed_cmd = 0x0b;
		mesa->relay_sep_status = status;
		mesa->relay_result = ret;
	}
	return ret;
}

static void mesa_bio_changed(struct mesa_a9_bio *bio)
{
	lockdep_assert_held(&bio->lock);
	bio->generation++;
	WRITE_ONCE(bio->news, true);
	wake_up_interruptible(bio->wq);
}

static void mesa_bio_capture_ready(struct mesa_a9_bio *bio, bool enrol)
{
	mutex_lock(&bio->lock);
	if (!bio->cancel) {
		if (enrol)
			bio->enrol.guidance = SEP_BIO_GUIDANCE_PLACE;
		else
			bio->verify.guidance = SEP_BIO_GUIDANCE_PLACE;
		mesa_bio_changed(bio);
	}
	mutex_unlock(&bio->lock);
}

/* mode: 0 = frame only, 1 = match touch, 2 = enrolment touch. */
static int mesa_a9_capture_once_locked(struct mesa_a9 *mesa, int mode,
				       bool first)
{
	bool relay = mode != 0;
	struct mesa_a9_status st = { };
	struct mesa_a9_image_result image_result = { };
	size_t frame_len = mesa->variant->frame_len;
	u8 read_cmd[11] = { 0x80, 0x13, 0x00, 0x0b };
	u8 *frame = NULL, *zeros = NULL;
	unsigned int max_polls, polls, poll_ms, logged = 0;
	unsigned int seen_state = ~0U, seen_status = ~0U, seen_flags9 = ~0U;
	unsigned int seen_flags11 = ~0U, seen_context = ~0U;
	bool started = false, fault = false, sensor_reset = false;
	int pause_ret, relay_ret = 0, ret;
	int irqs;
	unsigned int rearms = 0;
	unsigned long lift_deadline = 0, clear_since = 0;
	bool need_lift = false, stale = false, prompted = false;

	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (!mesa->patch_loaded)
		return -EHOSTDOWN;
	if (mesa->capture_attempted && !relay)
		return -EALREADY;

	mesa->capture_attempted = true;
	mesa->capture_result = -EINPROGRESS;
	mesa->capture_complete = false;
	mesa->capture_len = 0;
	mesa->capture_polls = 0;
	if (relay) {
		/* Catch up every already-recorded service event before this op. */
		ret = mesa_a9_drain_notifications_locked(mesa, true);
		if (ret)
			goto done;
		/*
		 * No MatchMode (0x25) here: sepOS matches in its idle mode and
		 * 0x25 only attaches a credential or token to the next match.
		 */
		mesa->relay_attempted = true;
		mesa->relay_complete = false;
		mesa->relay_result = -EINPROGRESS;
		mesa->relay_failed_cmd = 0;
		mesa->relay_sep_status = 0;
		mesa->match_result_fetched = false;
		mesa->match_identity_found = false;
	}

	ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
				 sizeof(mesa_a9_capture_start_tx));
	if (ret) {
		fault = true;
		goto done;
	}
	started = true;

	poll_ms = clamp(capture_poll_ms, 1U, 2000U);
	max_polls = DIV_ROUND_UP(clamp(capture_wait_ms, 100U, 600000U), poll_ms);
	/*
	 * One press, one verdict.  For 3 s after a frame that a verify consumed, the next verify takes a
	 * frame only once the sensor has shown no finger (state 0x11, flags11 bit 1 clear) for 400 ms;
	 * frames of the same resting finger are read and dropped.  Seen on 2026-11-30: one press
	 * satisfied two fprintd-verify runs 250 ms apart.
	 */
	if (mode == 1 && mesa->bio.capturing && mesa->last_match_frame) {
		lift_deadline = mesa->last_match_frame + 3 * HZ;
		need_lift = time_before(jiffies, lift_deadline);
	}
	for (polls = 0; mesa->bio.capturing || polls < max_polls; polls++) {
		/* A disarm, remove and shutdown end a finger wait too. */
		if ((mesa->bio.capturing && READ_ONCE(mesa->bio.cancel)) ||
		    mesa_a9_run_aborted(mesa)) {
			ret = -ECANCELED;
			goto pause;
		}
		ret = mesa_a9_status_once_locked(mesa, &st);
		mesa->capture_polls++;
		if (ret) {
			fault = true;
			goto pause;
		}
		/*
		 * Apple treats state 0x09, and reset flag values 0x10/0x20/0x40
		 * observed without a reset command, as a sensor self-reset.  A
		 * capture never sends that command, so the volatile patch/session
		 * must be rebuilt before another operation.
		 */
		if (mesa->variant->restartable &&
		    (st.state == 0x09 || mesa_a9_status_reset_reason(st.flags11))) {
			sensor_reset = true;
			fault = true;
			ret = -EIO;
			goto pause;
		}
		/* Status bytes are not secret: log each change (bounded). */
		if ((st.state != seen_state || st.status != seen_status ||
		     st.flags9 != seen_flags9 || st.flags11 != seen_flags11 ||
		     st.context != seen_context) && logged < 32) {
			dev_info(&mesa->spi->dev,
				 "capture: poll %u state=%#x status=%#x flags9=%#x flags11=%#x context=%u irqs=%d\n",
				 polls, st.state, st.status, st.flags9,
				 st.flags11, st.context,
				 atomic_read(&mesa->irq_count));
			seen_state = st.state;
			seen_status = st.status;
			seen_flags9 = st.flags9;
			seen_flags11 = st.flags11;
			seen_context = st.context;
			logged++;
		}
		/*
		 * State 0 = idle: the sensor dropped a scan (state 0x11, error 5: the finger left) and ended
		 * the capture.  Apple re-arms; so do we.  Seen on a j71t during enrolment, after touch 3.
		 */
		if (polls && st.state == 0 && !(st.flags11 & 0x70) &&
		    (mesa->bio.capturing || rearms < 200)) {
			rearms++;
			ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
						 sizeof(mesa_a9_capture_start_tx));
			if (ret) {
				fault = true;
				goto pause;
			}
			if (!mesa->bio.capturing || rearms <= 32)
				dev_info(&mesa->spi->dev, "capture: idle, re-armed (%u)\n", rearms);
		}
		if (need_lift) {
			if (time_after(jiffies, lift_deadline)) {
				need_lift = false;
			} else if (st.state == 0x11 && !(st.flags11 & 0x2)) {
				if (!clear_since)
					clear_since = jiffies | 1;
				else if (time_after(jiffies, clear_since + msecs_to_jiffies(400)))
					need_lift = false;
			} else {
				clear_since = 0;
			}
		}
		if (st.state == 7) {
			if (mesa->variant->fallback_len && st.context <= SZ_64K &&
			    st.context >= mesa->variant->fallback_len)
				frame_len = st.context >= mesa->variant->frame_len ?
					mesa->variant->frame_len : mesa->variant->fallback_len;
			else if (st.context != frame_len) {
				ret = -EPROTO;
				fault = true;
				goto pause;
			}
			put_unaligned_le32(frame_len, read_cmd + 7);
			/*
			 * A frame that is ready on the very first status read of an operation was taken
			 * before the operation started (the sensor stays armed between operations, and
			 * the Home button gets pressed).  It is not this operation's touch: drop it.  A
			 * finger that is resting on the sensor produces a new frame right after.  Seen
			 * on 2026-12-01: an enrolment counted touch 1 before the owner touched.
			 */
			stale = first && !polls && mesa->bio.capturing;
			if (need_lift || stale) {
				u8 *drop = kvzalloc(2 * frame_len, GFP_KERNEL);

				if (!drop) {
					ret = -ENOMEM;
					goto pause;
				}
				ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
				if (!ret)
					ret = mesa_a9_spi_locked(mesa, drop, drop + frame_len,
								 frame_len);
				memzero_explicit(drop, 2 * frame_len);
				kvfree(drop);
				if (!ret)
					ret = mesa_a9_spi_locked(mesa, mesa_a9_capture_start_tx, NULL,
								 sizeof(mesa_a9_capture_start_tx));
				if (ret) {
					fault = true;
					goto pause;
				}
				dev_info(&mesa->spi->dev, "capture: %s, frame dropped\n",
					 stale ? "frame from before the operation" : "resting finger");
				clear_since = 0;
				goto wait;
			}
			break;
		}
		/*
		 * Apple reads the status when the sensor interrupts.  Wake on the interrupt when there is
		 * one; the poll interval stays as the fallback until the interrupt is proven on hardware.
		 */
wait:
		/* Each touch needs a fresh wait with the sensor clear. */
		if (relay && mesa->bio.capturing && !prompted && !need_lift &&
		    st.state == 0x11 && !(st.flags11 & 0x2)) {
			mesa_bio_capture_ready(&mesa->bio, mode == 2);
			prompted = true;
		}
		irqs = atomic_read(&mesa->irq_count);
		wait_event_timeout(mesa->irq_wait,
				   atomic_read(&mesa->irq_count) != irqs ||
				   (mesa->bio.capturing && READ_ONCE(mesa->bio.cancel)) ||
				   mesa_a9_run_aborted(mesa),
				   msecs_to_jiffies(poll_ms));
	}
	if (!mesa->bio.capturing && polls == max_polls) {
		ret = -ETIMEDOUT;
		goto pause;
	}

	ret = mesa_a9_spi_locked(mesa, read_cmd, NULL, sizeof(read_cmd));
	if (ret) {
		fault = true;
		goto pause;
	}

	frame = kvzalloc(frame_len, GFP_KERNEL);
	zeros = kvzalloc(frame_len, GFP_KERNEL);
	if (!frame || !zeros) {
		ret = -ENOMEM;
		goto pause;
	}
	ret = mesa_a9_spi_locked(mesa, zeros, frame, frame_len);
	if (ret) {
		fault = true;
		goto pause;
	}

	if (frame_len == mesa->variant->frame_len && mesa->variant->subarray_len) {
		size_t n = mesa->variant->subarray_len, off;

		for (off = 0; off < frame_len; off += n) {
			if (get_unaligned_le32(frame + off + 3) != n ||
			    get_unaligned_le16(frame + off + n - 2) != mesa_a9_crc16(frame + off, n - 2))
				dev_warn_ratelimited(mesa->dev, "capture subarray %zu failed length/CRC check\n",
						     off / n);
		}
	}
	mesa->capture_complete = true;
	mesa->capture_len = frame_len;
	if (mode == 1 && mesa->bio.capturing)
		mesa->last_match_frame = jiffies | 1;
	if (relay && frame_len != mesa->variant->frame_len) {
		dev_warn(mesa->dev, "8-bit capture (%zu bytes) cannot be relayed\n", frame_len);
		ret = -EMSGSIZE;
		goto pause;
	}
	if (relay) {
		bool bracket_open = false;

		relay_ret = mesa_a9_relay_frame_locked(mesa, frame,
						 &image_result, mode == 2,
						 first, &bracket_open);
		if (!relay_ret)
			relay_ret = mode == 2 ?
				mesa_a9_enroll_result_locked(mesa,
							     &image_result) :
				mesa_a9_match_result_locked(mesa,
							    &image_result);
		if (bracket_open) {
			ktime_t close_deadline = ktime_add_ms(ktime_get(), 500);
			size_t close_len = 0;
			u32 close_status = 0;
			bool close_submitted = false;
			int close_ret;

			/*
			 * 0x22 closes a per-frame bracket opened (or
			 * ambiguously submitted) by 0x23. Wait out pre-submission
			 * GT quarantine (-EAGAIN) or TX FIFO occupancy (-EBUSY)
			 * within a bounded cleanup window before marking
			 * recovery required.
			 */
			for (;;) {
				close_len = 0;
				close_status = 0;
				close_submitted = false;
				close_ret = apple_sep_a9_sbio_transfer_ex(
					0x22, NULL, 0, NULL, 0, &close_len,
					&close_status, &close_submitted);
				if (close_submitted ||
				    (close_ret != -EAGAIN && close_ret != -EBUSY))
					break;
				if (!ktime_before(ktime_get(), close_deadline))
					break;
				msleep(20);
				if (!ktime_before(ktime_get(), close_deadline))
					break;
			}
			if (close_ret) {
				WRITE_ONCE(mesa->bio.needs_recovery, true);
				if (!relay_ret) {
					relay_ret = close_ret;
					if (mode == 2) {
						mesa->enroll_failed_cmd = 0x22;
						mesa->enroll_sep_status = close_status;
					} else {
						mesa->relay_failed_cmd = 0x22;
						mesa->relay_sep_status = close_status;
					}
				}
			} else if (!relay_ret && mode != 2) {
				/* Let the SEP poller file any notification causally emitted by this frame. */
				msleep(MESA_A9_NOTIFY_SETTLE_MS);
				relay_ret = mesa_a9_drain_notifications_locked(mesa, true);
			}
		}
		mesa->relay_result = relay_ret;
		mesa->relay_complete = !relay_ret;
		if (relay_ret)
			ret = relay_ret;
	}

pause:
	pause_ret = started ?
		mesa_a9_spi_locked(mesa, mesa_a9_capture_pause_tx, NULL,
				   sizeof(mesa_a9_capture_pause_tx)) : 0;
	if (pause_ret)
		fault = true;
	if (!ret && pause_ret)
		ret = pause_ret;
done:
	if (frame)
		memzero_explicit(frame, frame_len);
	if (zeros)
		memzero_explicit(zeros, frame_len);
	kvfree(frame);
	kvfree(zeros);
	mesa->last_status = st;
	mesa->last_status_valid = st.raw[0] == MESA_A9_STATUS_HDR0;
	mesa->capture_result = ret;
	memzero_explicit(&image_result, sizeof(image_result));
	/*
	 * On a restartable sensor a status or transfer failure is a sensor
	 * fault and the SEP's 0x12d asks for a reload: both schedule a
	 * recovery.  The operation itself fails here and is not replayed.
	 */
	if (!mesa->variant->restartable)
		return ret;
	if ((fault ||
	     (relay_ret &&
	      mesa->relay_sep_status == MESA_A9_SEP_RELOAD_REQUIRED)) &&
	    mesa->bio.capturing &&
	    mesa->bio.enrol.state != SEP_BIO_STATE_IDLE)
		WRITE_ONCE(mesa->bio.enrol_engine_preserved, true);
	if (sensor_reset)
		mesa_a9_recovery_request(mesa, MESA_A9_REC_SENSOR_RESET);
	else if (fault)
		mesa_a9_recovery_request(mesa, MESA_A9_REC_CAPTURE);
	else if (relay_ret && mesa->relay_sep_status == MESA_A9_SEP_RELOAD_REQUIRED)
		mesa_a9_recovery_request(mesa, MESA_A9_REC_SEP_RELOAD);
	return ret;
}

/*
 * A zero Linux count says nothing about identities held by the service.
 * Never initialise a potentially shared store on that evidence. A complete
 * restore only permits a request. The service still authorises enrolment.
 */
static bool mesa_bio_missing_store(struct mesa_a9 *mesa)
{
	return mesa->variant->requires_restored_store &&
	       (!mesa->bio.global_loaded || !mesa->bio.user_loaded ||
		READ_ONCE(mesa->bio.restoring));
}

static bool mesa_t7000_needs_consent(const struct mesa_a9 *mesa)
{
	return mesa->variant->catacomb == MESA_CATACOMB_T7000 &&
	       !apple_sep_a9_no_ios_consented();
}

static bool mesa_bio_fresh_enrol_allowed(const struct mesa_a9 *mesa)
{
	return READ_ONCE(mesa->enroll_fresh_allowed) &&
	       !READ_ONCE(mesa->bio.restore_failed);
}

static bool mesa_bio_enrol_blocked(struct mesa_a9 *mesa)
{
	if (mesa_t7000_needs_consent(mesa))
		return true;
	if (READ_ONCE(mesa->bio.restore_failed))
		return true;
	return mesa_bio_missing_store(mesa) &&
	       !mesa_bio_fresh_enrol_allowed(mesa);
}

/*
 * echo N > enroll: first enrolment for user 501, at most N touches (1..60).
 * NoCatacomb 0x2d may clear an existing store. Do not issue it on a
 * platform that needs a restored context. EnrollMode 0x03 uses the
 * auth-token form with a zero-length token (empty-passcode keybag),
 * then one capture per touch until
 * the 0x08 reply reports a stored identity.  Lift the finger between touches.
 */
static void mesa_bio_touch(struct mesa_a9 *mesa)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	unsigned int progress = min_t(unsigned int, mesa->enroll_progress, 255);
	bool accepted = mesa->enroll_image_eligible && !mesa->enroll_step_status;

	mutex_lock(&bio->lock);
	bio->enrol.status = accepted ? 0 : MESA_A9_STATUS_RETRY;
	if (accepted) {
		bio->enrol.state = SEP_BIO_STATE_PROGRESS;
		bio->enrol.stage = max(bio->enrol.stage,
				      progress * (MESA_A9_BIO_STAGES - 1) / 255);
		bio->enrol.progress_percent = progress * 100 / 255;
	}
	bio->enrol.guidance = accepted ? SEP_BIO_GUIDANCE_LIFT_AND_MOVE :
					SEP_BIO_GUIDANCE_NONE;
	mesa_bio_changed(bio);
	mutex_unlock(&bio->lock);
	/* The next capture signals PLACE only after its own successful poll. */
	wait_event_timeout(mesa->irq_wait, READ_ONCE(bio->cancel), msecs_to_jiffies(900));
}

/* Also reset diagnostics for work cancelled before the hardware call. */
static void mesa_a9_reset_enroll_report(struct mesa_a9 *mesa)
{
	lockdep_assert_held(&mesa->lock);
	mesa->enroll_attempted = false;
	mesa->enroll_complete = false;
	mesa->enroll_touches = 0;
	mesa->enroll_failed_cmd = 0;
	mesa->enroll_sep_status = 0;
	mesa->enroll_step_status = 0;
	mesa->enroll_progress = 0;
	mesa->enroll_stored = 0;
	mesa->relay_failed_cmd = 0;
	mesa->relay_sep_status = 0;
}

/*
 * In shared mode the SEP holds the fingerprints of an installed iOS.  Enrolling,
 * deleting or saving would seal them to keys iOS does not have, so each such
 * path ends here, before anything is sent to sepOS.  Logged once per path.
 * A delete and the save after it pass while the sep-bio file is in write-back
 * mode: its holder writes the result into the files of iOS.  So does the one
 * enrolment that the file may start there, with a token for iOS's passcode.
 */
#define mesa_a9_shared_refused(mesa, what)				\
({									\
	bool __shared = apple_sep_a9_xart_shared();			\
									\
	if (__shared)							\
		dev_warn_once(&(mesa)->spi->dev,			\
			      "shared mode: %s refused\n", what);	\
	__shared;							\
})

static int mesa_a9_enroll_locked(struct mesa_a9 *mesa, unsigned int touches,
				 const u8 *token)
{
	static const u8 no_catacomb[4] = { 0xff, 0xff, 0xff, 0xff };
	u8 record[MESA_A9_MATCH_MODE_LEN] = { };
	size_t out_len = 0;
	u32 status = 0;
	unsigned int i, idle = 0;
	int ret;

	if (!(token && apple_sep_a9_bio_enrolling()) &&
	    mesa_a9_shared_refused(mesa, "enrol"))
		return -EPERM;
	ret = mesa_a9_guard(mesa, true);
	if (ret)
		return ret;
	if (!mesa->patch_loaded)
		return -EHOSTDOWN;

	mesa->enroll_attempted = true;
	if (mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}
	if (mesa_bio_missing_store(mesa)) {
		if (!mesa_bio_fresh_enrol_allowed(mesa)) {
			ret = -ENODATA;
			goto out;
		}
		dev_warn(mesa->dev,
			 "enroll: fresh-provisioning opt-in active on a missing/unrestored store\n");
	}
	ret = mesa_a9_drain_notifications_locked(mesa, true);
	if (ret)
		goto out;
	/* Never beside the fingers of iOS: it would start an empty record */
	if (!token && !mesa->enroll_no_catacomb_sent && !mesa->bio.global_loaded &&
	    !mesa->bio.user_loaded && !mesa->bio.ids.count) {
		ret = mesa_a9_sbio_xfer(0x2d, no_catacomb, sizeof(no_catacomb),
					NULL, 0, &out_len, &status);
		if (ret) {
			mesa->enroll_failed_cmd = 0x2d;
			mesa->enroll_sep_status = status;
			goto out;
		}
		mesa->enroll_no_catacomb_sent = true;
	}
	put_unaligned_le32(MESA_A9_USER_ID, record + 4);
	put_unaligned_le32(1, record + 8);	/* auth-token form, length 0 */
	if (token) {
		/* A keybag with a passcode wants the keystore's token for it */
		put_unaligned_le32(SEP_BIO_A9_AUTH_TOKEN_LEN, record + 12);
		memcpy(record + 16, token, SEP_BIO_A9_AUTH_TOKEN_LEN);
	}
	out_len = 0;
	status = 0;
	ret = mesa_a9_sbio_xfer(0x03, record, sizeof(record), NULL, 0,
				&out_len, &status);
	memzero_explicit(record, sizeof(record));
	if (ret) {
		mesa->enroll_failed_cmd = 0x03;
		mesa->enroll_sep_status = status;
		goto out;
	}

	for (i = 0; (mesa->bio.capturing || i < touches) && !mesa->enroll_complete; ) {
		/* Count a frame even if its relay fails, never a failed wait. */
		mesa->capture_complete = false;
		ret = mesa_a9_capture_once_locked(mesa, 2, i == 0);
		/* A wait without a finger is not a touch; two in a row end the enrolment. */
		if (!mesa->bio.capturing && ret == -ETIMEDOUT && ++idle < 2)
			continue;
		if (ret != -ETIMEDOUT)
			idle = 0;
		if (mesa->capture_complete)
			mesa->enroll_touches++;
		i++;
		dev_info(&mesa->spi->dev,
			 "enroll: attempt %u ret=%d eligible=%u image_error=%d step=%#x progress=%u stored=%u complete=%u failed_cmd=%#x relay_cmd=%#x sep_status=%#x\n",
			 i, ret, mesa->enroll_image_eligible,
			 mesa->enroll_image_error, mesa->enroll_step_status,
			 mesa->enroll_progress, mesa->enroll_stored,
			 mesa->enroll_complete, mesa->enroll_failed_cmd,
			 mesa->relay_failed_cmd, mesa->relay_sep_status);
		if (ret)
			break;
		/* Time to lift the finger before the next capture is started. */
		if (!mesa->enroll_complete) {
			if (mesa->bio.capturing)
				mesa_bio_touch(mesa);
			else
				msleep(900);
		}
	}
	/* Exhausting the debugfs touch budget is not a completed enrolment. */
	if (!ret && !mesa->enroll_complete)
		ret = -ENODATA;
	if (ret && !mesa->enroll_complete &&
	    !READ_ONCE(mesa->bio.enrol_engine_preserved)) {
		int abort_ret;

		/* 0x05 leaves EnrollMode even when no frame was ready. */
		abort_ret = mesa_a9_sbio_xfer(0x05, NULL, 0, NULL, 0, &out_len, &status);
		if (abort_ret) {
			dev_warn(mesa->dev, "enrol abort failed: %d SEP %#x\n", abort_ret, status);
			if (mesa->variant->restartable)
				mesa_a9_recovery_request(mesa, MESA_A9_REC_CAPTURE);
			else
				WRITE_ONCE(mesa->bio.needs_recovery, true);
		}
	}
out:
	mesa->enroll_result = ret;
	dev_info(&mesa->spi->dev,
		 "enroll: done ret=%d touches=%u complete=%u failed_cmd=%#x sep_status=%#x\n",
		 ret, mesa->enroll_touches, mesa->enroll_complete,
		 mesa->enroll_failed_cmd, mesa->enroll_sep_status);
	return ret;
}

static int mesa_bio_find(const struct sep_bio_a9_identities5 *ids, const u8 *uuid)
{
	unsigned int i;

	for (i = 0; i < ids->count; i++)
		if (!memcmp(ids->id[i].uuid, uuid, SEP_BIO_UUID_LEN))
			return i;
	return -ENOENT;
}

/*
 * The table holds the five identities that the enclave can, which is what a
 * catacomb of iOS may bring.  An enrolment here stops at three: a catacomb is
 * saved through a 64 KiB buffer, the templates of one finger grow to 19 KiB
 * as it is used, and a finger that cannot be saved is lost at the next boot.
 */
#define MESA_A9_BIO_ENROL_MAX	3U

static u32 mesa_bio_capacity(void)
{
	return apple_sep_a9_xart_shared() ? SEP_BIO_A9_CAPACITY5 :
					    MESA_A9_BIO_ENROL_MAX;
}

static void mesa_bio_info(void *priv, struct sep_bio_info *out)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;

	mutex_lock(&bio->lock);
	out->sensor_present = !mesa_bio_check_ready(mesa);
	/* The local index cannot attest to a live SEP identity count. */
	out->enrolled = bio->ids.count;
	/* Capacity is usable slots in this context, not a hardware count. */
	out->capacity = mesa_bio_enrol_blocked(mesa) ? 0 : mesa_bio_capacity();
	out->enroll_stages = MESA_A9_BIO_STAGES;
	if (apple_sep_a9_xart_shared())
		out->reserved[0] |= SEP_BIO_INFO_ENROL_UNSUPPORTED;
	mutex_unlock(&bio->lock);
}

static void mesa_bio_list(void *priv, struct sep_bio_list *out)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;

	mutex_lock(&bio->lock);
	out->count = bio->ids.count;
	memcpy(out->id, bio->ids.id, out->count * sizeof(out->id[0]));
	mutex_unlock(&bio->lock);
}

static void mesa_bio_clear_op(struct mesa_a9_bio *bio)
{
	memset(&bio->enrol, 0, sizeof(bio->enrol));
	memzero_explicit(&bio->verify, sizeof(bio->verify));
	memzero_explicit(bio->nonce, sizeof(bio->nonce));
	memzero_explicit(bio->token_nonce, sizeof(bio->token_nonce));
	memset(bio->token_identity, 0, sizeof(bio->token_identity));
	memzero_explicit(bio->enrol_token, sizeof(bio->enrol_token));
	bio->enrol_shared = false;
	memset(bio->label, 0, sizeof(bio->label));
	WRITE_ONCE(bio->news, false);
}

/* @token: an enrolment beside the fingers of iOS, which may be five */
static u32 mesa_bio_enrol_max(const u8 *token)
{
	return token ? SEP_BIO_A9_CAPACITY5 : MESA_A9_BIO_ENROL_MAX;
}

static int mesa_bio_start(struct mesa_a9 *mesa, const u8 *label, const u8 *nonce,
			  const u8 *token)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	bool fresh_enrol;
	int ret = 0;

	mutex_lock(&bio->lock);
	fresh_enrol = label && mesa_bio_fresh_enrol_allowed(mesa) &&
		      !(bio->global_loaded && bio->user_loaded);
	if (bio->active || (bio->restoring && !fresh_enrol) || bio->testing)
		ret = -EBUSY;
	else if (bio->enrol_engine_preserved)
		ret = -EAGAIN;
	else
		ret = mesa_bio_check_ready(mesa);
	if (!ret && label && mesa_t7000_needs_consent(mesa))
		ret = -EPERM;
	if (!ret && label && mesa_bio_missing_store(mesa)) {
		if (!mesa_bio_fresh_enrol_allowed(mesa)) {
			ret = -ENODATA;
		} else {
			dev_warn(mesa->dev,
				 "bio start: fresh-provisioning opt-in active on a missing/unrestored store\n");
		}
	}
	if (!ret && label && bio->ids.count >= mesa_bio_enrol_max(token))
		ret = -ENOSPC;
	/*
	 * The first template of a user also binds the keybag, and a user
	 * without a record gets an empty one: not with the keybag of iOS.
	 */
	else if (!ret && token && !(bio->global_loaded && bio->user_loaded &&
				    bio->ids.count))
		ret = -ENODATA;
	if (ret)
		goto out;
	mesa_bio_clear_op(bio);
	WRITE_ONCE(bio->cancel, false);
	if (token) {
		memcpy(bio->enrol_token, token, sizeof(bio->enrol_token));
		bio->enrol_shared = true;
	}
	if (label) {
		memcpy(bio->label, label, sizeof(bio->label));
		bio->enrol.state = SEP_BIO_STATE_PENDING;
		bio->enrol.stages_total = MESA_A9_BIO_STAGES;
		bio->enrol.guidance = SEP_BIO_GUIDANCE_NONE;
	} else if (!bio->ids.count) {
		bio->verify.state = SEP_BIO_STATE_DONE;
		bio->verify.result = SEP_BIO_NO_MATCH;
		mesa_bio_changed(bio);
		goto out;
	} else {
		memcpy(bio->nonce, nonce, sizeof(bio->nonce));
		bio->verify.state = SEP_BIO_STATE_PENDING;
		bio->verify.guidance = SEP_BIO_GUIDANCE_NONE;
	}
	WRITE_ONCE(bio->active, true);
	mesa_bio_changed(bio);
	queue_work(bio->queue, &bio->work);
out:
	mutex_unlock(&bio->lock);
	return ret;
}

static int mesa_bio_enrol(void *priv, const struct sep_bio_enrol_start *req)
{
	/* Here, so that the ioctl fails and not the worker behind it. */
	if (mesa_a9_shared_refused((struct mesa_a9 *)priv, "enrol start"))
		return -EPERM;
	return mesa_bio_start(priv, req->label, NULL, NULL);
}

/*
 * The enrolment of write-back: the misc layer lets it through at its step of
 * that mode only, and holds its lock from that check to the end of this.
 */
static int mesa_bio_enrol_token(void *priv,
				const struct sep_bio_a9_enrol_start *req)
{
	if (!apple_sep_a9_bio_enrolling()) {
		mesa_a9_shared_refused((struct mesa_a9 *)priv, "enrol start");
		return -EPERM;
	}
	return mesa_bio_start(priv, req->label, NULL, req->token);
}

static int mesa_bio_verify(void *priv, const struct sep_bio_verify_start *req)
{
	return mesa_bio_start(priv, NULL, req->nonce, NULL);
}

/* Only an explicit negative result counts as a non-match. */
static int mesa_bio_check_match(struct mesa_a9 *mesa)
{
	const u8 *uuid = mesa->match_identity + sizeof(__le32);

	if (!mesa->match_result_fetched)
		return -ENODATA;
	if (mesa->match_identity_found &&
	    (get_unaligned_le32(mesa->match_identity) != MESA_A9_USER_ID ||
	     mesa_bio_find(&mesa->bio.ids, uuid) < 0))
		return -EPROTO;
	return 0;
}

static int mesa_bio_match(struct mesa_a9 *mesa)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	struct sep_bio_verify_poll *v = &bio->verify;
	const u8 *uuid = mesa->match_identity + sizeof(__le32);
	int ret;

	ret = mesa_bio_check_match(mesa);
	if (ret) {
		if (ret == -ENODATA)
			v->status = MESA_A9_STATUS_RETRY;
		return ret;
	}
	if (!mesa->match_identity_found) {
		v->result = SEP_BIO_NO_MATCH;
		return 0;
	}
	ret = get_random_bytes_wait(v->token, sizeof(v->token));
	if (ret || !memchr_inv(v->token, 0, sizeof(v->token))) {
		memzero_explicit(v->token, sizeof(v->token));
		return ret ?: -EIO;
	}
	memcpy(v->uuid, uuid, sizeof(v->uuid));
	memcpy(bio->token_nonce, bio->nonce, sizeof(bio->nonce));
	memcpy(bio->token_identity, uuid, sizeof(bio->token_identity));
	bio->minted_mono = ktime_get_ns();
	bio->minted_boot = ktime_get_boottime_ns();
	v->deadline_ns = bio->minted_mono + 10ULL * NSEC_PER_SEC;
	v->result = SEP_BIO_MATCH;
	return 0;
}

static int mesa_bio_record(struct mesa_a9 *mesa, const u8 *label)
{
	struct sep_bio_a9_identities5 *ids = &mesa->bio.ids;
	const u8 *uuid = mesa->enroll_identity + sizeof(__le32);
	int i;

	if (get_unaligned_le32(mesa->enroll_identity) != MESA_A9_USER_ID ||
	    !memchr_inv(uuid, 0, SEP_BIO_UUID_LEN))
		return -EPROTO;
	/* A new enrolment must not relabel an existing finger. */
	if (mesa_bio_find(ids, uuid) >= 0)
		return -EEXIST;
	if (ids->count >= SEP_BIO_A9_CAPACITY5)
		return -ENOSPC;
	i = ids->count++;
	memcpy(ids->id[i].uuid, uuid, SEP_BIO_UUID_LEN);
	if (label)
		memcpy(ids->id[i].label, label, SEP_BIO_LABEL_LEN);
	return 0;
}

static void mesa_bio_work(struct work_struct *work)
{
	struct mesa_a9_bio *bio = container_of(work, struct mesa_a9_bio, work);
	struct mesa_a9 *mesa = container_of(bio, struct mesa_a9, bio);
	bool enrol, stored = false, dirty = false, shared;
	u8 token[SEP_BIO_A9_AUTH_TOKEN_LEN];
	int ret;

	mutex_lock(&mesa->lock);
	enrol = bio->enrol.state != SEP_BIO_STATE_IDLE;
	if (enrol)
		mesa_a9_reset_enroll_report(mesa);
	else
		mesa->relay_sep_status = 0;
	mutex_lock(&bio->lock);
	shared = enrol && bio->enrol_shared;
	memcpy(token, bio->enrol_token, sizeof(token));
	memzero_explicit(bio->enrol_token, sizeof(bio->enrol_token));
	mutex_unlock(&bio->lock);
	bio->capturing = true;
	if (READ_ONCE(bio->cancel))
		ret = -ECANCELED;
	else if (!mesa_bio_present(mesa))
		ret = -ENODEV;
	else if (bio->restoring &&
		 !(enrol && mesa_bio_fresh_enrol_allowed(mesa) &&
		   !(bio->global_loaded && bio->user_loaded)))
		ret = -EBUSY;
	else if (enrol &&
		 bio->ids.count >= mesa_bio_enrol_max(shared ? token : NULL))
		ret = -ENOSPC;
	else if (enrol) {
		ret = mesa_a9_enroll_locked(mesa, 0, shared ? token : NULL);
		stored = mesa->enroll_complete;
	} else {
		ret = mesa_a9_capture_once_locked(mesa, 1, true);
		if (READ_ONCE(bio->cancel) && mesa_a9_match_cancel_locked(mesa)) {
			if (mesa->variant->restartable)
				mesa_a9_recovery_request(mesa, MESA_A9_REC_CAPTURE);
			else
				WRITE_ONCE(bio->needs_recovery, true);
		}
	}
	memzero_explicit(token, sizeof(token));
	bio->capturing = false;
	mutex_lock(&bio->lock);
	if (enrol) {
		if (stored) {
			/* 0x08 may have stored the template even if a late cancel or close raced. */
			int record_ret = mesa_bio_record(mesa, bio->label);

			if (!record_ret) {
				memcpy(bio->enrol.uuid,
				       mesa->enroll_identity + sizeof(__le32),
				       sizeof(bio->enrol.uuid));
				bio->restoring = false;
				dirty = true;
			} else {
				WRITE_ONCE(bio->needs_recovery, true);
			}
			ret = ret ?: record_ret;
		} else if (READ_ONCE(bio->cancel)) {
			ret = -ECANCELED;
		} else if (!ret) {
			ret = -EPROTO;
		}
		mesa->enroll_result = ret;
		memzero_explicit(mesa->enroll_identity, sizeof(mesa->enroll_identity));
		/* Before the caller can see the end and ask for the save */
		if (shared)
			apple_sep_a9_bio_enrol_done(!ret);
		bio->enrol.guidance = SEP_BIO_GUIDANCE_NONE;
		bio->enrol.status = 0;
		if (ret) {
			bio->enrol.state = SEP_BIO_STATE_FAILED;
			if (!READ_ONCE(bio->cancel))
				bio->enrol.status = mesa->enroll_sep_status ?: mesa->relay_sep_status ?: 2;
		} else {
			bio->enrol.state = SEP_BIO_STATE_DONE;
			bio->enrol.stage = MESA_A9_BIO_STAGES;
			bio->enrol.progress_percent = 100;
		}
	} else {
		if (READ_ONCE(bio->cancel))
			ret = -ECANCELED;
		if (!ret)
			ret = mesa_bio_match(mesa);
		bio->verify.guidance = SEP_BIO_GUIDANCE_NONE;
		bio->verify.state = ret ? SEP_BIO_STATE_FAILED : SEP_BIO_STATE_DONE;
		if (ret) {
			bio->verify.result = SEP_BIO_NOT_COMPARED;
			if (!bio->verify.status && ret != -ECANCELED)
				bio->verify.status = mesa->relay_sep_status ?: 2;
		}
	}
	WRITE_ONCE(bio->active, false);
	mesa_bio_changed(bio);
	mutex_unlock(&bio->lock);
	mutex_unlock(&mesa->lock);
	if (dirty)
		apple_sep_a9_bio_dirty();
}

static void mesa_bio_cancel(void *priv, bool closing)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;

	mutex_lock(&bio->lock);
	if (bio->active)
		WRITE_ONCE(bio->cancel, true);
	mutex_unlock(&bio->lock);
	wake_up(&mesa->irq_wait);
	flush_work(&bio->work);
	if (closing) {
		mutex_lock(&bio->lock);
		mesa_bio_clear_op(bio);
		mutex_unlock(&bio->lock);
	}
}

static bool mesa_bio_token_valid(struct mesa_a9_bio *bio)
{
	u64 mono = ktime_get_ns();
	u64 elapsed = ktime_get_boottime_ns() - bio->minted_boot;

	return mono <= bio->verify.deadline_ns &&
	       elapsed <= (mono - bio->minted_mono) + NSEC_PER_MSEC &&
	       !memcmp(bio->nonce, bio->token_nonce, sizeof(bio->nonce)) &&
	       !memcmp(bio->verify.uuid, bio->token_identity, sizeof(bio->token_identity));
}

static int mesa_bio_snapshot(void *priv, unsigned int cmd, void *out, u64 *generation)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;
	int ret = 0;

	mutex_lock(&bio->lock);
	*generation = bio->generation;
	if (cmd == SEP_BIO_ENROL_POLL) {
		struct sep_bio_enrol_poll *e = out;

		if (bio->verify.state)
			ret = -EBUSY;
		*e = bio->enrol;
		e->stages_total = MESA_A9_BIO_STAGES;
	} else {
		struct sep_bio_verify_poll *v = out;

		if (bio->enrol.state)
			ret = -EBUSY;
		*v = bio->verify;
		if (v->state == SEP_BIO_STATE_DONE && v->result == SEP_BIO_MATCH &&
		    !mesa_bio_token_valid(bio)) {
			v->result = SEP_BIO_NOT_COMPARED;
			memset(v->uuid, 0, sizeof(v->uuid));
			memzero_explicit(v->token, sizeof(v->token));
			v->deadline_ns = 0;
		}
	}
	mutex_unlock(&bio->lock);
	return ret;
}

static void mesa_bio_ack(void *priv, u64 generation)
{
	struct mesa_a9_bio *bio = &((struct mesa_a9 *)priv)->bio;

	mutex_lock(&bio->lock);
	if (generation == bio->generation) {
		WRITE_ONCE(bio->news, false);
		if (bio->enrol.state == SEP_BIO_STATE_PROGRESS)
			bio->enrol.state = SEP_BIO_STATE_PENDING;
		if (bio->active)
			bio->enrol.status = 0;
		if (bio->verify.state == SEP_BIO_STATE_DONE &&
		    bio->verify.result == SEP_BIO_MATCH) {
			bio->verify.result = SEP_BIO_NOT_COMPARED;
			memset(bio->verify.uuid, 0, sizeof(bio->verify.uuid));
			memzero_explicit(bio->verify.token, sizeof(bio->verify.token));
			bio->verify.deadline_ns = 0;
		}
	}
	mutex_unlock(&bio->lock);
}

static bool mesa_bio_ready(void *priv)
{
	struct mesa_a9 *mesa = priv;

	return READ_ONCE(mesa->bio.news);
}

/* The misc layer serializes START with these maintenance operations. Never
 * wait behind an active capture (its hardware lock spans the finger wait).
 */
static int mesa_bio_lock_idle(struct mesa_a9 *mesa)
{
	if (!mutex_trylock(&mesa->lock))
		return -EBUSY;
	if (READ_ONCE(mesa->bio.active)) {
		mutex_unlock(&mesa->lock);
		return -EBUSY;
	}
	return 0;
}


/*
 * Remove one identity the way iOS does: SBIO 0x57 with the 20-byte identity (user id, UUID), nothing
 * before or after it.  Status 0x103 means sepOS does not hold that identity, so the local entry is
 * stale and goes as well.  The templates must be saved again afterwards; the dirty event asks for it.
 */
static int mesa_bio_remove_locked(struct mesa_a9 *mesa, unsigned int index)
{
	struct mesa_a9_bio *bio = &mesa->bio;
	u8 identity[sizeof(__le32) + SEP_BIO_UUID_LEN];
	size_t length;
	u32 status = 0;
	int ret;

	put_unaligned_le32(MESA_A9_USER_ID, identity);
	mutex_lock(&bio->lock);
	memcpy(identity + sizeof(__le32), bio->ids.id[index].uuid, SEP_BIO_UUID_LEN);
	mutex_unlock(&bio->lock);

	ret = mesa_a9_sbio_xfer(0x57, identity, sizeof(identity), NULL, 0, &length, &status);
	dev_info(&mesa->spi->dev, "remove identity: ret=%d sep_status=%#x\n", ret, status);
	if (ret && status != 0x103)
		return ret;

	mutex_lock(&bio->lock);
	if (index < bio->ids.count) {
		memmove(&bio->ids.id[index], &bio->ids.id[index + 1],
			(bio->ids.count - index - 1) * sizeof(bio->ids.id[0]));
		bio->ids.count--;
		memset(&bio->ids.id[bio->ids.count], 0, sizeof(bio->ids.id[0]));
	}
	mutex_unlock(&bio->lock);
	return 0;
}

/* req == NULL removes every identity, one 0x57 each, as iOS does; there is no remove-all command. */
static int mesa_bio_delete(void *priv, const struct sep_bio_delete *req)
{
	struct mesa_a9 *mesa = priv;
	bool removed = false;
	int index, ret;

	/* Write-back removes single identities; it never empties the table. */
	if (!(req && apple_sep_a9_bio_writeback()) &&
	    mesa_a9_shared_refused(mesa, "delete"))
		return -EPERM;
	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	if (mesa_t7000_needs_consent(mesa)) {
		mutex_unlock(&mesa->lock);
		return -EPERM;
	}
	if (req) {
		index = mesa_bio_find(&mesa->bio.ids, req->uuid);
		ret = index < 0 ? -ENOENT : mesa_bio_remove_locked(mesa, index);
		removed = !ret;
	} else {
		while (!ret && mesa->bio.ids.count) {
			ret = mesa_bio_remove_locked(mesa, mesa->bio.ids.count - 1);
			removed |= !ret;
		}
	}
	mutex_unlock(&mesa->lock);
	if (removed)
		apple_sep_a9_bio_dirty();
	return ret;
}

static void mesa_bio_loaded(struct mesa_a9 *mesa, bool global)
{
	mutex_lock(&mesa->bio.lock);
	if (global)
		mesa->bio.global_loaded = true;
	else
		mesa->bio.user_loaded = true;
	mesa->bio.restoring = true;
	mutex_unlock(&mesa->bio.lock);
}

/*
 * The single-user catacomb has no DSID, nonce table or commit.
 * PREPARE exports the user blob; the global export is empty. CONFIRM is
 * local. LOAD accepts the empty global or imports the user's sealed blob.
 */
static int mesa_t8010_blob(struct mesa_a9 *mesa, unsigned int cmd, u32 kind,
			   void *data, u32 *len)
{
	size_t length;
	u32 status;
	int ret;

	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (kind == SEP_BIO_A9_GLOBAL) {
			*len = 0;
			return 0;
		}
		ret = mesa_a9_sbio_xfer(0x56, NULL, 0, data, SEP_BIO_A9_BLOB_MAX,
					&length, &status);
		if (ret)
			return ret;
		if (length < 0x80 || length > SEP_BIO_A9_BLOB_MAX)
			return -EPROTO;
		*len = length;
		return 0;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		return 0;
	case SEP_BIO_A9_CATACOMB_LOAD:
		/* Reject malformed headers before 0x55 clears the live record. */
		if (*len) {
			const u8 *blob = data;
			bool submitted = false;

			if (*len < 0x80 || get_unaligned_le32(blob) != 0x4346544c ||
			    get_unaligned_le32(blob + 8) || blob[0x18] != 0x3a ||
			    get_unaligned_be24(blob + 0x25) != *len - 0x38)
				return -EINVAL;
			ret = apple_sep_a9_sbio_transfer_ex(0x55, data, *len, NULL, 0,
							    &length, &status, &submitted);
			if (ret) {
				if (submitted) {
					/* 0x55 can clear user 501 before checking the tag. */
					mutex_lock(&mesa->bio.lock);
					memset(&mesa->bio.ids, 0, sizeof(mesa->bio.ids));
					mesa->bio.user_loaded = false;
					mesa->bio.restoring = true;
					mutex_unlock(&mesa->bio.lock);
				}
				return ret;
			}
		}
		mesa_bio_loaded(mesa, !*len);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int mesa_t7000_blob(struct mesa_a9 *mesa, unsigned int cmd, u32 kind,
			   void *data, u32 *len)
{
	size_t length;
	u32 status;
	int ret;

	if (!apple_sep_a9_no_ios_consented())
		return -EPERM;

	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (kind == SEP_BIO_A9_GLOBAL) {
			*len = 0;
			return 0;
		}
		ret = mesa_a9_sbio_xfer(0x56, NULL, 0, data, SEP_BIO_A9_BLOB_MAX,
					&length, &status);
		if (ret)
			return ret;
		if (length < 0x40 || length > SEP_BIO_A9_BLOB_MAX)
			return -EPROTO;
		*len = length;
		return 0;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		/* Single-user 0x0d confirm stays gated until hardware-verified. */
		return -EOPNOTSUPP;
	case SEP_BIO_A9_CATACOMB_LOAD:
		if (*len) {
			bool submitted = false;

			if (*len < 0x40 || *len > SEP_BIO_A9_BLOB_MAX)
				return -EINVAL;
			ret = apple_sep_a9_sbio_transfer_ex(0x55, data, *len, NULL, 0,
							    &length, &status, &submitted);
			if (ret) {
				if (submitted) {
					mutex_lock(&mesa->bio.lock);
					memset(&mesa->bio.ids, 0, sizeof(mesa->bio.ids));
					mesa->bio.global_loaded = false;
					mesa->bio.user_loaded = false;
					mesa->bio.restoring = true;
					WRITE_ONCE(mesa->bio.restore_failed, true);
					mutex_unlock(&mesa->bio.lock);
				}
				return ret;
			}
		}
		mesa_bio_loaded(mesa, !*len);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int mesa_bio_blob(void *priv, unsigned int cmd, u32 kind, void *data, u32 *len)
{
	struct mesa_a9 *mesa = priv;
	u32 capacity = *len;
	u8 key[24] = {};
	size_t length;
	u32 status;
	int ret;

	/* A load stays: it changes nothing that is stored. */
	if (cmd != SEP_BIO_A9_CATACOMB_LOAD && !apple_sep_a9_bio_writeback() &&
	    mesa_a9_shared_refused(mesa, "catacomb save"))
		return -EPERM;
	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	switch (mesa->variant->catacomb) {
	case MESA_CATACOMB_T8010:
		ret = mesa_t8010_blob(mesa, cmd, kind, data, len);
		mutex_unlock(&mesa->lock);
		return ret;
	case MESA_CATACOMB_T7000:
		ret = mesa_t7000_blob(mesa, cmd, kind, data, len);
		mutex_unlock(&mesa->lock);
		return ret;
	case MESA_CATACOMB_S8000:
		break;
	}
	put_unaligned_le32(kind == SEP_BIO_A9_GLOBAL ? U32_MAX : MESA_A9_USER_ID, key);
	switch (cmd) {
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (capacity < SEP_BIO_A9_BLOB_MAX || capacity > SEP_BIO_A9_LOAD_MAX) {
			ret = -EINVAL;
			break;
		}
		ret = mesa_a9_sbio_xfer(0x6c, key, sizeof(key), data, capacity,
					&length, &status);
		if (!ret && (length < 0x40 || length > capacity))
			ret = -EPROTO;
		if (!ret)
			*len = length;
		break;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		ret = mesa_a9_sbio_xfer(0x37, key, sizeof(key), NULL, 0, &length, &status);
		break;
	case SEP_BIO_A9_CATACOMB_LOAD: {
		u32 uid;
		bool global;

		if (*len < 0x40) {
			ret = -EINVAL;
			break;
		}
		uid = get_unaligned_le32(data + 8);
		global = uid == U32_MAX;

		if ((!global && uid != MESA_A9_USER_ID) || memchr_inv(data + 12, 0, 20))
			ret = -EINVAL;
		else {
			ret = mesa_a9_sbio_xfer(0x6d, data, *len, NULL, 0, &length, &status);
			if (!ret)
				mesa_bio_loaded(mesa, global);
		}
		break;
	}
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&mesa->lock);
	return ret;
}

static int mesa_bio_identities(void *priv, struct sep_bio_a9_identities5 *ids, bool set)
{
	struct mesa_a9 *mesa = priv;
	struct mesa_a9_bio *bio = &mesa->bio;
	unsigned int i, j;
	int ret;

	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	mutex_lock(&bio->lock);
	if (!set) {
		*ids = bio->ids;
		goto out;
	}
	if (mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}
	if (ids->count > SEP_BIO_A9_CAPACITY5 || ids->reserved) {
		ret = -EINVAL;
		goto out;
	}
	if ((bio->restoring || bio->restore_failed) &&
	    !(bio->global_loaded && bio->user_loaded)) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < ids->count; i++) {
		if (!memchr_inv(ids->id[i].uuid, 0, SEP_BIO_UUID_LEN)) {
			ret = -EINVAL;
			goto out;
		}
		for (j = 0; j < i; j++)
			if (!memcmp(ids->id[j].uuid, ids->id[i].uuid, SEP_BIO_UUID_LEN)) {
				ret = -EINVAL;
				goto out;
			}
	}
	mesa_bio_clear_op(bio);
	memset(&bio->ids, 0, sizeof(bio->ids));
	bio->ids.count = ids->count;
	memcpy(bio->ids.id, ids->id, ids->count * sizeof(ids->id[0]));
	bio->restoring = false;
	WRITE_ONCE(bio->restore_failed, false);
out:
	mutex_unlock(&bio->lock);
	mutex_unlock(&mesa->lock);
	return ret;
}

static const struct apple_sep_a9_bio_ops mesa_bio_ops = {
	.info = mesa_bio_info,
	.list = mesa_bio_list,
	.enrol = mesa_bio_enrol,
	.verify = mesa_bio_verify,
	.snapshot = mesa_bio_snapshot,
	.ack = mesa_bio_ack,
	.ready = mesa_bio_ready,
	.cancel = mesa_bio_cancel,
	.delete = mesa_bio_delete,
	.blob = mesa_bio_blob,
	.identities = mesa_bio_identities,
	.enrol_token = mesa_bio_enrol_token,
};

/*
 * One explicit start, after the biometric service is online. Keep factory
 * data out of the firmware cache and use the same one-shot arm and hardware
 * lock. Never open, reset or restore an identity store.
 *
 * When session_only is true, stop after patch commit and operating state
 * without loading calibration (used by uncalibrated T8010/sanddollar Home
 * button bring-up).
 */
static int mesa_a9_start_sensor_locked(struct mesa_a9 *mesa, bool session_only)
{
	const struct firmware *fw;
	int ret;

	lockdep_assert_held(&mesa->lock);
	if (!session_only && mesa->variant->sanddollar)
		return -EOPNOTSUPP;
	if (session_only && !mesa->variant->sanddollar)
		return -EOPNOTSUPP;
	if (!mesa->mode_supported || !mesa->irq_requested)
		return -ENODEV;
	if (mesa->arm_used || mesa->armed || mesa->powered || mesa->session_attempted)
		return -EALREADY;
	ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
	if (ret)
		return ret;

	if (!session_only) {
		mesa->calibration_buf = kvzalloc(MESA_A9_CALIBRATION_MAX, GFP_KERNEL);
		if (!mesa->calibration_buf)
			return -ENOMEM;
		ret = request_firmware_into_buf(&fw, "apple/mesa/FSCl.bin", mesa->dev,
						mesa->calibration_buf,
						MESA_A9_CALIBRATION_MAX);
		if (ret)
			goto clear;
		if (fw->data == mesa->calibration_buf &&
		    fw->size <= MESA_A9_CALIBRATION_MAX)
			mesa->calibration_len = fw->size;
		release_firmware(fw);
		if (!mesa_a9_calibration_serial(mesa)) {
			ret = -EINVAL;
			goto clear;
		}
		/* Firmware lookup can sleep. Do not consume the attempt if offline. */
		ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
		if (ret)
			goto clear;
	}

	mesa->arm_used = true;
	mesa->armed = true;
	ret = mesa_a9_power_on_locked(mesa);
	if (!ret)
		ret = mesa_a9_prepare_session_locked(mesa, session_only);
	if (!ret && !session_only) {
		ret = mesa_bio_check_ready(mesa);
		/* A transient pending SAVE does not invalidate a prepared session. */
		if (ret == -EBUSY) {
			apple_sep_a9_bio_sensor_ready();
			ret = 0;
		}
	}
	if (!ret)
		return 0;
	mesa_a9_power_off_locked(mesa);
	mesa_a9_patch_clear_locked(mesa);
	mesa->armed = false;
clear:
	mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

/*
 * prepare_sensor on a restartable sensor.  It can be repeated within one
 * boot: after a failure, and after disarm.  While the SEP holds no completed
 * calibration this is the cold flow and the factory calibration comes from
 * the firmware loader; afterwards it is the runtime flow, which sends none.
 * A failure that a rail cycle may fix schedules an automatic recovery and is
 * still returned here.  Refused while a recovery is queued or running, and
 * once the session is up (restart rebuilds a working one).
 *
 * This half checks, stages the calibration and arms, under ctl_lock, which
 * orders it against a disarm.  The flow then runs under mesa->lock alone, so
 * that a disarm can end it.
 */
static int mesa_a9_start_arm_locked(struct mesa_a9 *mesa)
{
	const struct firmware *fw;
	int ret;

	lockdep_assert_held(&mesa->lock);
	if (!mesa->mode_supported || !mesa->irq_requested ||
	    READ_ONCE(mesa->stopping))
		return -ENODEV;
	if (mesa_a9_rec_busy(mesa))
		return -EBUSY;
	if (READ_ONCE(mesa->session_ready))
		return -EALREADY;
	ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
	if (ret)
		return ret;

	/* A blob kept for a retry that still has to send it is used as it is. */
	if (!mesa->calibration_applied && !mesa->calibration_buf) {
		mesa->calibration_buf = kvzalloc(MESA_A9_CALIBRATION_MAX, GFP_KERNEL);
		if (!mesa->calibration_buf)
			return -ENOMEM;
		ret = request_firmware_into_buf(&fw, "apple/mesa/FSCl.bin", mesa->dev,
						mesa->calibration_buf,
						MESA_A9_CALIBRATION_MAX);
		if (ret)
			goto clear;
		if (fw->data == mesa->calibration_buf &&
		    fw->size <= MESA_A9_CALIBRATION_MAX)
			mesa->calibration_len = fw->size;
		release_firmware(fw);
		if (!mesa_a9_calibration_serial(mesa)) {
			ret = -EINVAL;
			goto clear;
		}
		/* Firmware lookup can sleep. Do not start if the service left. */
		ret = apple_sep_a9_sbio_check_notifications(MESA_A9_NOTIFY_TAGS);
		if (ret)
			goto clear;
	}

	mesa->armed = true;
	spin_lock(&mesa->rec_lock);
	/* Over a system sleep the resume enables it. */
	if (mesa->rec_paused)
		mesa->rec_was_enabled = !mesa->stopping;
	else
		WRITE_ONCE(mesa->rec_enabled, !mesa->stopping);
	spin_unlock(&mesa->rec_lock);
	WRITE_ONCE(mesa->bringup_running, true);
	mesa_a9_state_changed(mesa);
	return 0;
clear:
	mesa_a9_calibration_clear_locked(mesa);
	return ret;
}

/* The flow of an armed start.  A disarm ends it at its next check. */
static int mesa_a9_start_run_locked(struct mesa_a9 *mesa)
{
	enum mesa_a9_rec_reason retry = MESA_A9_REC_NONE;
	int ret;

	lockdep_assert_held(&mesa->lock);
	ret = mesa_a9_power_on_locked(mesa);
	if (!ret) {
		ret = mesa_a9_bringup_locked(mesa, &retry);
		if (ret && retry != MESA_A9_REC_NONE)
			mesa_a9_recovery_request(mesa, retry);
	}
	WRITE_ONCE(mesa->bringup_running, false);
	mesa_a9_state_changed(mesa);
	return ret;
}

static ssize_t prepare_sensor_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	bool session_only = false;
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (sysfs_streq(buf, "1"))
		session_only = false;
	else if (sysfs_streq(buf, "session"))
		session_only = true;
	else
		return -EINVAL;
	if (mesa->variant->restartable) {
		if (session_only)
			return -EOPNOTSUPP;
		mutex_lock(&mesa->ctl_lock);
		ret = mesa_bio_lock_idle(mesa);
		if (!ret) {
			ret = mesa_a9_start_arm_locked(mesa);
			if (ret)
				mutex_unlock(&mesa->lock);
		}
		mutex_unlock(&mesa->ctl_lock);
		if (ret)
			return ret;
		ret = mesa_a9_start_run_locked(mesa);
		mutex_unlock(&mesa->lock);
		return ret ? ret : count;
	}
	ret = mesa_bio_lock_idle(mesa);
	if (ret)
		return ret;
	ret = mesa_a9_start_sensor_locked(mesa, session_only);
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(prepare_sensor);

static ssize_t session_ready_show(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	bool ready = READ_ONCE(mesa->session_ready) &&
		     READ_ONCE(mesa->patch_loaded);

	return sysfs_emit(buf, "%u\n", ready ? 1U : 0U);
}
static DEVICE_ATTR_RO(session_ready);

/* The restart writer's wait ends on its own pass, a disarm or removal. */
static bool mesa_a9_restart_settled(struct mesa_a9 *mesa, u64 ticket)
{
	bool settled;

	spin_lock(&mesa->rec_lock);
	settled = mesa->rec_explicit_done >= ticket || mesa->stopping ||
		  (!mesa->rec_enabled && !mesa->rec_paused);
	spin_unlock(&mesa->rec_lock);
	return settled;
}

/*
 * restart: one explicit recovery (the same proven 0x19 reset teardown),
 * legal after a failed start or patch load and repeatable without a disarm.
 * The writer waits, without any driver lock held, for the pass that serves
 * its request and returns that pass's errno, or the byte count on success.
 * One writer at a time; refused while disarmed, while stopping, and while
 * write-back holds a delete or save sequence open.
 */
static ssize_t restart_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	u64 ticket = 0;
	long left;
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (apple_sep_a9_bio_writeback())
		return -EBUSY;

	spin_lock(&mesa->rec_lock);
	if (mesa->stopping) {
		ret = -ENODEV;
	} else if (!mesa->rec_enabled) {
		ret = -EACCES;
	} else if (mesa->rec_restart_owned) {
		ret = -EBUSY;
	} else {
		mesa->rec_restart_owned = true;
		/* The next accepted start is the pass that serves this request. */
		ticket = mesa->rec_generation + 1;
		mesa->rec_requests++;
		mesa->rec_explicit_pending = true;
		mesa->rec_reason = MESA_A9_REC_EXPLICIT;
		mesa_a9_rec_queue_locked(mesa);
	}
	spin_unlock(&mesa->rec_lock);
	if (ret)
		return ret;
	WRITE_ONCE(mesa->bio.needs_recovery, true);
	mesa_a9_state_changed(mesa);

	left = wait_event_interruptible_timeout(mesa->rec_wait,
						mesa_a9_restart_settled(mesa, ticket),
						msecs_to_jiffies(MESA_A9_RESTART_WAIT_MS));

	spin_lock(&mesa->rec_lock);
	if (mesa->rec_explicit_done >= ticket)
		ret = mesa->rec_explicit_ret;
	else if (mesa->stopping)
		ret = -ENODEV;
	else if (!mesa->rec_enabled && !mesa->rec_paused)
		ret = -ECANCELED;
	else if (left < 0)
		ret = -EINTR;	/* the pass still runs; do not restart it */
	else
		ret = -ETIMEDOUT;
	mesa->rec_restart_owned = false;
	spin_unlock(&mesa->rec_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(restart);

/*
 * disarm: the running operation is cancelled and waited for, recovery stops,
 * the rails go off.  A calibration that the SEP holds, the catacomb and the
 * identities are not touched, so prepare_sensor afterwards takes the runtime
 * flow.  No driver lock is held while the operation and the work are flushed.
 */
static ssize_t disarm_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&mesa->ctl_lock);
	mesa_a9_quiesce(mesa, false);
	mutex_lock(&mesa->lock);
	mesa_a9_disarm_locked(mesa);
	mutex_unlock(&mesa->lock);
	mutex_unlock(&mesa->ctl_lock);
	dev_info(mesa->dev, "disarmed; rails off\n");
	return count;
}
static DEVICE_ATTR_WO(disarm);

static ssize_t recovery_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", READ_ONCE(mesa->rec_auto) ? "auto" : "off");
}

/*
 * recovery: "auto" lets a sensor fault queue a recovery pass, "off" leaves
 * the sensor failed until a restart is written.  A pass that is already
 * queued or running is not stopped.
 */
static ssize_t recovery_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = mesa_a9_may_mutate();
	if (ret)
		return ret;
	if (sysfs_streq(buf, "auto"))
		on = true;
	else if (sysfs_streq(buf, "off"))
		on = false;
	else
		return -EINVAL;
	spin_lock(&mesa->rec_lock);
	WRITE_ONCE(mesa->rec_auto, on);
	spin_unlock(&mesa->rec_lock);
	return count;
}
static DEVICE_ATTR_RW(recovery);

/*
 * One word for what the sensor is doing, pollable:
 *   off          not prepared, or disarmed
 *   preparing    prepare_sensor is running its flow
 *   quarantined  a command got no answer by its 500 ms watchdog and its
 *                1000 ms deadline has not passed: no new command yet
 *   recovering   a recovery pass is queued or running
 *   ready        session and patch are up, a match or enrolment may start
 *   failed       prepared, not ready, and no recovery is on its way
 */
static const char *mesa_a9_sensor_state(struct mesa_a9 *mesa)
{
	unsigned long flags;
	bool quarantined;

	if (!READ_ONCE(mesa->armed))
		return "off";
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	quarantined = mesa->cmd_late_open &&
		      time_before(jiffies, mesa->cmd_deadline_at);
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	if (quarantined)
		return "quarantined";
	if (mesa_a9_rec_busy(mesa))
		return "recovering";
	if (READ_ONCE(mesa->bringup_running))
		return "preparing";
	if (mesa_bio_present(mesa) && !READ_ONCE(mesa->bio.needs_recovery))
		return "ready";
	return "failed";
}

static ssize_t sensor_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n",
			  mesa_a9_sensor_state(dev_get_drvdata(dev)));
}
static DEVICE_ATTR_RO(sensor_state);

static ssize_t recovery_count_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	unsigned int n;

	spin_lock(&mesa->rec_lock);
	n = mesa->rec_attempts;
	spin_unlock(&mesa->rec_lock);
	return sysfs_emit(buf, "%u\n", n);
}
static DEVICE_ATTR_RO(recovery_count);

static ssize_t recovery_failures_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	unsigned int n;

	spin_lock(&mesa->rec_lock);
	n = mesa->rec_failures;
	spin_unlock(&mesa->rec_lock);
	return sysfs_emit(buf, "%u\n", n);
}
static DEVICE_ATTR_RO(recovery_failures);

static void mesa_a9_state_work(struct work_struct *work)
{
	struct mesa_a9 *mesa = container_of(work, struct mesa_a9, state_work);

	sysfs_notify(&mesa->dev->kobj, NULL, "sensor_state");
}

/*
 * Opt-in for first-use provisioning on T7000: the enrolment paths refuse a
 * missing or unrestored store (-ENODATA) until this flag releases them.
 * Root only (CAP_SYS_RAWIO); one window per boot.
 */
static ssize_t enroll_fresh_allow_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct mesa_a9 *mesa = dev_get_drvdata(dev);
	bool on, was_allowed, allowed, used;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	if (!mutex_trylock(&mesa->lock))
		return -EBUSY;
	ret = mesa_a9_may_mutate();
	if (ret)
		goto out;
	if (on && mesa_t7000_needs_consent(mesa)) {
		ret = -EPERM;
		goto out;
	}

	was_allowed = mesa->enroll_fresh_allowed;
	ret = mesa_a9_fresh_optin_next(was_allowed, mesa->enroll_fresh_used,
				       on, &allowed, &used);
	if (ret) {
		dev_warn(mesa->dev,
			 "enroll fresh-provisioning opt-in is one window per boot; reboot or reload\n");
		goto out;
	}
	WRITE_ONCE(mesa->enroll_fresh_allowed, allowed);
	WRITE_ONCE(mesa->enroll_fresh_used, used);
	if (on && !was_allowed)
		dev_warn(mesa->dev,
			 "enroll fresh-provisioning opt-in granted; one window this boot\n");
	else if (!on && was_allowed)
		dev_info(mesa->dev,
			 "enroll fresh-provisioning opt-in cleared\n");
out:
	mutex_unlock(&mesa->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(enroll_fresh_allow);

static struct attribute *mesa_a9_attrs[] = {
	&dev_attr_prepare_sensor.attr,
	&dev_attr_session_ready.attr,
	&dev_attr_enroll_fresh_allow.attr,
	NULL,
};

static const struct attribute_group mesa_a9_group = {
	.attrs = mesa_a9_attrs,
};

/* Only a restartable sensor has these files. */
static struct attribute *mesa_a9_restart_attrs[] = {
	&dev_attr_restart.attr,
	&dev_attr_disarm.attr,
	&dev_attr_recovery.attr,
	&dev_attr_sensor_state.attr,
	&dev_attr_recovery_count.attr,
	&dev_attr_recovery_failures.attr,
	NULL,
};

static umode_t mesa_a9_restart_visible(struct kobject *kobj,
				       struct attribute *attr, int n)
{
	struct mesa_a9 *mesa = dev_get_drvdata(kobj_to_dev(kobj));

	return mesa && mesa->variant->restartable ? attr->mode : 0;
}

static const struct attribute_group mesa_a9_restart_group = {
	.attrs = mesa_a9_restart_attrs,
	.is_visible = mesa_a9_restart_visible,
};

static const struct attribute_group *mesa_a9_groups[] = {
	&mesa_a9_group,
	&mesa_a9_restart_group,
	NULL,
};

/*
 * debugfs mesa-a9/state: a read-only dump of the recovery, command, reset
 * and patch-load records of a restartable sensor, for diagnosis.  Nothing
 * here is control and no program should depend on it: sensor_state,
 * session_ready, recovery_count and recovery_failures are the interface.
 */
static int mesa_a9_state_show(struct seq_file *s, void *unused)
{
	struct mesa_a9 *mesa = s->private;
	unsigned long flags;

	if (!mutex_trylock(&mesa->lock))
		return -EBUSY;
	seq_printf(s, "sensor_state=%s armed=%u powered=%u session_ready=%u patch_loaded=%u\n",
		   mesa_a9_sensor_state(mesa), mesa->armed, mesa->powered,
		   mesa->session_ready, mesa->patch_loaded);
	seq_printf(s, "calibration_applied=%u calibration_accepted=%u needs_recovery=%u enrol_engine_preserved=%u sep_session_active=%u\n",
		   mesa->calibration_applied, mesa->calibration_accepted,
		   mesa->bio.needs_recovery, mesa->bio.enrol_engine_preserved,
		   mesa->sep_session_active);
	seq_printf(s, "flow=%s flow_stop_step=%s flow_stop_reason=%s flow_stop_ret=%d flow_stop_cmd=%#x flow_stop_sep_status=%#x\n",
		   mesa->flow.runtime ? "runtime" : "cold",
		   mesa_a9_step_name(mesa->flow.stop_step),
		   mesa_a9_stop_name(mesa->flow.stop_reason),
		   mesa->flow.stop_ret, mesa->flow.stop_cmd,
		   mesa->flow.stop_sep_status);
	seq_printf(s, "session_teardown_attempted=%u session_teardown_complete=%u session_teardown_cmd=%#x session_teardown_sep_status=%#x\n",
		   mesa->session_teardown_attempted,
		   mesa->session_teardown_complete, mesa->session_teardown_cmd,
		   mesa->session_teardown_sep_status);
	spin_lock(&mesa->rec_lock);
	seq_printf(s, "recovery_enabled=%u recovery_auto=%u recovery_stopping=%u recovery_pending=%u recovery_in_progress=%u recovery_generation=%llu recovery_done_generation=%llu\n",
		   mesa->rec_enabled, mesa->rec_auto, mesa->stopping,
		   mesa->rec_pending, mesa->rec_running,
		   (unsigned long long)mesa->rec_generation,
		   (unsigned long long)mesa->rec_done_generation);
	seq_printf(s, "recovery_reason=%s recovery_last_reason=%s recovery_last_request=%s recovery_last_ret=%d recovery_requests=%u recovery_attempts=%u recovery_successes=%u recovery_failures=%u\n",
		   mesa_a9_rec_name(mesa->rec_reason),
		   mesa_a9_rec_name(mesa->rec_last_reason),
		   mesa_a9_rec_name(mesa->rec_last_request), mesa->rec_last_ret,
		   mesa->rec_requests, mesa->rec_attempts, mesa->rec_successes,
		   mesa->rec_failures);
	spin_unlock(&mesa->rec_lock);
	spin_lock_irqsave(&mesa->cmd_lock, flags);
	seq_printf(s, "command_phase=%s command_seq=%u command_irq_seq=%u command_irq_start=%d command_irq_complete=%d command_waiting=%u command_late_open=%u command_late_irqs=%u\n",
		   mesa_a9_cmd_name(mesa->cmd_phase), mesa->cmd_seq,
		   mesa->cmd_irq_seq, mesa->cmd_irq_start,
		   mesa->cmd_irq_complete, mesa->cmd_waiting,
		   mesa->cmd_late_open, mesa->cmd_late_irqs);
	spin_unlock_irqrestore(&mesa->cmd_lock, flags);
	seq_printf(s, "command_last_ret=%d command_last_state=%#x command_last_status=%#x command_watchdog_ms=%d command_deadline_ms=%d command_watchdog_expired=%u command_deadline_expired=%u command_quarantine_refused=%u\n",
		   mesa->cmd_last_ret, mesa->cmd_last_state,
		   mesa->cmd_last_status, MESA_A9_CMD_WATCHDOG_MS,
		   MESA_A9_CMD_DEADLINE_MS, mesa->cmd_watchdog_expired,
		   mesa->cmd_deadline_expired, mesa->cmd_quarantine_refused);
	seq_printf(s, "reset_commands=%u reset_result=%d reset_fail_reason=%s reset_irq_start=%d reset_irq_complete=%d reset_irqs=%u reset_irq_after_3v0_ms=%u reset_status_reads=%u reset_mask=%#x\n",
		   mesa->reset_commands, mesa->reset_result,
		   mesa_a9_rec_name(mesa->reset_fail_reason),
		   mesa->reset_irq_start, mesa->reset_irq_complete,
		   mesa->reset_irqs, mesa->reset_irq_ms,
		   mesa->reset_status_reads, mesa->reset_mask);
	seq_printf(s, "patch_result=%d patch_fail_reason=%s patch_setup_irqs=%u patch_upload_irqs=%u patch_setup_irq_start=%d patch_setup_irq_complete=%d patch_upload_irq_start=%d patch_upload_irq_complete=%d\n",
		   mesa->patch_result, mesa_a9_rec_name(mesa->patch_fail_reason),
		   mesa->patch_setup_irqs, mesa->patch_upload_irqs,
		   mesa->patch_setup_irq_start, mesa->patch_setup_irq_complete,
		   mesa->patch_upload_irq_start,
		   mesa->patch_upload_irq_complete);
	mutex_unlock(&mesa->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mesa_a9_state);

/* Runs after the devm IRQ is freed: the descriptor's lazy disable again. */
static void mesa_a9_irq_lazy_restore(void *data)
{
	struct spi_device *spi = data;

	irq_clear_status_flags(spi->irq, IRQ_DISABLE_UNLAZY);
}

/*
 * Probe is a resource acquisition, not a bring-up. No rail is enabled, no
 * byte is clocked and spi_setup() is deferred to the first status poll (the
 * SPI core has already configured the device from firmware at registration).
 */
static int mesa_a9_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mesa_a9 *mesa;
	u32 on_gap, off_gap, on_delay, off_ms;
	int ret;

	mesa = devm_kzalloc(dev, sizeof(*mesa), GFP_KERNEL);
	if (!mesa)
		return -ENOMEM;

	mesa->variant = spi_get_device_match_data(spi);
	if (!mesa->variant)
		return -ENODEV;

	on_gap = mesa->variant->on_gap_ms;
	off_gap = mesa->variant->off_gap_ms;
	on_delay = mesa->variant->on_delay_ms;
	off_ms = mesa->variant->off_delay_ms;
	if (mesa->variant->sanddollar) {
		device_property_read_u32(dev, "apple,power-on-1v8-3v0-delay-ms", &on_gap);
		device_property_read_u32(dev, "apple,power-off-3v0-1v8-delay-ms", &off_gap);
		device_property_read_u32(dev, "apple,power-on-delay-ms", &on_delay);
		if (!on_gap || on_gap > 5000 || !off_gap || off_gap > 5000 ||
		    !on_delay || on_delay > 5000)
			return -EINVAL;
	}
	mesa->on_gap_us = on_gap * 1000;
	mesa->off_gap_us = off_gap * 1000;
	mesa->on_delay_ms = on_delay;
	mesa->dev = dev;
	mesa->spi = spi;
	mesa->patch_half = -1;
	mesa->patch_result = -ENODATA;
	mesa->calibration_result = -ENODATA;
	mesa->session_result = -ENODATA;
	mesa->capture_result = -ENODATA;
	mesa->relay_result = -ENODATA;
	mesa->rec_last_ret = -ENODATA;
	mesa->rec_explicit_ret = -ENODATA;
	mesa->cmd_last_ret = -ENODATA;
	mesa->reset_result = -ENODATA;
	mesa->rec_auto = true;
	mutex_init(&mesa->lock);
	mutex_init(&mesa->ctl_lock);
	spin_lock_init(&mesa->rec_lock);
	spin_lock_init(&mesa->cmd_lock);
	init_waitqueue_head(&mesa->irq_wait);
	init_waitqueue_head(&mesa->rec_wait);
	INIT_DELAYED_WORK(&mesa->rec_work, mesa_a9_recovery_work);
	INIT_WORK(&mesa->state_work, mesa_a9_state_work);
	spi_set_drvdata(spi, mesa);

	/* Named supplies, in the same order the power-on sequence uses. */
	if (mesa->variant->vdd_1v8_optional) {
		mesa->vdd_1v8 = devm_regulator_get_optional(dev, "vdd-1v8");
		if (IS_ERR(mesa->vdd_1v8)) {
			if (PTR_ERR(mesa->vdd_1v8) == -ENODEV)
				mesa->vdd_1v8 = NULL;
			else
				return dev_err_probe(dev, PTR_ERR(mesa->vdd_1v8),
						     "vdd-1v8 supply\n");
		}
	} else {
		mesa->vdd_1v8 = devm_regulator_get(dev, "vdd-1v8");
		if (IS_ERR(mesa->vdd_1v8))
			return dev_err_probe(dev, PTR_ERR(mesa->vdd_1v8),
					     "vdd-1v8 supply\n");
	}

	mesa->vdd_3v0 = devm_regulator_get(dev, "vdd-3v0");
	if (IS_ERR(mesa->vdd_3v0))
		return dev_err_probe(dev, PTR_ERR(mesa->vdd_3v0),
				     "vdd-3v0 supply\n");

	if (!device_property_read_u32(dev, "apple,power-off-delay-ms",
				      &off_ms) &&
	    (!off_ms || off_ms > MESA_A9_OFF_MAX_MS)) {
		dev_warn(dev, "power-off delay %u ms outside 1..%u; using %u\n",
			 off_ms, MESA_A9_OFF_MAX_MS,
			 mesa->variant->off_delay_ms);
		off_ms = mesa->variant->off_delay_ms;
	}
	mesa->power_off_ms = off_ms;

	mesa->bus_hz = spi->max_speed_hz;
	mesa->xfer_hz = mesa->bus_hz;
	if (!mesa->xfer_hz || mesa->xfer_hz > MESA_A9_XFER_HZ_MAX)
		mesa->xfer_hz = MESA_A9_XFER_HZ_MAX;

	/*
	 * Mode comes from firmware. J71t Mesa uses CPOL=0, CPHA=1; Apple's
	 * additional clock-phase bit is controller-specific. Anything else (CS polarity
	 * inversion, LSB first, 3-wire, loopback, no CS) is refused rather
	 * than silently translated, and no fallback between modes exists.
	 */
	mesa->mode_supported = !(spi->mode & ~(SPI_CPOL | SPI_CPHA));
	if (!mesa->mode_supported)
		dev_warn(dev,
			 "spi mode %#x is not supported; status will refuse\n",
			 spi->mode);

	/*
	 * Optional IRQ. Its trigger is firmware-owned: no IRQF_TRIGGER_* flag
	 * is passed here. It starts disabled and is enabled only after an explicit
	 * power-on has settled both rails.
	 */
	if (!spi->irq && mesa->variant->sanddollar)
		return dev_err_probe(dev, -EINVAL, "missing sensor IRQ\n");
	if (spi->irq < 0)
		return dev_err_probe(dev, spi->irq, "IRQ lookup\n");
	if (spi->irq > 0) {
		/*
		 * A restartable sensor completes its reset on this IRQ, which
		 * goes on once 1V8 is up.  Disabling masks the pin at once: an
		 * edge while it is off (rails down, a command ended) is
		 * dropped, not latched and resent by the next enable_irq()
		 * into a command armed after it.
		 */
		if (mesa->variant->restartable) {
			irq_set_status_flags(spi->irq, IRQ_DISABLE_UNLAZY);
			ret = devm_add_action_or_reset(dev,
						       mesa_a9_irq_lazy_restore,
						       spi);
			if (ret)
				return ret;
		}
		ret = devm_request_threaded_irq(dev, spi->irq, NULL,
						mesa_a9_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						dev_name(dev), mesa);
		if (ret)
			return dev_err_probe(dev, ret, "IRQ %d request\n",
					     spi->irq);
		mesa->irq_requested = true;
	}

	/* One ordered queue serializes recovery passes; nothing runs yet. */
	if (mesa->variant->restartable) {
		mesa->rec_queue = alloc_ordered_workqueue("mesa-a9-recovery", 0);
		if (!mesa->rec_queue)
			return -ENOMEM;
	}
	mutex_init(&mesa->bio.lock);
	INIT_WORK(&mesa->bio.work, mesa_bio_work);
	mesa->bio.queue = alloc_ordered_workqueue("mesa-a9-bio", 0);
	if (!mesa->bio.queue) {
		ret = -ENOMEM;
		goto err_rec_queue;
	}
	ret = apple_sep_a9_bio_register(&mesa_bio_ops, mesa, &mesa->bio.wq);
	if (ret) {
		destroy_workqueue(mesa->bio.queue);
		goto err_rec_queue;
	}
	if (mesa->variant->restartable) {
		mesa->pm_nb.notifier_call = mesa_a9_pm_notify;
		if (register_pm_notifier(&mesa->pm_nb))
			dev_warn(dev,
				 "no sleep notifier: recovery is not ordered against system sleep\n");
		mesa->dbg = debugfs_create_dir("mesa-a9", NULL);
		debugfs_create_file("state", 0400, mesa->dbg, mesa,
				    &mesa_a9_state_fops);
	}

	dev_info(dev,
		 "probe: inert (no rail, no transfer); mode=%u supported=%u bus_hz=%u xfer_hz=%u power_off_ms=%u irq=%d\n",
		 spi->mode, (unsigned int)mesa->mode_supported, mesa->bus_hz,
		 mesa->xfer_hz, mesa->power_off_ms, spi->irq);

	return 0;

err_rec_queue:
	if (mesa->rec_queue)
		destroy_workqueue(mesa->rec_queue);
	return ret;
}

/*
 * Removal and shutdown both end with both rails off. A failed
 * regulator_disable() is retried exactly once; there is no other retry.
 */
static void mesa_a9_remove(struct spi_device *spi)
{
	struct mesa_a9 *mesa = spi_get_drvdata(spi);

	/*
	 * A restartable sensor: mark the driver stopping, which ends a restart
	 * writer's wait, then cancel the operation and the recovery work with
	 * no driver lock held; nothing is queued again after that.
	 */
	if (mesa->variant->restartable) {
		unregister_pm_notifier(&mesa->pm_nb);
		mesa_a9_quiesce(mesa, true);
	}
	apple_sep_a9_bio_unregister(mesa);
	if (mesa->variant->restartable) {
		debugfs_remove_recursive(mesa->dbg);
		cancel_delayed_work_sync(&mesa->rec_work);
		destroy_workqueue(mesa->rec_queue);
		cancel_work_sync(&mesa->state_work);
	}
	destroy_workqueue(mesa->bio.queue);
	mutex_lock(&mesa->lock);
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_calibration_clear_locked(mesa);
	mesa_a9_irq_disable_locked(mesa);
	mesa->armed = false;
	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		mesa_a9_power_off_locked(mesa);
	mutex_unlock(&mesa->lock);
}

static void mesa_a9_shutdown(struct spi_device *spi)
{
	struct mesa_a9 *mesa = spi_get_drvdata(spi);

	if (mesa->variant->restartable) {
		unregister_pm_notifier(&mesa->pm_nb);
		mesa_a9_quiesce(mesa, true);
	}
	apple_sep_a9_bio_unregister(mesa);
	mutex_lock(&mesa->lock);
	mesa_a9_patch_clear_locked(mesa);
	mesa_a9_calibration_clear_locked(mesa);
	mesa_a9_irq_disable_locked(mesa);
	mesa->armed = false;
	mesa_a9_power_off_locked(mesa);
	if (mesa->vdd_1v8_on || mesa->vdd_3v0_on)
		mesa_a9_power_off_locked(mesa);
	mutex_unlock(&mesa->lock);
}

static const struct of_device_id mesa_a9_of_match[] = {
	{ .compatible = "apple,t7000-mesa", .data = &mesa_t7000 },
	{ .compatible = "apple,s8000-mesa", .data = &mesa_s8000 },
	{ .compatible = "apple,t8010-mesa", .data = &mesa_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(of, mesa_a9_of_match);

static const struct spi_device_id mesa_a9_spi_id[] = {
	{ "t7000-mesa", (kernel_ulong_t)&mesa_t7000 },
	{ "s8000-mesa", (kernel_ulong_t)&mesa_s8000 },
	{ "t8010-mesa", (kernel_ulong_t)&mesa_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(spi, mesa_a9_spi_id);

static struct spi_driver mesa_a9_driver = {
	.probe = mesa_a9_probe,
	.remove = mesa_a9_remove,
	.shutdown = mesa_a9_shutdown,
	.id_table = mesa_a9_spi_id,
	.driver = {
		.name = "mesa-a9",
		.dev_groups = mesa_a9_groups,
		.of_match_table = mesa_a9_of_match,
	},
};

static bool mesa_a9_registered;

/*
 * Off by default: nothing may power or address the sensor without an explicit
 * opt-in.
 * Enable explicitly with mesa_a9.enable=1 on the kernel command line or on
 * modprobe.
 */
static bool enable;
module_param(enable, bool, 0444);
module_param(capture_poll_ms, uint, 0644);
MODULE_PARM_DESC(capture_poll_ms, "Status poll interval while waiting for a frame");
module_param(capture_wait_ms, uint, 0644);
MODULE_PARM_DESC(capture_wait_ms, "How long one capture waits for a frame");
MODULE_PARM_DESC(enable, "Probe the A9 Mesa sensor transport (default: off)");

static int __init mesa_a9_init(void)
{
	int ret;

	if (!enable) {
		pr_info("mesa-a9: disabled; pass mesa_a9.enable=1 to probe\n");
		return 0;
	}

	ret = spi_register_driver(&mesa_a9_driver);
	if (ret)
		return ret;

	mesa_a9_registered = true;
	return 0;
}

static void __exit mesa_a9_exit(void)
{
	if (mesa_a9_registered)
		spi_unregister_driver(&mesa_a9_driver);
}

module_init(mesa_a9_init);
module_exit(mesa_a9_exit);

MODULE_DESCRIPTION("Apple A9 Mesa sensor AP-side patch and capture transport");
MODULE_LICENSE("GPL");
