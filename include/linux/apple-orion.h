/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple Orion Bellatrix Smart Connector controller interface
 *
 * Copyright (C) 2026 Orchard Contributors
 */

#ifndef _LINUX_APPLE_ORION_H
#define _LINUX_APPLE_ORION_H

#include <linux/bits.h>
#include <linux/notifier.h>
#include <linux/types.h>

/*
 * Stage flags packed into the max_ma argument of apple_orion_set_input_power()
 * to preserve the 11-symbol exported ABI:
 *   - max_ma == 0 or (max_ma & APPLE_ORION_INPUT_PWR_PHASE1): Stage A / SMC
 *     Phase 1 (connectInputPower + D2AP=1 + D2SC + D2NO=1 before PD Request)
 *   - max_ma > 0 without PHASE1/HV bits: Stage B / SMC Phase 2 on 5V PS_RDY
 *     (D2SC strictly omitted + D2NO=1 to confirm contract)
 *   - APPLE_ORION_INPUT_PWR_PHASE1 | APPLE_ORION_INPUT_PWR_HV_9V | pdo2_ma:
 *     9V Phase 1 prep at 5V (step CHI1=480 -> CHA1<=480, write CHHV={1,9000}
 *     before PD Request PDO[2]; returns -EOPNOTSUPP if HV disabled/failed)
 *   - APPLE_ORION_INPUT_PWR_HV_9V | pdo2_ma (without PHASE1):
 *     9V Phase 2 confirm on PDO[2] PS_RDY (verify VQ0u 7500..9600 mV,
 *     ADC1>=5800 mV, CHIS==1, CH0R==0, B0AT<=42.0C, write D2VR=9000 Phase 2)
 *   - APPLE_ORION_INPUT_PWR_HV_PREP_EXIT (optionally | HV_FAIL):
 *     Controlled 9V->5V step 1 (step CHI1=480 -> CHA1<=480 before Request PDO[1])
 *   - APPLE_ORION_INPUT_PWR_HV_EXIT | req_5v_ma (optionally | HV_FAIL):
 *     Controlled 9V->5V step 2 after PDO[1] PS_RDY (poll VQ0u<=5600 mV, else
 *     open CONFIG2[0]=0 first; write CHHV={0,5000}, CHI1=0xffffffff, 5V Phase 2)
 *   - APPLE_ORION_INPUT_PWR_HV_CHECK:
 *     Periodic 1s 9V telemetry + allow_hinge_hv check (-ECANCELED for soft
 *     controlled 9V->5V exit; negative fault errno after safe unwind)
 */
#define APPLE_ORION_INPUT_PWR_PHASE1		BIT(31)
#define APPLE_ORION_INPUT_PWR_HV_9V		BIT(30)
#define APPLE_ORION_INPUT_PWR_HV_PREP_EXIT	BIT(29)
#define APPLE_ORION_INPUT_PWR_HV_EXIT		BIT(28)
#define APPLE_ORION_INPUT_PWR_HV_CHECK		BIT(27)
#define APPLE_ORION_INPUT_PWR_HV_FAIL		BIT(26)
#define APPLE_ORION_INPUT_PWR_MA_MASK		GENMASK(15, 0)

struct device;
struct apple_orion;

/*
 * Events broadcast via apple_orion_register_notifier() on a blocking notifier
 * chain (process context; never called with controller locks held).
 */
enum apple_orion_event {
	APPLE_ORION_EVENT_ATTACH          = 1,
	APPLE_ORION_EVENT_DETACH          = 2,
	APPLE_ORION_EVENT_FAULT           = 3,
	APPLE_ORION_EVENT_SUSPEND         = 4,
	APPLE_ORION_EVENT_RESUME          = 5,
	APPLE_ORION_EVENT_EXT_VBUS_ATTACH = 6,
	APPLE_ORION_EVENT_EXT_VBUS_DETACH = 7,
	APPLE_ORION_EVENT_HS_RESET        = 8,
};

/**
 * struct apple_orion_hsaid_params - Negotiated Low-Speed 0xF0/0xF1 HSAID link parameters
 * @tx_max_len: Max Host->Accessory HSAID payload length in bytes
 * @preamble_bytes: Number of 0xFF sync bytes to prepend to every H->A frame (tx_preamble + 1)
 * @link_state: Raw rx[1] status byte from 0xF1 response
 * @link_flags: Raw rx[5] flags byte from 0xF1 response
 * @digital_id: Verified 6-byte accessory Digital ID from Bellatrix FIFO 0x75..0x7A
 */
struct apple_orion_hsaid_params {
	u16 tx_max_len;
	u16 preamble_bytes;
	u8  link_state;
	u8  link_flags;
	u8  digital_id[6];
};

/**
 * apple_orion_crc8() - Reflected CRC-8/MAXIM (init 0xFF, poly 0x8C)
 * @buf: Input byte buffer
 * @len: Buffer length in bytes
 *
 * Used by both Bellatrix Digital ID verification and Layer-2 HSAID UART frames.
 *
 * Return: Computed 8-bit CRC.
 */
static inline u8 apple_orion_crc8(const u8 *buf, size_t len)
{
	u8 crc = 0xff;
	size_t i;

	for (i = 0; i < len; i++) {
		u8 b = buf[i];
		int bit;

		for (bit = 0; bit < 8; bit++) {
			u8 mix = (b ^ crc) & 0x01;

			crc >>= 1;
			b >>= 1;
			if (mix)
				crc ^= 0x8c;
		}
	}

	return crc;
}

#if IS_ENABLED(CONFIG_APPLE_ORION_BELLATRIX)

struct apple_orion *apple_orion_get_by_phandle(struct device *dev,
					       const char *propname);
void apple_orion_put(struct apple_orion *orion);

int apple_orion_register_notifier(struct apple_orion *orion,
				  struct notifier_block *nb);
int apple_orion_unregister_notifier(struct apple_orion *orion,
				    struct notifier_block *nb);

bool apple_orion_is_connected(struct apple_orion *orion);
int apple_orion_activate_hsaid(struct apple_orion *orion,
			       struct apple_orion_hsaid_params *params);
void apple_orion_deactivate_hsaid(struct apple_orion *orion);

bool apple_orion_hinge_charging_allowed(struct apple_orion *orion);
int apple_orion_get_ext_vbus(struct apple_orion *orion,
			     bool *ext_vbus, int *vbus_mv);
int apple_orion_set_host_boost(struct apple_orion *orion, bool enable);
int apple_orion_set_input_power(struct apple_orion *orion,
				bool enable, bool ext_vbus, u32 max_ma);

#else /* !CONFIG_APPLE_ORION_BELLATRIX */

static inline struct apple_orion *apple_orion_get_by_phandle(struct device *dev,
							     const char *propname)
{
	return ERR_PTR(-ENODEV);
}

static inline void apple_orion_put(struct apple_orion *orion)
{
}

static inline int apple_orion_register_notifier(struct apple_orion *orion,
						struct notifier_block *nb)
{
	return -ENODEV;
}

static inline int apple_orion_unregister_notifier(struct apple_orion *orion,
						  struct notifier_block *nb)
{
	return -ENODEV;
}

static inline bool apple_orion_is_connected(struct apple_orion *orion)
{
	return false;
}

static inline int apple_orion_activate_hsaid(struct apple_orion *orion,
					     struct apple_orion_hsaid_params *params)
{
	return -ENODEV;
}

static inline void apple_orion_deactivate_hsaid(struct apple_orion *orion)
{
}

static inline bool apple_orion_hinge_charging_allowed(struct apple_orion *orion)
{
	return false;
}

static inline int apple_orion_get_ext_vbus(struct apple_orion *orion,
					   bool *ext_vbus, int *vbus_mv)
{
	return -ENODEV;
}

static inline int apple_orion_set_host_boost(struct apple_orion *orion,
					     bool enable)
{
	return -ENODEV;
}

static inline int apple_orion_set_input_power(struct apple_orion *orion,
					      bool enable, bool ext_vbus,
					      u32 max_ma)
{
	return -ENODEV;
}

#endif /* CONFIG_APPLE_ORION_BELLATRIX */

#endif /* _LINUX_APPLE_ORION_H */
