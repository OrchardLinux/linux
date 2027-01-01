/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Spreadtrum SC7730 soft resets
 */

#ifndef _DT_BINDINGS_RESET_SC7730_H_
#define _DT_BINDINGS_RESET_SC7730_H_

/* sprd,sc7730-aonapb-gate */
#define RST_KPD			0

/* sprd,sc7730-apahb-gate */
#define RST_DSI			0
#define RST_DISPC0		1
#define RST_DISPC1		2
#define RST_GSP			3
#define RST_USB			4
#define RST_USB_UTMI		5
#define RST_USB_PHY		6
#define RST_SDIO0		7
#define RST_SDIO1		8
#define RST_SDIO2		9
#define RST_EMMC		10
#define RST_GPS			11
#define RST_ZIPENC		12
#define RST_ZIPDEC		13

/* sprd,sc7730-apapb-gate */
#define RST_IIS0		0
#define RST_IIS1		1
#define RST_IIS2		2
#define RST_IIS3		3
#define RST_SPI0		4
#define RST_SPI1		5
#define RST_SPI2		6
#define RST_I2C0		7
#define RST_I2C1		8
#define RST_I2C2		9
#define RST_I2C3		10
#define RST_I2C4		11
#define RST_UART0		12
#define RST_UART1		13
#define RST_UART2		14
#define RST_UART3		15
#define RST_UART4		16

#endif /* _DT_BINDINGS_RESET_SC7730_H_ */
