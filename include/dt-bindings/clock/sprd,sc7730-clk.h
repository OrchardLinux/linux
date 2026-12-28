/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Spreadtrum SC7730 clocks
 */

#ifndef _DT_BINDINGS_CLK_SC7730_H_
#define _DT_BINDINGS_CLK_SC7730_H_

#define CLK_MPLL_GATE		0
#define CLK_DPLL_GATE		1
#define CLK_TDPLL_GATE		2
#define CLK_WPLL_GATE		3
#define CLK_CPLL_GATE		4
#define CLK_WIFIPLL_GATE	5
#define CLK_GPLL_GATE		6
#define CLK_GPU_153M6_GATE	7
#define CLK_GPU_208M_GATE	8
#define CLK_GPU_256M_GATE	9
#define CLK_GPU_312M_GATE	10
#define CLK_GPU_384M_GATE	11
#define CLK_GPU_460M8_GATE	12
#define CLK_GPU_512M_GATE	13

#define CLK_WPLL		0
#define CLK_MPLL		1
#define CLK_DPLL		2
#define CLK_TDPLL		3
#define CLK_CPLL		4
#define CLK_WIFIPLL		5
#define CLK_GPLL		6
#define CLK_WPLL_460M8		7
#define CLK_WPLL_307M2		8
#define CLK_GPLL_512M		9
#define CLK_CPLL_312M		10
#define CLK_CPLL_208M		11
#define CLK_CPLL_104M		12
#define CLK_CPLL_52M		13
#define CLK_TDPLL_384M		14
#define CLK_TDPLL_256M		15
#define CLK_TDPLL_192M		16
#define CLK_TDPLL_153M6		17
#define CLK_TDPLL_128M		18
#define CLK_TDPLL_96M		19
#define CLK_TDPLL_76M8		20
#define CLK_TDPLL_64M		21
#define CLK_TDPLL_51M2		22
#define CLK_TDPLL_48M		23
#define CLK_TDPLL_38M4		24
#define CLK_TDPLL_24M		25
#define CLK_TDPLL_12M		26

#define CLK_AON_APB		0
#define CLK_AUDIF		1
#define CLK_ADI			2
#define CLK_PWM0		3
#define CLK_PWM1		4
#define CLK_PWM2		5
#define CLK_PWM3		6
#define CLK_THM			7
#define CLK_MSPI		8
#define CLK_AON_I2C		9

#define CLK_AP_AHB		0
#define CLK_AP_APB		1
#define CLK_GSP			2
#define CLK_DISPC0		3
#define CLK_DISPC0_DBI		4
#define CLK_DISPC0_DPI		5
#define CLK_DISPC1		6
#define CLK_DISPC1_DBI		7
#define CLK_DISPC1_DPI		8
#define CLK_SDIO0		9
#define CLK_SDIO1		10
#define CLK_SDIO2		11
#define CLK_EMMC		12
#define CLK_GPS			13
#define CLK_USB_REF		14
#define CLK_UART0		15
#define CLK_UART1		16
#define CLK_UART2		17
#define CLK_UART3		18
#define CLK_UART4		19
#define CLK_I2C0		20
#define CLK_I2C1		21
#define CLK_I2C2		22
#define CLK_I2C3		23
#define CLK_I2C4		24
#define CLK_SPI0		25
#define CLK_SPI1		26
#define CLK_SPI2		27
#define CLK_IIS0		28
#define CLK_IIS1		29
#define CLK_IIS2		30
#define CLK_IIS3		31
#define CLK_ZIPENC		32
#define CLK_ZIPDEC		33

#define CLK_FM_EB		0
#define CLK_PWM0_EB		1
#define CLK_PWM1_EB		2
#define CLK_PWM2_EB		3
#define CLK_PWM3_EB		4
#define CLK_KPD_EB		5
#define CLK_AP_SYST_EB		6
#define CLK_AON_TMR_EB		7
#define CLK_AP_TMR0_EB		8
#define CLK_EFUSE_EB		9
#define CLK_ADI_EB		10
#define CLK_AUDIF_EB		11
#define CLK_AUD_EB		12
#define CLK_VBC_EB		13
#define CLK_MSPI_EB		14
#define CLK_MM_EB		15
#define CLK_GPU_EB		16
#define CLK_CA7_TS0_EB		17
#define CLK_CA7_TS1_EB		18
#define CLK_CA7_DAP_EB		19
#define CLK_AON_I2C_EB		20
#define CLK_THM_EB		21
#define CLK_DISP_EMC_EB		22
#define CLK_ZIP_EMC_EB		23
#define CLK_GSP_EMC_EB		24
#define CLK_CODEC7_EB		25
#define CLK_CRYPTO_EB		26
#define CLK_KPD_RTC_EB		27

#define CLK_DISPC0_EB		0
#define CLK_DISPC1_EB		1
#define CLK_GSP_EB		2
#define CLK_USB_EB		3
#define CLK_SDIO0_EB		4
#define CLK_SDIO1_EB		5
#define CLK_SDIO2_EB		6
#define CLK_EMMC_EB		7
#define CLK_GPS_EB		8
#define CLK_ZIPENC_EB		9
#define CLK_ZIPDEC_EB		10

#define CLK_IIS0_EB		0
#define CLK_IIS1_EB		1
#define CLK_IIS2_EB		2
#define CLK_IIS3_EB		3
#define CLK_SPI0_EB		4
#define CLK_SPI1_EB		5
#define CLK_SPI2_EB		6
#define CLK_I2C0_EB		7
#define CLK_I2C1_EB		8
#define CLK_I2C2_EB		9
#define CLK_I2C3_EB		10
#define CLK_I2C4_EB		11
#define CLK_UART0_EB		12
#define CLK_UART1_EB		13
#define CLK_UART2_EB		14
#define CLK_UART3_EB		15
#define CLK_UART4_EB		16
#define CLK_AP_CKG_EB		17
#define CLK_INTC0_EB		18
#define CLK_INTC1_EB		19
#define CLK_INTC2_EB		20
#define CLK_INTC3_EB		21

#endif /* _DT_BINDINGS_CLK_SC7730_H_ */
