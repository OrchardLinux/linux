// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC7730 clock driver
 *
 * Clock tree from the vendor's scx30g3-clocks.dtsi. Not covered are the
 * camera and video clocks, the CPU's with its debug and timestamp clocks,
 * the memory controller's, the crypto and NAND clocks, the auxiliary and
 * probe outputs and the GPU's 300 MHz source.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/sprd,sc7730-clk.h>
#include <dt-bindings/reset/sprd,sc7730-reset.h>

#include "common.h"
#include "composite.h"
#include "gate.h"
#include "mux.h"
#include "reset.h"

/* Set and clear registers of the global register blocks */
#define SC_OFFSET	0x1000

/*
 * The AP's requests for the PLLs, a PLL runs while any processor of the chip
 * requests it. CPU, memory and the bus clocks run from the first three. The
 * others keep the bootloader's request: consumers without a driver may run
 * from them.
 */
static SPRD_PLL_SC_GATE_CLK_FW_NAME(mpll_gate, "mpll-gate", "ext-26m",
				    0x94, SC_OFFSET, BIT(0),
				    CLK_IS_CRITICAL, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(dpll_gate, "dpll-gate", "ext-26m",
				    0x98, SC_OFFSET, BIT(0),
				    CLK_IS_CRITICAL, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(tdpll_gate, "tdpll-gate", "ext-26m",
				    0x9c, SC_OFFSET, BIT(0),
				    CLK_IS_CRITICAL, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(wpll_gate, "wpll-gate", "ext-26m",
				    0xa0, SC_OFFSET, BIT(0),
				    CLK_IGNORE_UNUSED, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(cpll_gate, "cpll-gate", "ext-26m",
				    0xa4, SC_OFFSET, BIT(0),
				    CLK_IGNORE_UNUSED, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(wifipll_gate, "wifipll-gate", "ext-26m",
				    0xa8, SC_OFFSET, BIT(0),
				    CLK_IGNORE_UNUSED, 0, 240);
static SPRD_PLL_SC_GATE_CLK_FW_NAME(gpll_gate, "gpll-gate", "ext-26m",
				    0xac, SC_OFFSET, BIT(0),
				    CLK_IGNORE_UNUSED, 0, 240);

/*
 * PLL control register, the rate is parent * (N + K / 2^20). That holds with
 * PLL_DIV_S set, as the bootloader does for every PLL. The other mode is not
 * supported and reads as rate 0.
 */
#define PLL_N		GENMASK(5, 0)
#define PLL_FRAC_EN	BIT(6)
#define PLL_DIV_S	BIT(10)
#define PLL_K		GENMASK(31, 12)
#define PLL_K_ONE	BIT(20)

static unsigned long sc7730_pll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct sprd_clk_common *common = hw_to_sprd_clk_common(hw);
	unsigned long parent_khz = parent_rate / 1000;
	unsigned long khz;
	unsigned int val;

	if (regmap_read(common->regmap, common->reg, &val))
		return 0;
	if (!(val & PLL_DIV_S))
		return 0;

	khz = parent_khz * FIELD_GET(PLL_N, val);
	if (val & PLL_FRAC_EN)
		khz += DIV_ROUND_CLOSEST_ULL((u64)parent_khz *
					     FIELD_GET(PLL_K, val), PLL_K_ONE);

	return khz * 1000;
}

/* The bootloader sets the rates */
static const struct clk_ops sc7730_pll_ops = {
	.recalc_rate	= sc7730_pll_recalc_rate,
};

#define SC7730_PLL(_struct, _name, _parent, _reg)			\
	struct sprd_clk_common _struct = {				\
		.reg	 = _reg,					\
		.hw.init = CLK_HW_INIT_HW(_name, _parent,		\
					  &sc7730_pll_ops, 0),		\
	}

static SC7730_PLL(wpll, "wpll", &wpll_gate.common.hw, 0x301c);
static SC7730_PLL(mpll, "mpll", &mpll_gate.common.hw, 0x3070);
static SC7730_PLL(dpll, "dpll", &dpll_gate.common.hw, 0x3074);
static SC7730_PLL(tdpll, "tdpll", &tdpll_gate.common.hw, 0x3078);
static SC7730_PLL(cpll, "cpll", &cpll_gate.common.hw, 0x307c);
static SC7730_PLL(wifipll, "wifipll", &wifipll_gate.common.hw, 0x3080);
static SC7730_PLL(gpll, "gpll", &gpll_gate.common.hw, 0x3084);

static CLK_FIXED_FACTOR_HW(wpll_460m8, "wpll-460m8", &wpll.hw, 2, 1, 0);
static CLK_FIXED_FACTOR_HW(wpll_307m2, "wpll-307m2", &wpll.hw, 3, 1, 0);
static CLK_FIXED_FACTOR_HW(gpll_512m, "gpll-512m", &gpll.hw, 2, 1, 0);
static CLK_FIXED_FACTOR_HW(cpll_312m, "cpll-312m", &cpll.hw, 2, 1, 0);
static CLK_FIXED_FACTOR_HW(cpll_208m, "cpll-208m", &cpll.hw, 3, 1, 0);
static CLK_FIXED_FACTOR_HW(cpll_104m, "cpll-104m", &cpll.hw, 6, 1, 0);
static CLK_FIXED_FACTOR_HW(cpll_52m, "cpll-52m", &cpll.hw, 12, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_384m, "tdpll-384m", &tdpll.hw, 2, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_256m, "tdpll-256m", &tdpll.hw, 3, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_192m, "tdpll-192m", &tdpll.hw, 4, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_153m6, "tdpll-153m6", &tdpll.hw, 5, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_128m, "tdpll-128m", &tdpll.hw, 6, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_96m, "tdpll-96m", &tdpll.hw, 8, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_76m8, "tdpll-76m8", &tdpll.hw, 10, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_64m, "tdpll-64m", &tdpll.hw, 12, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_51m2, "tdpll-51m2", &tdpll.hw, 15, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_48m, "tdpll-48m", &tdpll.hw, 16, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_38m4, "tdpll-38m4", &tdpll.hw, 20, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_24m, "tdpll-24m", &tdpll.hw, 32, 1, 0);
static CLK_FIXED_FACTOR_HW(tdpll_12m, "tdpll-12m", &tdpll.hw, 64, 1, 0);

/* The PMU's gates between the PLLs and the GPU */
static SPRD_SC_GATE_CLK_HW(gpu_153m6_gate, "gpu-153m6-gate", &tdpll_153m6.hw,
			   0x11c, SC_OFFSET, BIT(6), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_208m_gate, "gpu-208m-gate", &cpll_208m.hw, 0x11c,
			   SC_OFFSET, BIT(2), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_256m_gate, "gpu-256m-gate", &tdpll_256m.hw,
			   0x11c, SC_OFFSET, BIT(3), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_312m_gate, "gpu-312m-gate", &cpll_312m.hw, 0x11c,
			   SC_OFFSET, BIT(1), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_384m_gate, "gpu-384m-gate", &tdpll_384m.hw,
			   0x11c, SC_OFFSET, BIT(5), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_460m8_gate, "gpu-460m8-gate", &wpll_460m8.hw,
			   0x11c, SC_OFFSET, BIT(4), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_512m_gate, "gpu-512m-gate", &gpll_512m.hw, 0x11c,
			   SC_OFFSET, BIT(7), 0, 0);

static const struct clk_parent_data aon_apb_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_76m8.hw },
	{ .hw = &tdpll_96m.hw },
	{ .hw = &tdpll_128m.hw },
};
static SPRD_COMP_CLK_DATA(aon_apb, "aon-apb", aon_apb_parents, 0x28,
			  0, 2, 8, 2, 0);

static const struct clk_parent_data audif_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_38m4.hw },
	{ .hw = &tdpll_51m2.hw },
};
static SPRD_MUX_CLK_DATA(audif, "audif", audif_parents, 0x2c, 0, 2, 0);

static const struct clk_parent_data adi_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_38m4.hw },
	{ .hw = &tdpll_51m2.hw },
	{ .hw = &tdpll_64m.hw },
};
static SPRD_MUX_CLK_DATA(adi, "adi", adi_parents, 0x34, 0, 2, 0);

static const struct clk_parent_data pwm_parents[] = {
	{ .fw_name = "ext-32k" },
	{ .fw_name = "ext-26m" },
};
static SPRD_MUX_CLK_DATA(pwm0, "pwm0", pwm_parents, 0x38, 0, 1, 0);
static SPRD_MUX_CLK_DATA(pwm1, "pwm1", pwm_parents, 0x3c, 0, 1, 0);
static SPRD_MUX_CLK_DATA(pwm2, "pwm2", pwm_parents, 0x40, 0, 1, 0);
static SPRD_MUX_CLK_DATA(pwm3, "pwm3", pwm_parents, 0x44, 0, 1, 0);
static SPRD_MUX_CLK_DATA(thm, "thm", pwm_parents, 0x48, 0, 1, 0);

static const struct clk_parent_data mspi_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &cpll_52m.hw },
	{ .hw = &tdpll_76m8.hw },
	{ .hw = &tdpll_96m.hw },
};
static SPRD_MUX_CLK_DATA(mspi, "mspi", mspi_parents, 0x54, 0, 2, 0);

static const struct clk_parent_data i2c_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_48m.hw },
	{ .hw = &tdpll_51m2.hw },
	{ .hw = &tdpll_153m6.hw },
};
static SPRD_MUX_CLK_DATA(aon_i2c, "aon-i2c", i2c_parents, 0x58, 0, 2, 0);

static const struct clk_parent_data ap_ahb_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_76m8.hw },
	{ .hw = &tdpll_128m.hw },
	{ .hw = &tdpll_192m.hw },
};
static SPRD_MUX_CLK_DATA(ap_ahb, "ap-ahb", ap_ahb_parents, 0x20, 0, 2, 0);

static const struct clk_parent_data ap_apb_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_64m.hw },
	{ .hw = &tdpll_96m.hw },
	{ .hw = &tdpll_128m.hw },
};
static SPRD_MUX_CLK_DATA(ap_apb, "ap-apb", ap_apb_parents, 0x24, 0, 2, 0);

static const struct clk_parent_data gsp_parents[] = {
	{ .hw = &tdpll_96m.hw },
	{ .hw = &tdpll_153m6.hw },
	{ .hw = &tdpll_192m.hw },
	{ .hw = &tdpll_256m.hw },
};
static SPRD_MUX_CLK_DATA(gsp, "gsp", gsp_parents, 0x28, 0, 2, 0);

static const struct clk_parent_data dispc_parents[] = {
	{ .hw = &tdpll_153m6.hw },
	{ .hw = &tdpll_192m.hw },
	{ .hw = &tdpll_256m.hw },
	{ .hw = &cpll_312m.hw },
};
static SPRD_COMP_CLK_DATA(dispc0, "dispc0", dispc_parents, 0x2c, 0, 2, 8, 3, 0);

static const struct clk_parent_data dispc_dbi_parents[] = {
	{ .hw = &tdpll_128m.hw },
	{ .hw = &tdpll_153m6.hw },
	{ .hw = &tdpll_192m.hw },
	{ .hw = &tdpll_256m.hw },
};
static SPRD_COMP_CLK_DATA(dispc0_dbi, "dispc0-dbi", dispc_dbi_parents, 0x30,
			  0, 2, 8, 3, 0);

static const struct clk_parent_data dispc_dpi_parents[] = {
	{ .hw = &tdpll_128m.hw },
	{ .hw = &tdpll_153m6.hw },
	{ .hw = &tdpll_192m.hw },
	{ .hw = &tdpll_384m.hw },
};
static SPRD_COMP_CLK_DATA(dispc0_dpi, "dispc0-dpi", dispc_dpi_parents, 0x34,
			  0, 2, 8, 8, 0);
static SPRD_COMP_CLK_DATA(dispc1, "dispc1", dispc_parents, 0x38, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(dispc1_dbi, "dispc1-dbi", dispc_dbi_parents, 0x3c,
			  0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(dispc1_dpi, "dispc1-dpi", dispc_dpi_parents, 0x40,
			  0, 2, 8, 8, 0);

static const struct clk_parent_data sdio0_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_256m.hw },
	{ .hw = &cpll_312m.hw },
	{ .hw = &tdpll_384m.hw },
};
static SPRD_COMP_CLK_DATA(sdio0, "sdio0", sdio0_parents, 0x48, 0, 2, 8, 3, 0);

static const struct clk_parent_data sdio1_parents[] = {
	{ .hw = &tdpll_48m.hw },
	{ .hw = &tdpll_76m8.hw },
	{ .hw = &tdpll_96m.hw },
	{ .hw = &tdpll_128m.hw },
};
static SPRD_MUX_CLK_DATA(sdio1, "sdio1", sdio1_parents, 0x4c, 0, 2, 0);
static SPRD_MUX_CLK_DATA(sdio2, "sdio2", sdio1_parents, 0x50, 0, 2, 0);
static SPRD_MUX_CLK_DATA(emmc, "emmc", sdio0_parents, 0x54, 0, 2, 0);

static const struct clk_parent_data gps_parents[] = {
	{ .hw = &tdpll_64m.hw },
	{ .hw = &tdpll_76m8.hw },
};
static SPRD_MUX_CLK_DATA(gps, "gps", gps_parents, 0x58, 0, 1, 0);

static const struct clk_parent_data usb_ref_parents[] = {
	{ .hw = &tdpll_12m.hw },
	{ .hw = &tdpll_24m.hw },
};
static SPRD_MUX_CLK_DATA(usb_ref, "usb-ref", usb_ref_parents, 0x60, 0, 1, 0);

static const struct clk_parent_data uart_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_48m.hw },
	{ .hw = &tdpll_51m2.hw },
	{ .hw = &tdpll_96m.hw },
};
static SPRD_COMP_CLK_DATA(uart0, "uart0", uart_parents, 0x64, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(uart1, "uart1", uart_parents, 0x68, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(uart2, "uart2", uart_parents, 0x6c, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(uart3, "uart3", uart_parents, 0x70, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(uart4, "uart4", uart_parents, 0x74, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(i2c0, "i2c0", i2c_parents, 0x78, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(i2c1, "i2c1", i2c_parents, 0x7c, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(i2c2, "i2c2", i2c_parents, 0x80, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(i2c3, "i2c3", i2c_parents, 0x84, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(i2c4, "i2c4", i2c_parents, 0x88, 0, 2, 8, 3, 0);

static const struct clk_parent_data spi_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_96m.hw },
	{ .hw = &tdpll_153m6.hw },
	{ .hw = &tdpll_192m.hw },
};
static SPRD_COMP_CLK_DATA(spi0, "spi0", spi_parents, 0x8c, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(spi1, "spi1", spi_parents, 0x90, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(spi2, "spi2", spi_parents, 0x94, 0, 2, 8, 3, 0);

static const struct clk_parent_data iis_parents[] = {
	{ .fw_name = "ext-26m" },
	{ .hw = &tdpll_128m.hw },
	{ .hw = &tdpll_153m6.hw },
};
static SPRD_COMP_CLK_DATA(iis0, "iis0", iis_parents, 0x98, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(iis1, "iis1", iis_parents, 0x9c, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(iis2, "iis2", iis_parents, 0xa0, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK_DATA(iis3, "iis3", iis_parents, 0xa4, 0, 2, 8, 3, 0);
static SPRD_MUX_CLK_DATA(zipenc, "zipenc", gsp_parents, 0xa8, 0, 2, 0);
static SPRD_MUX_CLK_DATA(zipdec, "zipdec", gsp_parents, 0xac, 0, 2, 0);

/*
 * CLK_IGNORE_UNUSED: the timers, the ADI bus to the PMIC and the display
 * path of the bootloader's picture run without a consumer here.
 */
static SPRD_SC_GATE_CLK_HW(fm_eb, "fm-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(1), 0, 0);
static SPRD_SC_GATE_CLK_HW(pwm0_eb, "pwm0-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(4), 0, 0);
static SPRD_SC_GATE_CLK_HW(pwm1_eb, "pwm1-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(5), 0, 0);
static SPRD_SC_GATE_CLK_HW(pwm2_eb, "pwm2-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(6), 0, 0);
static SPRD_SC_GATE_CLK_HW(pwm3_eb, "pwm3-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(7), 0, 0);
static SPRD_SC_GATE_CLK_HW(kpd_eb, "kpd-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(8), 0, 0);
static SPRD_SC_GATE_CLK_HW(ap_syst_eb, "ap-syst-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(10), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(aon_tmr_eb, "aon-tmr-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(11), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(ap_tmr0_eb, "ap-tmr0-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(12), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(efuse_eb, "efuse-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(13), 0, 0);
static SPRD_SC_GATE_CLK_HW(adi_eb, "adi-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(16), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(audif_eb, "audif-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(17), 0, 0);
static SPRD_SC_GATE_CLK_HW(aud_eb, "aud-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(18), 0, 0);
static SPRD_SC_GATE_CLK_HW(vbc_eb, "vbc-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(19), 0, 0);
static SPRD_SC_GATE_CLK_HW(mspi_eb, "mspi-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(23), 0, 0);
static SPRD_SC_GATE_CLK_HW(mm_eb, "mm-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(25), 0, 0);
static SPRD_SC_GATE_CLK_HW(gpu_eb, "gpu-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(27), 0, 0);
static SPRD_SC_GATE_CLK_HW(ca7_ts0_eb, "ca7-ts0-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(28), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(ca7_ts1_eb, "ca7-ts1-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(29), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(ca7_dap_eb, "ca7-dap-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(30), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(aon_i2c_eb, "aon-i2c-eb", &aon_apb.common.hw,
			   0x0, SC_OFFSET, BIT(31), 0, 0);
static SPRD_SC_GATE_CLK_HW(thm_eb, "thm-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(1), 0, 0);
static SPRD_SC_GATE_CLK_HW(disp_emc_eb, "disp-emc-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(11), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(zip_emc_eb, "zip-emc-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(12), 0, 0);
static SPRD_SC_GATE_CLK_HW(gsp_emc_eb, "gsp-emc-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(13), 0, 0);
static SPRD_SC_GATE_CLK_HW(codec7_eb, "codec7-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(14), 0, 0);
static SPRD_SC_GATE_CLK_HW(crypto_eb, "crypto-eb", &aon_apb.common.hw,
			   0x4, SC_OFFSET, BIT(15), 0, 0);
static SPRD_SC_GATE_CLK_FW_NAME(kpd_rtc_eb, "kpd-rtc-eb", "ext-32k", 0x10,
				SC_OFFSET, BIT(1), 0, 0);

static SPRD_SC_GATE_CLK_HW(dispc0_eb, "dispc0-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(1), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(dispc1_eb, "dispc1-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(2), 0, 0);
static SPRD_SC_GATE_CLK_HW(gsp_eb, "gsp-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(3), 0, 0);
static SPRD_SC_GATE_CLK_HW(usb_eb, "usb-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(4), 0, 0);
static SPRD_SC_GATE_CLK_HW(sdio0_eb, "sdio0-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(8), 0, 0);
static SPRD_SC_GATE_CLK_HW(sdio1_eb, "sdio1-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(9), 0, 0);
static SPRD_SC_GATE_CLK_HW(sdio2_eb, "sdio2-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(10), 0, 0);
static SPRD_SC_GATE_CLK_HW(emmc_eb, "emmc-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(11), 0, 0);
static SPRD_SC_GATE_CLK_HW(gps_eb, "gps-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(12), 0, 0);
static SPRD_SC_GATE_CLK_HW(zipenc_eb, "zipenc-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(20), 0, 0);
static SPRD_SC_GATE_CLK_HW(zipdec_eb, "zipdec-eb", &ap_ahb.common.hw,
			   0x0, SC_OFFSET, BIT(21), 0, 0);

/* CLK_IGNORE_UNUSED: the AP clock block itself and the interrupt controllers */
static SPRD_SC_GATE_CLK_HW(iis0_eb, "iis0-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(1), 0, 0);
static SPRD_SC_GATE_CLK_HW(iis1_eb, "iis1-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(2), 0, 0);
static SPRD_SC_GATE_CLK_HW(iis2_eb, "iis2-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(3), 0, 0);
static SPRD_SC_GATE_CLK_HW(iis3_eb, "iis3-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(4), 0, 0);
static SPRD_SC_GATE_CLK_HW(spi0_eb, "spi0-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(5), 0, 0);
static SPRD_SC_GATE_CLK_HW(spi1_eb, "spi1-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(6), 0, 0);
static SPRD_SC_GATE_CLK_HW(spi2_eb, "spi2-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(7), 0, 0);
static SPRD_SC_GATE_CLK_HW(i2c0_eb, "i2c0-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(8), 0, 0);
static SPRD_SC_GATE_CLK_HW(i2c1_eb, "i2c1-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(9), 0, 0);
static SPRD_SC_GATE_CLK_HW(i2c2_eb, "i2c2-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(10), 0, 0);
static SPRD_SC_GATE_CLK_HW(i2c3_eb, "i2c3-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(11), 0, 0);
static SPRD_SC_GATE_CLK_HW(i2c4_eb, "i2c4-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(12), 0, 0);
static SPRD_SC_GATE_CLK_HW(uart0_eb, "uart0-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(13), 0, 0);
static SPRD_SC_GATE_CLK_HW(uart1_eb, "uart1-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(14), 0, 0);
static SPRD_SC_GATE_CLK_HW(uart2_eb, "uart2-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(15), 0, 0);
static SPRD_SC_GATE_CLK_HW(uart3_eb, "uart3-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(16), 0, 0);
static SPRD_SC_GATE_CLK_HW(uart4_eb, "uart4-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(17), 0, 0);
static SPRD_SC_GATE_CLK_HW(ap_ckg_eb, "ap-ckg-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(18), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(intc0_eb, "intc0-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(19), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(intc1_eb, "intc1-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(20), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(intc2_eb, "intc2-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(21), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK_HW(intc3_eb, "intc3-eb", &ap_apb.common.hw,
			   0x0, SC_OFFSET, BIT(22), CLK_IGNORE_UNUSED, 0);

static struct sprd_clk_common *sc7730_pmu_gate_clks[] = {
	&mpll_gate.common,
	&dpll_gate.common,
	&tdpll_gate.common,
	&wpll_gate.common,
	&cpll_gate.common,
	&wifipll_gate.common,
	&gpll_gate.common,
	&gpu_153m6_gate.common,
	&gpu_208m_gate.common,
	&gpu_256m_gate.common,
	&gpu_312m_gate.common,
	&gpu_384m_gate.common,
	&gpu_460m8_gate.common,
	&gpu_512m_gate.common,
};

static struct clk_hw_onecell_data sc7730_pmu_gate_hws = {
	.hws	= {
		[CLK_MPLL_GATE]		= &mpll_gate.common.hw,
		[CLK_DPLL_GATE]		= &dpll_gate.common.hw,
		[CLK_TDPLL_GATE]	= &tdpll_gate.common.hw,
		[CLK_WPLL_GATE]		= &wpll_gate.common.hw,
		[CLK_CPLL_GATE]		= &cpll_gate.common.hw,
		[CLK_WIFIPLL_GATE]	= &wifipll_gate.common.hw,
		[CLK_GPLL_GATE]		= &gpll_gate.common.hw,
		[CLK_GPU_153M6_GATE]	= &gpu_153m6_gate.common.hw,
		[CLK_GPU_208M_GATE]	= &gpu_208m_gate.common.hw,
		[CLK_GPU_256M_GATE]	= &gpu_256m_gate.common.hw,
		[CLK_GPU_312M_GATE]	= &gpu_312m_gate.common.hw,
		[CLK_GPU_384M_GATE]	= &gpu_384m_gate.common.hw,
		[CLK_GPU_460M8_GATE]	= &gpu_460m8_gate.common.hw,
		[CLK_GPU_512M_GATE]	= &gpu_512m_gate.common.hw,
	},
	.num	= CLK_GPU_512M_GATE + 1,
};

static const struct sprd_clk_desc sc7730_pmu_gate_desc = {
	.clk_clks	= sc7730_pmu_gate_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_pmu_gate_clks),
	.hw_clks	= &sc7730_pmu_gate_hws,
};

static struct sprd_clk_common *sc7730_pll_clks[] = {
	&wpll,
	&mpll,
	&dpll,
	&tdpll,
	&cpll,
	&wifipll,
	&gpll,
};

static struct clk_hw_onecell_data sc7730_pll_hws = {
	.hws	= {
		[CLK_WPLL]		= &wpll.hw,
		[CLK_MPLL]		= &mpll.hw,
		[CLK_DPLL]		= &dpll.hw,
		[CLK_TDPLL]		= &tdpll.hw,
		[CLK_CPLL]		= &cpll.hw,
		[CLK_WIFIPLL]		= &wifipll.hw,
		[CLK_GPLL]		= &gpll.hw,
		[CLK_WPLL_460M8]	= &wpll_460m8.hw,
		[CLK_WPLL_307M2]	= &wpll_307m2.hw,
		[CLK_GPLL_512M]		= &gpll_512m.hw,
		[CLK_CPLL_312M]		= &cpll_312m.hw,
		[CLK_CPLL_208M]		= &cpll_208m.hw,
		[CLK_CPLL_104M]		= &cpll_104m.hw,
		[CLK_CPLL_52M]		= &cpll_52m.hw,
		[CLK_TDPLL_384M]	= &tdpll_384m.hw,
		[CLK_TDPLL_256M]	= &tdpll_256m.hw,
		[CLK_TDPLL_192M]	= &tdpll_192m.hw,
		[CLK_TDPLL_153M6]	= &tdpll_153m6.hw,
		[CLK_TDPLL_128M]	= &tdpll_128m.hw,
		[CLK_TDPLL_96M]		= &tdpll_96m.hw,
		[CLK_TDPLL_76M8]	= &tdpll_76m8.hw,
		[CLK_TDPLL_64M]		= &tdpll_64m.hw,
		[CLK_TDPLL_51M2]	= &tdpll_51m2.hw,
		[CLK_TDPLL_48M]		= &tdpll_48m.hw,
		[CLK_TDPLL_38M4]	= &tdpll_38m4.hw,
		[CLK_TDPLL_24M]		= &tdpll_24m.hw,
		[CLK_TDPLL_12M]		= &tdpll_12m.hw,
	},
	.num	= CLK_TDPLL_12M + 1,
};

static const struct sprd_clk_desc sc7730_pll_desc = {
	.clk_clks	= sc7730_pll_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_pll_clks),
	.hw_clks	= &sc7730_pll_hws,
};

static struct sprd_clk_common *sc7730_aon_clk_clks[] = {
	&aon_apb.common,
	&audif.common,
	&adi.common,
	&pwm0.common,
	&pwm1.common,
	&pwm2.common,
	&pwm3.common,
	&thm.common,
	&mspi.common,
	&aon_i2c.common,
};

static struct clk_hw_onecell_data sc7730_aon_clk_hws = {
	.hws	= {
		[CLK_AON_APB]	= &aon_apb.common.hw,
		[CLK_AUDIF]	= &audif.common.hw,
		[CLK_ADI]	= &adi.common.hw,
		[CLK_PWM0]	= &pwm0.common.hw,
		[CLK_PWM1]	= &pwm1.common.hw,
		[CLK_PWM2]	= &pwm2.common.hw,
		[CLK_PWM3]	= &pwm3.common.hw,
		[CLK_THM]	= &thm.common.hw,
		[CLK_MSPI]	= &mspi.common.hw,
		[CLK_AON_I2C]	= &aon_i2c.common.hw,
	},
	.num	= CLK_AON_I2C + 1,
};

static const struct sprd_clk_desc sc7730_aon_clk_desc = {
	.clk_clks	= sc7730_aon_clk_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_aon_clk_clks),
	.hw_clks	= &sc7730_aon_clk_hws,
};

static struct sprd_clk_common *sc7730_ap_clk_clks[] = {
	&ap_ahb.common,
	&ap_apb.common,
	&gsp.common,
	&dispc0.common,
	&dispc0_dbi.common,
	&dispc0_dpi.common,
	&dispc1.common,
	&dispc1_dbi.common,
	&dispc1_dpi.common,
	&sdio0.common,
	&sdio1.common,
	&sdio2.common,
	&emmc.common,
	&gps.common,
	&usb_ref.common,
	&uart0.common,
	&uart1.common,
	&uart2.common,
	&uart3.common,
	&uart4.common,
	&i2c0.common,
	&i2c1.common,
	&i2c2.common,
	&i2c3.common,
	&i2c4.common,
	&spi0.common,
	&spi1.common,
	&spi2.common,
	&iis0.common,
	&iis1.common,
	&iis2.common,
	&iis3.common,
	&zipenc.common,
	&zipdec.common,
};

static struct clk_hw_onecell_data sc7730_ap_clk_hws = {
	.hws	= {
		[CLK_AP_AHB]		= &ap_ahb.common.hw,
		[CLK_AP_APB]		= &ap_apb.common.hw,
		[CLK_GSP]		= &gsp.common.hw,
		[CLK_DISPC0]		= &dispc0.common.hw,
		[CLK_DISPC0_DBI]	= &dispc0_dbi.common.hw,
		[CLK_DISPC0_DPI]	= &dispc0_dpi.common.hw,
		[CLK_DISPC1]		= &dispc1.common.hw,
		[CLK_DISPC1_DBI]	= &dispc1_dbi.common.hw,
		[CLK_DISPC1_DPI]	= &dispc1_dpi.common.hw,
		[CLK_SDIO0]		= &sdio0.common.hw,
		[CLK_SDIO1]		= &sdio1.common.hw,
		[CLK_SDIO2]		= &sdio2.common.hw,
		[CLK_EMMC]		= &emmc.common.hw,
		[CLK_GPS]		= &gps.common.hw,
		[CLK_USB_REF]		= &usb_ref.common.hw,
		[CLK_UART0]		= &uart0.common.hw,
		[CLK_UART1]		= &uart1.common.hw,
		[CLK_UART2]		= &uart2.common.hw,
		[CLK_UART3]		= &uart3.common.hw,
		[CLK_UART4]		= &uart4.common.hw,
		[CLK_I2C0]		= &i2c0.common.hw,
		[CLK_I2C1]		= &i2c1.common.hw,
		[CLK_I2C2]		= &i2c2.common.hw,
		[CLK_I2C3]		= &i2c3.common.hw,
		[CLK_I2C4]		= &i2c4.common.hw,
		[CLK_SPI0]		= &spi0.common.hw,
		[CLK_SPI1]		= &spi1.common.hw,
		[CLK_SPI2]		= &spi2.common.hw,
		[CLK_IIS0]		= &iis0.common.hw,
		[CLK_IIS1]		= &iis1.common.hw,
		[CLK_IIS2]		= &iis2.common.hw,
		[CLK_IIS3]		= &iis3.common.hw,
		[CLK_ZIPENC]		= &zipenc.common.hw,
		[CLK_ZIPDEC]		= &zipdec.common.hw,
	},
	.num	= CLK_ZIPDEC + 1,
};

static const struct sprd_clk_desc sc7730_ap_clk_desc = {
	.clk_clks	= sc7730_ap_clk_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_ap_clk_clks),
	.hw_clks	= &sc7730_ap_clk_hws,
};

static struct sprd_clk_common *sc7730_aonapb_gate_clks[] = {
	&fm_eb.common,
	&pwm0_eb.common,
	&pwm1_eb.common,
	&pwm2_eb.common,
	&pwm3_eb.common,
	&kpd_eb.common,
	&ap_syst_eb.common,
	&aon_tmr_eb.common,
	&ap_tmr0_eb.common,
	&efuse_eb.common,
	&adi_eb.common,
	&audif_eb.common,
	&aud_eb.common,
	&vbc_eb.common,
	&mspi_eb.common,
	&mm_eb.common,
	&gpu_eb.common,
	&ca7_ts0_eb.common,
	&ca7_ts1_eb.common,
	&ca7_dap_eb.common,
	&aon_i2c_eb.common,
	&thm_eb.common,
	&disp_emc_eb.common,
	&zip_emc_eb.common,
	&gsp_emc_eb.common,
	&codec7_eb.common,
	&crypto_eb.common,
	&kpd_rtc_eb.common,
};

static struct clk_hw_onecell_data sc7730_aonapb_gate_hws = {
	.hws	= {
		[CLK_FM_EB]		= &fm_eb.common.hw,
		[CLK_PWM0_EB]		= &pwm0_eb.common.hw,
		[CLK_PWM1_EB]		= &pwm1_eb.common.hw,
		[CLK_PWM2_EB]		= &pwm2_eb.common.hw,
		[CLK_PWM3_EB]		= &pwm3_eb.common.hw,
		[CLK_KPD_EB]		= &kpd_eb.common.hw,
		[CLK_AP_SYST_EB]	= &ap_syst_eb.common.hw,
		[CLK_AON_TMR_EB]	= &aon_tmr_eb.common.hw,
		[CLK_AP_TMR0_EB]	= &ap_tmr0_eb.common.hw,
		[CLK_EFUSE_EB]		= &efuse_eb.common.hw,
		[CLK_ADI_EB]		= &adi_eb.common.hw,
		[CLK_AUDIF_EB]		= &audif_eb.common.hw,
		[CLK_AUD_EB]		= &aud_eb.common.hw,
		[CLK_VBC_EB]		= &vbc_eb.common.hw,
		[CLK_MSPI_EB]		= &mspi_eb.common.hw,
		[CLK_MM_EB]		= &mm_eb.common.hw,
		[CLK_GPU_EB]		= &gpu_eb.common.hw,
		[CLK_CA7_TS0_EB]	= &ca7_ts0_eb.common.hw,
		[CLK_CA7_TS1_EB]	= &ca7_ts1_eb.common.hw,
		[CLK_CA7_DAP_EB]	= &ca7_dap_eb.common.hw,
		[CLK_AON_I2C_EB]	= &aon_i2c_eb.common.hw,
		[CLK_THM_EB]		= &thm_eb.common.hw,
		[CLK_DISP_EMC_EB]	= &disp_emc_eb.common.hw,
		[CLK_ZIP_EMC_EB]	= &zip_emc_eb.common.hw,
		[CLK_GSP_EMC_EB]	= &gsp_emc_eb.common.hw,
		[CLK_CODEC7_EB]		= &codec7_eb.common.hw,
		[CLK_CRYPTO_EB]		= &crypto_eb.common.hw,
		[CLK_KPD_RTC_EB]	= &kpd_rtc_eb.common.hw,
	},
	.num	= CLK_KPD_RTC_EB + 1,
};

static const struct sprd_reset_map sc7730_aonapb_gate_resets[] = {
	[RST_KPD]		= { 0x8, BIT(8) },
};

static const struct sprd_clk_desc sc7730_aonapb_gate_desc = {
	.clk_clks	= sc7730_aonapb_gate_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_aonapb_gate_clks),
	.hw_clks	= &sc7730_aonapb_gate_hws,
	.resets		= sc7730_aonapb_gate_resets,
	.num_resets	= ARRAY_SIZE(sc7730_aonapb_gate_resets),
};

static struct sprd_clk_common *sc7730_apahb_gate_clks[] = {
	&dispc0_eb.common,
	&dispc1_eb.common,
	&gsp_eb.common,
	&usb_eb.common,
	&sdio0_eb.common,
	&sdio1_eb.common,
	&sdio2_eb.common,
	&emmc_eb.common,
	&gps_eb.common,
	&zipenc_eb.common,
	&zipdec_eb.common,
};

static struct clk_hw_onecell_data sc7730_apahb_gate_hws = {
	.hws	= {
		[CLK_DISPC0_EB]	= &dispc0_eb.common.hw,
		[CLK_DISPC1_EB]	= &dispc1_eb.common.hw,
		[CLK_GSP_EB]	= &gsp_eb.common.hw,
		[CLK_USB_EB]	= &usb_eb.common.hw,
		[CLK_SDIO0_EB]	= &sdio0_eb.common.hw,
		[CLK_SDIO1_EB]	= &sdio1_eb.common.hw,
		[CLK_SDIO2_EB]	= &sdio2_eb.common.hw,
		[CLK_EMMC_EB]	= &emmc_eb.common.hw,
		[CLK_GPS_EB]	= &gps_eb.common.hw,
		[CLK_ZIPENC_EB]	= &zipenc_eb.common.hw,
		[CLK_ZIPDEC_EB]	= &zipdec_eb.common.hw,
	},
	.num	= CLK_ZIPDEC_EB + 1,
};

static const struct sprd_reset_map sc7730_apahb_gate_resets[] = {
	[RST_DSI]		= { 0x4, BIT(0) },
	[RST_DISPC0]		= { 0x4, BIT(1) },
	[RST_DISPC1]		= { 0x4, BIT(2) },
	[RST_GSP]		= { 0x4, BIT(3) },
	[RST_USB]		= { 0x4, BIT(5) },
	[RST_USB_UTMI]		= { 0x4, BIT(6) },
	[RST_USB_PHY]		= { 0x4, BIT(7) },
	[RST_SDIO0]		= { 0x4, BIT(11) },
	[RST_SDIO1]		= { 0x4, BIT(12) },
	[RST_SDIO2]		= { 0x4, BIT(13) },
	[RST_EMMC]		= { 0x4, BIT(14) },
	[RST_GPS]		= { 0x4, BIT(15) },
	[RST_ZIPENC]		= { 0x4, BIT(22) },
	[RST_ZIPDEC]		= { 0x4, BIT(23) },
};

static const struct sprd_clk_desc sc7730_apahb_gate_desc = {
	.clk_clks	= sc7730_apahb_gate_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_apahb_gate_clks),
	.hw_clks	= &sc7730_apahb_gate_hws,
	.resets		= sc7730_apahb_gate_resets,
	.num_resets	= ARRAY_SIZE(sc7730_apahb_gate_resets),
};

static struct sprd_clk_common *sc7730_apapb_gate_clks[] = {
	&iis0_eb.common,
	&iis1_eb.common,
	&iis2_eb.common,
	&iis3_eb.common,
	&spi0_eb.common,
	&spi1_eb.common,
	&spi2_eb.common,
	&i2c0_eb.common,
	&i2c1_eb.common,
	&i2c2_eb.common,
	&i2c3_eb.common,
	&i2c4_eb.common,
	&uart0_eb.common,
	&uart1_eb.common,
	&uart2_eb.common,
	&uart3_eb.common,
	&uart4_eb.common,
	&ap_ckg_eb.common,
	&intc0_eb.common,
	&intc1_eb.common,
	&intc2_eb.common,
	&intc3_eb.common,
};

static struct clk_hw_onecell_data sc7730_apapb_gate_hws = {
	.hws	= {
		[CLK_IIS0_EB]	= &iis0_eb.common.hw,
		[CLK_IIS1_EB]	= &iis1_eb.common.hw,
		[CLK_IIS2_EB]	= &iis2_eb.common.hw,
		[CLK_IIS3_EB]	= &iis3_eb.common.hw,
		[CLK_SPI0_EB]	= &spi0_eb.common.hw,
		[CLK_SPI1_EB]	= &spi1_eb.common.hw,
		[CLK_SPI2_EB]	= &spi2_eb.common.hw,
		[CLK_I2C0_EB]	= &i2c0_eb.common.hw,
		[CLK_I2C1_EB]	= &i2c1_eb.common.hw,
		[CLK_I2C2_EB]	= &i2c2_eb.common.hw,
		[CLK_I2C3_EB]	= &i2c3_eb.common.hw,
		[CLK_I2C4_EB]	= &i2c4_eb.common.hw,
		[CLK_UART0_EB]	= &uart0_eb.common.hw,
		[CLK_UART1_EB]	= &uart1_eb.common.hw,
		[CLK_UART2_EB]	= &uart2_eb.common.hw,
		[CLK_UART3_EB]	= &uart3_eb.common.hw,
		[CLK_UART4_EB]	= &uart4_eb.common.hw,
		[CLK_AP_CKG_EB]	= &ap_ckg_eb.common.hw,
		[CLK_INTC0_EB]	= &intc0_eb.common.hw,
		[CLK_INTC1_EB]	= &intc1_eb.common.hw,
		[CLK_INTC2_EB]	= &intc2_eb.common.hw,
		[CLK_INTC3_EB]	= &intc3_eb.common.hw,
	},
	.num	= CLK_INTC3_EB + 1,
};

static const struct sprd_reset_map sc7730_apapb_gate_resets[] = {
	[RST_IIS0]		= { 0x4, BIT(1) },
	[RST_IIS1]		= { 0x4, BIT(2) },
	[RST_IIS2]		= { 0x4, BIT(3) },
	[RST_IIS3]		= { 0x4, BIT(4) },
	[RST_SPI0]		= { 0x4, BIT(5) },
	[RST_SPI1]		= { 0x4, BIT(6) },
	[RST_SPI2]		= { 0x4, BIT(7) },
	[RST_I2C0]		= { 0x4, BIT(8) },
	[RST_I2C1]		= { 0x4, BIT(9) },
	[RST_I2C2]		= { 0x4, BIT(10) },
	[RST_I2C3]		= { 0x4, BIT(11) },
	[RST_I2C4]		= { 0x4, BIT(12) },
	[RST_UART0]		= { 0x4, BIT(13) },
	[RST_UART1]		= { 0x4, BIT(14) },
	[RST_UART2]		= { 0x4, BIT(15) },
	[RST_UART3]		= { 0x4, BIT(16) },
	[RST_UART4]		= { 0x4, BIT(17) },
};

static const struct sprd_clk_desc sc7730_apapb_gate_desc = {
	.clk_clks	= sc7730_apapb_gate_clks,
	.num_clk_clks	= ARRAY_SIZE(sc7730_apapb_gate_clks),
	.hw_clks	= &sc7730_apapb_gate_hws,
	.resets		= sc7730_apapb_gate_resets,
	.num_resets	= ARRAY_SIZE(sc7730_apapb_gate_resets),
};

static const struct of_device_id sc7730_clk_ids[] = {
	{ .compatible = "sprd,sc7730-pmu-gate",	/* 0x402b0000 */
	  .data = &sc7730_pmu_gate_desc },
	{ .compatible = "sprd,sc7730-pll",	/* 0x402e0000 */
	  .data = &sc7730_pll_desc },
	{ .compatible = "sprd,sc7730-aon-clk",	/* 0x402d0000 */
	  .data = &sc7730_aon_clk_desc },
	{ .compatible = "sprd,sc7730-ap-clk",	/* 0x71200000 */
	  .data = &sc7730_ap_clk_desc },
	{ .compatible = "sprd,sc7730-aonapb-gate",	/* 0x402e0000 */
	  .data = &sc7730_aonapb_gate_desc },
	{ .compatible = "sprd,sc7730-apahb-gate",	/* 0x20d00000 */
	  .data = &sc7730_apahb_gate_desc },
	{ .compatible = "sprd,sc7730-apapb-gate",	/* 0x71300000 */
	  .data = &sc7730_apapb_gate_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, sc7730_clk_ids);

static int sc7730_clk_probe(struct platform_device *pdev)
{
	const struct sprd_clk_desc *desc;
	int ret;

	desc = device_get_match_data(&pdev->dev);
	if (!desc)
		return -ENODEV;

	ret = sprd_clk_regmap_init(pdev, desc);
	if (ret)
		return ret;

	return sprd_clk_probe(&pdev->dev, desc->hw_clks);
}

static struct platform_driver sc7730_clk_driver = {
	.probe	= sc7730_clk_probe,
	.driver	= {
		.name	= "sc7730-clk",
		.of_match_table	= sc7730_clk_ids,
	},
};
module_platform_driver(sc7730_clk_driver);

MODULE_DESCRIPTION("Spreadtrum SC7730 clock driver");
MODULE_LICENSE("GPL");
