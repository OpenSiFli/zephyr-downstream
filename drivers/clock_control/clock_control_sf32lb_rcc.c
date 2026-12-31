/*
 * Copyright (c) 2025 Core Devices LLC
 * Copyright (c) 2025 SiFli Technologies(Nanjing) Co., Ltd
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_rcc_clk

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/dt-bindings/clock/sf32lb-clocks-common.h>
#if defined(CONFIG_SOC_SERIES_SF32LB52X)
#include <zephyr/dt-bindings/clock/sf32lb52x-clocks.h>
#elif defined(CONFIG_SOC_SERIES_SF32LB57X)
#include <zephyr/dt-bindings/clock/sf32lb57x-clocks.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#include <ll_hpsys_cfg.h>
#include <ll_pmuc.h>
#include <ll_rcc.h>

#define SF32LB_CLOCK_FREQ_BY_NAME(inst, name)                                                      \
	COND_CODE_1(DT_NODE_HAS_COMPAT(DT_INST_CLOCKS_CTLR_BY_NAME(inst, name),                   \
					       sifli_sf32lb_pmuc_clk),                          \
		    (DT_PROP_BY_IDX(DT_INST_CLOCKS_CTLR_BY_NAME(inst, name),                   \
				    clock_frequencies,                                         \
				    DT_INST_CLOCKS_CELL_BY_NAME(inst, name, clk_id))),         \
		    (DT_PROP(DT_INST_CLOCKS_CTLR_BY_NAME(inst, name), clock_frequency)))

#define SF32LB_DLL_FREQ(inst, node)                                                                \
	COND_CODE_1(DT_NODE_HAS_STATUS(DT_INST_CHILD(inst, node), okay),                          \
		    (DT_PROP(DT_INST_CHILD(inst, node), clock_frequency)), (0U))

#define SF32LB_DLL1_FREQ(inst) SF32LB_DLL_FREQ(inst, dll1)
#define SF32LB_DLL2_FREQ(inst) SF32LB_DLL_FREQ(inst, dll2)

/* Enum values match the register field encoding used by RCC. Value 2 is reserved. */
enum sf32lb_sys_clk_idx {
	SF32LB_SYS_CLK_IDX_HRC48 = 0,
	SF32LB_SYS_CLK_IDX_HXT48 = 1,
	SF32LB_SYS_CLK_IDX_DLL1 = 3,
};

enum sf32lb_sys_clk_src_idx {
	SF32LB_SYS_CLK_SRC_HRC48 = 0,
	SF32LB_SYS_CLK_SRC_HXT48 = 1,
	SF32LB_SYS_CLK_SRC_DLL1 = 2,
};

enum sf32lb_peri_clk_idx {
	SF32LB_PERI_CLK_IDX_HRC48 = 0,
	SF32LB_PERI_CLK_IDX_HXT48 = 1,
};

enum sf32lb_mpi_clk_idx {
	SF32LB_MPI_CLK_IDX_PERI = 0,
	SF32LB_MPI_CLK_IDX_DLL1 = 1,
	SF32LB_MPI_CLK_IDX_DLL2 = 2,
};

enum sf32lb_usb_clk_idx {
	SF32LB_USB_CLK_IDX_SYSCLK = 0,
	SF32LB_USB_CLK_IDX_DLL2 = 1,
};

#define SF32LB_SYS_CLK_SRC_RAW(inst)                                                               \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_sys_clk_src, SF32LB_SYS_CLK_SRC_HRC48)
#define SF32LB_SYS_CLK_SRC_IDX(inst)                                                               \
	((SF32LB_SYS_CLK_SRC_RAW(inst) == SF32LB_SYS_CLK_SRC_HXT48)  ? SF32LB_SYS_CLK_IDX_HXT48    \
	 : (SF32LB_SYS_CLK_SRC_RAW(inst) == SF32LB_SYS_CLK_SRC_DLL1) ? SF32LB_SYS_CLK_IDX_DLL1     \
								     : SF32LB_SYS_CLK_IDX_HRC48)
#define SF32LB_PERI_CLK_SRC_IDX(inst)                                                              \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_peri_clk_src, SF32LB_PERI_CLK_IDX_HXT48)
#define SF32LB_MPI1_CLK_SRC_IDX(inst)                                                              \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_mpi1_clk_src, SF32LB_MPI_CLK_IDX_PERI)
#define SF32LB_MPI2_CLK_SRC_IDX(inst)                                                              \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_mpi2_clk_src, SF32LB_MPI_CLK_IDX_PERI)
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
/* Enum values match HPSYS_RCC.CSR.SEL_LCDC[17:16]. */
enum sf32lb57_lcdc_clk_idx {
	SF32LB57_LCDC_CLK_IDX_SYSCLK = 0,
	SF32LB57_LCDC_CLK_IDX_DLL2 = 1,
	SF32LB57_LCDC_CLK_IDX_HRC48 = 2,
	SF32LB57_LCDC_CLK_IDX_AUDPLL = 3,
};

#define SF32LB_MPI3_CLK_SRC_VALUE(inst)                                                            \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_mpi3_clk_src, SF32LB_MPI_CLK_IDX_PERI)
#define SF32LB_LCDC_CLK_SRC_VALUE(inst)                                                            \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_lcdc_clk_src, SF32LB57_LCDC_CLK_IDX_SYSCLK)
#endif
#define SF32LB_USB_CLK_SRC_IDX(inst)                                                               \
	DT_ENUM_IDX_OR(DT_DRV_INST(inst), sifli_usb_clk_src, SF32LB_USB_CLK_IDX_SYSCLK)
#define SF32LB_SYS_CLK_SRC_VALUE(inst)  SF32LB_SYS_CLK_SRC_IDX(inst)
#define SF32LB_PERI_CLK_SRC_VALUE(inst) SF32LB_PERI_CLK_SRC_IDX(inst)
#define SF32LB_MPI1_CLK_SRC_VALUE(inst) SF32LB_MPI1_CLK_SRC_IDX(inst)
#define SF32LB_MPI2_CLK_SRC_VALUE(inst) SF32LB_MPI2_CLK_SRC_IDX(inst)
#define SF32LB_USB_CLK_SRC_VALUE(inst)  SF32LB_USB_CLK_SRC_IDX(inst)

#define SF32LB_SYS_CLK_FREQ(inst)                                                                  \
	((SF32LB_SYS_CLK_SRC_IDX(inst) == SF32LB_SYS_CLK_IDX_HRC48)                                \
		 ? SF32LB_CLOCK_FREQ_BY_NAME(inst, hrc48)                                          \
	 : (SF32LB_SYS_CLK_SRC_IDX(inst) == SF32LB_SYS_CLK_IDX_HXT48)                              \
		 ? SF32LB_CLOCK_FREQ_BY_NAME(inst, hxt48)                                          \
		 : SF32LB_DLL1_FREQ(inst))

#define SF32LB_PERI_CLK_FREQ(inst)                                                                 \
	((SF32LB_PERI_CLK_SRC_IDX(inst) == SF32LB_PERI_CLK_IDX_HXT48)                              \
		 ? SF32LB_CLOCK_FREQ_BY_NAME(inst, hxt48)                                          \
		 : SF32LB_CLOCK_FREQ_BY_NAME(inst, hrc48))

#define SF32LB_USB_DIV_VALUE(inst) DT_INST_PROP_OR(DT_DRV_INST(inst), sifli_usb_div, 4)

#define SF32LB_RCC_NEEDS_HXT48(inst)                                                               \
	(DT_NODE_HAS_STATUS(DT_INST_CHILD(inst, dll1), okay) ||                                    \
	 DT_NODE_HAS_STATUS(DT_INST_CHILD(inst, dll2), okay) ||                                    \
	 (SF32LB_SYS_CLK_SRC_IDX(inst) == SF32LB_SYS_CLK_IDX_HXT48) ||                             \
	 (SF32LB_PERI_CLK_SRC_IDX(inst) == SF32LB_PERI_CLK_IDX_HXT48))

#define SF32LB_SYS_CLK_REQUIRES_DLL1(inst) (SF32LB_SYS_CLK_SRC_IDX(inst) == SF32LB_SYS_CLK_IDX_DLL1)
#define SF32LB_MPI1_CLK_REQUIRES_DLL2(inst)                                                        \
	(SF32LB_MPI1_CLK_SRC_VALUE(inst) == SF32LB_MPI_CLK_IDX_DLL2)
#define SF32LB_MPI1_CLK_REQUIRES_DLL1(inst)                                                        \
	(SF32LB_MPI1_CLK_SRC_VALUE(inst) == SF32LB_MPI_CLK_IDX_DLL1)
#define SF32LB_MPI2_CLK_REQUIRES_DLL2(inst)                                                        \
	(SF32LB_MPI2_CLK_SRC_VALUE(inst) == SF32LB_MPI_CLK_IDX_DLL2)
#define SF32LB_MPI2_CLK_REQUIRES_DLL1(inst)                                                        \
	(SF32LB_MPI2_CLK_SRC_VALUE(inst) == SF32LB_MPI_CLK_IDX_DLL1)
#define SF32LB_USB_CLK_REQUIRES_DLL2(inst)                                                         \
	(SF32LB_USB_CLK_SRC_VALUE(inst) == SF32LB_USB_CLK_IDX_DLL2)

struct clock_control_sf32lb_rcc_config {
	uintptr_t base;
	uintptr_t cfg;
	uintptr_t pmuc;
	uint8_t hdiv;
	uint8_t pdiv1;
	uint8_t pdiv2;
	uint8_t sys_clk_src;
	uint8_t peri_clk_src;
	uint8_t mpi1_clk_src;
	uint8_t mpi2_clk_src;
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	uint8_t mpi3_clk_src;
	uint8_t lcdc_clk_src;
#endif
	uint8_t usb_clk_src;
	uint8_t usb_div;
	uint32_t peri_clk_freq;
	uint32_t hrc48_freq;
	uint32_t hxt48_freq;
	uint32_t dll1_freq;
	uint32_t dll2_freq;
	const struct device *hxt48;
};

static inline void configure_dll(HPSYS_RCC_TypeDef *rcc, uint32_t freq, uint32_t dll_idx)
{
	uint32_t stg = (freq / 24000000UL) - 1U;

	ll_rcc_dll_disable(rcc, dll_idx);
	ll_rcc_dll_set_out_div2(rcc, dll_idx, 0U);
	ll_rcc_dll_set_in_div2(rcc, dll_idx, 1U);
	ll_rcc_dll_set_stg(rcc, dll_idx, stg);
	ll_rcc_dll_enable(rcc, dll_idx);
	while (!ll_rcc_dll_is_ready(rcc, dll_idx)) {
	}
}

static bool sf32lb_rcc_needs_hxt48(const struct clock_control_sf32lb_rcc_config *config)
{
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	if (config->lcdc_clk_src == SF32LB57_LCDC_CLK_IDX_AUDPLL) {
		return true;
	}
#endif

	return (config->sys_clk_src == SF32LB_SYS_CLK_IDX_HXT48) ||
	       (config->peri_clk_src == SF32LB_PERI_CLK_IDX_HXT48) || (config->dll1_freq != 0U) ||
	       (config->dll2_freq != 0U);
}

/*
 * Rate queries are computed from the DT configuration so that
 * clock_control_get_rate() returns the configured target frequency even
 * before this driver's init has programmed the hardware (see manual 2.9,
 * CSR.SEL_* / CFGR.HDIV / CFGR.PDIV1 encode the same values).
 */
static uint32_t sf32lb_get_sys_clk(const struct clock_control_sf32lb_rcc_config *config)
{
	switch (config->sys_clk_src) {
	case SF32LB_SYS_CLK_IDX_HXT48:
		return config->hxt48_freq;
	case SF32LB_SYS_CLK_IDX_DLL1:
		return config->dll1_freq;
	case SF32LB_SYS_CLK_IDX_HRC48:
	default:
		return config->hrc48_freq;
	}
}

static uint32_t sf32lb_get_hclk(const struct clock_control_sf32lb_rcc_config *config)
{
	uint32_t hdiv = config->hdiv;

	if (hdiv == 0U) {
		return sf32lb_get_sys_clk(config);
	}

	return sf32lb_get_sys_clk(config) / hdiv;
}

static uint32_t sf32lb_get_pclk1(const struct clock_control_sf32lb_rcc_config *config)
{
	uint32_t divisor = BIT(config->pdiv1);

	return sf32lb_get_hclk(config) / MAX(divisor, 1U);
}

#if defined(CONFIG_SOC_SERIES_SF32LB52X)
#define AUDIO_CLK_ID(name) SF32LB52X_CLOCK_##name
#else
#define AUDIO_CLK_ID(name) SF32LB57X_CLOCK_##name
#endif

/* Audio muxes live in the peripherals, not in RCC. Report the selected
 * source before local dividers, without enabling a gated peripheral.
 */
static int sf32lb_get_audio_clk(const struct clock_control_sf32lb_rcc_config *config, uint16_t id,
				uint32_t *rate)
{
	HPSYS_RCC_TypeDef *rcc = (HPSYS_RCC_TypeDef *)config->base;
	uint32_t offset = FIELD_GET(SF32LB_CLOCK_OFFSET_MSK, id);
	uint32_t group = (offset - offsetof(HPSYS_RCC_TypeDef, ENR1)) / sizeof(rcc->ENR1);
	uint32_t mask = BIT(FIELD_GET(SF32LB_CLOCK_BIT_MSK, id));
	bool use_pll;

	if (!ll_rcc_is_clock_enabled(rcc, group, mask)) {
		return -EAGAIN;
	}

	switch (id) {
	case AUDIO_CLK_ID(I2S1):
		use_pll = hwp_i2s1->DEBUG_LOOP & I2S_DEBUG_LOOP_SP_CLK_SEL;
		break;
	case AUDIO_CLK_ID(PDM1):
		use_pll = hwp_pdm1->CFG0 & PDM_CFG0_CLK_SEL;
		break;
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	case SF32LB57X_CLOCK_I2S2:
		use_pll = hwp_i2s2->DEBUG_LOOP & I2S_DEBUG_LOOP_SP_CLK_SEL;
		break;
	case SF32LB57X_CLOCK_PDM2:
		use_pll = hwp_pdm2->CFG0 & PDM_CFG0_CLK_SEL;
		break;
#endif
	case AUDIO_CLK_ID(AUDPRC):
		use_pll = hwp_audprc->CFG & AUDPRC_CFG_STB_CLK_SEL;
		break;
	case AUDIO_CLK_ID(AUDCODEC): {
		bool tx = hwp_audcodec->DAC_CH0_CFG & AUDCODEC_DAC_CH0_CFG_ENABLE;
		bool rx = hwp_audcodec->ADC_CH0_CFG & AUDCODEC_ADC_CH0_CFG_ENABLE;
		bool dac_pll = hwp_audcodec->DAC_CFG & AUDCODEC_DAC_CFG_CLK_SRC_SEL;
		bool adc_pll = hwp_audcodec->ADC_CFG & AUDCODEC_ADC_CFG_CLK_SRC_SEL;

		/* Ignore stale selectors on the inactive direction. */
		if (tx == rx && dac_pll != adc_pll) {
			return -EAGAIN;
		}
		use_pll = rx ? adc_pll : dac_pll;
		break;
	}
	default:
		return -ENOTSUP;
	}

	if (use_pll) {
#ifdef CONFIG_CLOCK_CONTROL_SF32LB_AUDPLL
		const struct device *pll = DEVICE_DT_GET_ONE(sifli_sf32lb_audpll);

		if (device_is_ready(pll)) {
			return clock_control_get_rate(pll, NULL, rate);
		}
#endif
		return -EAGAIN;
	}

	if (!config->hxt48_freq) {
		return -EAGAIN;
	}
	*rate = config->hxt48_freq;
	return 0;
}

static uint32_t sf32lb_get_clk_peri(const struct clock_control_sf32lb_rcc_config *config)
{
	return config->peri_clk_freq;
}

static uint32_t sf32lb_get_mpi_clk(const struct clock_control_sf32lb_rcc_config *config,
				   uint8_t src)
{
	switch (src) {
	case SF32LB_MPI_CLK_IDX_DLL1:
		return config->dll1_freq;
	case SF32LB_MPI_CLK_IDX_DLL2:
		return config->dll2_freq;
	default:
		return config->peri_clk_freq;
	}
}

static uint32_t sf32lb_get_usb_clk(const struct clock_control_sf32lb_rcc_config *config)
{
	uint32_t src = (config->usb_clk_src == SF32LB_USB_CLK_IDX_DLL2)
			       ? config->dll2_freq
			       : sf32lb_get_sys_clk(config);

	if (config->usb_div == 0U) {
		return src;
	}

	return src / config->usb_div;
}

static int clock_control_sf32lb_rcc_on(const struct device *dev, clock_control_subsys_t sys)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	HPSYS_RCC_TypeDef *rcc = (HPSYS_RCC_TypeDef *)config->base;
	uint16_t id = *(uint16_t *)sys;
	uint32_t offset = FIELD_GET(SF32LB_CLOCK_OFFSET_MSK, id);
	uint32_t mask = BIT(FIELD_GET(SF32LB_CLOCK_BIT_MSK, id));
	uint32_t group = (offset - offsetof(HPSYS_RCC_TypeDef, ENR1)) / sizeof(rcc->ENR1);

	ll_rcc_enable_clock(rcc, group, mask);

	return 0;
}

static int clock_control_sf32lb_rcc_off(const struct device *dev, clock_control_subsys_t sys)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	HPSYS_RCC_TypeDef *rcc = (HPSYS_RCC_TypeDef *)config->base;
	uint16_t id = *(uint16_t *)sys;
	uint32_t offset = FIELD_GET(SF32LB_CLOCK_OFFSET_MSK, id);
	uint32_t mask = BIT(FIELD_GET(SF32LB_CLOCK_BIT_MSK, id));
	uint32_t group = (offset - offsetof(HPSYS_RCC_TypeDef, ENR1)) / sizeof(rcc->ENR1);

	ll_rcc_disable_clock(rcc, group, mask);

	return 0;
}

#if defined(CONFIG_SOC_SERIES_SF32LB52X)
int clock_control_sf32lb_rcc_get_rate(const struct device *dev, clock_control_subsys_t sys,
				      uint32_t *rate)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	uint16_t id = *(uint16_t *)sys;

	switch (id) {
	case SF32LB52X_CLOCK_DMAC1:
	case SF32LB52X_CLOCK_EXTDMA:
	case SF32LB52X_CLOCK_EPIC:
	case SF32LB52X_CLOCK_EZIP1:
	case SF32LB52X_CLOCK_LCDC1:
	case SF32LB52X_CLOCK_AES:
	case SF32LB52X_CLOCK_SDMMC1:
	case SF32LB52X_CLOCK_CRC1:
	case SF32LB52X_CLOCK_SECU1:
		*rate = sf32lb_get_hclk(config);
		return 0;
	case SF32LB52X_CLOCK_MPI1:
		*rate = sf32lb_get_mpi_clk(config, config->mpi1_clk_src);
		return 0;
	case SF32LB52X_CLOCK_MPI2:
		*rate = sf32lb_get_mpi_clk(config, config->mpi2_clk_src);
		return 0;
	case SF32LB52X_CLOCK_USBC:
		*rate = sf32lb_get_usb_clk(config);
		return 0;
	case SF32LB52X_CLOCK_MAILBOX1:
	case SF32LB52X_CLOCK_PINMUX1:
	case SF32LB52X_CLOCK_SYSCFG1:
	case SF32LB52X_CLOCK_GPIO1:
	case SF32LB52X_CLOCK_PTC1:
	case SF32LB52X_CLOCK_TRNG:
	case SF32LB52X_CLOCK_EFUSEC:
	case SF32LB52X_CLOCK_GPADC:
	case SF32LB52X_CLOCK_TSEN:
	case SF32LB52X_CLOCK_GPTIM1:
	case SF32LB52X_CLOCK_ATIM1:
		*rate = sf32lb_get_pclk1(config);
		return 0;
	case SF32LB52X_CLOCK_GPTIM2:
		*rate = 24000000U;
		return 0;
	case SF32LB52X_CLOCK_BTIM1:
	case SF32LB52X_CLOCK_BTIM2:
		*rate = sf32lb_get_pclk1(config) / 2U;
		return 0;
	case SF32LB52X_CLOCK_I2C1:
	case SF32LB52X_CLOCK_I2C2:
	case SF32LB52X_CLOCK_I2C3:
	case SF32LB52X_CLOCK_I2C4:
	case SF32LB52X_CLOCK_SPI1:
	case SF32LB52X_CLOCK_SPI2:
	case SF32LB52X_CLOCK_USART2:
	case SF32LB52X_CLOCK_USART3:
		*rate = sf32lb_get_clk_peri(config);
		return 0;
	case SF32LB52X_CLOCK_I2S1:
	case SF32LB52X_CLOCK_AUDPRC:
	case SF32LB52X_CLOCK_AUDCODEC:
	case SF32LB52X_CLOCK_PDM1:
		return sf32lb_get_audio_clk(config, id, rate);
	default:
		break;
	}

	return -ENOTSUP;
}
#endif

#if defined(CONFIG_SOC_SERIES_SF32LB57X)
static uint32_t sf32lb57_get_lcdc_clk(const struct clock_control_sf32lb_rcc_config *config)
{
	switch (config->lcdc_clk_src) {
	case SF32LB57_LCDC_CLK_IDX_SYSCLK:
		return sf32lb_get_sys_clk(config);
	case SF32LB57_LCDC_CLK_IDX_DLL2:
		return config->dll2_freq;
	case SF32LB57_LCDC_CLK_IDX_HRC48:
		return config->hrc48_freq;
	case SF32LB57_LCDC_CLK_IDX_AUDPLL:
		/* Temporarily assume a 48 MHz audio PLL rate for LCDC. */
		return 48000000U;
	default:
		return 0U;
	}
}

int clock_control_sf32lb_rcc_get_rate(const struct device *dev, clock_control_subsys_t sys,
				      uint32_t *rate)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	uint16_t id = *(uint16_t *)sys;
	uint32_t freq;

	switch (id) {
	case SF32LB57X_CLOCK_DMAC1:
	case SF32LB57X_CLOCK_EPIC:
	case SF32LB57X_CLOCK_EZIP1:
	case SF32LB57X_CLOCK_JPEGD:
	case SF32LB57X_CLOCK_DCMI:
	case SF32LB57X_CLOCK_AES:
	case SF32LB57X_CLOCK_SDMMC1:
	case SF32LB57X_CLOCK_SDMMC2:
	case SF32LB57X_CLOCK_CRC1:
	case SF32LB57X_CLOCK_PTM1:
	case SF32LB57X_CLOCK_SECU1:
		freq = sf32lb_get_hclk(config);
		break;
	case SF32LB57X_CLOCK_MAILBOX1:
	case SF32LB57X_CLOCK_PINMUX1:
	case SF32LB57X_CLOCK_SYSCFG1:
	case SF32LB57X_CLOCK_GPIO1:
	case SF32LB57X_CLOCK_TRNG:
	case SF32LB57X_CLOCK_EFUSEC:
	case SF32LB57X_CLOCK_TSEN:
	case SF32LB57X_CLOCK_ATIM1:
	case SF32LB57X_CLOCK_ATIM2:
	case SF32LB57X_CLOCK_GPTIM1:
	case SF32LB57X_CLOCK_BTIM1:
		/* GPIO1 uses PCLK1 in active mode. PINMUX1 and SYSCFG1 are APB1 clients. */
		freq = sf32lb_get_pclk1(config);
		break;
	case SF32LB57X_CLOCK_I2C1:
	case SF32LB57X_CLOCK_I2C2:
	case SF32LB57X_CLOCK_I2C3:
	case SF32LB57X_CLOCK_I2C4:
	case SF32LB57X_CLOCK_SPI1:
	case SF32LB57X_CLOCK_SPI2:
	case SF32LB57X_CLOCK_USART2:
	case SF32LB57X_CLOCK_USART3:
	case SF32LB57X_CLOCK_CAN1:
	case SF32LB57X_CLOCK_CAN2:
	case SF32LB57X_CLOCK_GPTIM2:
	case SF32LB57X_CLOCK_BTIM2:
	case SF32LB57X_CLOCK_PWM1:
	case SF32LB57X_CLOCK_GPADC:
		freq = sf32lb_get_clk_peri(config);
		break;
	case SF32LB57X_CLOCK_MPI1:
		freq = sf32lb_get_mpi_clk(config, config->mpi1_clk_src);
		break;
	case SF32LB57X_CLOCK_MPI2:
		freq = sf32lb_get_mpi_clk(config, config->mpi2_clk_src);
		break;
	case SF32LB57X_CLOCK_MPI3:
		freq = sf32lb_get_mpi_clk(config, config->mpi3_clk_src);
		break;
	case SF32LB57X_CLOCK_LCDC1:
		freq = sf32lb57_get_lcdc_clk(config);
		break;
	case SF32LB57X_CLOCK_USBC:
		freq = sf32lb_get_usb_clk(config);
		break;
	case SF32LB57X_CLOCK_I2S1:
	case SF32LB57X_CLOCK_I2S2:
	case SF32LB57X_CLOCK_AUDPRC:
	case SF32LB57X_CLOCK_AUDCODEC:
	case SF32LB57X_CLOCK_PDM1:
	case SF32LB57X_CLOCK_PDM2:
		return sf32lb_get_audio_clk(config, id, rate);
	default:
		return -ENOTSUP;
	}

	if (freq == 0U) {
		return -EAGAIN;
	}

	*rate = freq;
	return 0;
}
#endif

static enum clock_control_status clock_control_sf32lb_rcc_get_status(const struct device *dev,
								     clock_control_subsys_t sys)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	HPSYS_RCC_TypeDef *rcc = (HPSYS_RCC_TypeDef *)config->base;
	uint16_t id = *(uint16_t *)sys;
	uint32_t offset = FIELD_GET(SF32LB_CLOCK_OFFSET_MSK, id);
	uint32_t mask = BIT(FIELD_GET(SF32LB_CLOCK_BIT_MSK, id));
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	uint32_t group = (offset - SF32LB57X_RCC_ENR1) / 4U;
#else
	uint32_t group = (offset - SF32LB52X_RCC_ENR1) / 4U;
#endif

	if (ll_rcc_is_clock_enabled(rcc, group, mask) != 0U) {
		return CLOCK_CONTROL_STATUS_ON;
	}

	return CLOCK_CONTROL_STATUS_OFF;
}

static DEVICE_API(clock_control, clock_control_sf32lb_rcc_api) = {
	.on = clock_control_sf32lb_rcc_on,
	.off = clock_control_sf32lb_rcc_off,
	.get_rate = clock_control_sf32lb_rcc_get_rate,
	.get_status = clock_control_sf32lb_rcc_get_status,
};

static int clock_control_sf32lb_rcc_init(const struct device *dev)
{
	const struct clock_control_sf32lb_rcc_config *config = dev->config;
	HPSYS_RCC_TypeDef *rcc = (HPSYS_RCC_TypeDef *)config->base;
	bool need_hxt48 = sf32lb_rcc_needs_hxt48(config);
	int ret;

	if (need_hxt48) {
		if ((config->hxt48 == NULL) || !device_is_ready(config->hxt48)) {
			return -ENODEV;
		}

		ret = clock_control_on(config->hxt48, NULL);
		if (ret < 0) {
			return ret;
		}
	}

	if (config->dll1_freq != 0U || config->dll2_freq != 0U) {
		/* Enable HXT48 DLL buffer and  HPBG rail before DLL config */
		ll_pmuc_hxt48_enable_dll_buf((PMUC_TypeDef *)config->pmuc);
#if defined(CONFIG_SOC_SERIES_SF32LB52X)
		ll_cfg_hpbg_enable((HPSYS_CFG_TypeDef *)config->cfg);
#endif
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
		ll_cfg_anau_bandgap_enable((HPSYS_CFG_TypeDef *)config->cfg);
#endif

		/* Switch sys/peri clock to HXT48 before DLL configuration */
		ll_rcc_set_sys_clock_source(rcc, LL_RCC_SYS_CLKSRC_HXT48);
		ll_rcc_set_peri_clock_source(rcc, LL_RCC_PERI_CLKSRC_HXT48);

		if (config->dll1_freq != 0U) {
			configure_dll(rcc, config->dll1_freq, LL_RCC_DLL_INDEX_1);
		}

		if (config->dll2_freq != 0U) {
			configure_dll(rcc, config->dll2_freq, LL_RCC_DLL_INDEX_2);
		}
	}

	/* configure HDIV/PDIV1/PDIV2 dividers */
	ll_rcc_set_ahb_div(rcc, config->hdiv);
	ll_rcc_set_apb1_div(rcc, config->pdiv1);
	ll_rcc_set_apb2_div(rcc, config->pdiv2);

	/* configure clock sources */
	ll_rcc_set_sys_clock_source(rcc, config->sys_clk_src);
	ll_rcc_set_peri_clock_source(rcc, config->peri_clk_src);
	ll_rcc_set_mpi1_clock_source(rcc, config->mpi1_clk_src);
	ll_rcc_set_mpi2_clock_source(rcc, config->mpi2_clk_src);
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	ll_rcc_set_mpi3_clock_source(rcc, config->mpi3_clk_src);
	ll_rcc_set_lcdc_clock_source(rcc, config->lcdc_clk_src);
#endif
	ll_rcc_set_usb_clock_source(rcc, config->usb_clk_src);

	/* configure USB divider */
	ll_rcc_set_usb_div(rcc, config->usb_div);

	return 0;
}

/* DLL1/2 requires HXT48 */
IF_ENABLED(UTIL_OR(
		DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
		DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay)),
	   (BUILD_ASSERT(
		(DT_NODE_HAS_STATUS(DT_INST_CLOCKS_CTLR_BY_NAME(0, hxt48), okay)),
		"DLL1/2 require HXT48 to be enabled");))

/* DLL1/2 frequency must be a multiple of step size (24 MHz) */
IF_ENABLED(DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay), (
	   BUILD_ASSERT(
		((DT_PROP(DT_INST_CHILD(0, dll1), clock_frequency) != 0) &&
		 ((DT_PROP(DT_INST_CHILD(0, dll1), clock_frequency) % 24000000UL) == 0)),
		"DLL1 frequency must be a non-zero multiple of 24000000"
	   );))

IF_ENABLED(DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay), (
	   BUILD_ASSERT(
		((DT_PROP(DT_INST_CHILD(0, dll2), clock_frequency) != 0) &&
		 ((DT_PROP(DT_INST_CHILD(0, dll2), clock_frequency) % 24000000UL) == 0)),
		"DLL2 frequency must be a non-zero multiple of 24000000"
	   );))

BUILD_ASSERT(!SF32LB_RCC_NEEDS_HXT48(0) ||
		     DT_NODE_HAS_STATUS(DT_INST_CLOCKS_CTLR_BY_NAME(0, hxt48), okay),
	     "HXT48 clock must be enabled when selected or when DLLs are used");

BUILD_ASSERT(!SF32LB_SYS_CLK_REQUIRES_DLL1(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
	     "DLL1 system clock selection requires the dll1 node to be enabled");

BUILD_ASSERT(!SF32LB_MPI1_CLK_REQUIRES_DLL2(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
	     "MPI1 clock selection requires the dll2 node to be enabled when set to DLL2");

BUILD_ASSERT(!SF32LB_MPI1_CLK_REQUIRES_DLL1(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
	     "MPI1 clock selection requires the dll1 node to be enabled when set to DLL1");

BUILD_ASSERT(!SF32LB_MPI2_CLK_REQUIRES_DLL2(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
	     "MPI2 clock selection requires the dll2 node to be enabled when set to DLL2");

BUILD_ASSERT(!SF32LB_MPI2_CLK_REQUIRES_DLL1(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
	     "MPI2 clock selection requires the dll1 node to be enabled when set to DLL1");

#if defined(CONFIG_SOC_SERIES_SF32LB57X)
BUILD_ASSERT(SF32LB_MPI3_CLK_SRC_VALUE(0) != SF32LB_MPI_CLK_IDX_DLL1 ||
		     DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
	     "MPI3 clock selection requires the dll1 node to be enabled when set to DLL1");
BUILD_ASSERT(SF32LB_MPI3_CLK_SRC_VALUE(0) != SF32LB_MPI_CLK_IDX_DLL2 ||
		     DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
	     "MPI3 clock selection requires the dll2 node to be enabled when set to DLL2");
BUILD_ASSERT(SF32LB_LCDC_CLK_SRC_VALUE(0) != SF32LB57_LCDC_CLK_IDX_DLL2 ||
		     DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
	     "LCDC clock selection requires the dll2 node to be enabled when set to DLL2");
BUILD_ASSERT(SF32LB_LCDC_CLK_SRC_VALUE(0) != SF32LB57_LCDC_CLK_IDX_AUDPLL ||
		     DT_NODE_HAS_STATUS(DT_INST_CLOCKS_CTLR_BY_NAME(0, hxt48), okay),
	     "LCDC clock selection requires HXT48 to be enabled when set to AUDPLL");
#elif defined(CONFIG_SOC_SERIES_SF32LB52X)
/* Keep 57x defaults in the driver so these checks only see explicit DT properties. */
BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(0, sifli_mpi3_clk_src),
	     "sifli,mpi3-clk-src is not supported on SF32LB52x");
BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(0, sifli_lcdc_clk_src),
	     "sifli,lcdc-clk-src is not supported on SF32LB52x");
#endif

BUILD_ASSERT(IN_RANGE(SF32LB_USB_DIV_VALUE(0), 1, 7),
	     "USB clock divider must be in the range [1, 7]");

BUILD_ASSERT(!SF32LB_USB_CLK_REQUIRES_DLL2(0) || DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
	     "USB clock selection requires the dll2 node to be enabled when set to DLL2");

static const struct clock_control_sf32lb_rcc_config config = {
	.base = DT_REG_ADDR(DT_INST_PARENT(0)),
	.cfg = DT_REG_ADDR(DT_INST_PHANDLE(0, sifli_cfg)),
	.pmuc = DT_REG_ADDR(DT_INST_PHANDLE(0, sifli_pmuc)),
	.hxt48 = DEVICE_DT_GET_OR_NULL(DT_INST_CLOCKS_CTLR_BY_NAME(0, hxt48)),
	.hdiv = DT_INST_PROP(0, sifli_hdiv),
	.pdiv1 = DT_INST_PROP(0, sifli_pdiv1),
	.pdiv2 = DT_INST_PROP(0, sifli_pdiv2),
	.sys_clk_src = SF32LB_SYS_CLK_SRC_VALUE(0),
	.peri_clk_src = SF32LB_PERI_CLK_SRC_VALUE(0),
	.mpi1_clk_src = SF32LB_MPI1_CLK_SRC_VALUE(0),
	.mpi2_clk_src = SF32LB_MPI2_CLK_SRC_VALUE(0),
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
	.mpi3_clk_src = SF32LB_MPI3_CLK_SRC_VALUE(0),
	.lcdc_clk_src = SF32LB_LCDC_CLK_SRC_VALUE(0),
#endif
	.usb_clk_src = SF32LB_USB_CLK_SRC_VALUE(0),
	.usb_div = SF32LB_USB_DIV_VALUE(0),
	.peri_clk_freq = SF32LB_PERI_CLK_FREQ(0),
	.hrc48_freq = SF32LB_CLOCK_FREQ_BY_NAME(0, hrc48),
	.hxt48_freq = SF32LB_CLOCK_FREQ_BY_NAME(0, hxt48),
	.dll1_freq = COND_CODE_1(DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll1), okay),
				 (DT_PROP(DT_INST_CHILD(0, dll1), clock_frequency)), (0U)),
		 .dll2_freq = COND_CODE_1(DT_NODE_HAS_STATUS(DT_INST_CHILD(0, dll2), okay),
				  (DT_PROP(DT_INST_CHILD(0, dll2), clock_frequency)), (0U)),
};

DEVICE_DT_INST_DEFINE(0, clock_control_sf32lb_rcc_init, NULL, NULL, &config, PRE_KERNEL_1,
		      CONFIG_CLOCK_CONTROL_INIT_PRIORITY, &clock_control_sf32lb_rcc_api);
