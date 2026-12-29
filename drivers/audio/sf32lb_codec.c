/*
 * Copyright (c) 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_audcodec

#include <errno.h>
#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dma/sf32lb.h>
#include <zephyr/drivers/clock_control/sf32lb_audpll.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/audio/codec.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/cache.h>
#include <zephyr/logging/log.h>

#include <ll_audcodec.h>

LOG_MODULE_REGISTER(sifli_codec, CONFIG_AUDIO_CODEC_LOG_LEVEL);

/* Only the 48 MHz PLL preset matches the XTAL divider table. The
 * 44.1 kHz family always needs 44.1 MHz; PDM requests 49.152 MHz.
 */
#define CODEC_PLL_NODE      DT_INST_CLOCKS_CTLR_BY_NAME(0, audio)
#define CODEC_CLK_USING_PLL (DT_PROP(CODEC_PLL_NODE, clock_frequency) == 48000000)
#define AUDCODEC_MIN_VOLUME -36
#define AUDCODEC_MAX_VOLUME 54

/** some register read/write need delay some time, based on the chip's IP manual.
 *  no exact time, generally, it asks for at least how much.
 */
#define WAIT_PLL_STABLE_US        100
#define WAIT_VCM_STABLE_US        5
#define WAIT_AMP_STABLE_US        1
#define WAIT_DAC_STABLE_US        10
#define WAIT_MICBIAS_STABLE_US    2000
#define WAIT_RESET_LOW_TO_HIGH_US 1000

/* hardware gain of volume, The maximum gain should be tested
 * to prevent the speaker from burning out.
 */
#define VOLUME_0_GAIN  -55
#define VOLUME_1_GAIN  -34
#define VOLUME_2_GAIN  -32
#define VOLUME_3_GAIN  -30
#define VOLUME_4_GAIN  -28
#define VOLUME_5_GAIN  -26
#define VOLUME_6_GAIN  -24
#define VOLUME_7_GAIN  -22
#define VOLUME_8_GAIN  -20
#define VOLUME_9_GAIN  -17
#define VOLUME_10_GAIN -14
#define VOLUME_11_GAIN -11
#define VOLUME_12_GAIN -10
#define VOLUME_13_GAIN -8
#define VOLUME_14_GAIN -6
#define VOLUME_15_GAIN -2

/** Wait time in us before codec state become stable */
#define CODEC_STABLE_WAIT_US 10

struct sf32lb_codec_dac_clk {
	uint32_t samplerate;
	uint8_t clk_src_sel; /* 0:xtal 48M 1:PLL 44.1M */
	uint8_t clk_div;
	uint8_t osr_sel; /* 0:100 1:150 2:300 4:64 5:128 6:256 */
	uint16_t sinc_gain;
	uint8_t sel_clk_dac_source; /* 0:xtal 48M 1:PLL */
	uint8_t diva_clk_dac;
	uint8_t diva_clk_chop_dac;
	uint8_t divb_clk_chop_dac;
	uint8_t diva_clk_chop_bg;
	uint8_t diva_clk_chop_refgen;
	uint8_t sel_clk_dac;
};

struct sf32lb_codec_adc_clk {
	uint32_t samplerate;
	uint8_t clk_src_sel; /*0:xtal 48M 1:PLL 44.1M */
	uint8_t clk_div;
	uint8_t osr_sel;            /* 0:200 1:300 2:400 3:600 */
	uint8_t sel_clk_adc_source; /* 0:xtal 48M 1:PLL  */
	uint8_t sel_clk_adc;
	uint8_t diva_clk_adc; /* lp pll_cfg6 */
	uint8_t fsp;
};

struct sf32lb_codec_dac_cfg {
	uint8_t opmode; /* 0:audprc tx to audcode; 1: mem tx to audcodec */
	const struct sf32lb_codec_dac_clk *dac_clk;
};

struct sf32lb_codec_adc_cfg {
	uint8_t opmode;
	const struct sf32lb_codec_adc_clk *adc_clk;
};

struct sf32lb_codec_hw_config {
	uint16_t en_dly_sel; /* codec enable delay count */
	struct sf32lb_codec_dac_cfg dac_cfg; /* dac AUDCODEC DAC PATH configure */
	struct sf32lb_codec_adc_cfg adc_cfg; /* dac AUDCODEC ADC PATH configure */
};

struct sf32lb_audcodec_data {
	struct k_spinlock lock;
	struct sf32lb_codec_hw_config hw_config;
	audio_codec_tx_done_callback_t tx_done;
	audio_codec_rx_done_callback_t rx_done;
	void *tx_cb_user_data;
	void *rx_cb_user_data;
	uint8_t *tx_buf;
	uint8_t *tx_write_ptr;
	uint8_t *rx_buf;
	uint32_t tx_half_dma_size;
	uint32_t rx_half_dma_size;
	uint8_t tx_enable;
	uint8_t rx_enable;
	uint8_t last_volume;
	clock_control_subsys_t pll_request;
	int fine_vol_0;
	const struct device *dev;
};

struct sf32lb_codec_driver_config {
	AUDCODEC_TypeDef *codec;
	struct sf32lb_dma_dt_spec dma_tx;
	struct sf32lb_dma_dt_spec dma_rx;
	const struct device *audpll;
	struct gpio_dt_spec pa_power_dt;
	uint32_t pa_startup_delay_ms;
	const struct pinctrl_dev_config *pcfg;
};

static const int hardware_gain_of_volume[16] = {
	VOLUME_0_GAIN,  VOLUME_1_GAIN,  VOLUME_2_GAIN,  VOLUME_3_GAIN,
	VOLUME_4_GAIN,  VOLUME_5_GAIN,  VOLUME_6_GAIN,  VOLUME_7_GAIN,
	VOLUME_8_GAIN,  VOLUME_9_GAIN,  VOLUME_10_GAIN, VOLUME_11_GAIN,
	VOLUME_12_GAIN, VOLUME_13_GAIN, VOLUME_14_GAIN, VOLUME_15_GAIN};

/* DAC digital sinc filter gain compensation factor.
 * Value 0x14D (333 decimal) comes from the AUDCODEC IP reference
 * configuration. Do not modify without revalidating audio levels
 * against the codec datasheet / characterization results.
 */
#define SINC_GAIN 0x14D

static const struct sf32lb_codec_dac_clk codec_dac_clk_config[] = {
#if CODEC_CLK_USING_PLL
	{48000, 1, 1, 0, SINC_GAIN, 1, 5, 4, 2, 20, 20, 0},
	{32000, 1, 1, 1, SINC_GAIN, 1, 5, 4, 2, 20, 20, 0},
	{24000, 1, 1, 5, SINC_GAIN, 1, 10, 2, 2, 10, 10, 1},
	{16000, 1, 1, 4, SINC_GAIN, 1, 5, 4, 2, 20, 20, 0},
	{12000, 1, 1, 7, SINC_GAIN, 1, 20, 2, 1, 5, 5, 1},
	{8000, 1, 1, 8, SINC_GAIN, 1, 10, 2, 2, 10, 10, 1},
#else
	{48000, 0, 1, 0, SINC_GAIN, 0, 5, 4, 2, 20, 20, 0},
	{32000, 0, 1, 1, SINC_GAIN, 0, 5, 4, 2, 20, 20, 0},
	{24000, 0, 1, 5, SINC_GAIN, 0, 10, 2, 2, 10, 10, 1},
	{16000, 0, 1, 4, SINC_GAIN, 0, 5, 4, 2, 20, 20, 0},
	{12000, 0, 1, 7, SINC_GAIN, 0, 20, 2, 1, 5, 5, 1},
	{8000, 0, 1, 8, SINC_GAIN, 0, 10, 2, 2, 10, 10, 1},
#endif
#if DT_PROP(CODEC_PLL_NODE, clock_frequency) == 44100000
	{44100, 1, 1, 0, SINC_GAIN, 1, 5, 4, 2, 20, 20, 0},
	{22050, 1, 1, 5, SINC_GAIN, 1, 10, 2, 2, 10, 10, 1},
	{11025, 1, 1, 7, SINC_GAIN, 1, 20, 2, 1, 5, 5, 1},
#endif
};

const struct sf32lb_codec_adc_clk codec_adc_clk_config[] = {
#if CODEC_CLK_USING_PLL
	{48000, 1, 5, 0, 1, 1, 5, 0},  {32000, 1, 5, 1, 1, 1, 5, 0},  {24000, 1, 10, 0, 1, 0, 5, 2},
	{16000, 1, 10, 1, 1, 0, 5, 2}, {12000, 1, 10, 2, 1, 0, 5, 2}, {8000, 1, 10, 3, 1, 0, 5, 2},
#else
	{48000, 0, 5, 0, 0, 1, 5, 0},  {32000, 0, 5, 1, 0, 1, 5, 0},  {24000, 0, 10, 0, 0, 0, 5, 2},
	{16000, 0, 10, 1, 0, 0, 5, 2}, {12000, 0, 10, 2, 0, 0, 5, 2}, {8000, 0, 10, 3, 0, 0, 5, 2},
#endif
#if DT_PROP(CODEC_PLL_NODE, clock_frequency) == 44100000
	{44100, 1, 5, 0, 1, 1, 5, 1},  {22050, 1, 5, 2, 1, 1, 5, 1},  {11025, 1, 10, 2, 1, 0, 5, 3},
#endif
};

static void config_dac_path(AUDCODEC_TypeDef *codec, bool bypass)
{
	uint32_t reg_val = FIELD_PREP(AUDCODEC_DAC_CH0_DEBUG_BYPASS_Msk, bypass) |
			   FIELD_PREP(AUDCODEC_DAC_CH0_DEBUG_DATA_OUT_Msk, 0xFF);

	ll_audcodec_dac_set_channel_mute(codec, 0U, bypass);
	ll_audcodec_dac_set_channel_debug(codec, 0U, reg_val);
#ifdef AUDCODEC_DAC_CH1_DEBUG_BYPASS_Msk
	reg_val = FIELD_PREP(AUDCODEC_DAC_CH1_DEBUG_BYPASS_Msk, bypass) |
		  FIELD_PREP(AUDCODEC_DAC_CH1_DEBUG_DATA_OUT_Msk, 0xFF);
	ll_audcodec_dac_set_channel_mute(codec, 1U, bypass);
	ll_audcodec_dac_set_channel_debug(codec, 1U, reg_val);
#endif
}

static K_MUTEX_DEFINE(codec_lock);

static void config_analog_dac_path(AUDCODEC_TypeDef *codec, const struct sf32lb_codec_dac_clk *clk,
				   bool reset_pll)
{
	ll_audcodec_pll_set_dac_clk_config(codec, 1U, 1U, clk->sel_clk_dac_source,
					   clk->sel_clk_dac, 1U);

	ll_audcodec_pll_set_chop_clocks(codec, 1U, 1U);

	if (reset_pll) {
		sf32lb_audpll_reset_if_exclusive(DEVICE_DT_GET(CODEC_PLL_NODE), WAIT_PLL_STABLE_US);
	}
	ll_audcodec_dac1_set_lp_mode(codec, 0U);
	ll_audcodec_dac1_set_en_os_dac(codec, 0U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_os_dac(codec, 0U);
#endif
	ll_audcodec_dac1_set_en_vcm(codec, 1U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_vcm(codec, 0U);
#endif
	/* wait for vcm stable */
	k_busy_wait(WAIT_VCM_STABLE_US);

	ll_audcodec_dac1_set_en_amp(codec, 1U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_amp(codec, 0U);
#endif
	k_busy_wait(WAIT_AMP_STABLE_US);

	ll_audcodec_dac1_set_en_os_dac(codec, 1U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_os_dac(codec, 1U);
#endif
	k_busy_wait(WAIT_DAC_STABLE_US);
	ll_audcodec_dac1_set_en_dac(codec, 1U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_dac(codec, 0U);
#endif
	k_busy_wait(WAIT_DAC_STABLE_US);
	ll_audcodec_dac1_set_sr(codec, 0U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_sr(codec, 0U);
#endif
}

static void config_analog_adc_path(AUDCODEC_TypeDef *codec, const struct sf32lb_codec_adc_clk *clk,
				   bool reset_pll)
{
	uint32_t reg_val;

#ifdef AUDCODEC_ADC_ANA_CFG_PSW_EN
	ll_audcodec_adc_set_psw_enable(codec, 1U);
#endif
	ll_audcodec_bg_set_smpl(codec, 0U);
	ll_audcodec_adc_set_micbias_enable(codec, 1U);
#ifdef AUDCODEC_ADC_ANA_CFG_MICBIAS_CHOP_EN
	ll_audcodec_adc_set_micbias_chop_enable(codec, 0U);
#endif
	/* delay 2ms*/
	k_busy_wait(WAIT_MICBIAS_STABLE_US);

	ll_audcodec_bg_set_smpl(codec, 0U); /* noise pop */

	/* adc1 and adc2 clock */
	reg_val = FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_TST_CLK_Msk, 0) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_TST_CLK_Msk, 0) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_CLK_RCCAL_Msk, 0) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_CLK_CHOP_MICBIAS_Msk, 3) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_CLK_CHOP_MICBIAS_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_CLK_ADC2_Msk, clk->sel_clk_adc) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_DIVA_CLK_ADC2_Msk, clk->diva_clk_adc) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_CLK_ADC2_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_CLK_ADC1_Msk, clk->sel_clk_adc) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_DIVA_CLK_ADC1_Msk, clk->diva_clk_adc) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_CLK_ADC1_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_CLK_ADC0_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_DIVA_CLK_ADC0_Msk, 5) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_EN_CLK_ADC0_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG6_SEL_CLK_ADC_SOURCE_Msk, clk->sel_clk_adc_source);
	ll_audcodec_pll_set_cfg6(codec, reg_val);

	if (reset_pll) {
		sf32lb_audpll_reset_if_exclusive(DEVICE_DT_GET(CODEC_PLL_NODE),
						 WAIT_RESET_LOW_TO_HIGH_US);
	}

	ll_audcodec_adc1_set_diff_enable(codec, 0U);

#ifdef AUDCODEC_ADC1_CFG1_DACN_EN
	ll_audcodec_adc1_set_dacn_enable(codec, 0U);
#endif

	ll_audcodec_adc1_set_fsp(codec, clk->fsp);

	/* this make long mic startup pulse */
	ll_audcodec_adc1_set_vcmst(codec, 1U);
	ll_audcodec_adc1_set_clear(codec, 1U);

	ll_audcodec_adc1_set_gc(codec, 0x4U);

	ll_audcodec_adc1_set_enable(codec, 1U);
	ll_audcodec_adc1_set_rstb(codec, 0U);

#ifdef AUDCODEC_ADC1_CFG1_VREF_SEL_Msk
	ll_audcodec_adc1_set_vref_sel(codec, 2U);
#endif

	/* wait 20ms */
	k_sleep(K_MSEC(20));

	ll_audcodec_adc1_set_rstb(codec, 1U);
	ll_audcodec_adc1_set_vcmst(codec, 0U);
	ll_audcodec_adc1_set_clear(codec, 0U);
}

static void config_tx_channel(AUDCODEC_TypeDef *codec, struct sf32lb_codec_dac_cfg *cfg)
{
	uint32_t reg_val;
	const struct sf32lb_codec_dac_clk *dac_clk = cfg->dac_clk;

	ll_audcodec_set_adc_en_dly_sel(codec, 3U);

	reg_val = FIELD_PREP(AUDCODEC_DAC_CFG_OSR_SEL_Msk, dac_clk->osr_sel) |
		  FIELD_PREP(AUDCODEC_DAC_CFG_OP_MODE_Msk, cfg->opmode) |
		  FIELD_PREP(AUDCODEC_DAC_CFG_PATH_RESET_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CFG_CLK_SRC_SEL_Msk, dac_clk->clk_src_sel) |
		  FIELD_PREP(AUDCODEC_DAC_CFG_CLK_DIV_Msk, dac_clk->clk_div);
	ll_audcodec_dac_set_path_config(codec, reg_val);

	reg_val = FIELD_PREP(AUDCODEC_DAC_CH0_CFG_ENABLE_Msk, 1) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DOUT_MUTE_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DEM_MODE_Msk, 2) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DMA_EN_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_ROUGH_VOL_Msk, 6) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_FINE_VOL_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DATA_FORMAT_Msk, 1) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_SINC_GAIN_Msk, dac_clk->sinc_gain) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DITHER_GAIN_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_DITHER_EN_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_CLK_ANA_POL_Msk, 0);
	ll_audcodec_dac_set_channel_config(codec, 0U, reg_val);

	reg_val = FIELD_PREP(AUDCODEC_DAC_CH0_CFG_EXT_RAMP_EN_Msk, 1) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_EXT_RAMP_MODE_Msk, 1) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_EXT_ZERO_ADJUST_EN_Msk, 1) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_EXT_RAMP_INTERVAL_Msk, 2) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_CFG_EXT_RAMP_STAT_Msk, 0);
	ll_audcodec_dac_set_channel_config_ext(codec, 0U, reg_val);

	reg_val = FIELD_PREP(AUDCODEC_DAC_CH0_DEBUG_BYPASS_Msk, 0) |
		  FIELD_PREP(AUDCODEC_DAC_CH0_DEBUG_DATA_OUT_Msk, 0xFF);
	ll_audcodec_dac_set_channel_debug(codec, 0U, reg_val);
}

static inline void close_analog_adc_path(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_adc1_set_enable(codec, 0U);
	ll_audcodec_adc2_set_enable(codec, 0U);
	ll_audcodec_adc_set_micbias_enable(codec, 0U);
#ifdef AUDCODEC_ADC_ANA_CFG_PSW_EN
	ll_audcodec_adc_set_psw_enable(codec, 0U);
#endif
}

static inline void close_analog_dac_path(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_dac1_set_sr(codec, 1U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_sr(codec, 1U);
#endif
	k_busy_wait(CODEC_STABLE_WAIT_US);
	ll_audcodec_dac1_set_en_dac(codec, 0U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_dac(codec, 0U);
#endif
	k_busy_wait(CODEC_STABLE_WAIT_US);
	ll_audcodec_dac1_set_en_vcm(codec, 0U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_vcm(codec, 0U);
#endif
	k_busy_wait(CODEC_STABLE_WAIT_US);
	ll_audcodec_dac1_set_en_amp(codec, 0U);
	ll_audcodec_dac1_set_en_os_dac(codec, 0U);
#ifdef AUDCODEC_DAC2_CFG_EN_DAC
	ll_audcodec_dac2_set_en_amp(codec, 0U);
	ll_audcodec_dac2_set_en_os_dac(codec, 0U);
#endif
}

static inline void clear_dac_channel(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_dac_set_channel_enable(codec, 0U, 0U);
#ifdef AUDCODEC_DAC_CH1_CFG_ENABLE
	ll_audcodec_dac_set_channel_enable(codec, 1U, 0U);
#endif
	ll_audcodec_dac_path_set_reset(codec);
	ll_audcodec_dac_path_clear_reset(codec);
}

static inline void clear_adc_channel(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_adc_set_channel_enable(codec, 0U, 0U);
	ll_audcodec_adc_set_channel_enable(codec, 1U, 0U);

	ll_audcodec_adc_path_set_reset(codec);
	ll_audcodec_adc_path_clear_reset(codec);
}

static inline void disable_adc(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_disable_adc(codec);
}

static inline void disable_dac(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_disable_dac(codec);
}

static void config_dac_path_volume(AUDCODEC_TypeDef *codec, int volume)
{
	uint32_t rough_vol, fine_vol;

	/** parameter volume is 1db unit
	 *   datasheet of audio codec as following:
	 *   dac fine volume control range from 0db to 6db, step is 0.5db.
	 *   0x0   0db
	 *   0x1   0.5db
	 *   0x2   1db
	 *   ......
	 *   0xb   5.5db
	 *   0xc   mute
	 *   -----------------------------------------------------------
	 *   dac rough volume control range from -36db to 54db, step is 6db.
	 *   0x0   -36db
	 *   0x1   -30db
	 *    ....
	 *   0x6     0db
	 *   0x7     6db
	 *   ....
	 *   0xe    48db
	 *   0xf    54db
	 */
	rough_vol = (volume - AUDCODEC_MIN_VOLUME) / 6;
	fine_vol = (((volume - AUDCODEC_MIN_VOLUME) % 6) << 1);

	ll_audcodec_dac_set_channel_volume(codec, 0U, rough_vol, fine_vol);

	LOG_DBG("set volume rough:%d, fine:%d, cfg0:0x%x", rough_vol, fine_vol,
		ll_audcodec_dac_get_channel_config(codec, 0U));
}

static void mute_dac_path(const struct device *dev, AUDCODEC_TypeDef *codec, int mute)
{
	struct sf32lb_audcodec_data *data = dev->data;

	if (mute) {
		data->fine_vol_0 =
			FIELD_GET(AUDCODEC_DAC_CH0_CFG_FINE_VOL_Msk,
				  ll_audcodec_dac_get_channel_config(codec, 0U));
		ll_audcodec_dac_set_channel_fine_volume(codec, 0U, 0xFU);
	} else {
		ll_audcodec_dac_set_channel_fine_volume(codec, 0U, data->fine_vol_0);
	}
}

static void config_rx_channel(AUDCODEC_TypeDef *codec, struct sf32lb_codec_adc_cfg *cfg)
{
	uint32_t reg_val;
	const struct sf32lb_codec_adc_clk *adc_clk = cfg->adc_clk;

	reg_val = FIELD_PREP(AUDCODEC_ADC_CFG_OSR_SEL_Msk, adc_clk->osr_sel) |
		  FIELD_PREP(AUDCODEC_ADC_CFG_OP_MODE_Msk, cfg->opmode) |
		  FIELD_PREP(AUDCODEC_ADC_CFG_PATH_RESET_Msk, 0) |
		  FIELD_PREP(AUDCODEC_ADC_CFG_CLK_SRC_SEL_Msk, adc_clk->clk_src_sel) |
		  FIELD_PREP(AUDCODEC_ADC_CFG_CLK_DIV_Msk, adc_clk->clk_div);
	ll_audcodec_adc_set_path_config(codec, reg_val);

	reg_val = FIELD_PREP(AUDCODEC_ADC_CH0_CFG_ENABLE_Msk, 1) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_HPF_BYPASS_Msk, 0) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_HPF_COEF_Msk, 0x7) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_STB_INV_Msk, 0) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_DMA_EN_Msk, 0) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_ROUGH_VOL_Msk, 0xa) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_FINE_VOL_Msk, 0) |
		  FIELD_PREP(AUDCODEC_ADC_CH0_CFG_DATA_FORMAT_Msk, 1);
	ll_audcodec_adc_set_channel_config(codec, 0U, reg_val);
}

static int codec_prepare_clock(const struct device *dev, bool tx, bool rx, bool *reset_pll)
{
	const struct sf32lb_codec_driver_config *cfg = dev->config;
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_dac_clk *dac = data->hw_config.dac_cfg.dac_clk;
	const struct sf32lb_codec_adc_clk *adc = data->hw_config.adc_cfg.adc_clk;
	bool use_pll = (tx && dac->clk_src_sel) || (rx && adc->clk_src_sel);
	uint32_t rate = tx ? dac->samplerate : adc->samplerate;
	int ret;

	*reset_pll = false;
	/* Both directions share the same clock and must agree on the sample rate. */
	if ((tx && rx && dac->samplerate != adc->samplerate) ||
	    (data->tx_enable && dac->samplerate != rate) ||
	    (data->rx_enable && adc->samplerate != rate)) {
		return -EBUSY;
	}
	if (data->tx_enable || data->rx_enable) {
		return 0;
	}

	/* XTAL still needs the shared analog references. */
	data->pll_request = use_pll ? SF32LB_AUDPLL_OUTPUT : SF32LB_AUDPLL_ANALOG;
	ret = clock_control_on(cfg->audpll, data->pll_request);
	*reset_pll = ret == 0;
	return ret;
}

static void codec_release_idle_clock(const struct device *dev)
{
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_driver_config *cfg = dev->config;

	if (data->tx_enable || data->rx_enable) {
		return;
	}
	(void)clock_control_off(cfg->audpll, data->pll_request);
}

static void sf32lb_codec_set_dac_volume(const struct device *dev, uint8_t volume)
{
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_driver_config *cfg = dev->config;

	if (volume > 15) {
		volume = 15;
	}

	int gain = hardware_gain_of_volume[volume];

	if (gain > AUDCODEC_MAX_VOLUME) {
		gain = AUDCODEC_MAX_VOLUME;
	}
	if (gain < AUDCODEC_MIN_VOLUME) {
		gain = AUDCODEC_MIN_VOLUME;
	}

	config_dac_path_volume(cfg->codec, gain);

	data->last_volume = volume;
}

static int codec_set_property(const struct device *dev, audio_property_t property,
			      audio_channel_t channel, audio_property_value_t val)
{
	int ret = 0;
	const struct sf32lb_codec_driver_config *cfg = dev->config;

	switch (property) {
	case AUDIO_PROPERTY_OUTPUT_MUTE:
		mute_dac_path(dev, cfg->codec, val.mute);
		break;
	case AUDIO_PROPERTY_OUTPUT_VOLUME:
		sf32lb_codec_set_dac_volume(dev, (uint8_t)val.vol);
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

int codec_apply_properties(const struct device *dev)
{
	/* Properties are applied immediately in codec_set_property(), so nothing to do here. */
	(void)dev;
	return 0;
}

int codec_register_done_callback(const struct device *dev, audio_codec_tx_done_callback_t tx_cb,
				 void *tx_cb_user_data, audio_codec_rx_done_callback_t rx_cb,
				 void *rx_cb_user_data)
{
	struct sf32lb_audcodec_data *data = dev->data;

	data->tx_cb_user_data = tx_cb_user_data;
	data->rx_cb_user_data = rx_cb_user_data;
	data->tx_done = tx_cb;
	data->rx_done = rx_cb;

	return 0;
}

static int codec_write(const struct device *dev, uint8_t *data, size_t size)
{
	struct sf32lb_audcodec_data *dev_data = dev->data;

	if (!data || size > dev_data->tx_half_dma_size) {
		return -EINVAL;
	}

	K_SPINLOCK(&dev_data->lock) {
		memcpy(dev_data->tx_write_ptr, data, size);
		if (size < dev_data->tx_half_dma_size) {
			memset(dev_data->tx_write_ptr + size, 0, dev_data->tx_half_dma_size - size);
		}
		/* DMA reads the entire half, including any zero padding. */
		sys_cache_data_flush_range(dev_data->tx_write_ptr, dev_data->tx_half_dma_size);
	}
	return 0;
}

static int codec_configure(const struct device *dev, struct audio_codec_cfg *cfg)
{
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_driver_config *sf32lb_cfg = dev->config;
	struct sf32lb_codec_hw_config *hw_cfg = &data->hw_config;
	struct pcm_config *pcm_cfg;

	if (cfg->dai_type != AUDIO_DAI_TYPE_PCM) {
		LOG_ERR("dai_type must be AUDIO_DAI_TYPE_PCM");
		return -EINVAL;
	}

	pcm_cfg = &cfg->dai_cfg.pcm;
	if ((pcm_cfg->dir & AUDIO_DAI_DIR_RX) && data->rx_enable) {
		return -EBUSY;
	}
	if (!pcm_cfg->block_size || pcm_cfg->block_size > SIZE_MAX / 2) {
		return -EINVAL;
	}

	if ((pcm_cfg->dir & AUDIO_DAI_DIR_TX)) {
		size_t align = MAX(sizeof(uint32_t), sys_cache_data_line_size_get());
		uint8_t i;

		if (data->tx_enable) {
			return -EBUSY;
		}
		if (!pcm_cfg->block_size || pcm_cfg->block_size > (SIZE_MAX - (align - 1)) / 2) {
			return -EINVAL;
		}

		for (i = 0; i < ARRAY_SIZE(codec_dac_clk_config); i++) {
			if (pcm_cfg->samplerate == codec_dac_clk_config[i].samplerate) {
				hw_cfg->dac_cfg.dac_clk = &codec_dac_clk_config[i];
				break;
			}
		}
		if (i == ARRAY_SIZE(codec_dac_clk_config)) {
			return -EINVAL;
		}

		if (!data->tx_buf || data->tx_half_dma_size != pcm_cfg->block_size) {
			/* Pad the allocation, not the DMA half-buffer stride. */
			size_t bytes = ROUND_UP(pcm_cfg->block_size * 2, align);
			uint8_t *buf = k_aligned_alloc(align, bytes);

			if (!buf) {
				return -ENOMEM;
			}
			k_free(data->tx_buf);
			data->tx_buf = buf;
			data->tx_half_dma_size = pcm_cfg->block_size;
		}

		memset(data->tx_buf, 0, data->tx_half_dma_size * 2);
		sys_cache_data_flush_range(data->tx_buf, data->tx_half_dma_size * 2);
		sys_write32((uint32_t)data->tx_buf, (uintptr_t)&data->tx_write_ptr);

		hw_cfg->dac_cfg.opmode = 1; /* not work with audprc */
		config_tx_channel(sf32lb_cfg->codec, &hw_cfg->dac_cfg);

		LOG_DBG("tx samperate=%d", hw_cfg->dac_cfg.dac_clk->samplerate);
	}

	if ((pcm_cfg->dir & AUDIO_DAI_DIR_RX)) {
		uint8_t i;

		for (i = 0; i < ARRAY_SIZE(codec_adc_clk_config); i++) {
			if (pcm_cfg->samplerate == codec_adc_clk_config[i].samplerate) {
				hw_cfg->adc_cfg.adc_clk = &codec_adc_clk_config[i];
				break;
			}
		}
		if (i == ARRAY_SIZE(codec_adc_clk_config)) {
			return -EINVAL;
		}

		if (!data->rx_buf || data->rx_half_dma_size != pcm_cfg->block_size) {
			uint8_t *buf = k_aligned_alloc(sizeof(uint32_t), pcm_cfg->block_size * 2);

			if (!buf) {
				return -ENOMEM;
			}
			k_free(data->rx_buf);
			data->rx_buf = buf;
			data->rx_half_dma_size = pcm_cfg->block_size;
		}
		memset(data->rx_buf, 0, data->rx_half_dma_size * 2);

		hw_cfg->adc_cfg.opmode = 1; /* not work with audprc */
		config_rx_channel(sf32lb_cfg->codec, &hw_cfg->adc_cfg);

		LOG_DBG("rx samperate=%d", hw_cfg->adc_cfg.adc_clk->samplerate);
	}

	return 0;
}

void dma_tx_callback(const struct device *dev_dma, void *user_data, uint32_t channel, int status)
{
	struct sf32lb_audcodec_data *data = (struct sf32lb_audcodec_data *)user_data;
	const struct device *dev = data->dev;

	if (status == DMA_STATUS_HALF_COMPLETE) {
		/* half DMA finished, update pointer of DMA circle buffer for writing new data
		 */
		sys_write32((uint32_t)data->tx_buf, (uintptr_t)&data->tx_write_ptr);

		if (data->tx_done) {
			data->tx_done(dev, data->tx_cb_user_data);
		}
	} else if (status == DMA_STATUS_COMPLETE) {
		sys_write32((uint32_t)data->tx_buf + data->tx_half_dma_size,
			    (uintptr_t)&data->tx_write_ptr);

		if (data->tx_done) {
			data->tx_done(dev, data->tx_cb_user_data);
		}
	} else {
		LOG_ERR("dma tx err:%d", status);
	}
}

void dma_rx_callback(const struct device *dev_dma, void *user_data, uint32_t channel, int status)
{
	struct sf32lb_audcodec_data *data = (struct sf32lb_audcodec_data *)user_data;
	const struct device *dev = data->dev;

	if (status == DMA_STATUS_COMPLETE) {
		if (data->rx_done) {
			data->rx_done(dev, data->rx_buf + data->rx_half_dma_size,
				      data->rx_half_dma_size, data->rx_cb_user_data);
		}
	} else if (status == DMA_STATUS_HALF_COMPLETE) {
		if (data->rx_done) {
			data->rx_done(dev, data->rx_buf, data->rx_half_dma_size,
				      data->rx_cb_user_data);
		}
	} else {
		LOG_ERR("dma rx err:%d", status);
	}
}

static void pa_power_enable(const struct sf32lb_codec_driver_config *cfg)
{
	(void)gpio_pin_configure_dt(&cfg->pa_power_dt, GPIO_OUTPUT_ACTIVE);
	k_sleep(K_MSEC(cfg->pa_startup_delay_ms));
}

static void pa_power_disable(const struct gpio_dt_spec *spec)
{
	/* configure PA power pin */
	(void)gpio_pin_configure_dt(spec, GPIO_OUTPUT_INACTIVE);
	k_sleep(K_MSEC(10)); /* wait for PA power stable */
}

static int codec_start(const struct device *dev, audio_dai_dir_t dir)
{
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_driver_config *cfg = dev->config;
	struct sf32lb_codec_hw_config *hw_cfg = &data->hw_config;

	bool start_rx = (!data->rx_enable && (dir & AUDIO_DAI_DIR_RX));
	bool start_tx = (!data->tx_enable && (dir & AUDIO_DAI_DIR_TX));
	bool reset_pll;
	int ret;

	if ((!start_rx && !start_tx) || (start_rx && !data->rx_buf) ||
	    (start_tx && !data->tx_buf)) {
		return -EIO;
	}
	ret = codec_prepare_clock(dev, start_tx, start_rx, &reset_pll);
	if (ret < 0) {
		return ret;
	}

	if (start_rx) {
		LOG_DBG("codec start rx, blk=%d", data->rx_half_dma_size);

		if (sf32lb_dma_reload_dt(&cfg->dma_rx, (uintptr_t)&cfg->codec->ADC_CH0_ENTRY,
					 (uintptr_t)data->rx_buf, data->rx_half_dma_size * 2) < 0) {
			LOG_ERR("DMA Rx reload failed");
			goto release_clock;
		}

		if (sf32lb_dma_start_dt(&cfg->dma_rx) < 0) {
			LOG_ERR("DMA Rx start failed");
			goto release_clock;
		}

		ll_audcodec_adc_set_channel_dma_enable(cfg->codec, 0U, 1U);

		config_analog_adc_path(cfg->codec, hw_cfg->adc_cfg.adc_clk, reset_pll);
	}

	if (start_tx) {
		LOG_DBG("codec start tx, blk=%d", data->tx_half_dma_size);

		if (sf32lb_dma_reload_dt(&cfg->dma_tx, (uintptr_t)data->tx_buf,
					 (uintptr_t)&cfg->codec->DAC_CH0_ENTRY,
					 data->tx_half_dma_size * 2) < 0) {
			LOG_ERR("DMA Tx reload failed");
			goto rollback_rx;
		}

		mute_dac_path(dev, cfg->codec, 1);

		if (sf32lb_dma_start_dt(&cfg->dma_tx) < 0) {
			LOG_ERR("DMA Tx start failed");
			goto rollback_rx;
		}

		ll_audcodec_dac_set_channel_dma_enable(cfg->codec, 0U, 1U);

		config_dac_path(cfg->codec, 1);
		config_analog_dac_path(cfg->codec, hw_cfg->dac_cfg.dac_clk, reset_pll);
		config_dac_path(cfg->codec, 0);
	}

	/* speech echo cancellation algorithm requires a fixed delay time between ADC and DAC,
	 * enable at last.
	 */
	if (start_tx) {
		data->tx_enable = 1;
		ll_audcodec_enable_dac(cfg->codec);

		pa_power_enable(cfg);
		mute_dac_path(dev, cfg->codec, 0);
	}

	if (start_rx) {
		data->rx_enable = 1;
		ll_audcodec_enable_adc(cfg->codec);
	}

	return 0;

rollback_rx:
	if (start_rx) {
		ll_audcodec_adc_set_channel_dma_enable(cfg->codec, 0U, 0U);
		sf32lb_dma_stop_dt(&cfg->dma_rx);
		close_analog_adc_path(cfg->codec);
	}
release_clock:
	codec_release_idle_clock(dev);
	return -EIO;
}

static int codec_stop(const struct device *dev, audio_dai_dir_t dir)
{
	struct sf32lb_audcodec_data *data = dev->data;
	const struct sf32lb_codec_driver_config *cfg = dev->config;
	bool stop_rx = (data->rx_enable && (dir & AUDIO_DAI_DIR_RX));
	bool stop_tx = (data->tx_enable && (dir & AUDIO_DAI_DIR_TX));
	int r = 0;

	if (stop_tx) {
		LOG_DBG("stop tx");
		pa_power_disable(&cfg->pa_power_dt);
		mute_dac_path(dev, cfg->codec, 1); /* avoid pop noise */
		sf32lb_dma_stop_dt(&cfg->dma_tx);
		config_dac_path(cfg->codec, 1);
		close_analog_dac_path(cfg->codec);
		disable_dac(cfg->codec);
		clear_dac_channel(cfg->codec);
		if (data->tx_buf) {
			k_free(data->tx_buf);
			data->tx_buf = NULL;
		}
		data->tx_enable = 0;
	}

	if (stop_rx) {
		LOG_DBG("stop rx");
		sf32lb_dma_stop_dt(&cfg->dma_rx);
		disable_adc(cfg->codec);
		close_analog_adc_path(cfg->codec);
		clear_adc_channel(cfg->codec);
		if (data->rx_buf) {
			k_free(data->rx_buf);
			data->rx_buf = NULL;
		}
		data->rx_enable = 0;
	}

	if (stop_rx || stop_tx) {
		codec_release_idle_clock(dev);
	} else {
		LOG_ERR("stop err");
		r = -EIO;
	}
	return r;
}

static void codec_start_output(const struct device *dev)
{
	LOG_WRN("start_output is not supported, please use start function for this device");
	ARG_UNUSED(dev);
}

static void codec_stop_output(const struct device *dev)
{
	LOG_WRN("stop_output is not supported, please use stop function for this device");
	ARG_UNUSED(dev);
}

static void config_audcodec_dma(const struct device *dev, uint8_t is_tx)
{
	int ret;
	const struct sf32lb_dma_dt_spec *spec;
	const struct sf32lb_codec_driver_config *cfg = dev->config;
	struct dma_config config_dma = {0};
	struct dma_block_config block_cfg = {0};
	struct sf32lb_audcodec_data *data = dev->data;

	if (is_tx) {
		block_cfg.source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
		block_cfg.dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		config_dma.channel_direction = MEMORY_TO_PERIPHERAL;
		block_cfg.source_reload_en = 1U;
		block_cfg.dest_reload_en = 0U;
		config_dma.dma_callback = dma_tx_callback;
		spec = &cfg->dma_tx;
	} else {
		block_cfg.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		block_cfg.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
		config_dma.channel_direction = PERIPHERAL_TO_MEMORY;
		block_cfg.source_reload_en = 0U;
		block_cfg.dest_reload_en = 1U;
		config_dma.dma_callback = dma_rx_callback;
		spec = &cfg->dma_rx;
	}

	sf32lb_dma_config_init_dt(spec, &config_dma);

	config_dma.head_block = &block_cfg;
	/* audio must 4 bytes unit */
	config_dma.source_data_size = 4U;
	config_dma.dest_data_size = 4U;
	config_dma.half_complete_callback_en = 1U;
	config_dma.error_callback_dis = 1U;
	config_dma.block_count = 1U;
	config_dma.user_data = (void *)data;
	data->dev = dev;

	ret = sf32lb_dma_config_dt(spec, &config_dma);

	if (ret < 0) {
		LOG_ERR("dma cfg err=%d", ret);
	}
}

static int codec_driver_init(const struct device *dev)
{
	const struct sf32lb_codec_driver_config *cfg = dev->config;
	struct sf32lb_audcodec_data *data = dev->data;
	struct sf32lb_codec_hw_config *hw_cfg = &data->hw_config;
	int r = 0;

	if (!sf32lb_dma_is_ready_dt(&cfg->dma_tx) || !sf32lb_dma_is_ready_dt(&cfg->dma_rx)) {
		r = -ENODEV;
		goto end;
	}

	if (cfg->pcfg->state_cnt > 0) {
		r = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (r < 0) {
			return r;
		}
	}

	if (!device_is_ready(cfg->audpll)) {
		return -ENODEV;
	}

	/* set clock */
	hw_cfg->en_dly_sel = 0;
	hw_cfg->dac_cfg.opmode = 1;
	hw_cfg->adc_cfg.opmode = 1;

	config_audcodec_dma(dev, 1);
	config_audcodec_dma(dev, 0);

end:
	return r;
}

static int codec_shared_start(const struct device *dev, audio_dai_dir_t dir)
{
	int ret;

	k_mutex_lock(&codec_lock, K_FOREVER);
	ret = codec_start(dev, dir);
	k_mutex_unlock(&codec_lock);
	return ret;
}

static int codec_shared_stop(const struct device *dev, audio_dai_dir_t dir)
{
	int ret;

	k_mutex_lock(&codec_lock, K_FOREVER);
	ret = codec_stop(dev, dir);
	k_mutex_unlock(&codec_lock);
	return ret;
}

static DEVICE_API(audio_codec, codec_driver_api) = {
	.configure = codec_configure,
	.start_output = codec_start_output,
	.stop_output = codec_stop_output,
	.set_property = codec_set_property,
	.apply_properties = codec_apply_properties,
	.start = codec_shared_start,
	.stop = codec_shared_stop,
	.write = codec_write,
	.register_done_callback = codec_register_done_callback,
};

#define SF32LB_AUDIO_CODEC_DEFINE(n)                                                               \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static const struct sf32lb_codec_driver_config config##n = {                               \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.codec = (AUDCODEC_TypeDef *)DT_INST_REG_ADDR(n),                                  \
		.dma_tx = SF32LB_DMA_DT_INST_SPEC_GET_BY_NAME(n, tx),                              \
		.dma_rx = SF32LB_DMA_DT_INST_SPEC_GET_BY_NAME(n, rx),                              \
		.audpll = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(n, audio)),                    \
		.pa_power_dt = GPIO_DT_SPEC_INST_GET(n, pa_power_gpios),                           \
		.pa_startup_delay_ms = DT_INST_PROP(n, pa_startup_delay_ms),                       \
	};                                                                                         \
                                                                                                   \
	static struct sf32lb_audcodec_data data##n;                                                \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, codec_driver_init, NULL, &data##n, &config##n, POST_KERNEL,       \
			      CONFIG_AUDIO_CODEC_INIT_PRIORITY, &codec_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SF32LB_AUDIO_CODEC_DEFINE)
