/*
 * Copyright (c) 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_audpll

#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/drivers/clock_control/sf32lb_audpll.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <ll_audcodec.h>
#include <ll_pmuc.h>

LOG_MODULE_REGISTER(sf32lb_audpll, CONFIG_CLOCK_CONTROL_LOG_LEVEL);

#define PLL_LOCK_ATTEMPTS  3
#define PLL_CAL_TIMEOUT_US 1000

struct pll_vco {
	uint32_t freq;
	uint32_t vco_value;
	uint32_t target_cnt;
};

static struct pll_vco g_pll_vco_tab[2] = {
	{48, 0, 2001},
	{44, 0, 1834},
};

static inline void refgen_init(AUDCODEC_TypeDef *codec)
{
	ll_audcodec_bg_set_smpl(codec, 0U);
	ll_audcodec_refgen_set_chop_enable(codec, 0U);
	ll_audcodec_refgen_set_enable(codec, 1U);
	ll_audcodec_refgen_set_lv_mode(codec, 0U);
	ll_audcodec_pll_set_chop_clocks(codec, 1U, 1U);

	k_sleep(K_MSEC(2));

	ll_audcodec_bg_set_smpl(codec, 0U);
}

static void pll_turn_off(AUDCODEC_TypeDef *codec)
{
	/* turn off pll */
	ll_audcodec_pll_set_analog_enable(codec, 0U);
	ll_audcodec_pll_set_en_dig(codec, 0U);
	ll_audcodec_pll_set_en_sdm(codec, 0U);
	ll_audcodec_pll_set_en_clk_dig(codec, 0U);

	/* turn off refgen */
	ll_audcodec_refgen_set_enable(codec, 0U);

	/* turn off bandgap */
	ll_audcodec_bg_set_cfg1(codec, 0U);
	ll_audcodec_bg_set_cfg2(codec, 0U);
	ll_audcodec_bg_set_enable(codec, 0U);
	ll_audcodec_bg_set_smpl(codec, 0U);
}

static void pll_turn_on(AUDCODEC_TypeDef *codec)
{
	uint32_t reg_val;

	/* turn on bandgap */
	reg_val = FIELD_PREP(AUDCODEC_BG_CFG0_EN_Msk, 1) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_LP_MODE_Msk, 0) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_VREF_SEL_Msk, 0xc) | /* 0xc: 3.3v  2:AVDD = 1.8V */
		  FIELD_PREP(AUDCODEC_BG_CFG0_EN_SMPL_Msk, 0) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_EN_RCFLT_Msk, 1) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_MIC_VREF_SEL_Msk, 4) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_EN_AMP_Msk, 1) |
		  FIELD_PREP(AUDCODEC_BG_CFG0_SET_VC_Msk, 0);
	ll_audcodec_bg_set_cfg0(codec, reg_val);

	/* avoid noise */
	ll_audcodec_bg_set_cfg1(codec, 0U); /* 48000 */
	ll_audcodec_bg_set_cfg2(codec, 0U); /* 48000000 */

	/* wait BG CFG stable */
	k_busy_wait(100);

	ll_audcodec_pll_set_analog_enable(codec, 1U);

	ll_audcodec_pll_set_icp_sel(codec, IS_ENABLED(CONFIG_SOC_SERIES_SF32LB57X) ? 3U : 8U);

	ll_audcodec_pll_set_en_dig(codec, 1U);
	ll_audcodec_pll_set_en_sdm(codec, 1U);
	ll_audcodec_pll_set_en_clk_dig(codec, 1U);

	reg_val = FIELD_PREP(AUDCODEC_PLL_CFG1_R3_SEL_Msk, 3) |
		  FIELD_PREP(AUDCODEC_PLL_CFG1_RZ_SEL_Msk, 1) |
		  FIELD_PREP(AUDCODEC_PLL_CFG1_C2_SEL_Msk, 3) |
		  FIELD_PREP(AUDCODEC_PLL_CFG1_CZ_SEL_Msk, 6) |
		  FIELD_PREP(AUDCODEC_PLL_CFG1_CSD_RST_Msk, 0) |
		  FIELD_PREP(AUDCODEC_PLL_CFG1_CSD_EN_Msk, 0);
	ll_audcodec_pll_set_cfg1(codec, reg_val);

	/* wait CSD stable */
	k_busy_wait(50);

	refgen_init(codec);
}

struct pll_preset {
	uint32_t hz;
	uint32_t sdin;
	uint8_t fcw;
	uint8_t vco_index;
};

/* Output = (FCW + 3 + SDIN / 2^20) * 6 MHz. */
static const struct pll_preset pll_presets[] = {
	{49152000U, 201327, 5, 0},
	{45158400U, 551970, 4, 1},
	{48000000U, 0, 5, 0},
	{44100000U, 0x5999A, 4, 1},
};

static int pll_update_freq(AUDCODEC_TypeDef *codec, const struct pll_preset *preset)
{
	uint32_t reg_val = FIELD_PREP(AUDCODEC_PLL_CFG3_SDIN_Msk, preset->sdin) |
			   FIELD_PREP(AUDCODEC_PLL_CFG3_FCW_Msk, preset->fcw) |
			   AUDCODEC_PLL_CFG3_SDMIN_BYPASS_Msk | AUDCODEC_PLL_CFG3_EN_SDM_Msk;

	ll_audcodec_pll_release_reset(codec);
	/* wait reset stable */
	k_busy_wait(50);

	ll_audcodec_pll_set_cfg3(codec, reg_val);

	ll_audcodec_pll_set_sdm_update(codec, 1U);
	ll_audcodec_pll_set_sdmin_bypass(codec, 0U);
	ll_audcodec_pll_assert_reset(codec);

	/* RSRB change from clear to set, must has enough delay */
	k_busy_wait(50);

	ll_audcodec_pll_release_reset(codec);

	/* check pll lock */
	k_busy_wait(50);

	ll_audcodec_pll_set_csd_en(codec, 1U);
	ll_audcodec_pll_set_csd_rst(codec, 1U);

	/* CSD change from set to clear, must has enough delay */
	k_busy_wait(50);

	ll_audcodec_pll_set_csd_rst(codec, 0U);

	bool locked = ll_audcodec_pll_is_locked(codec);

	ll_audcodec_pll_set_csd_en(codec, 0U);
	return locked ? 0 : -ETIMEDOUT;
}

static int pll_set_rate(AUDCODEC_TypeDef *codec, uint32_t hz)
{
	for (size_t i = 0; i < ARRAY_SIZE(pll_presets); i++) {
		const struct pll_preset *preset = &pll_presets[i];

		if (preset->hz != hz) {
			continue;
		}
		ll_audcodec_pll_set_fc_vco(codec, g_pll_vco_tab[preset->vco_index].vco_value);
		for (int attempt = 0; attempt < PLL_LOCK_ATTEMPTS; attempt++) {
			if (pll_update_freq(codec, preset) == 0) {
				return 0;
			}
		}
		LOG_ERR("AUDPLL lock timed out at %u Hz", hz);
		return -ETIMEDOUT;
	}
	return -EINVAL;
}

static bool wait_pll_done(AUDCODEC_TypeDef *codec)
{
	if (!WAIT_FOR(ll_audcodec_pll_is_cal_done(codec), PLL_CAL_TIMEOUT_US, k_busy_wait(1))) {
		ll_audcodec_pll_set_cal_enable(codec, 0U);
		return false;
	}
	return true;
}

static inline void fix_pll_vco_table(struct pll_vco *vco, uint32_t delta_cnt,
				     uint32_t delta_cnt_min, uint32_t delta_cnt_max,
				     uint32_t fc_vco_min, uint32_t fc_vco_max, uint32_t fc_vco)
{
	if (delta_cnt_min <= delta_cnt && delta_cnt_min <= delta_cnt_max) {
		vco->vco_value = fc_vco_min;
	} else if (delta_cnt_max <= delta_cnt && delta_cnt_max <= delta_cnt_min) {
		vco->vco_value = fc_vco_max;
	} else {
		vco->vco_value = fc_vco;
	}
}

static int adjust_pll_vco(AUDCODEC_TypeDef *codec, struct pll_vco *vco)
{
	uint32_t reg_val;
	uint32_t pll_cnt = 0;
	uint32_t xtal_cnt = 0;
	uint32_t fc_vco = 16;
	uint32_t fc_vco_min = 0;
	uint32_t fc_vco_max = 0;
	uint32_t delta_cnt = 0;
	uint32_t delta_cnt_min = 0;
	uint32_t delta_cnt_max = 0;
	uint32_t delta_fc_vco = 8;
	uint32_t target_cnt = vco->target_cnt;

	/* Search the calibration bin shared by each pair of PLL presets. */
	while (delta_fc_vco != 0) {
		ll_audcodec_pll_set_fc_vco(codec, fc_vco);
		ll_audcodec_pll_set_cal_enable(codec, 1U);

		if (!wait_pll_done(codec)) {
			return -ETIMEDOUT;
		}

		reg_val = ll_audcodec_pll_get_cal_result(codec);
		pll_cnt = FIELD_GET(AUDCODEC_PLL_CAL_RESULT_PLL_CNT_Msk, reg_val);

		reg_val = ll_audcodec_pll_get_cal_result(codec);
		xtal_cnt = FIELD_GET(AUDCODEC_PLL_CAL_RESULT_XTAL_CNT_Msk, reg_val);

		ll_audcodec_pll_set_cal_enable(codec, 0U);

		if (pll_cnt < target_cnt) {
			fc_vco = fc_vco + delta_fc_vco;
			delta_cnt = target_cnt - pll_cnt;
		} else {
			fc_vco = fc_vco - delta_fc_vco;
			delta_cnt = pll_cnt - target_cnt;
		}

		delta_fc_vco = delta_fc_vco >> 1;
	}

	LOG_DBG("call par CFG1(%x)", ll_audcodec_pll_get_cfg1(codec));

	if (fc_vco == 0) {
		fc_vco_min = 0;
	} else {
		fc_vco_min = fc_vco - 1;
	}
	if (fc_vco == 31) {
		fc_vco_max = fc_vco;
	} else {
		fc_vco_max = fc_vco + 1;
	}

	ll_audcodec_pll_set_fc_vco(codec, fc_vco_min);

	ll_audcodec_pll_set_cal_enable(codec, 1U);

	LOG_DBG("fc %d, xtal %d, pll %d", fc_vco, xtal_cnt, pll_cnt);

	if (!wait_pll_done(codec)) {
		return -ETIMEDOUT;
	}

	reg_val = ll_audcodec_pll_get_cal_result(codec);
	pll_cnt = FIELD_GET(AUDCODEC_PLL_CAL_RESULT_PLL_CNT_Msk, reg_val);

	ll_audcodec_pll_set_cal_enable(codec, 0U);

	if (pll_cnt < target_cnt) {
		delta_cnt_min = target_cnt - pll_cnt;
	} else {
		delta_cnt_min = pll_cnt - target_cnt;
	}

	ll_audcodec_pll_set_fc_vco(codec, fc_vco_max);
	ll_audcodec_pll_set_cal_enable(codec, 1U);

	if (!wait_pll_done(codec)) {
		return -ETIMEDOUT;
	}

	reg_val = ll_audcodec_pll_get_cal_result(codec);
	pll_cnt = FIELD_GET(AUDCODEC_PLL_CAL_RESULT_PLL_CNT_Msk, reg_val);
	ll_audcodec_pll_set_cal_enable(codec, 0U);

	if (pll_cnt < target_cnt) {
		delta_cnt_max = target_cnt - pll_cnt;
	} else {
		delta_cnt_max = pll_cnt - target_cnt;
	}

	fix_pll_vco_table(vco, delta_cnt, delta_cnt_min, delta_cnt_max, fc_vco_min, fc_vco_max,
			  fc_vco);
	return 0;
}

static int pll_calibration(AUDCODEC_TypeDef *codec)
{
	uint32_t reg_val;
	int ret = 0;

	pll_turn_on(codec);

	/* VCO freq calibration */
	ll_audcodec_pll_enable_open_loop(codec);
	ll_audcodec_pll_set_en_lf_vcin(codec, 1U);

	reg_val = FIELD_PREP(AUDCODEC_PLL_CAL_CFG_EN_Msk, 0) |
		  FIELD_PREP(AUDCODEC_PLL_CAL_CFG_LEN_Msk, 2000);
	ll_audcodec_pll_set_cal_config(codec, reg_val);

	for (uint8_t i = 0; i < ARRAY_SIZE(g_pll_vco_tab); i++) {
		ret = adjust_pll_vco(codec, &g_pll_vco_tab[i]);
		if (ret < 0) {
			LOG_ERR("AUDPLL VCO calibration timed out");
			break;
		}
	}
	ll_audcodec_pll_set_en_lf_vcin(codec, 0U);
	ll_audcodec_pll_disable_open_loop(codec);

	pll_turn_off(codec);
	return ret;
}

/* One physical PLL per SoC. Serialize sleeping operations; the spinlock
 * protects reference changes and the non-blocking final power-down.
 */
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1);
static AUDCODEC_TypeDef *const regs = (AUDCODEC_TypeDef *)DT_REG_ADDR(DT_PARENT(DT_DRV_INST(0)));
static const struct sf32lb_clock_dt_spec gate = SF32LB_CLOCK_DT_INST_SPEC_GET(0);
static K_MUTEX_DEFINE(pll_lock);
static struct k_spinlock refs_lock;
static const uint32_t fixed_rate = DT_INST_PROP(0, clock_frequency);
static unsigned int analog_refs;
static unsigned int output_refs;
static bool calibrated;
static bool starting;

static int audpll_on(const struct device *dev, clock_control_subsys_t sys)
{
	bool analog = sys == SF32LB_AUDPLL_ANALOG;
	int ret = 0;

	k_mutex_lock(&pll_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&refs_lock);
	bool cold = !analog_refs && !output_refs;
	bool tune = !analog && !output_refs;

	if (!analog && sys != SF32LB_AUDPLL_OUTPUT) {
		ret = -EINVAL;
		goto out;
	}
	/* Keep the references powered if another client stops during startup. */
	starting = true;
	k_spin_unlock(&refs_lock, key);
	if (!calibrated) {
		ret = pll_calibration(regs);
		calibrated = ret == 0;
	}
	if (!ret && cold) {
		pll_turn_on(regs);
	}
	if (!ret && tune) {
		ret = pll_set_rate(regs, fixed_rate);
	}
	key = k_spin_lock(&refs_lock);
	starting = false;
	if (ret) {
		if (!analog_refs && !output_refs && calibrated) {
			pll_turn_off(regs);
		}
	} else if (analog) {
		analog_refs++;
	} else {
		output_refs++;
	}
out:
	k_spin_unlock(&refs_lock, key);
	k_mutex_unlock(&pll_lock);
	return ret;
}

static int audpll_off(const struct device *dev, clock_control_subsys_t sys)
{
	bool analog = sys == SF32LB_AUDPLL_ANALOG;
	unsigned int *refs = analog ? &analog_refs : &output_refs;
	k_spinlock_key_t key = k_spin_lock(&refs_lock);
	int ret = 0;

	if (!*refs || (!analog && sys != SF32LB_AUDPLL_OUTPUT)) {
		ret = -EINVAL;
	} else {
		(*refs)--;
		if (!starting && !analog_refs && !output_refs) {
			pll_turn_off(regs);
		}
	}
	k_spin_unlock(&refs_lock, key);
	return ret;
}

void sf32lb_audpll_reset_if_exclusive(const struct device *dev, uint32_t delay_us)
{
	k_mutex_lock(&pll_lock, K_FOREVER);
	k_spinlock_key_t key = k_spin_lock(&refs_lock);
	bool exclusive = analog_refs + output_refs == 1U;

	k_spin_unlock(&refs_lock, key);
	if (exclusive) {
		ll_audcodec_pll_assert_reset(regs);
		k_busy_wait(delay_us);
		ll_audcodec_pll_release_reset(regs);
	}
	k_mutex_unlock(&pll_lock);
}

static int audpll_get_rate(const struct device *dev, clock_control_subsys_t sys, uint32_t *rate)
{
	if (sys != SF32LB_AUDPLL_OUTPUT) {
		return -EINVAL;
	}
	*rate = fixed_rate;
	return 0;
}

static int audpll_init(const struct device *dev)
{
	if (!sf32lb_clock_is_ready_dt(&gate)) {
		return -ENODEV;
	}
	/* CODEC also accesses this register block outside stream lifetime. */
	ll_pmuc_hxt48_enable_audio_buf((PMUC_TypeDef *)PMUC_BASE);
	return sf32lb_clock_control_on_dt(&gate);
}

static DEVICE_API(clock_control, audpll_api) = {
	.on = audpll_on,
	.off = audpll_off,
	.get_rate = audpll_get_rate,
};

DEVICE_DT_INST_DEFINE(0, audpll_init, NULL, NULL, NULL, POST_KERNEL,
		      CONFIG_CLOCK_CONTROL_INIT_PRIORITY, &audpll_api);
