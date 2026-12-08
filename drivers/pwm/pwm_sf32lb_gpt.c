/*
 * Copyright (c) 2025, Qingsong Gou <gouqs@hotmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_gpt_pwm

#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/irq.h>

#include <ll_gptim.h>

#define MAX_CH_NUM      4U

LOG_MODULE_REGISTER(pwm_sf32lb, CONFIG_PWM_LOG_LEVEL);

#ifdef CONFIG_PWM_CAPTURE
/* complementary channel mapping used for pulse/period capture */
static const uint32_t complementary_channel[] = {2, 1, 4, 3};

struct pwm_sf32lb_capture_data {
	pwm_capture_callback_handler_t callback;
	void *user_data;
	uint32_t overflows;
	bool capture_period;
	bool capture_pulse;
	bool continuous;
	uint8_t channel;
	bool enabled;
	uint32_t request_id;
	/* pending result for work handler */
	uint32_t pending_period;
	uint32_t pending_pulse;
	int pending_status;
	uint32_t pending_request_id;
	bool pending;
	bool first_capture;
};

struct pwm_sf32lb_data {
	struct pwm_sf32lb_capture_data capture;
	struct k_work work;
	const struct device *dev;
};
static void pwm_sf32lb_work_handler(struct k_work *work);

#else
struct pwm_sf32lb_data { int dummy; };
#endif

struct pwm_sf32lb_config {
	GPT_TypeDef *tim;
	const struct pinctrl_dev_config *pcfg;
	struct sf32lb_clock_dt_spec clock;
	uint16_t prescaler;
#ifdef CONFIG_PWM_CAPTURE
	void (*irq_config_func)(const struct device *dev);
#endif
};

static int pwm_sf32lb_set_cycles(const struct device *dev, uint32_t channel, uint32_t period_cycles,
				 uint32_t pulse_cycles, pwm_flags_t flags)
{
	const struct pwm_sf32lb_config *config = dev->config;
	GPT_TypeDef *tim = config->tim;

	if (channel >= MAX_CH_NUM) {
		LOG_ERR("Invalid PWM channel: %u. Must be 0-3.", channel);
		return -EINVAL;
	}

	LOG_DBG("Setting PWM period_cycles: %d, pulse_cycles: %d", period_cycles, pulse_cycles);

	if ((period_cycles > UINT16_MAX) || (pulse_cycles > UINT16_MAX)) {
		LOG_ERR("Cannot set PWM output, value exceeds 16-bit timer limit.");
		return -ENOTSUP;
	}

	if (pulse_cycles > period_cycles) {
		LOG_ERR("PWM pulse exceeds period: %u > %u", pulse_cycles, period_cycles);
		return -EINVAL;
	}

	if (period_cycles == 0U) {
		ll_gptim_disable_channel(tim, channel + 1U);
		return 0;
	}

	ll_gptim_disable_channel(tim, channel + 1U);

	ll_gptim_set_channel_polarity(tim, channel + 1U,
				      (flags & PWM_POLARITY_INVERTED) ? 1U : 0U);

	ll_gptim_set_auto_reload(tim, (uint16_t)(period_cycles - 1U));

	/*
	 * The API requires a *constant* level for 0 % and 100 % duty. Hunting
	 * those two levels with a compare value (CCR = 0 / CCR = ARR + 1) keeps
	 * the channel driven by the OCxREF compare edge, which produces a
	 * residual edge in the period and cannot express 100 % at all once
	 * ARR = 0xffff. Use the dedicated forced output modes instead: they set
	 * OCxREF statically, and because OCxREF is ahead of the CCxP inversion
	 * the same mode yields the inactive/active level for both polarities.
	 */
	if (pulse_cycles == 0U) {
		ll_gptim_set_output_compare_mode(tim, channel + 1U,
						 LL_GPTIM_OC_MODE_FORCE_INACTIVE);
	} else if (pulse_cycles == period_cycles) {
		ll_gptim_set_output_compare_mode(tim, channel + 1U,
						 LL_GPTIM_OC_MODE_FORCE_ACTIVE);
	} else {
		ll_gptim_set_compare(tim, channel + 1U, (uint16_t)pulse_cycles);
		ll_gptim_set_output_compare_mode(tim, channel + 1U, LL_GPTIM_OC_MODE_PWM1);
	}

	ll_gptim_set_output_compare_preload(tim, channel + 1U, 1U);

	/*
	 * OCxPE (CCR preload) is enabled above, so the new CCR only takes effect
	 * at the next update event. Generate an update now (UG) so the new
	 * period/pulse applies immediately instead of after up to one full
	 * counter period. This is required for the pwm_gpio_loopback test,
	 * which samples the output right after pwm_set().
	 */
	ll_gptim_generate_update(tim);
	ll_gptim_enable_channel(tim, channel + 1U);

	return 0;
}

static int pwm_sf32lb_get_cycles_per_sec(const struct device *dev, uint32_t channel,
					 uint64_t *cycles)
{
	const struct pwm_sf32lb_config *config = dev->config;
	uint32_t clock_freq;
	uint32_t prescaler;
	int ret;

	if (channel >= MAX_CH_NUM) {
		LOG_ERR("Invalid PWM channel: %u. Must be 0-3.", channel);
		return -EINVAL;
	}

	ret = sf32lb_clock_control_get_rate_dt(&config->clock, &clock_freq);
	if (ret < 0) {
		return ret;
	}

	prescaler = ll_gptim_get_prescaler(config->tim);
	*cycles = (uint64_t)(clock_freq / (prescaler + 1U));

	return ret;
}

static int pwm_sf32lb_init(const struct device *dev)
{
	const struct pwm_sf32lb_config *config = dev->config;
	GPT_TypeDef *tim = config->tim;
	int ret;

	if (!sf32lb_clock_is_ready_dt(&config->clock)) {
		return -ENODEV;
	}

	ret = sf32lb_clock_control_on_dt(&config->clock);
	if (ret < 0) {
		return ret;
	}

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Failed to configure pins");
		return ret;
	}

	ll_gptim_set_prescaler(tim, config->prescaler);
	ll_gptim_generate_update(tim);
	ll_gptim_enable(tim);

#ifdef CONFIG_PWM_CAPTURE
	config->irq_config_func(dev);

	struct pwm_sf32lb_data *data = dev->data;
	data->dev = dev;
	k_work_init(&data->work, pwm_sf32lb_work_handler);
#endif /* CONFIG_PWM_CAPTURE */
	return ret;
}

#ifdef CONFIG_PWM_CAPTURE
static void pwm_sf32lb_isr(const struct device *dev);

#define IRQ_CONFIG_FUNC(n)                                                      \
	static void pwm_sf32lb_irq_config_func_##n(const struct device *dev)        \
	{                                                                          \
		IRQ_CONNECT(DT_IRQN(DT_INST_PARENT(n)), DT_IRQ(DT_INST_PARENT(n), priority), \
				pwm_sf32lb_isr, DEVICE_DT_INST_GET(n), 0);                 \
		irq_enable(DT_IRQN(DT_INST_PARENT(n)));                                 \
	}
#define CAPTURE_INIT(n) .irq_config_func = pwm_sf32lb_irq_config_func_##n,
#else
#define IRQ_CONFIG_FUNC(n)
#define CAPTURE_INIT(n)
#endif

#ifdef CONFIG_PWM_CAPTURE

static void set_channel_ccxs(const struct device *dev, uint32_t channel, uint32_t ccxs_val)
{
	const struct pwm_sf32lb_config *config = dev->config;
	GPT_TypeDef *tim = config->tim;

	if (channel >= MAX_CH_NUM) {
		return;
	}

	ll_gptim_set_channel_direction(tim, channel + 1U, ccxs_val);
}

static void set_channel_polarity(const struct device *dev, uint32_t channel, bool inverted)
{
	const struct pwm_sf32lb_config *config = dev->config;
	GPT_TypeDef *tim = config->tim;

	ll_gptim_set_channel_polarity(tim, channel + 1U, inverted ? 1U : 0U);
}

static void init_capture_channels(const struct device *dev, uint32_t channel,
				pwm_flags_t flags)
{
	const struct pwm_sf32lb_config *config = dev->config;
	bool is_inverted = (flags & PWM_POLARITY_MASK) == PWM_POLARITY_INVERTED;
	uint32_t comp_idx;

	if (channel >= MAX_CH_NUM) {
		return;
	}

	comp_idx = complementary_channel[channel] - 1U;

	set_channel_ccxs(dev, channel, 1U);
	set_channel_polarity(dev, channel, is_inverted);

	if (comp_idx < MAX_CH_NUM && comp_idx != channel) {
		set_channel_ccxs(dev, comp_idx, 2U);
		set_channel_polarity(dev, comp_idx, !is_inverted);
	}

	switch (channel) {
	case 0:
		ll_gptim_set_trigger_source(config->tim, LL_GPTIM_TRIGGER_SRC_TI1FP1);
		ll_gptim_set_slave_mode(config->tim, LL_GPTIM_SLAVE_MODE_RESET);
		break;
	case 1:
		ll_gptim_set_trigger_source(config->tim, LL_GPTIM_TRIGGER_SRC_TI2FP2);
		ll_gptim_set_slave_mode(config->tim, LL_GPTIM_SLAVE_MODE_RESET);
		break;
	default:
		break;
	}
}

static void pwm_sf32lb_work_handler(struct k_work *work)
{
	struct pwm_sf32lb_data *data = CONTAINER_OF(work, struct pwm_sf32lb_data, work);
	struct pwm_sf32lb_capture_data *cpt = &data->capture;

	if (!cpt->pending) {
		return;
	}

	uint32_t period = cpt->pending_period;
	uint32_t pulse = cpt->pending_pulse;
	int status = cpt->pending_status;
	uint8_t channel = cpt->channel;

	cpt->pending = false;

	pwm_capture_callback_handler_t cb = cpt->callback;
	void *ud = cpt->user_data;
	uint32_t request_id = cpt->request_id;
	const struct device *pdev = data->dev;

	if (cpt->pending_request_id != request_id) {
		return;
	}

	if (cb) {
		cb(pdev, channel,
		   cpt->capture_period ? period : 0u,
		   cpt->capture_pulse ? pulse : 0u,
		   status, ud);
	}

	if (!cpt->continuous) {
		unsigned int key = irq_lock();
		cpt->callback = NULL;
		cpt->user_data = NULL;
		irq_unlock(key);
	}
}

static int pwm_sf32lb_configure_capture(const struct device *dev,
				       uint32_t channel, pwm_flags_t flags,
				       pwm_capture_callback_handler_t cb,
				       void *user_data)
{
	struct pwm_sf32lb_data *data = dev->data;
	struct pwm_sf32lb_capture_data *cpt = &data->capture;
	const struct pwm_sf32lb_config *config = dev->config;

	if (channel >= 2U) {
		LOG_ERR("PWM capture only supported on channel 0 or 1 "
			"(no HW reset-trigger source for channel %u)", channel);
		return -ENOTSUP;
	}

	if (cpt->enabled) {
		return -EBUSY;
	}

	if (!(flags & PWM_CAPTURE_TYPE_MASK)) {
		LOG_ERR("No PWM capture type specified");
		return -EINVAL;
	}

	/*
	 * The GPT is a 16-bit timer. Run the counter over its full range so
	 * that any period shorter than 65536 ticks is measured without the
	 * counter wrapping (which would set UIF and be reported as -ERANGE).
	 */
	ll_gptim_set_auto_reload(config->tim, 0xffffU);
	/*
	 * Restrict update requests to counter overflow only. In reset mode the
	 * slave controller reinitializes the counter on every input edge, and
	 * with the default (URS=0) those resets also raise UIF, making every
	 * capture look like an overflow.
	 */
	ll_gptim_set_update_request_overflow_only(config->tim);

	unsigned int key = irq_lock();
	cpt->callback = cb;
	cpt->user_data = user_data;
	cpt->capture_period = (flags & PWM_CAPTURE_TYPE_PERIOD) ? true : false;
	cpt->capture_pulse = (flags & PWM_CAPTURE_TYPE_PULSE) ? true : false;
	cpt->continuous = (flags & PWM_CAPTURE_MODE_CONTINUOUS) ? true : false;
	cpt->request_id++;
	irq_unlock(key);

	init_capture_channels(dev, channel, flags);

	return 0;
}

static int pwm_sf32lb_enable_capture(const struct device *dev, uint32_t channel)
{
	const struct pwm_sf32lb_config *config = dev->config;
	struct pwm_sf32lb_data *data = dev->data;
	struct pwm_sf32lb_capture_data *cpt = &data->capture;
	GPT_TypeDef *tim = config->tim;
	uint32_t comp_idx;

	if (channel >= 2U) {
		LOG_ERR("PWM input capture only supports CH1/CH2");
		return -ENOTSUP;
	}

	comp_idx = complementary_channel[channel] - 1U;

	if (!cpt->callback) {
		LOG_ERR("PWM capture not configured");
		return -EINVAL;
	}

	if (cpt->enabled) {
		return -EBUSY;
	}

	cpt->channel = channel;
	cpt->overflows = 0u;
	cpt->first_capture = true;

	unsigned int key = irq_lock();
	cpt->enabled = true;
	irq_unlock(key);

	ll_gptim_clear_update_flag(tim);
	ll_gptim_clear_channel_flag(tim, 1);
	ll_gptim_clear_channel_flag(tim, 2);
	ll_gptim_clear_channel_flag(tim, 3);
	ll_gptim_clear_channel_flag(tim, 4);

	ll_gptim_enable_channel_interrupt(tim, channel + 1U);
	ll_gptim_enable_update_interrupt(tim);

	ll_gptim_enable_channel(tim, channel + 1U);

	if (comp_idx < MAX_CH_NUM && comp_idx != channel) {
		ll_gptim_enable_channel(tim, comp_idx + 1U);
	}
	return 0;
}

static int pwm_sf32lb_disable_capture(const struct device *dev, uint32_t channel)
{
	const struct pwm_sf32lb_config *config = dev->config;
	struct pwm_sf32lb_data *data = dev->data;
	struct pwm_sf32lb_capture_data *cpt = &data->capture;
	GPT_TypeDef *tim = config->tim;
	uint32_t comp_idx;

	if (channel >= MAX_CH_NUM) {
		LOG_ERR("PWM capture only exists on channels 0..3");
		return -ENOTSUP;
	}

	ll_gptim_disable_channel_interrupt(tim, channel + 1U);
	ll_gptim_disable_update_interrupt(tim);
	ll_gptim_disable_channel(tim, channel + 1U);
	ll_gptim_clear_channel_flag(tim, channel + 1U);

	comp_idx = complementary_channel[channel] - 1U;
	if (comp_idx < MAX_CH_NUM && comp_idx != channel) {
		ll_gptim_disable_channel(tim, comp_idx + 1U);
		ll_gptim_clear_channel_flag(tim, comp_idx + 1U);
	}

	if (channel < 2U) {
		ll_gptim_set_slave_mode(tim, LL_GPTIM_SLAVE_MODE_DISABLED);
		ll_gptim_set_trigger_source(tim, 0U);
	}

	unsigned int key = irq_lock();
	cpt->enabled = false;
	irq_unlock(key);
	return 0;
}

static void pwm_sf32lb_isr(const struct device *dev)
{
	const struct pwm_sf32lb_config *config = dev->config;
	struct pwm_sf32lb_data *data = dev->data;
	struct pwm_sf32lb_capture_data *cpt = &data->capture;
	GPT_TypeDef *tim = config->tim;
	uint8_t channel = cpt->channel;
	int status = 0;

	if (channel >= MAX_CH_NUM) {
		/* invalid channel index, clear interrupts and bail */
		ll_gptim_clear_channel_flag(tim, 1);
		return;
	}

	/* Update (overflow) */
	if (ll_gptim_get_update_flag(tim)) {
		ll_gptim_clear_update_flag(tim);
		cpt->overflows++;
	}

	/* Capture event for channel */
	if (ll_gptim_get_channel_flag(tim, channel + 1U)) {
		uint32_t period = ll_gptim_get_capture(tim, channel + 1U);
		uint32_t comp_idx = complementary_channel[channel] - 1U;
		uint32_t pulse = ll_gptim_get_capture(tim, comp_idx + 1U);
		ll_gptim_clear_channel_flag(tim, channel + 1U);

		if (cpt->first_capture) {
			cpt->first_capture = false;
			cpt->overflows = 0u;
			return;
		}
		if (cpt->overflows) {
			status = -ERANGE;
		}

		if (!cpt->continuous) {
			ll_gptim_disable_channel(tim, channel + 1U);
			ll_gptim_disable_channel_interrupt(tim, channel + 1U);

			cpt->enabled = false;
		} else {
			cpt->overflows = 0u;
		}

		cpt->pending_period = period;
		cpt->pending_pulse = pulse;
		cpt->pending_status = status;
		cpt->pending_request_id = cpt->request_id;
		cpt->pending = true;
		k_work_submit(&data->work);
	}
}

#endif

static DEVICE_API(pwm, pwm_sf32lb_driver_api) = {
	.set_cycles = pwm_sf32lb_set_cycles,
	.get_cycles_per_sec = pwm_sf32lb_get_cycles_per_sec,
#ifdef CONFIG_PWM_CAPTURE
	.configure_capture = pwm_sf32lb_configure_capture,
	.enable_capture = pwm_sf32lb_enable_capture,
	.disable_capture = pwm_sf32lb_disable_capture,
#endif /* CONFIG_PWM_CAPTURE */
};

#define PWM_SF32LB_DEFINE(n)                                                                       \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	IRQ_CONFIG_FUNC(n)																			\
	static struct pwm_sf32lb_data pwm_sf32lb_data_##n;                                       \
	static const struct pwm_sf32lb_config pwm_sf32lb_config_##n = {                            \
		.tim = (GPT_TypeDef *)DT_REG_ADDR(DT_INST_PARENT(n)),                              \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.clock = SF32LB_CLOCK_DT_INST_PARENT_SPEC_GET(n),                                  \
		.prescaler = DT_PROP(DT_INST_PARENT(n), sifli_prescaler),                          \
		CAPTURE_INIT(n)																	\
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, pwm_sf32lb_init, NULL, &pwm_sf32lb_data_##n,                                      \
			      &pwm_sf32lb_config_##n, POST_KERNEL, CONFIG_PWM_INIT_PRIORITY,       \
			      &pwm_sf32lb_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PWM_SF32LB_DEFINE)
