/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_pdm

#include <zephyr/audio/dmic.h>
#include <zephyr/cache.h>
#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/drivers/dma/sf32lb.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <ll_pdm.h>

#include "sf32lb_audpll.h"

/* One half contains 5 ms of stereo or 10 ms of mono at 16 kHz. */
#define HALF_BYTES 320U
#ifdef CONFIG_AUDIO_DMIC_SF32LB_AUDPLL
#define PDM_CLK_HZ 3072000U
#define PDM_CLK_DIV 16U
#define PDM_SINC_RATE 96U
#else
#define PDM_CLK_HZ 2400000U
#define PDM_CLK_DIV 4U
#define PDM_SINC_RATE 75U
#endif
#define QUEUE_DEPTH 8

#ifdef CONFIG_DCACHE
BUILD_ASSERT(HALF_BYTES % CONFIG_DCACHE_LINE_SIZE == 0);
#endif

struct pdm_config {
	PDM_TypeDef *regs;
	const struct pinctrl_dev_config *pins;
	struct sf32lb_dma_dt_spec rx;
	struct sf32lb_clock_dt_spec clock;
	struct gpio_dt_spec supply;
	uint32_t delay_us;
};

struct pcm_block {
	void *ptr;
	size_t size;
};

struct pdm_data {
	uint8_t ring[2][HALF_BYTES] __aligned(32);
	struct k_mutex lock;
	struct k_msgq ready;
	struct pcm_block queue[QUEUE_DEPTH];
	struct k_mem_slab *slab;
	uint8_t *partial;
	size_t used;
	size_t size;
	bool stereo;
	atomic_t active;
	atomic_t error;
};

static void rx_error(const struct device *dev, int err)
{
	const struct pdm_config *cfg = dev->config;
	struct pdm_data *data = dev->data;
	struct pcm_block marker = {0};

	ll_pdm_disable(cfg->regs);
	atomic_set(&data->error, err);
	/* Wake an outstanding read. STOP/RESET releases the DMA and supply in thread context. */
	(void)k_msgq_put(&data->ready, &marker, K_NO_WAIT);
}

static void rx_done(const struct device *dma, void *arg, uint32_t channel, int status)
{
	const struct device *dev = arg;
	struct pdm_data *data = dev->data;
	const struct pdm_config *cfg = dev->config;
	uint8_t *src;
	size_t left = HALF_BYTES;

	if (!atomic_get(&data->active) || atomic_get(&data->error)) {
		return;
	}
	if (status < 0 || ll_pdm_is_active_flag_overflow_l(cfg->regs) ||
	    (data->stereo && ll_pdm_is_active_flag_overflow_r(cfg->regs))) {
		rx_error(dev, status < 0 ? status : -EOVERFLOW);
		return;
	}
	if (status != DMA_STATUS_HALF_COMPLETE && status != DMA_STATUS_COMPLETE) {
		return;
	}

	/* Never read the FIFO here: DMA has already consumed those samples. */
	src = data->ring[status == DMA_STATUS_COMPLETE];
	sys_cache_data_invd_range(src, HALF_BYTES);
	while (left > 0U) {
		size_t n = MIN(left, data->size - data->used);

		if (!data->partial) {
			void *ptr;

			if (k_mem_slab_alloc(data->slab, &ptr, K_NO_WAIT) < 0) {
				rx_error(dev, -ENOBUFS);
				return;
			}
			data->partial = ptr;
		}
		memcpy(data->partial + data->used, src, n);
		data->used += n;
		left -= n;
		src += n;
		if (data->used == data->size) {
			struct pcm_block block = {.ptr = data->partial, .size = data->size};

			if (k_msgq_put(&data->ready, &block, K_NO_WAIT) < 0) {
				rx_error(dev, -ENOBUFS);
				return;
			}
			data->partial = NULL;
			data->used = 0;
		}
	}
}

static int pdm_configure(const struct device *dev, struct dmic_cfg *req)
{
	struct pdm_data *data = dev->data;
	struct pcm_stream_cfg *s;
	struct pdm_chan_cfg *ch;
	uint32_t map = dmic_build_channel_map(0, 0, PDM_CHAN_LEFT);

	if (!req || !req->streams || req->channel.req_num_streams != 1) {
		return -EINVAL;
	}
	s = req->streams;
	ch = &req->channel;
	if (ch->req_num_chan == 2) {
		map |= dmic_build_channel_map(1, 0, PDM_CHAN_RIGHT);
	} else if (ch->req_num_chan != 1) {
		return -ENOTSUP;
	}
	if (ch->req_chan_map_lo != map || ch->req_chan_map_hi || s->pcm_width != 16 ||
	    s->pcm_rate != 16000 || s->gain_db || req->io.pdm_clk_pol || req->io.pdm_data_pol ||
	    req->io.pdm_clk_skew || req->io.min_pdm_clk_freq > PDM_CLK_HZ ||
	    (req->io.max_pdm_clk_freq && req->io.max_pdm_clk_freq < PDM_CLK_HZ) ||
	    req->io.min_pdm_clk_dc > 50 ||
	    (req->io.max_pdm_clk_dc && req->io.max_pdm_clk_dc < 50)) {
		return -ENOTSUP;
	}
	if (!s->mem_slab || s->block_size < HALF_BYTES ||
	    s->block_size > s->mem_slab->info.block_size ||
	    s->block_size % (ch->req_num_chan * sizeof(int16_t))) {
		return -EINVAL;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	if (atomic_get(&data->active)) {
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}
	data->size = s->block_size;
	data->slab = s->mem_slab;
	data->stereo = ch->req_num_chan == 2;
	ch->act_num_chan = ch->req_num_chan;
	ch->act_num_streams = 1;
	ch->act_chan_map_lo = map;
	ch->act_chan_map_hi = 0;
	k_mutex_unlock(&data->lock);
	return 0;
}

static void setup_pdm(PDM_TypeDef *pdm, bool stereo)
{
	ll_pdm_disable(pdm);
	ll_pdm_disable_same_edge(pdm);
	ll_pdm_disable_swap(pdm);
	ll_pdm_disable_synergy(pdm);
	/* XTAL: 9.6 MHz / 4 / 75 / 2; AUDPLL: 49.152 MHz / 16 / 96 / 2. */
#ifdef CONFIG_AUDIO_DMIC_SF32LB_AUDPLL
	ll_pdm_select_clock(pdm, 1U);
#else
	ll_pdm_select_clock(pdm, 0U);
#endif
	ll_pdm_set_clock_div(pdm, PDM_CLK_DIV);
	ll_pdm_set_sinc_order(pdm, 0);
	ll_pdm_set_sinc_rate(pdm, PDM_SINC_RATE);
	ll_pdm_set_comp_filter_bypass(pdm, 0);
	ll_pdm_set_comp_filter_coeff_sel(pdm, 0);
	ll_pdm_set_hbf1_gain_enable(pdm, 1);
	ll_pdm_set_hbf1_bypass(pdm, 0);
	ll_pdm_set_hbf2_gain_enable(pdm, 0);
	ll_pdm_set_hbf2_bypass(pdm, 1);
	ll_pdm_set_hpf_coeff(pdm, 7);
	ll_pdm_hpf_enable(pdm);
	ll_pdm_set_pga_gain_l(pdm, 0x26);
	ll_pdm_set_pga_gain_r(pdm, 0x26);
	ll_pdm_set_byte_trunc(pdm, 1);
	ll_pdm_clear_flag_overflow_l(pdm);
	ll_pdm_clear_flag_overflow_r(pdm);
	ll_pdm_enable_left(pdm);
	ll_pdm_unmask_dma_l(pdm);
	if (stereo) {
		/* Both 16-bit channels are packed into each DATA_L word. */
		ll_pdm_fifo_combine_enable(pdm);
		ll_pdm_enable_stereo(pdm);
		ll_pdm_enable_right(pdm);
		ll_pdm_unmask_dma_r(pdm);
	} else {
		ll_pdm_fifo_combine_disable(pdm);
		ll_pdm_disable_stereo(pdm);
		ll_pdm_disable_right(pdm);
		ll_pdm_mask_dma_r(pdm);
	}
}

static int pdm_start(const struct device *dev)
{
	const struct pdm_config *cfg = dev->config;
	struct pdm_data *data = dev->data;
	struct dma_block_config block = {
		.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE,
		.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT,
		.dest_reload_en = 1, /* Keep both halves running in circular mode. */
	};
	struct dma_config dma = {
		.channel_direction = PERIPHERAL_TO_MEMORY,
		.source_data_size = 4,
		.dest_data_size = 4,
		.half_complete_callback_en = 1,
		.dma_callback = rx_done,
		.user_data = (void *)dev,
		.head_block = &block,
		.block_count = 1,
	};
	int ret;

	if (!data->slab || atomic_get(&data->active)) {
		return -EINVAL;
	}
	ret = sf32lb_clock_control_on_dt(&cfg->clock);
	if (ret < 0) {
		return ret;
	}
	if (IS_ENABLED(CONFIG_AUDIO_DMIC_SF32LB_AUDPLL)) {
		ret = sf32lb_audpll_pdm_get();
		if (ret < 0) {
			(void)sf32lb_clock_control_off_dt(&cfg->clock);
			return ret;
		}
	}
	setup_pdm(cfg->regs, data->stereo);
	sf32lb_dma_config_init_dt(&cfg->rx, &dma);
	ret = sf32lb_dma_config_dt(&cfg->rx, &dma);
	if (!ret) {
		ret = sf32lb_dma_reload_dt(&cfg->rx, (uintptr_t)&cfg->regs->DATA_L,
					   (uintptr_t)data->ring, sizeof(data->ring));
	}
	if (ret < 0) {
		goto clock_off;
	}
	if (cfg->supply.port) {
		ret = gpio_pin_set_dt(&cfg->supply, 1);
		if (ret < 0) {
			goto clock_off;
		}
		k_usleep(cfg->delay_us);
	}
	sys_cache_data_flush_and_invd_range(data->ring, sizeof(data->ring));
	atomic_clear(&data->error);
	atomic_set(&data->active, 1);
	ret = sf32lb_dma_start_dt(&cfg->rx);
	if (!ret) {
		ll_pdm_enable(cfg->regs);
		return 0;
	}
	atomic_clear(&data->active);
	if (cfg->supply.port) {
		(void)gpio_pin_set_dt(&cfg->supply, 0);
	}
clock_off:
	if (IS_ENABLED(CONFIG_AUDIO_DMIC_SF32LB_AUDPLL)) {
		sf32lb_audpll_pdm_put();
	}
	(void)sf32lb_clock_control_off_dt(&cfg->clock);
	return ret;
}

static int pdm_stop(const struct device *dev)
{
	const struct pdm_config *cfg = dev->config;
	struct pdm_data *data = dev->data;
	struct pcm_block block;
	int ret, err;

	if (!atomic_clear(&data->active)) {
		return 0;
	}
	ll_pdm_disable(cfg->regs);
	ret = sf32lb_dma_stop_dt(&cfg->rx);
	if (data->partial) {
		k_mem_slab_free(data->slab, data->partial);
		data->partial = NULL;
		data->used = 0;
	}
	while (k_msgq_get(&data->ready, &block, K_NO_WAIT) == 0) {
		if (block.ptr) {
			k_mem_slab_free(data->slab, block.ptr);
		}
	}
	k_msgq_purge(&data->ready);
	if (cfg->supply.port) {
		err = gpio_pin_set_dt(&cfg->supply, 0);
		ret = ret ? ret : err;
	}
	if (IS_ENABLED(CONFIG_AUDIO_DMIC_SF32LB_AUDPLL)) {
		sf32lb_audpll_pdm_put();
	}
	err = sf32lb_clock_control_off_dt(&cfg->clock);
	return ret ? ret : err;
}

static int pdm_trigger(const struct device *dev, enum dmic_trigger cmd)
{
	struct pdm_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	switch (cmd) {
	case DMIC_TRIGGER_START:
		ret = pdm_start(dev);
		break;
	case DMIC_TRIGGER_RESET:
	case DMIC_TRIGGER_STOP:
		ret = pdm_stop(dev);
		if (cmd == DMIC_TRIGGER_RESET) {
			data->slab = NULL;
		}
		break;
	default:
		ret = -ENOTSUP;
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int pdm_read(const struct device *dev, uint8_t stream, void **buf, size_t *size,
		    int32_t timeout)
{
	struct pdm_data *data = dev->data;
	struct pcm_block block;
	int ret;

	if (stream || !buf || !size || !atomic_get(&data->active)) {
		return -EINVAL;
	}
	ret = atomic_get(&data->error);
	if (ret) {
		return ret;
	}
	ret = k_msgq_get(&data->ready, &block,
			 timeout == SYS_FOREVER_MS ? K_FOREVER : K_MSEC(timeout));
	if (ret < 0) {
		return ret;
	}
	if (!block.ptr) {
		return -EIO;
	}
	*buf = block.ptr;
	*size = block.size;
	return 0;
}

static int pdm_init(const struct device *dev)
{
	const struct pdm_config *cfg = dev->config;
	struct pdm_data *data = dev->data;
	int ret;

	if (!sf32lb_dma_is_ready_dt(&cfg->rx) || !sf32lb_clock_is_ready_dt(&cfg->clock) ||
	    (cfg->supply.port && !gpio_is_ready_dt(&cfg->supply))) {
		return -ENODEV;
	}
	k_mutex_init(&data->lock);
	k_msgq_init(&data->ready, (char *)data->queue, sizeof(struct pcm_block), QUEUE_DEPTH);
	ret = pinctrl_apply_state(cfg->pins, PINCTRL_STATE_DEFAULT);
	if (!ret && cfg->supply.port) {
		ret = gpio_pin_configure_dt(&cfg->supply, GPIO_OUTPUT_INACTIVE);
	}
	return ret;
}

static DEVICE_API(dmic, pdm_api) = {
	.configure = pdm_configure,
	.trigger = pdm_trigger,
	.read = pdm_read,
};

#define PDM_DEFINE(n)                                                                              \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static struct pdm_data data_##n;                                                           \
	static const struct pdm_config cfg_##n = {                                                 \
		.regs = (PDM_TypeDef *)DT_INST_REG_ADDR(n),                                        \
		.pins = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.rx = SF32LB_DMA_DT_INST_SPEC_GET_BY_NAME(n, rx),                                  \
		.clock = SF32LB_CLOCK_DT_INST_SPEC_GET(n),                                        \
		.supply = GPIO_DT_SPEC_INST_GET_OR(n, supply_gpios, {0}),                         \
		.delay_us = DT_INST_PROP(n, startup_delay_us),                                    \
	};                                                                                        \
	DEVICE_DT_INST_DEFINE(n, pdm_init, NULL, &data_##n, &cfg_##n, POST_KERNEL,                 \
			      CONFIG_AUDIO_DMIC_INIT_PRIORITY, &pdm_api);

DT_INST_FOREACH_STATUS_OKAY(PDM_DEFINE)
