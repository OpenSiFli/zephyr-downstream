/*
 * Copyright (c) 2025, Qingsong Gou <gouqs@hotmail.com>
 * Copyright (c) 2025, Haoran Jiang <halfsweet@halfsweet.cn>
 * Copyright (c) 2025, SiFli Technologies(Nanjing) Co., Ltd
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb_i2c

#include "i2c-priv.h"

#include <zephyr/arch/cpu.h>
#include <zephyr/irq.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/dma/sf32lb.h>
#include <zephyr/sys/sys_io.h>

LOG_MODULE_REGISTER(i2c_sf32lb, CONFIG_I2C_LOG_LEVEL);

#include <ll_i2c.h>

#define SF32LB_I2C_TIMEOUT_MAX_US (30000)

#define SF32LB_I2C_DMA_MAX_LEN (511U)

struct i2c_sf32lb_config {
	uintptr_t base;
	const struct pinctrl_dev_config *pincfg;
	struct sf32lb_clock_dt_spec clock;
	uint32_t bitrate;

	void (*irq_cfg_func)(void);
	bool dma_used;
	struct sf32lb_dma_dt_spec dma_rx;
	struct sf32lb_dma_dt_spec dma_tx;

};

struct i2c_sf32lb_data {
	struct k_mutex lock;
	uint8_t rw_flags;
	struct k_sem i2c_compl;
	struct i2c_msg *current_msg;
	uint8_t *buf_ptr;
	uint32_t remaining;
	bool is_tx;
	int error;
	uint32_t dev_config;
	bool read_continue;

};

static inline I2C_TypeDef *i2c_sf32lb_regs(const struct i2c_sf32lb_config *config)
{
	return (I2C_TypeDef *)config->base;
}

static inline uintptr_t i2c_sf32lb_fifo_addr(const struct i2c_sf32lb_config *config)
{
	return (uintptr_t)&i2c_sf32lb_regs(config)->FIFO;
}

static inline uint32_t i2c_sf32lb_get_status(I2C_TypeDef *i2c)
{
	return ll_i2c_get_status(i2c);
}

static inline void i2c_sf32lb_clear_status(I2C_TypeDef *i2c, uint32_t flags)
{
	ll_i2c_clear_status(i2c, flags);
}

static inline void i2c_sf32lb_disable_all_irqs(I2C_TypeDef *i2c)
{
	ll_i2c_disable_all_irqs(i2c);
}

static inline void i2c_sf32lb_write_data(I2C_TypeDef *i2c, uint8_t data)
{
	ll_i2c_write_data(i2c, data);
}

static inline void i2c_sf32lb_write_tcr(I2C_TypeDef *i2c, uint32_t tcr)
{
	ll_i2c_write_tcr(i2c, tcr);
}

static inline void i2c_sf32lb_enable_msde(I2C_TypeDef *i2c)
{
	ll_i2c_enable_msde(i2c);
}

static inline void i2c_sf32lb_disable_msde(I2C_TypeDef *i2c)
{
	ll_i2c_disable_msde(i2c);
}

static inline void i2c_sf32lb_config_speed_mode(I2C_TypeDef *i2c, uint32_t mode)
{
	ll_i2c_set_speed_mode(i2c, mode);
}

static inline uint32_t i2c_sf32lb_get_speed_mode(I2C_TypeDef *i2c)
{
	return ll_i2c_get_speed_mode(i2c);
}

static inline void i2c_sf32lb_request_reset(I2C_TypeDef *i2c)
{
	ll_i2c_request_reset(i2c);
}

static inline uint32_t i2c_sf32lb_is_reset_requested(I2C_TypeDef *i2c)
{
	return ll_i2c_is_reset_requested(i2c);
}

static inline void i2c_sf32lb_enable_transfer_irqs(I2C_TypeDef *i2c, bool tx)
{
	/* Publish all enables atomically: an already-latched event can run the
	 * ISR immediately and finish the message before this function returns.
	 */
	sys_write32((tx ? I2C_IER_TEIE : I2C_IER_RFIE) | I2C_IER_MSDIE | I2C_IER_BEDIE |
			    I2C_IER_ALDIE,
		    (mem_addr_t)&i2c->IER);
}

static inline void i2c_sf32lb_enable_dma_irqs(I2C_TypeDef *i2c)
{
	sys_write32(I2C_IER_DMADONEIE | I2C_IER_BEDIE | I2C_IER_ALDIE, (mem_addr_t)&i2c->IER);
}

static inline void i2c_sf32lb_disable_dma_irqs(I2C_TypeDef *i2c)
{
	ll_i2c_disable_it_dmadone(i2c);
	ll_i2c_disable_it_bed(i2c);
}

/* Reset and timing restoration follow the reference HAL and UM5201. */
static void i2c_sf32lb_unit_reset(I2C_TypeDef *i2c)
{
	sys_set_bits((mem_addr_t)&i2c->CR, I2C_CR_UR);
	k_busy_wait(100);
	sys_clear_bits((mem_addr_t)&i2c->CR, I2C_CR_UR);
}

static void i2c_sf32lb_disarm(const struct device *dev)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	unsigned int key = irq_lock();

	i2c_sf32lb_disable_all_irqs(i2c);
	data->current_msg = NULL;
	k_sem_reset(&data->i2c_compl);
	irq_unlock(key);
	ll_i2c_disable_dma(i2c);
	ll_i2c_config_dma_last(i2c, 0, 0);
	if (cfg->dma_used) {
		(void)sf32lb_dma_stop_dt(&cfg->dma_tx);
		(void)sf32lb_dma_stop_dt(&cfg->dma_rx);
	}
}

static int i2c_sf32lb_program_timing(const struct device *dev, uint32_t config, bool reset)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	uint32_t rate, speed, flv, cnt;
	int ret;

	if ((config & I2C_MODE_CONTROLLER) == 0U || (config & I2C_ADDR_10_BITS) != 0U) {
		return -ENOTSUP;
	}
	switch (I2C_SPEED_GET(config)) {
	case I2C_SPEED_STANDARD:
		speed = 100000U;
		break;
	case I2C_SPEED_FAST:
		speed = 400000U;
		break;
	case I2C_SPEED_FAST_PLUS:
		speed = 1000000U;
		break;
	default:
		return -ENOTSUP; /* HS needs a master-code phase, not just MODE. */
	}
	ret = sf32lb_clock_control_get_rate_dt(&cfg->clock, &rate);
	if (ret != 0) {
		return ret;
	}
	uint32_t cycles = (rate + speed / 2U) / speed;

	if (cycles < 8U) {
		return -EINVAL;
	}
	flv = (cycles - 6U) / 2U;
	if (flv > (I2C_LCR_FLV >> I2C_LCR_FLV_Pos)) {
		return -EINVAL;
	}
	cnt = flv / 2U;
	cnt = cnt < 3U ? 0U : cnt - 3U;
	if (reset) {
		i2c_sf32lb_unit_reset(i2c);
	}
	/* SF32LB52 reference HAL uses FS timing for 100k/400k; SLV is reserved
	 * at its slowest setting for the hardware's nine-clock bus reset.
	 */
	sys_write32(LL_I2C_MODE_FAST | I2C_CR_SCLE | I2C_CR_MSDE, (mem_addr_t)&i2c->CR);
	sys_write32(I2C_LCR_SLV | (flv << I2C_LCR_FLV_Pos), (mem_addr_t)&i2c->LCR);
	sys_write32(cnt << I2C_WCR_CNT_Pos, (mem_addr_t)&i2c->WCR);
	ll_i2c_set_slave_address(i2c, 0x7CU);
	i2c_sf32lb_disable_all_irqs(i2c);
	return 0;
}

static int i2c_sf32lb_stop_now(I2C_TypeDef *i2c)
{
	/* UM5201: MA generates STOP without transferring another byte; TB=0. */
	if ((sys_read32((mem_addr_t)&i2c->TCR) & I2C_TCR_TB) != 0U) {
		return -EBUSY;
	}
	i2c_sf32lb_write_tcr(i2c, I2C_TCR_MA);
	if (!WAIT_FOR(!ll_i2c_is_active_flag_ub(i2c), SF32LB_I2C_TIMEOUT_MAX_US, NULL)) {
		return -ETIMEDOUT;
	}
	i2c_sf32lb_write_tcr(i2c, 0);
	return 0;
}

static int i2c_sf32lb_reset_locked(const struct device *dev)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	const uint32_t lines = I2C_BMR_SDA | I2C_BMR_SCL;
	int ret = 0;

	i2c_sf32lb_disarm(dev);
	i2c_sf32lb_unit_reset(i2c);
	/* A target interrupted while transmitting may hold SDA low. The
	 * reference HAL issues RSTREQ in this state too; clock it to completion
	 * and validate both lines afterwards. A held SCL cannot be clocked.
	 */
	if ((sys_read32((mem_addr_t)&i2c->BMR) & I2C_BMR_SCL) == 0U) {
		ret = -EBUSY;
	} else {
		sys_set_bits((mem_addr_t)&i2c->LCR, I2C_LCR_SLV);
		sys_write32(9U << I2C_RCCR_RSTCYC_Pos, (mem_addr_t)&i2c->RCCR);
		i2c_sf32lb_request_reset(i2c);
		if (!WAIT_FOR(!i2c_sf32lb_is_reset_requested(i2c), SF32LB_I2C_TIMEOUT_MAX_US,
			      NULL)) {
			ret = -ETIMEDOUT;
		}
	}
	i2c_sf32lb_unit_reset(i2c);
	int config_ret = i2c_sf32lb_program_timing(dev, data->dev_config, false);

	if (ret == 0) {
		ret = config_ret;
	}
	if (ret == 0 &&
	    ((sys_read32((mem_addr_t)&i2c->BMR) & lines) != lines ||
	     (i2c_sf32lb_get_status(i2c) & (I2C_SR_UB | I2C_SR_IBB | I2C_SR_EBB)) != 0U)) {
		ret = -EBUSY;
	}
	i2c_sf32lb_clear_status(i2c, i2c_sf32lb_get_status(i2c));
	data->rw_flags = 0xffU;
	return ret;
}

static void i2c_sf32lb_finish(const struct device *dev, int error)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;

	i2c_sf32lb_disable_all_irqs(i2c_sf32lb_regs(cfg));
	data->error = error;
	data->current_msg = NULL;
	k_sem_give(&data->i2c_compl);
}

static void i2c_sf32lb_tx_helper(const struct device *dev, uint32_t sr)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);

	if ((sr & I2C_SR_TE) != 0U) {
		ll_i2c_clear_flag_te(i2c);
		if ((sr & I2C_SR_NACK) != 0U) {
			i2c_sf32lb_finish(dev, -EIO);
			return;
		}
		if (data->remaining > 0) {
			i2c_sf32lb_write_data(i2c, *data->buf_ptr++);
			data->remaining--;
			uint32_t tcr = I2C_TCR_TB;

			if (data->remaining == 0 && i2c_is_stop_op(data->current_msg)) {
				tcr |= I2C_TCR_STOP;
			}
			i2c_sf32lb_write_tcr(i2c, tcr);
		} else if (!i2c_is_stop_op(data->current_msg)) {
			i2c_sf32lb_finish(dev, 0);
			return;
		}
	}
	if ((sr & I2C_SR_MSD) != 0U) {
		ll_i2c_clear_flag_msd(i2c);
		i2c_sf32lb_finish(dev, data->remaining > 0U ? -EIO : 0);
	}
}

static void i2c_sf32lb_rx_helper(const struct device *dev, uint32_t sr)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);

	if ((sr & I2C_SR_RF) != 0U) {
		ll_i2c_clear_flag_rf(i2c);
		if (data->remaining == 0 || ((sr & I2C_SR_NACK) != 0U && data->remaining > 1U)) {
			i2c_sf32lb_finish(dev, -EIO);
			return;
		}
		*data->buf_ptr++ = ll_i2c_receive_byte(i2c);
		data->remaining--;
		if (data->remaining > 0) {
			uint32_t tcr = I2C_TCR_TB;

			if (data->remaining == 1) {
				if (i2c_is_stop_op(data->current_msg)) {
					tcr |= I2C_TCR_STOP;
				}
				if (!data->read_continue) {
					tcr |= I2C_TCR_NACK;
				}
			}
			i2c_sf32lb_write_tcr(i2c, tcr);
		} else if (!i2c_is_stop_op(data->current_msg)) {
			i2c_sf32lb_finish(dev, 0);
			return;
		}
	}
	if ((sr & I2C_SR_MSD) != 0U) {
		ll_i2c_clear_flag_msd(i2c);
		i2c_sf32lb_finish(dev, data->remaining > 0U ? -EIO : 0);
	}
}

static void i2c_sf32lb_isr(const struct device *dev)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	uint32_t sr = i2c_sf32lb_get_status(i2c);
	uint32_t enabled = sys_read32((mem_addr_t)&i2c->IER);

	/* Do not clear a polled address event when servicing a stale NVIC IRQ. */
	if ((sr & enabled) == 0U) {
		return;
	}
	if (data->current_msg == NULL) {
		i2c_sf32lb_disable_all_irqs(i2c);
		i2c_sf32lb_clear_status(i2c, sr & enabled);
		return;
	}
	if ((sr & (I2C_SR_BED | I2C_SR_ALD)) != 0U) {
		i2c_sf32lb_clear_status(i2c, sr & (I2C_SR_BED | I2C_SR_ALD));
		i2c_sf32lb_finish(dev, (sr & I2C_SR_ALD) != 0U ? -EAGAIN : -EIO);
		return;
	}
	if (cfg->dma_used) {
		if ((sr & I2C_SR_DMADONE) != 0U) {
			ll_i2c_clear_flag_dmadone(i2c);
			ll_i2c_disable_dma(i2c);
			bool failed = (data->is_tx && (sr & I2C_SR_NACK) != 0U) ||
				      ll_i2c_get_dma_count(i2c) != 0;
			i2c_sf32lb_finish(dev, failed ? -EIO : 0);
		}
	} else if (data->is_tx) {
		i2c_sf32lb_tx_helper(dev, sr);
	} else {
		i2c_sf32lb_rx_helper(dev, sr);
	}
}

static int i2c_sf32lb_send_addr(const struct device *dev, uint16_t addr, struct i2c_msg *msg)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);

	ll_i2c_transmit_address7(
		i2c, addr, i2c_is_read_op(msg) ? LL_I2C_ADDR_DIR_READ : LL_I2C_ADDR_DIR_WRITE);
	i2c_sf32lb_write_tcr(i2c, I2C_TCR_START | I2C_TCR_TB);
	if (!WAIT_FOR((i2c_sf32lb_get_status(i2c) & (I2C_SR_TE | I2C_SR_BED | I2C_SR_ALD)) != 0U,
		      SF32LB_I2C_TIMEOUT_MAX_US, NULL)) {
		return -ETIMEDOUT;
	}
	uint32_t sr = i2c_sf32lb_get_status(i2c);

	i2c_sf32lb_clear_status(i2c, sr);
	if ((sr & I2C_SR_ALD) != 0U) {
		return -EAGAIN;
	}
	if ((sr & (I2C_SR_NACK | I2C_SR_BED)) != 0U) {
		return -EIO;
	}
	return 0;
}

static int i2c_sf32lb_dma_tx_config(const struct device *dev, struct i2c_msg *msg)
{
	const struct i2c_sf32lb_config *config = dev->config;
	struct dma_config tx_dma_cfg = {0};
	struct dma_block_config dma_blk = {0};
	int err;

	sf32lb_dma_config_init_dt(&config->dma_tx, &tx_dma_cfg);

	tx_dma_cfg.channel_direction = MEMORY_TO_PERIPHERAL;
	tx_dma_cfg.block_count = 1U;
	tx_dma_cfg.source_data_size = 1U;
	tx_dma_cfg.dest_data_size = 1U;

	tx_dma_cfg.head_block = &dma_blk;
	dma_blk.source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	dma_blk.source_address = (uint32_t)msg->buf;
	dma_blk.dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	dma_blk.dest_address = i2c_sf32lb_fifo_addr(config);
	dma_blk.block_size = msg->len;
	err = sf32lb_dma_config_dt(&config->dma_tx, &tx_dma_cfg);
	if (err < 0) {
		LOG_ERR("Error configuring Tx DMA (%d)", err);
		return err;
	}

	return 0;
}

static int i2c_sf32lb_dma_rx_config(const struct device *dev, struct i2c_msg *msg)
{
	const struct i2c_sf32lb_config *config = dev->config;
	struct dma_config rx_dma_cfg = {0};
	struct dma_block_config dma_blk = {0};
	int err;

	sf32lb_dma_config_init_dt(&config->dma_rx, &rx_dma_cfg);

	rx_dma_cfg.channel_direction = PERIPHERAL_TO_MEMORY;
	rx_dma_cfg.block_count = 1U;
	rx_dma_cfg.source_data_size = 1U;
	rx_dma_cfg.dest_data_size = 1U;

	rx_dma_cfg.head_block = &dma_blk;
	dma_blk.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	dma_blk.source_address = i2c_sf32lb_fifo_addr(config);
	dma_blk.dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	dma_blk.dest_address = (uint32_t)msg->buf;
	dma_blk.block_size = msg->len;

	err = sf32lb_dma_config_dt(&config->dma_rx, &rx_dma_cfg);
	if (err < 0) {
		LOG_ERR("Error configuring Rx DMA (%d)", err);
		return err;
	}

	return 0;
}

static int i2c_sf32lb_master_send_dma(const struct device *dev, uint16_t addr, struct i2c_msg *msg)
{
	int ret = 0;
	const struct i2c_sf32lb_config *config = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(config);
	bool addr_sent = (data->rw_flags != (msg->flags & I2C_MSG_RW_MASK)) ||
			 (msg->flags & I2C_MSG_RESTART);
	bool stop_needed = i2c_is_stop_op(msg);

	data->rw_flags = msg->flags & I2C_MSG_RW_MASK;
	data->error = 0;
	data->current_msg = msg;
	data->is_tx = true;

	if (msg->len > SF32LB_I2C_DMA_MAX_LEN) {
		LOG_ERR("DMA length %d exceeds max %d",
			msg->len, SF32LB_I2C_DMA_MAX_LEN);
		return -ENOTSUP;
	}

	if (addr_sent) {
		ret = i2c_sf32lb_send_addr(dev, addr, msg);
		if (ret < 0) {
			return ret;
		}
	}

	if (msg->len == 0) {
		return stop_needed ? i2c_sf32lb_stop_now(i2c) : 0;
	}

	ll_i2c_config_dma_last(i2c, stop_needed, 0);

	ll_i2c_clear_flag_dmadone(i2c);
	i2c_sf32lb_enable_dma_irqs(i2c);
	i2c_sf32lb_enable_msde(i2c);

	ret = i2c_sf32lb_dma_tx_config(dev, msg);
	if (ret < 0) {
		return ret;
	}

	ret = sf32lb_dma_start_dt(&config->dma_tx);
	if (ret < 0) {
		return ret;
	}

	ll_i2c_enable_dma(i2c);
	ll_i2c_set_dma_count(i2c, msg->len);
	ll_i2c_request_dma_tx(i2c);

	ret = k_sem_take(&data->i2c_compl, K_MSEC(SF32LB_I2C_TIMEOUT_MAX_US / 1000));
	if (ret < 0) {
		LOG_ERR("master send timeout");
		sf32lb_dma_stop_dt(&config->dma_tx);
		ll_i2c_disable_dma(i2c);
		i2c_sf32lb_disable_dma_irqs(i2c);
		ll_i2c_config_dma_last(i2c, 0, 0);
		i2c_sf32lb_disable_msde(i2c);
		return -ETIMEDOUT;
	}
	ll_i2c_disable_dma(i2c);
	ll_i2c_clear_flag_dmadone(i2c);
	sf32lb_dma_stop_dt(&config->dma_tx);
	if (data->error != 0) {
		return data->error;
	}

	/* Wait for bus idle if stop was issued */
	if (stop_needed) {
		if (!WAIT_FOR(!ll_i2c_is_active_flag_ub(i2c), SF32LB_I2C_TIMEOUT_MAX_US,
			      NULL)) {
			LOG_ERR("Wait for bus idle timeout");
			return -ETIMEDOUT;
		}
		ll_i2c_config_dma_last(i2c, 0, 0);
		i2c_sf32lb_disable_msde(i2c);
	}

	if (data->error != 0) {
		ret = data->error;
		data->error = 0;
	}

	return ret;
}

static int i2c_sf32lb_master_recv_dma(const struct device *dev, uint16_t addr, struct i2c_msg *msg)
{
	const struct i2c_sf32lb_config *config = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(config);
	bool addr_sent = (data->rw_flags != (msg->flags & I2C_MSG_RW_MASK)) ||
			 (msg->flags & I2C_MSG_RESTART);
	bool stop_needed = i2c_is_stop_op(msg);
	int ret;

	data->rw_flags = msg->flags & I2C_MSG_RW_MASK;
	data->error = 0;
	data->current_msg = msg;
	data->is_tx = false;

	if (msg->len > SF32LB_I2C_DMA_MAX_LEN) {
		return -ENOTSUP;
	}

	if (addr_sent) {
		ret = i2c_sf32lb_send_addr(dev, addr, msg);
		if (ret < 0) {
			return ret;
		}
	}

	if (msg->len == 0) {
		return stop_needed ? i2c_sf32lb_stop_now(i2c) : 0;
	}

	ll_i2c_config_dma_last(i2c, stop_needed, !data->read_continue);

	ll_i2c_clear_flag_dmadone(i2c);
	i2c_sf32lb_enable_dma_irqs(i2c);
	i2c_sf32lb_enable_msde(i2c);

	ret = i2c_sf32lb_dma_rx_config(dev, msg);
	if (ret < 0) {
		return ret;
	}

	ret = sf32lb_dma_start_dt(&config->dma_rx);
	if (ret < 0) {
		return ret;
	}

	ll_i2c_enable_dma(i2c);
	ll_i2c_set_dma_count(i2c, msg->len);
	ll_i2c_request_dma_rx(i2c);

	ret = k_sem_take(&data->i2c_compl, K_MSEC(SF32LB_I2C_TIMEOUT_MAX_US / 1000));
	if (ret < 0) {
		LOG_ERR("master recv timeout");
		ll_i2c_disable_dma(i2c);
		ll_i2c_clear_flag_dmadone(i2c);
		sf32lb_dma_stop_dt(&config->dma_rx);
		i2c_sf32lb_disable_all_irqs(i2c);
		return -ETIMEDOUT;
	}

	ll_i2c_disable_dma(i2c);
	ll_i2c_clear_flag_dmadone(i2c);
	sf32lb_dma_stop_dt(&config->dma_rx);
	if (data->error != 0) {
		return data->error;
	}

	if (stop_needed) {
		if (!WAIT_FOR(!ll_i2c_is_active_flag_ub(i2c), SF32LB_I2C_TIMEOUT_MAX_US,
			      NULL)) {
			LOG_ERR("Stop timed out (I2C_SR:0x%08x)",
				i2c_sf32lb_get_status(i2c));
			return -ETIMEDOUT;
		}
		ll_i2c_config_dma_last(i2c, 0, 0);
	}

	if (data->error != 0) {
		ret = data->error;
		data->error = 0;
	}

	return ret;
}

static int i2c_sf32lb_master_send(const struct device *dev, uint16_t addr, struct i2c_msg *msg)
{
	int ret = 0;
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	uint32_t tcr = I2C_TCR_TB;
	bool stop_needed = i2c_is_stop_op(msg);
	bool addr_sent = (data->rw_flags != (msg->flags & I2C_MSG_RW_MASK)) ||
			 (msg->flags & I2C_MSG_RESTART);

	data->rw_flags = msg->flags & I2C_MSG_RW_MASK;

	if (addr_sent) {
		ret = i2c_sf32lb_send_addr(dev, addr, msg);
		if (ret < 0) {
			return ret;
		}
	}

	if (msg->len == 0) {
		return stop_needed ? i2c_sf32lb_stop_now(i2c) : 0;
	}

	data->current_msg = msg;
	data->buf_ptr = msg->buf;
	data->remaining = msg->len;
	data->is_tx = true;
	data->error = 0;

	ll_i2c_clear_flag_te(i2c);

	i2c_sf32lb_write_data(i2c, *data->buf_ptr);
	data->buf_ptr++;
	data->remaining--;

	if (data->remaining == 0 && stop_needed) {
		tcr |= I2C_TCR_STOP;
	}
	i2c_sf32lb_write_tcr(i2c, tcr);

	i2c_sf32lb_enable_transfer_irqs(i2c, true);

	if (k_sem_take(&data->i2c_compl, K_MSEC(SF32LB_I2C_TIMEOUT_MAX_US / 1000)) != 0) {
		LOG_ERR("master sent timeout");
		i2c_sf32lb_disable_all_irqs(i2c);
		data->current_msg = NULL;
		return -ETIMEDOUT;
	}

	i2c_sf32lb_disable_all_irqs(i2c);

	if (data->error != 0) {
		ret = data->error;
	}

	return ret;
}

static int i2c_sf32lb_master_recv(const struct device *dev, uint16_t addr, struct i2c_msg *msg)
{
	int ret;
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	uint32_t tcr = I2C_TCR_TB;
	bool stop_needed = i2c_is_stop_op(msg);

	bool addr_sent = (data->rw_flags != (msg->flags & I2C_MSG_RW_MASK)) ||
			 (msg->flags & I2C_MSG_RESTART);
	data->rw_flags = msg->flags & I2C_MSG_RW_MASK;

	ret = 0;
	if (addr_sent) {
		ret = i2c_sf32lb_send_addr(dev, addr, msg);
		if (ret < 0) {
			return ret;
		}
	}

	if (msg->len == 0) {
		return stop_needed ? i2c_sf32lb_stop_now(i2c) : 0;
	}

	data->current_msg = msg;
	data->buf_ptr = msg->buf;
	data->remaining = msg->len;
	data->is_tx = false;
	data->error = 0;

	ll_i2c_clear_flag_rf(i2c);

	if (data->remaining == 1) {
		if (stop_needed) {
			tcr |= I2C_TCR_STOP;
		}
		if (!data->read_continue) {
			tcr |= I2C_TCR_NACK;
		}
	}

	i2c_sf32lb_write_tcr(i2c, tcr);

	i2c_sf32lb_enable_msde(i2c);
	i2c_sf32lb_enable_transfer_irqs(i2c, false);

	if (k_sem_take(&data->i2c_compl, K_MSEC(SF32LB_I2C_TIMEOUT_MAX_US / 1000)) != 0) {
		LOG_ERR("master recv timeout");
		i2c_sf32lb_disable_all_irqs(i2c);
		data->current_msg = NULL;
		return -ETIMEDOUT;
	}

	i2c_sf32lb_disable_all_irqs(i2c);

	if (data->error != 0) {
		ret = data->error;
	}

	return ret;
}

static int i2c_sf32lb_configure(const struct device *dev, uint32_t dev_config)
{
	struct i2c_sf32lb_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	i2c_sf32lb_disarm(dev);
	int ret = i2c_sf32lb_program_timing(dev, dev_config, true);

	if (ret == 0) {
		data->dev_config = dev_config;
	}
	k_mutex_unlock(&data->lock);
	return ret;
}

static int i2c_sf32lb_get_config(const struct device *dev, uint32_t *dev_config)
{
	struct i2c_sf32lb_data *data = dev->data;

	if (dev_config == NULL) {
		return -EINVAL;
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	*dev_config = data->dev_config;
	k_mutex_unlock(&data->lock);
	return 0;
}

static int i2c_sf32lb_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			       uint16_t addr)
{
	const struct i2c_sf32lb_config *cfg = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	I2C_TypeDef *i2c = i2c_sf32lb_regs(cfg);
	int ret = 0;

	if (num_msgs == 0) {
		return 0;
	}
	if (msgs == NULL) {
		return -EINVAL;
	}
	if (addr > 0x7fU) {
		return -ENOTSUP;
	}
	for (uint8_t i = 0; i < num_msgs; ++i) {
		if ((msgs[i].flags & I2C_MSG_ADDR_10_BITS) != 0U) {
			return -ENOTSUP;
		}
		if (msgs[i].len > 0U && msgs[i].buf == NULL) {
			return -EINVAL;
		}
		if (i2c_is_read_op(&msgs[i]) && msgs[i].len == 0) {
			return -ENOTSUP;
		}
		if (cfg->dma_used && msgs[i].len > SF32LB_I2C_DMA_MAX_LEN) {
			return -ENOTSUP;
		}
	}
	k_mutex_lock(&data->lock, K_FOREVER);
	i2c_sf32lb_disarm(dev);
	i2c_sf32lb_clear_status(i2c, i2c_sf32lb_get_status(i2c));
	data->rw_flags = 0xffU;
	/* UM5201 requires both bus lines idle before enabling the unit. */
	const uint32_t lines = I2C_BMR_SDA | I2C_BMR_SCL;

	if ((sys_read32((mem_addr_t)&i2c->BMR) & lines) != lines ||
	    (i2c_sf32lb_get_status(i2c) & (I2C_SR_UB | I2C_SR_IBB | I2C_SR_EBB)) != 0U) {
		ret = -EBUSY;
		goto done;
	}
	ll_i2c_enable(i2c);
	ll_i2c_enable_scl(i2c);
	i2c_sf32lb_enable_msde(i2c);
	for (uint8_t i = 0; i < num_msgs; ++i) {
		k_sem_reset(&data->i2c_compl);
		data->error = 0;
		i2c_sf32lb_clear_status(i2c, i2c_sf32lb_get_status(i2c));
		data->read_continue = i2c_is_read_op(&msgs[i]) && !i2c_is_stop_op(&msgs[i]) &&
				      (i + 1U < num_msgs) && i2c_is_read_op(&msgs[i + 1U]) &&
				      (msgs[i + 1U].flags & I2C_MSG_RESTART) == 0U;
		if (i2c_is_read_op(&msgs[i])) {
			ret = cfg->dma_used ? i2c_sf32lb_master_recv_dma(dev, addr, &msgs[i])
					    : i2c_sf32lb_master_recv(dev, addr, &msgs[i]);
		} else {
			ret = cfg->dma_used ? i2c_sf32lb_master_send_dma(dev, addr, &msgs[i])
					    : i2c_sf32lb_master_send(dev, addr, &msgs[i]);
		}
		data->current_msg = NULL;
		if (ret < 0) {
			break;
		}
		if (i2c_is_stop_op(&msgs[i])) {
			data->rw_flags = 0xffU;
		}
	}
	if (ret < 0) {
		i2c_sf32lb_disarm(dev);
		/* An address/data NACK still needs STOP. Do not emit a STOP after
		 * losing arbitration, or claim MA can interrupt an active TB.
		 */
		if (ret != -EAGAIN && ll_i2c_is_active_flag_ub(i2c)) {
			if (i2c_sf32lb_stop_now(i2c) < 0) {
				i2c_sf32lb_unit_reset(i2c);
				(void)i2c_sf32lb_program_timing(dev, data->dev_config, false);
			}
		}
	}
done:
	i2c_sf32lb_disarm(dev);
	i2c_sf32lb_clear_status(i2c, i2c_sf32lb_get_status(i2c));
	ll_i2c_disable(i2c);
	data->rw_flags = 0xffU;
	k_mutex_unlock(&data->lock);
	return ret;
}

static int i2c_sf32lb_recover_bus(const struct device *dev)
{
	struct i2c_sf32lb_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	int ret = i2c_sf32lb_reset_locked(dev);

	k_mutex_unlock(&data->lock);
	return ret;
}

static DEVICE_API(i2c, i2c_sf32lb_driver_api) = {
	.configure = i2c_sf32lb_configure,
	.get_config = i2c_sf32lb_get_config,
	.transfer = i2c_sf32lb_transfer,
	.recover_bus = i2c_sf32lb_recover_bus,
};

static int i2c_sf32lb_init(const struct device *dev)
{
	const struct i2c_sf32lb_config *config = dev->config;
	struct i2c_sf32lb_data *data = dev->data;
	int ret;

	ret = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	if (!sf32lb_clock_is_ready_dt(&config->clock)) {
		return -ENODEV;
	}

	if (config->dma_used) {
		if (!sf32lb_dma_is_ready_dt(&config->dma_tx)) {
			LOG_ERR("Tx DMA channel not ready");
			return -ENODEV;
		}

		if (!sf32lb_dma_is_ready_dt(&config->dma_rx)) {
			LOG_ERR("Rx DMA channel not ready");
			return -ENODEV;
		}

		ll_i2c_enable_it_dmadone(i2c_sf32lb_regs(config));
	}
	ret = sf32lb_clock_control_on_dt(&config->clock);
	if (ret < 0) {
		return ret;
	}

	ret = i2c_sf32lb_configure(dev, I2C_MODE_CONTROLLER | i2c_map_dt_bitrate(config->bitrate));
	if (ret < 0) {
		return ret;
	}

	ll_i2c_enable_scl(i2c_sf32lb_regs(config));

	data->rw_flags = I2C_MSG_READ;

	config->irq_cfg_func();

	return ret;
}

#define I2C_SF32LB_DEFINE(n)                                                                       \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void i2c_sf32lb_irq_config_func_##n(void)                                           \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), i2c_sf32lb_isr,             \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	};                                                                                         \
	static struct i2c_sf32lb_data i2c_sf32lb_data_##n = {                                      \
		.lock = Z_MUTEX_INITIALIZER(i2c_sf32lb_data_##n.lock),                             \
		.i2c_compl = Z_SEM_INITIALIZER(i2c_sf32lb_data_##n.i2c_compl, 0, 1),               \
	};                                                                                         \
	static const struct i2c_sf32lb_config i2c_sf32lb_config_##n = {                            \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                       \
		.clock = SF32LB_CLOCK_DT_INST_SPEC_GET(n),                                         \
		.bitrate = DT_INST_PROP_OR(n, clock_frequency, 100000),                            \
		.irq_cfg_func = i2c_sf32lb_irq_config_func_##n,                                    \
		.dma_used = DT_INST_NODE_HAS_PROP(n, dmas),                                        \
		.dma_tx = SF32LB_DMA_DT_INST_SPEC_GET_BY_NAME_OR(n, tx, {}),                       \
		.dma_rx = SF32LB_DMA_DT_INST_SPEC_GET_BY_NAME_OR(n, rx, {}),                       \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, i2c_sf32lb_init, NULL, &i2c_sf32lb_data_##n,                      \
			      &i2c_sf32lb_config_##n, POST_KERNEL, CONFIG_I2C_INIT_PRIORITY,       \
			      &i2c_sf32lb_driver_api);

DT_INST_FOREACH_STATUS_OKAY(I2C_SF32LB_DEFINE)
