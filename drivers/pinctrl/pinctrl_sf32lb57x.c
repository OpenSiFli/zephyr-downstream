/*
 * Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb57x_pinmux

#include <zephyr/arch/cpu.h>
#include <zephyr/drivers/clock_control/sf32lb.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <ll_pinmux.h>

#define PAD_OFFSET(member) offsetof(HPSYS_PINMUX_TypeDef, member)
#define PAD_INDEX(member)  (PAD_OFFSET(member) / sizeof(uint32_t))
#define PAD_COUNT(name) (DT_INST_REG_SIZE_BY_NAME(0, name) / sizeof(uint32_t))

/*
 * The reg entries only describe the hardware block layout; the driver always
 * indexes from PAD_SA00, so these asserts keep the two in sync.
 */
BUILD_ASSERT(DT_INST_REG_ADDR_BY_NAME(0, pad_pa) - DT_INST_REG_ADDR_BY_NAME(0, pad_sa) ==
	     PAD_OFFSET(PAD_PA00) - PAD_OFFSET(PAD_SA00));
BUILD_ASSERT(DT_INST_REG_ADDR_BY_NAME(0, pad_sb) - DT_INST_REG_ADDR_BY_NAME(0, pad_sa) ==
	     PAD_OFFSET(PAD_SB00) - PAD_OFFSET(PAD_SA00));
BUILD_ASSERT(DT_INST_REG_SIZE_BY_NAME(0, pad_sa) == PAD_OFFSET(PAD_SB00) - PAD_OFFSET(PAD_SA00));
BUILD_ASSERT(DT_INST_REG_SIZE_BY_NAME(0, pad_pa) ==
	     PAD_OFFSET(PAD_PA57) - PAD_OFFSET(PAD_PA00) + sizeof(uint32_t));
BUILD_ASSERT(DT_INST_REG_SIZE_BY_NAME(0, pad_sb) ==
	     PAD_OFFSET(PAD_SB12) - PAD_OFFSET(PAD_SB00) + sizeof(uint32_t));
BUILD_ASSERT(PAD_OFFSET(PAD_SA00) == 0);

struct sf32lb57x_pinctrl_config {
	uintptr_t pad_sa;
	struct sf32lb_clock_dt_spec clock;
};

static int pinctrl_sf32lb57x_configure_pin(
					 pinctrl_soc_pin_t pin)
{
	const struct device *dev = DEVICE_DT_INST_GET(0);
	const struct sf32lb57x_pinctrl_config *config = dev->config;
	/*
	 * ll_pinmux_* always index from PAD_SA00, so keep the controller base and
	 * translate the block-local pad number into a whole-map index:
	 * SA00 -> 0, SB00 -> 13, PA00 -> 26.
	 */
	HPSYS_PINMUX_TypeDef *pinmux = (HPSYS_PINMUX_TypeDef *)config->pad_sa;
	uint8_t port = FIELD_GET(SF32LB_PORT_MSK, pin);
	uint8_t pad_num = FIELD_GET(SF32LB_PAD_MSK, pin);
	uint32_t pad_index;
	/*
	 * fsel is passed raw and every other field already sits on its register
	 * bits, exactly as Z_PINCTRL_STATE_PIN_INIT encodes one pin.
	 */
	const ll_pinmux_pad_config_t pad_config = {
		.fsel = FIELD_GET(SF32LB_FSEL_MSK, pin),
		.pull = pin & (SF32LB_PE_MSK | SF32LB_PS_MSK),
		.input_en = pin & SF32LB_IE_MSK,
		.input_type = pin & SF32LB_IS_MSK,
		.slew = pin & SF32LB_SR_MSK,
		.drive = pin & SF32LB_DS_MSK,
	};

	switch (port) {
	case SF32LB_PORT_SA:
		pad_index = PAD_INDEX(PAD_SA00) + pad_num;
		break;
	case SF32LB_PORT_PA:
		pad_index = PAD_INDEX(PAD_PA00) + pad_num;
		break;
	case SF32LB_PORT_SB:
		pad_index = PAD_INDEX(PAD_SB00) + pad_num;
		break;
	default:
		return -EINVAL;
	}

	// if (pad_num >= pad_count) {
	// 	return -EINVAL;
	// }

	/* One masked write covers FSEL/PE/PS/IE/IS/SR/DS; POE stays untouched. */
	ll_pinmux_config_pad(pinmux, pad_index, &pad_config);
	return 0;
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt, uintptr_t reg)
{
	const struct device *dev = DEVICE_DT_INST_GET(0);

	ARG_UNUSED(reg);

	/* LXT32 uses dedicated pins and its empty state is applied before RCC init. */
	if (pin_cnt == 0U) {
		return 0;
	}

	if (!device_is_ready(dev)) {
		return -ENODEV;
	}

	for (uint8_t i = 0U; i < pin_cnt; i++) {
		int ret = pinctrl_sf32lb57x_configure_pin(pins[i]);

		if (ret < 0) {
			return ret;
		}
	}

	return 0;
}

static int sf32lb57x_pinctrl_init(const struct device *dev)
{
	const struct sf32lb57x_pinctrl_config *config = dev->config;

	if (!sf32lb_clock_is_ready_dt(&config->clock)) {
		return -ENODEV;
	}

	return sf32lb_clock_control_on_dt(&config->clock);
}

static const struct sf32lb57x_pinctrl_config config = {
	.pad_sa = DT_INST_REG_ADDR_BY_NAME(0, pad_sa),
	.clock = SF32LB_CLOCK_DT_INST_SPEC_GET(0),
};

DEVICE_DT_INST_DEFINE(0, sf32lb57x_pinctrl_init, NULL, NULL, &config, PRE_KERNEL_1,
		      CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, NULL);
