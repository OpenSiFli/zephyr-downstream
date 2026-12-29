/*
 * Copyright (c) 2025 SiFli Technologies(Nanjing) Co., Ltd
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sifli_sf32lb52x_ldo

#include <stdint.h>

#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#include <ll_pmuc.h>

LOG_MODULE_REGISTER(regulator_sf32lb_ldo, CONFIG_REGULATOR_LOG_LEVEL);

/* LDO descriptor with enable and power-down masks */
struct sf32lb_ldo_desc {
	uint32_t enable_mask;
	uint32_t pd_mask;
};

struct regulator_sf32lb_config {
	struct regulator_common_config common;
	PMUC_TypeDef *pmuc;
	const struct sf32lb_ldo_desc *desc;
};

struct regulator_sf32lb_data {
	struct regulator_common_data common;
};

static int regulator_sf32lb_enable(const struct device *dev)
{
	const struct regulator_sf32lb_config *config = dev->config;
	const struct sf32lb_ldo_desc *desc = config->desc;

	ll_pmuc_peri_ldo_enable(config->pmuc, desc->enable_mask, desc->pd_mask);

	return 0;
}

static int regulator_sf32lb_disable(const struct device *dev)
{
	const struct regulator_sf32lb_config *config = dev->config;
	const struct sf32lb_ldo_desc *desc = config->desc;

	ll_pmuc_peri_ldo_disable(config->pmuc, desc->enable_mask, desc->pd_mask);

	return 0;
}

static unsigned int regulator_sf32lb_count_voltages(const struct device *dev)
{
	int32_t min_uv;

	return (regulator_common_get_min_voltage(dev, &min_uv) < 0) ? 0U : 1U;
}

static int regulator_sf32lb_list_voltage(const struct device *dev, unsigned int idx,
					 int32_t *volt_uv)
{
	if (idx != 0) {
		return -EINVAL;
	}

	if (regulator_common_get_min_voltage(dev, volt_uv) < 0) {
		return -EINVAL;
	}

	return 0;
}

static int regulator_sf32lb_get_voltage(const struct device *dev, int32_t *volt_uv)
{
	return regulator_sf32lb_list_voltage(dev, 0, volt_uv);
}

static DEVICE_API(regulator, regulator_sf32lb_api) = {
	.enable = regulator_sf32lb_enable,
	.disable = regulator_sf32lb_disable,
	.count_voltages = regulator_sf32lb_count_voltages,
	.list_voltage = regulator_sf32lb_list_voltage,
	.get_voltage = regulator_sf32lb_get_voltage,
};

static int regulator_sf32lb_init(const struct device *dev)
{
	regulator_common_data_init(dev);

	return regulator_common_init(dev, false);
}

/* LDO descriptors: index 0 = ldo1_1v8, 1 = ldo2_3v3, 2 = ldo3_3v3. */
static const struct sf32lb_ldo_desc sf32lb_ldo_descs[] = {
	{
		.enable_mask = PMUC_PERI_LDO_EN_LDO18_Msk,
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
		.pd_mask = PMUC_PERI_LDO_LDO18_PD_VOUT_Msk,
#else
		.pd_mask = PMUC_PERI_LDO_LDO18_PD_Msk,
#endif
	},
	{
		.enable_mask = PMUC_PERI_LDO_EN_VDD33_LDO2_Msk,
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
		.pd_mask = PMUC_PERI_LDO_VDD33_LDO2_PD_VOUT_Msk,
#else
		.pd_mask = PMUC_PERI_LDO_VDD33_LDO2_PD_Msk,
#endif
	},
	{
		.enable_mask = PMUC_PERI_LDO_EN_VDD33_LDO3_Msk,
#if defined(CONFIG_SOC_SERIES_SF32LB57X)
		.pd_mask = PMUC_PERI_LDO_VDD33_LDO3_PD_VOUT_Msk,
#else
		.pd_mask = PMUC_PERI_LDO_VDD33_LDO3_PD_Msk,
#endif
	},
};

#define SF32LB_LDO_DATA_NAME(node_id) _CONCAT(data_, DT_DEP_ORD(node_id))
#define SF32LB_LDO_CONF_NAME(node_id) _CONCAT(config_, DT_DEP_ORD(node_id))

/* Define one LDO device for node_id, using an explicit descriptor index idx. */
#define REGULATOR_SF32LB_DEFINE_BY_IDX(node_id, idx)                                               \
	static struct regulator_sf32lb_data SF32LB_LDO_DATA_NAME(node_id);                         \
                                                                                                   \
	static const struct regulator_sf32lb_config SF32LB_LDO_CONF_NAME(node_id) = {              \
		.common = REGULATOR_DT_COMMON_CONFIG_INIT(node_id),                                \
		.pmuc = (PMUC_TypeDef *)DT_REG_ADDR(DT_PARENT(DT_PARENT(node_id))),                 \
		.desc = &sf32lb_ldo_descs[idx],                                                    \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_DEFINE(node_id, regulator_sf32lb_init, NULL, &SF32LB_LDO_DATA_NAME(node_id),     \
			 &SF32LB_LDO_CONF_NAME(node_id), PRE_KERNEL_1,                             \
			 CONFIG_REGULATOR_SF32LB_LDO_INIT_PRIORITY, &regulator_sf32lb_api);

/*
 * Conditionally define the device for child node 'label' of instance inst.
 * Only expands when that child node has status = "okay".
 * idx is the fixed index into sf32lb_ldo_descs[].
 */
#define REGULATOR_SF32LB_DEFINE_COND(inst, label, idx)						   \
	COND_CODE_1(DT_NODE_HAS_STATUS(DT_INST_CHILD(inst, label), okay),			   \
		    (REGULATOR_SF32LB_DEFINE_BY_IDX(DT_INST_CHILD(inst, label), idx)),		   \
		    ())

#define REGULATOR_SF32LB_DEFINE_ALL(inst)							   \
	REGULATOR_SF32LB_DEFINE_COND(inst, ldo1_1v8, 0)						   \
	REGULATOR_SF32LB_DEFINE_COND(inst, ldo2_3v3, 1)						   \
	REGULATOR_SF32LB_DEFINE_COND(inst, ldo3_3v3, 2)

DT_INST_FOREACH_STATUS_OKAY(REGULATOR_SF32LB_DEFINE_ALL)
