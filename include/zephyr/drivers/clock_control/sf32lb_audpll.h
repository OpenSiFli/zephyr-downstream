/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_
#define ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_

#include <stdbool.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/sys/util.h>

/* Output 0 uses the fixed clock-frequency from devicetree. */
#define SF32LB_AUDPLL_OUTPUT UINT_TO_POINTER(0U)
/* XTAL operation needs the analog references but does not reserve a rate. */
#define SF32LB_AUDPLL_ANALOG UINT_TO_POINTER(1U)

/* Reset after configuring the converters only if no other user is active. */
void sf32lb_audpll_reset_if_exclusive(const struct device *dev, uint32_t delay_us);

#endif /* ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_ */
