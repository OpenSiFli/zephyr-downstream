/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief SF32LB AUDPLL clock control helpers
 */

#ifndef ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_
#define ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_

#include <stdbool.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/sys/util.h>

/**
 * @brief SF32LB AUDPLL output clock identifier
 *
 * Output 0 uses the fixed clock frequency from devicetree.
 */
#define SF32LB_AUDPLL_OUTPUT UINT_TO_POINTER(0U)

/**
 * @brief SF32LB AUDPLL analog reference identifier
 *
 * XTAL operation needs the analog references but does not reserve a rate.
 */
#define SF32LB_AUDPLL_ANALOG UINT_TO_POINTER(1U)

/**
 * @brief Reset the AUDPLL if it has exactly one user
 *
 * Assert the AUDPLL reset for @p delay_us microseconds and then release it. The
 * reset is skipped when the PLL is unused or shared by multiple users.
 *
 * @param dev AUDPLL device.
 * @param delay_us Reset pulse duration in microseconds.
 */
void sf32lb_audpll_reset_if_exclusive(const struct device *dev, uint32_t delay_us);

#endif /* ZEPHYR_DRIVERS_CLOCK_CONTROL_SF32LB_AUDPLL_H_ */
