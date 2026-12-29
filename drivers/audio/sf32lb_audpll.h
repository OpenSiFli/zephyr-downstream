/* SPDX-License-Identifier: Apache-2.0 */

#ifndef ZEPHYR_DRIVERS_AUDIO_SF32LB_AUDPLL_H_
#define ZEPHYR_DRIVERS_AUDIO_SF32LB_AUDPLL_H_

/* Private interface to the shared 49.152 MHz clock in the audio codec. */
int sf32lb_audpll_pdm_get(void);
void sf32lb_audpll_pdm_put(void);

#endif /* ZEPHYR_DRIVERS_AUDIO_SF32LB_AUDPLL_H_ */
