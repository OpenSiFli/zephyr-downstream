/*
 * Copyright (c) 2025 Qingsong Gou <gouqs@hotmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_RESET_SF32LB_RESET_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_RESET_SF32LB_RESET_H_

#define SF32LB_RESET_DMAC1          (0U)  /**< DMA controller 1 reset. */
#define SF32LB_RESET_MAILBOX1       (1U)  /**< Mailbox 1 reset. */
#define SF32LB_RESET_PINMUX1        (2U)  /**< Pin multiplexer 1 reset. */
#define SF32LB_RESET_USART1         (3U)  /**< USART 1 reset. */
#define SF32LB_RESET_USART2         (4U)  /**< USART 2 reset. */
#define SF32LB_RESET_EZIP           (5U)  /**< EZIP decoder reset. */
#define SF32LB_RESET_EPIC           (6U)  /**< EPIC graphics engine reset. */
#define SF32LB_RESET_LCDC1          (7U)  /**< LCD controller 1 reset. */
#define SF32LB_RESET_I2S1           (8U)  /**< I2S interface 1 reset. */
#define SF32LB_RESET_I2S2           (9U)  /**< I2S interface 2 reset (SF32LB57x only). */
#define SF32LB_RESET_SYSCFG1        (10U) /**< System configuration controller 1 reset. */
#define SF32LB_RESET_EFUSEC         (11U) /**< eFuse controller reset. */
#define SF32LB_RESET_AES            (12U) /**< AES engine reset. */
#define SF32LB_RESET_CRC1           (13U) /**< CRC unit 1 reset. */
#define SF32LB_RESET_TRNG           (14U) /**< True random number generator reset. */
#define SF32LB_RESET_GPTIM1         (15U) /**< General-purpose timer 1 reset. */
#define SF32LB_RESET_GPTIM2         (16U) /**< General-purpose timer 2 reset. */
#define SF32LB_RESET_BTIM1          (17U) /**< Basic timer 1 reset. */
#define SF32LB_RESET_BTIM2          (18U) /**< Basic timer 2 reset. */
#define SF32LB_RESET_PWM1           (19U) /**< PWM controller 1 reset (SF32LB57x only). */
#define SF32LB_RESET_SPI1           (20U) /**< SPI controller 1 reset. */
#define SF32LB_RESET_SPI2           (21U) /**< SPI controller 2 reset. */
#define SF32LB_RESET_EXTDMA         (22U) /**< External DMA controller reset (SF32LB52x only). */
#define SF32LB_RESET_PDM1           (25U) /**< PDM interface 1 reset. */
#define SF32LB_RESET_PDM2           (26U) /**< PDM interface 2 reset (SF32LB57x only). */
#define SF32LB_RESET_I2C1           (27U) /**< I2C controller 1 reset. */
#define SF32LB_RESET_I2C2           (28U) /**< I2C controller 2 reset. */
#define SF32LB_RESET_PTC1           (31U) /**< PTC 1 reset (SF32LB52x only). */
#define SF32LB_RESET_PTM1           (31U) /**< PTM 1 reset (SF32LB57x only). */

#define SF32LB_RESET_GPIO1          (32U) /**< GPIO controller 1 reset. */
#define SF32LB_RESET_MPI1           (33U) /**< MPI controller 1 reset. */
#define SF32LB_RESET_MPI2           (34U) /**< MPI controller 2 reset. */
#define SF32LB_RESET_MPI3           (35U) /**< MPI controller 3 reset (SF32LB57x only). */
#define SF32LB_RESET_SDMMC1         (36U) /**< SD/MMC controller 1 reset. */
#define SF32LB_RESET_SDMMC2         (37U) /**< SD/MMC controller 2 reset (SF32LB57x only). */
#define SF32LB_RESET_USBC           (38U) /**< USB controller reset. */
#define SF32LB_RESET_I2C3           (40U) /**< I2C controller 3 reset. */
#define SF32LB_RESET_ATIM1          (41U) /**< Advanced timer 1 reset. */
#define SF32LB_RESET_ATIM2          (42U) /**< Advanced timer 2 reset (SF32LB57x only). */
#define SF32LB_RESET_USART3         (44U) /**< USART 3 reset. */
#define SF32LB_RESET_DCMI           (45U) /**< Digital camera interface reset (SF32LB57x only). */
#define SF32LB_RESET_CAN1           (49U) /**< CAN controller 1 reset (SF32LB57x only). */
#define SF32LB_RESET_CAN2           (50U) /**< CAN controller 2 reset (SF32LB57x only). */
#define SF32LB_RESET_AUDCODEC       (51U) /**< Audio codec reset. */
#define SF32LB_RESET_AUDPRC         (52U) /**< Audio processor reset. */
#define SF32LB_RESET_GPADC          (54U) /**< General-purpose ADC reset. */
#define SF32LB_RESET_TSEN           (55U) /**< Temperature sensor reset. */
#define SF32LB_RESET_JPEGD          (56U) /**< JPEG decoder reset (SF32LB57x only). */
#define SF32LB_RESET_I2C4           (57U) /**< I2C controller 4 reset. */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_RESET_SF32LB_RESET_H_ */
