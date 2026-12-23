/**
 * @file board_clock.h
 * @brief SYSCLK, peripheral clocks, and the fatal halt used during clock setup.
 */
#ifndef BOARD_CLOCK_H
#define BOARD_CLOCK_H

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Stop forever after a clock or regulator setup failure.
 *
 * Used before Error_Handler is meaningful, during the first RCC writes.
 */
void board_halt(void);

/**
 * @brief Configure HSI, PLL, 168 MHz SYSCLK, ADC/USB clocks, and CRS.
 *
 * The Arduino core calls this symbol. PF0/PF1 are GPIO, so there is no HSE.
 * SYSCLK is HSI 16 MHz * 21 / 2.
 */
void SystemClock_Config(void);

/**
 * @brief Enable GPIO, timer, ADC, USART, USB, and DMA clocks.
 */
void board_periph_clocks(void);

FOC_END_EXTERN_C

#endif
