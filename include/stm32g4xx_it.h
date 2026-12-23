/**
 * @file stm32g4xx_it.h
 * @brief DMA IRQ prototypes that the Arduino core does not already export.
 *
 * TIM1_UP_TIM16 is wrapped in the .cpp file. It is not declared here because
 * the linker --wrap symbol is the entry point.
 */
#ifndef STM32G4XX_IT_H
#define STM32G4XX_IT_H

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/** @brief ADC1 DMA complete. Forwards to HAL_DMA_IRQHandler. */
void DMA1_Channel1_IRQHandler(void);
/** @brief ADC2 DMA complete. Forwards to HAL_DMA_IRQHandler. */
void DMA1_Channel2_IRQHandler(void);
/** @brief ADC3 DMA complete. Forwards to HAL_DMA_IRQHandler. */
void DMA1_Channel3_IRQHandler(void);
/** @brief ADC4 DMA complete. Forwards to HAL_DMA_IRQHandler. */
void DMA1_Channel4_IRQHandler(void);
/** @brief ADC5 DMA complete. Forwards to HAL_DMA_IRQHandler. */
void DMA1_Channel5_IRQHandler(void);

FOC_END_EXTERN_C

#endif
