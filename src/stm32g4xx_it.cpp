/**
 * @file stm32g4xx_it.cpp
 * @brief DMA IRQ forwarders and the TIM1 update wrapper.
 *
 * Vectors already exported by the Arduino core or the USB library are not redefined.
 */
#include "stm32g4xx_it.h"

#include "board.h"
#include "motion_control.h"



// Vectors the Arduino core or USB library already export are not redefined:
// TIM1_UP_TIM16, TIM1_BRK_TIM15, TIM1_TRG_COM_TIM17, TIM1_CC, TIM8_UP,
// TIM8_CC, TIM20_UP, TIM20_CC, TIM2, TIM3, TIM4, USB_HP, USB_LP, USBWakeUp,
// USART1.
// CubeMX only generates the DMA1 channel handlers below.

extern "C" void __real_TIM1_UP_TIM16_IRQHandler(void);

/**
 * @brief TIM1 update wrapper. Runs the sensorless step, then the core handler.
 */
extern "C" void __wrap_TIM1_UP_TIM16_IRQHandler(void) {
  if ((TIM1->SR & TIM_SR_UIF) != 0U && (TIM1->DIER & TIM_DIER_UIE) != 0U) {
    TIM1->SR = ~TIM_SR_UIF;
    motion_control_on_tim1_update();
  }
  __real_TIM1_UP_TIM16_IRQHandler();
}

extern "C" void DMA1_Channel1_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc1);
}

extern "C" void DMA1_Channel2_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc2);
}

extern "C" void DMA1_Channel3_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc3);
}

extern "C" void DMA1_Channel4_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc4);
}

extern "C" void DMA1_Channel5_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc5);
}
