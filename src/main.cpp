/**
 * @file main.cpp
 * @brief Arduino setup and loop. Board bring-up is in the board_* modules.
 */
#include "board.h"
#include "board_adc.h"
#include "board_clock.h"
#include "board_debug.h"
#include "board_gpio.h"
#include "board_pwm.h"
#include "board_usb.h"
#include "motion_control.h"
#include "receiver_input.h"

#include <Arduino.h>
#include <stdio.h>
#include <stm32_def.h>

void setup() {
  HAL_PWREx_DisableUCPDDeadBattery();
  board_periph_clocks();
  board_gpio_init();
  board_adc_gpio_init();
  board_dma_polling_init();

  board_adc_configure(&hadc1, ADC1, 2, true);
  board_adc_dma_link(&hadc1, &hdma_adc1, DMA1_Channel1, DMA_REQUEST_ADC1, true);
  ADC_MultiModeTypeDef multimode = {};
  multimode.Mode = ADC_MODE_INDEPENDENT;
  board_hal_check(HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode));
  board_adc_rank(&hadc1, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  board_adc_rank(&hadc1, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  board_pwm_timer_init(&htim_mot0, TIM1);
  board_pwm_timer_init(&htim_mot1, TIM8);
  board_pwm_timer_init(&htim_mot2, TIM20);
  board_pwm_attach_pins();
  board_tim1_control_init();

  board_adc_configure(&hadc2, ADC2, 2, true);
  board_adc_dma_link(&hadc2, &hdma_adc2, DMA1_Channel2, DMA_REQUEST_ADC2, true);
  board_adc_rank(&hadc2, ADC_CHANNEL_3, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  board_adc_rank(&hadc2, ADC_CHANNEL_4, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  board_adc_configure(&hadc3, ADC3, 2, true);
  board_adc_dma_link(&hadc3, &hdma_adc3, DMA1_Channel3, DMA_REQUEST_ADC3, true);
  board_hal_check(HAL_ADCEx_MultiModeConfigChannel(&hadc3, &multimode));
  board_adc_rank(&hadc3, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  board_adc_rank(&hadc3, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  board_adc_configure(&hadc4, ADC4, 2, true);
  board_adc_dma_link(&hadc4, &hdma_adc4, DMA1_Channel4, DMA_REQUEST_ADC4, true);
  board_adc_rank(&hadc4, ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  board_adc_rank(&hadc4, ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_47CYCLES_5);

  board_adc_configure(&hadc5, ADC5, 2, true);
  board_adc_dma_link(&hadc5, &hdma_adc5, DMA1_Channel5, DMA_REQUEST_ADC5, true);
  board_adc_rank(&hadc5, ADC_CHANNEL_6, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_47CYCLES_5);
  board_adc_rank(&hadc5, ADC_CHANNEL_12, ADC_REGULAR_RANK_2, ADC_SAMPLETIME_640CYCLES_5);

  receiver_input_init();
  board_tim4_init();
  board_tim5_init();
  board_usart1_init();

  board_adc_calibrate_one(&hadc1);
  board_adc_calibrate_one(&hadc2);
  board_adc_calibrate_one(&hadc3);
  board_adc_calibrate_one(&hadc4);
  board_adc_calibrate_one(&hadc5);
  if (!board_adc_start_motor0_sampling()) {
    Error_Handler();
  }

  // An SWD reset does not look like a USB unplug, so Linux keeps the old CDC
  // device and the port stays dead. Force a disconnect the host can see,
  // then boot once more into a clean enumeration.
  board_usb_disconnect_for_host();
  // CDC full-speed ignores this baud for throughput. Plot rate is `rate`.
  Serial.begin(2000000);
  const uint32_t usb_wait_start = millis();
  while (!Serial && static_cast<uint32_t>(millis() - usb_wait_start) < 1500U) {
  }

  board_swo_init();
  motion_control_init();
  printf("\r\nSquaria FOC G474VB  SYSCLK %lu Hz\r\n"
         "PWM %lu Hz center-aligned  deadtime %lu ns  gates OFF\r\n",
         static_cast<unsigned long>(HAL_RCC_GetSysClockFreq()),
         static_cast<unsigned long>(kPwmHz), static_cast<unsigned long>(kDeadTimeNs));
}

void loop() {
  receiver_input_poll();
  motion_control_loop();
}
