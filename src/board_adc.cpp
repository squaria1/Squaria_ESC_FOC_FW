/**
 * @file board_adc.cpp
 * @brief ADC/DMA setup and the raw-count readers.
 *
 * Arduino pin names in board_adc_raw() are the remaining C++ dependency.
 */
#include "board_adc.h"
#include "board.h"
#include "board_gpio.h"
#include "board_pwm.h"

#include <Arduino.h>
#include <stm32_def.h>

static volatile uint32_t motor0_adc_sample_count;

/**
 * @brief Count ADC1 DMA completions for the telemetry rate estimate.
 * @param hadc ADC that finished. Only ADC1 is counted.
 */
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc == &hadc1) {
    ++motor0_adc_sample_count;
  }
}

void board_adc_configure(ADC_HandleTypeDef *hadc, ADC_TypeDef *instance, uint32_t conversions,
                     bool tim1_triggered) {
  hadc->Instance = instance;
  hadc->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  // 168 / 4 = 42 MHz
  hadc->Init.Resolution = ADC_RESOLUTION_12B;
  hadc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc->Init.GainCompensation = 0;
  hadc->Init.ScanConvMode = (conversions > 1U) ? ADC_SCAN_ENABLE : ADC_SCAN_DISABLE;
  hadc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc->Init.LowPowerAutoWait = DISABLE;
  hadc->Init.ContinuousConvMode = DISABLE;
  hadc->Init.NbrOfConversion = conversions;
  hadc->Init.DiscontinuousConvMode = DISABLE;
  hadc->Init.ExternalTrigConv = tim1_triggered ? ADC_EXTERNALTRIG_T1_TRGO : ADC_SOFTWARE_START;
  hadc->Init.ExternalTrigConvEdge =
      tim1_triggered ? ADC_EXTERNALTRIGCONVEDGE_RISING : ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc->Init.DMAContinuousRequests = tim1_triggered ? ENABLE : DISABLE;
  hadc->Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc->Init.OversamplingMode = DISABLE;
  board_hal_check(HAL_ADC_Init(hadc));
}

void board_adc_rank(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t rank, uint32_t sample) {
  ADC_ChannelConfTypeDef cfg = {};
  cfg.Channel = channel;
  cfg.Rank = rank;
  cfg.SamplingTime = sample;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset = 0;
  cfg.OffsetSign = ADC_OFFSET_SIGN_NEGATIVE;
  cfg.OffsetSaturation = DISABLE;
  board_hal_check(HAL_ADC_ConfigChannel(hadc, &cfg));
}

void board_adc_calibrate_one(ADC_HandleTypeDef *hadc) {
  board_hal_check(HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED));
}

bool board_adc_scan_once(ADC_HandleTypeDef *hadc, volatile uint16_t *dst, uint32_t count,
                          IRQn_Type dma_irq) {
  auto *buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(dst));
  if (HAL_ADC_Start_DMA(hadc, buffer, count) != HAL_OK) {
    return false;
  }

  const HAL_StatusTypeDef transfer =
      HAL_DMA_PollForTransfer(hadc->DMA_Handle, HAL_DMA_FULL_TRANSFER, 10U);
  if (transfer != HAL_OK) {
    __HAL_DMA_DISABLE(hadc->DMA_Handle);
    (void)HAL_ADC_Stop_DMA(hadc);
    HAL_NVIC_ClearPendingIRQ(dma_irq);
    return false;
  }

  const HAL_StatusTypeDef stop = HAL_ADC_Stop_DMA(hadc);
  HAL_NVIC_ClearPendingIRQ(dma_irq);
  return stop == HAL_OK;
}

void board_adc_gpio_init() {
  // Same pins as CubeMX HAL_ADC_MspInit. The Arduino core already defines
  // that function, so it cannot be overridden here.
  board_gpio_analog(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7);
  board_gpio_analog(GPIOB, GPIO_PIN_1);
  board_gpio_analog(GPIOE, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                         GPIO_PIN_14 | GPIO_PIN_15);
  board_gpio_analog(GPIOD, GPIO_PIN_8 | GPIO_PIN_9);
}

void board_adc_dma_link(ADC_HandleTypeDef *hadc, DMA_HandleTypeDef *hdma, DMA_Channel_TypeDef *channel,
                         uint32_t request, bool circular) {
  hdma->Instance = channel;
  hdma->Init.Request = request;
  hdma->Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma->Init.PeriphInc = DMA_PINC_DISABLE;
  hdma->Init.MemInc = DMA_MINC_ENABLE;
  hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma->Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma->Init.Mode = circular ? DMA_CIRCULAR : DMA_NORMAL;
  hdma->Init.Priority = DMA_PRIORITY_MEDIUM;
  board_hal_check(HAL_DMA_Init(hdma));
  __HAL_LINKDMA(hadc, DMA_Handle, *hdma);
}

void board_dma_polling_init() {
  HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel3_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel4_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel5_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel3_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel4_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel5_IRQn);
}

bool board_adc_scan() {
  // All five ADCs stream from TIM1. Do not restart DMA here.
  return true;
}

bool board_adc_start_motor0_sampling() {
  auto *adc1_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc1_raw));
  auto *adc2_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc2_raw));
  auto *adc3_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc3_raw));
  auto *adc4_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc4_raw));
  auto *adc5_buffer = reinterpret_cast<uint32_t *>(const_cast<uint16_t *>(adc5_raw));
  if (HAL_ADC_Start_DMA(&hadc1, adc1_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc2, adc2_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc3, adc3_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc4, adc4_buffer, 2) != HAL_OK ||
      HAL_ADC_Start_DMA(&hadc5, adc5_buffer, 2) != HAL_OK) {
    return false;
  }

  // One timebase for every motor. Counters keep running with MOE clear so a
  // stopped motor does not drift away from the current sample.
  board_pwm_align_counters();
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  return true;
}

uint32_t board_motor0_sample_count() {
  return motor0_adc_sample_count;
}

uint16_t board_adc_raw(int pin) {
  switch (pin) {
    case PA0:
      return adc1_raw[0];
    case PA1:
      return adc1_raw[1];
    case PA6:
      return adc2_raw[0];
    case PA7:
      return adc2_raw[1];
    case PB1:
      return adc3_raw[0];
    case PE9:
      return adc3_raw[1];
    case PE14:
      return adc4_raw[0];
    case PE15:
      return adc4_raw[1];
    case PE8:
      return adc5_raw[0];
    case PD8:
      return adc5_raw[1];
    default:
      return 0;
  }
}

float board_battery_voltage() {
  constexpr float kAdcReferenceV = 3.3f;
  constexpr float kDividerRatio = (220.0f + 30.0f) / 30.0f;
  return static_cast<float>(board_adc_raw(PD8)) * (kAdcReferenceV / 4096.0f) *
         kDividerRatio;
}
