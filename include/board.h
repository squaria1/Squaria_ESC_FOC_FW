#pragma once

#include <Arduino.h>

// Squaria FOC board, STM32G474VBT6. Parameters match CubeMX_Pinout.
// No HSE/LSE: PF0/PF1 and PC14/PC15 are GPIO. HSI 16 MHz * 21 / 2 = 168 MHz.
static constexpr uint32_t kSysClkHz = 168000000UL;
// One knob for every motor. TIM1, TIM8 and TIM20 use this switching frequency,
// and the closed-loop ISR runs once per period. Lower it if three motors do
// not fit in the period. Center-aligned: f = f_tim / (2 * (ARR + 1)).
static constexpr uint32_t kPwmHz = 20000UL;
static constexpr uint32_t kPwmArr = (kSysClkHz / (2UL * kPwmHz)) - 1UL;
static constexpr uint32_t kDeadTimeNs = 1000UL;
static constexpr uint32_t kAdcClkDiv = 4UL;

static_assert(kPwmHz >= 5000UL && kPwmHz <= 40000UL, "PWM frequency out of range");
static_assert(kPwmArr <= 65535UL, "PWM ARR does not fit in 16 bits");
static_assert(kSysClkHz / (2UL * (kPwmArr + 1UL)) == kPwmHz, "kPwmHz is not an integer division of the timer clock");

// CubeMX sequences one regular rank per ADC. The other analog pins are GPIO
// analog only and are not in a sequencer rank.
extern TIM_HandleTypeDef htim_mot0;  // TIM1
extern TIM_HandleTypeDef htim_mot1;  // TIM8
extern TIM_HandleTypeDef htim_mot2;  // TIM20
extern TIM_HandleTypeDef htim_rx;    // TIM2
extern TIM_HandleTypeDef htim_rx56;  // TIM3
extern TIM_HandleTypeDef htim5;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern ADC_HandleTypeDef hadc4;
extern ADC_HandleTypeDef hadc5;
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_adc2;
extern DMA_HandleTypeDef hdma_adc3;
extern DMA_HandleTypeDef hdma_adc4;
extern DMA_HandleTypeDef hdma_adc5;
extern UART_HandleTypeDef huart1;

// Current-sense ranks and the battery-voltage rank used by motion_control.cpp.
// ADC1: PA0 IN1, PA1 IN2
// ADC2: PA6 IN3, PA7 IN4
// ADC3: PB1 IN1, PE9 IN2
// ADC4: PE14 IN1, PE15 IN2
// ADC5: PE8 IN6, PD8 IN12 (V_BATT)
extern volatile uint16_t adc1_raw[2];
extern volatile uint16_t adc2_raw[2];
extern volatile uint16_t adc3_raw[2];
extern volatile uint16_t adc4_raw[2];
extern volatile uint16_t adc5_raw[2];

bool board_adc_scan();
bool board_adc_start_motor0_sampling();
uint32_t board_motor0_sample_count();
uint16_t board_adc_raw(int pin);
float board_battery_voltage();
