/**
 * @file board.h
 * @brief Squaria FOC board constants and peripheral handles.
 *
 * STM32G474VBT6. Parameters match CubeMX_Pinout. No HSE/LSE: PF0/PF1 and
 * PC14/PC15 are GPIO. HSI 16 MHz * 21 / 2 = 168 MHz.
 *
 * This header is valid C. Arduino pin names are not used here; readers that
 * need PA0 include Arduino.h in the .cpp that switches on those pins.
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "board_adc.h"
#include "foc_compat.h"

/** @brief SYSCLK after SystemClock_Config, Hz. */
#define kSysClkHz (168000000UL)
/** @brief Center-aligned PWM and closed-loop ISR rate, Hz. */
#define kPwmHz (20000UL)
/**
 * @brief Advanced-timer ARR for kPwmHz.
 *
 * Center-aligned: f = f_tim / (2 * (ARR + 1)).
 */
#define kPwmArr ((kSysClkHz / (2UL * kPwmHz)) - 1UL)
/** @brief Gate dead time, ns. */
#define kDeadTimeNs (400UL)
/** @brief ADC kernel clock divider. 168 MHz / 4 = 42 MHz. */
#define kAdcClkDiv (4UL)

FOC_STATIC_ASSERT(kPwmHz >= 5000UL && kPwmHz <= 40000UL, "PWM frequency out of range");
FOC_STATIC_ASSERT(kPwmArr <= 65535UL, "PWM ARR does not fit in 16 bits");
FOC_STATIC_ASSERT(kSysClkHz / (2UL * (kPwmArr + 1UL)) == kPwmHz,
                  "kPwmHz is not an integer division of the timer clock");

FOC_BEGIN_EXTERN_C

/**
 * @brief Stop in Error_Handler when a HAL call did not return HAL_OK.
 * @param status HAL status to test.
 */
void board_hal_check(HAL_StatusTypeDef status);

/** @brief TIM1, motor 0 INH/INL. */
extern TIM_HandleTypeDef htim_mot0;
/** @brief TIM8, motor 1. */
extern TIM_HandleTypeDef htim_mot1;
/** @brief TIM20, motor 2. */
extern TIM_HandleTypeDef htim_mot2;
/** @brief TIM2, FS-iA6 CH1..CH4. Owned by the receiver capture timers. */
extern TIM_HandleTypeDef htim_rx;
/** @brief TIM3, FS-iA6 CH5..CH6. Owned by the receiver capture timers. */
extern TIM_HandleTypeDef htim_rx56;
/** @brief TIM5 free-running counter. */
extern TIM_HandleTypeDef htim5;
/** @brief ADC1 regular scan, motor 0 phase A and motor 1 phase A. */
extern ADC_HandleTypeDef hadc1;
/** @brief ADC2 regular scan, motor 0 phase B and motor 1 phase B. */
extern ADC_HandleTypeDef hadc2;
/** @brief ADC3 regular scan, motor 0 phase C and motor 2 phase A. */
extern ADC_HandleTypeDef hadc3;
/** @brief ADC4 regular scan, motor 1 phase C and motor 2 phase B. */
extern ADC_HandleTypeDef hadc4;
/** @brief ADC5 regular scan, motor 2 phase C and battery. */
extern ADC_HandleTypeDef hadc5;
/** @brief DMA channel for ADC1. */
extern DMA_HandleTypeDef hdma_adc1;
/** @brief DMA channel for ADC2. */
extern DMA_HandleTypeDef hdma_adc2;
/** @brief DMA channel for ADC3. */
extern DMA_HandleTypeDef hdma_adc3;
/** @brief DMA channel for ADC4. */
extern DMA_HandleTypeDef hdma_adc4;
/** @brief DMA channel for ADC5. */
extern DMA_HandleTypeDef hdma_adc5;
/** @brief USART1 handle. Not used as the debug console. */
extern UART_HandleTypeDef huart1;

/**
 * @brief ADC1 regular results.
 *
 * Rank 1 is PA0 IN1. Rank 2 is PA1 IN2.
 */
extern volatile uint16_t adc1_raw[2];
/**
 * @brief ADC2 regular results.
 *
 * Rank 1 is PA6 IN3. Rank 2 is PA7 IN4.
 */
extern volatile uint16_t adc2_raw[2];
/**
 * @brief ADC3 regular results.
 *
 * Rank 1 is PB1 IN1. Rank 2 is PE9 IN2.
 */
extern volatile uint16_t adc3_raw[2];
/**
 * @brief ADC4 regular results.
 *
 * Rank 1 is PE14 IN1. Rank 2 is PE15 IN2.
 */
extern volatile uint16_t adc4_raw[2];
/**
 * @brief ADC5 regular results.
 *
 * Rank 1 is PE8 IN6. Rank 2 is PD8 IN12, the battery divider.
 */
extern volatile uint16_t adc5_raw[2];

FOC_END_EXTERN_C

#endif
