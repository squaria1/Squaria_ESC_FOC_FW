/**
 * @file board_pwm.h
 * @brief Center-aligned 6-PWM timers and the TIM1 control interrupt.
 */
#ifndef BOARD_PWM_H
#define BOARD_PWM_H

#include "foc_compat.h"
#include "stm32g4xx_hal.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Hold gate inputs low, then hand them to TIM1, TIM8, and TIM20.
 *
 * OSSI keeps the pins low after the AF switch until MOE is set by a spin command.
 */
void board_pwm_attach_pins(void);

/**
 * @brief Program one advanced timer for center-aligned 6-PWM.
 * @param htim Timer handle. Not NULL. Instance is overwritten.
 * @param instance TIM1, TIM8, or TIM20.
 *
 * Dead time comes from kDeadTimeNs. A dead-time code of 0 is treated as a fault
 * because it would be shoot-through.
 */
void board_pwm_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance);

/**
 * @brief Start TIM5 as a free-running 32-bit counter.
 */
void board_tim5_init(void);

/**
 * @brief Start the TIM4 LED blink.
 */
/**
 * @brief TIM4 interrupt callback. Toggles the PD12 heartbeat LED.
 */
void board_tim4_led_callback(void);

/**
 * @brief Start the TIM4 LED blink.
 */
void board_tim4_init(void);

/**
 * @brief TIM1 update callback. Runs one sensorless step for every live motor.
 */
void board_tim1_control_callback(void);

/**
 * @brief Register the TIM1 update callback and restore the 6-PWM setup.
 *
 * HardwareTimer takes the update interrupt. This function then rewrites the
 * center-aligned PWM registers and reattaches the gate pins.
 */
void board_tim1_control_init(void);

/**
 * @brief Zero TIM1, TIM8, and TIM20 together and start them.
 *
 * Counters keep running with MOE clear so a stopped motor does not drift away
 * from the current sample.
 */
void board_pwm_align_counters(void);

FOC_END_EXTERN_C

#endif
