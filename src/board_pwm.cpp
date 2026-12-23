/**
 * @file board_pwm.cpp
 * @brief Center-aligned PWM and the TIM1 control interrupt.
 *
 * HardwareTimer is the C++ dependency. The timer register values are unchanged.
 */
#include "board_pwm.h"
#include "board.h"
#include "board_gpio.h"
#include "motion_control.h"

#include <HardwareTimer.h>
#include <stm32g4xx_ll_tim.h>
#include <stm32_def.h>

static HardwareTimer tim4Timer;
static HardwareTimer tim1Control;

void board_pwm_attach_pins() {
  // Hold the gate inputs low, then hand them to the timer. OSSI keeps them
  // low after the AF switch until MOE is set by a spin command.
  board_gpio_output(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_PIN_RESET);
  board_gpio_output(GPIOB, GPIO_PIN_6 | GPIO_PIN_9 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
              GPIO_PIN_RESET);
  board_gpio_output(GPIOC, GPIO_PIN_2 | GPIO_PIN_7 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12,
              GPIO_PIN_RESET);
  board_gpio_output(GPIOE, GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
  board_gpio_output(GPIOF, GPIO_PIN_2, GPIO_PIN_RESET);

  const uint32_t speed = GPIO_SPEED_FREQ_HIGH;
  board_gpio_af(GPIOB, GPIO_PIN_13 | GPIO_PIN_14, GPIO_AF6_TIM1, GPIO_NOPULL, speed);
  board_gpio_af(GPIOB, GPIO_PIN_15, GPIO_AF4_TIM1, GPIO_NOPULL, speed);
  board_gpio_af(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_AF6_TIM1, GPIO_NOPULL, speed);

  board_gpio_af(GPIOC, GPIO_PIN_7 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12, GPIO_AF4_TIM8,
          GPIO_NOPULL, speed);
  board_gpio_af(GPIOB, GPIO_PIN_6, GPIO_AF5_TIM8, GPIO_NOPULL, speed);
  board_gpio_af(GPIOB, GPIO_PIN_9, GPIO_AF10_TIM8, GPIO_NOPULL, speed);

  board_gpio_af(GPIOE, GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_AF6_TIM20, GPIO_NOPULL,
          speed);
  board_gpio_af(GPIOC, GPIO_PIN_2, GPIO_AF6_TIM20, GPIO_NOPULL, speed);
  board_gpio_af(GPIOF, GPIO_PIN_2, GPIO_AF2_TIM20, GPIO_NOPULL, speed);
}

void board_pwm_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance) {
  htim->Instance = instance;
  htim->Init.Prescaler = 0;
  htim->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim->Init.Period = kPwmArr;
  htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim->Init.RepetitionCounter = 1;
  htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  // HAL_TIM_PWM_Init enables the timer clock. HAL_TIM_Base_Init is not used:
  // the Arduino core MSP assumes a HardwareTimer object.
  board_hal_check(HAL_TIM_PWM_Init(htim));

  TIM_OC_InitTypeDef oc = {};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  board_hal_check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_1));
  board_hal_check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_2));
  board_hal_check(HAL_TIM_PWM_ConfigChannel(htim, &oc, TIM_CHANNEL_3));
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH1);
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH2);
  LL_TIM_OC_EnablePreload(htim->Instance, LL_TIM_CHANNEL_CH3);

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = (instance == TIM1) ? TIM_TRGO_UPDATE : TIM_TRGO_RESET;
  master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  board_hal_check(HAL_TIMEx_MasterConfigSynchronization(htim, &master));

  // 1000 ns at 168 MHz encodes to DTG 0x94. The LL helper returns 0 if the
  // requested time cannot be represented, which would be shoot-through.
  const uint32_t dead_time = __LL_TIM_CALC_DEADTIME(kSysClkHz, LL_TIM_CLOCKDIVISION_DIV1, kDeadTimeNs);
  if (dead_time == 0U) {
    Error_Handler();
  }

  TIM_BreakDeadTimeConfigTypeDef break_dt = {};
  break_dt.OffStateRunMode = TIM_OSSR_ENABLE;
  break_dt.OffStateIDLEMode = TIM_OSSI_ENABLE;
  break_dt.LockLevel = TIM_LOCKLEVEL_OFF;
  break_dt.DeadTime = dead_time;
  break_dt.BreakState = TIM_BREAK_DISABLE;
  break_dt.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  break_dt.BreakFilter = 0;
  break_dt.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  break_dt.Break2State = TIM_BREAK2_DISABLE;
  break_dt.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  break_dt.Break2Filter = 0;
  break_dt.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  break_dt.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  board_hal_check(HAL_TIMEx_ConfigBreakDeadTime(htim, &break_dt));
  htim->Instance->ARR = kPwmArr;
  __HAL_TIM_MOE_DISABLE(htim);
}

void board_tim5_init() {
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 0xFFFFFFFFUL;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  // Same register result as HAL_TIM_Base_Init without the Arduino MSP.
  TIM5->CR1 &= ~TIM_CR1_CEN;
  TIM_Base_SetConfig(TIM5, &htim5.Init);
  htim5.State = HAL_TIM_STATE_READY;

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  board_hal_check(HAL_TIMEx_MasterConfigSynchronization(&htim5, &master));
}

void board_tim4_led_callback() {
  HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);
}

void board_tim4_init() {
  tim4Timer.setup(TIM4);
  tim4Timer.setPrescaleFactor(2688);
  tim4Timer.setOverflow(62500);
  tim4Timer.setInterruptPriority(2, 0);
  tim4Timer.attachInterrupt(board_tim4_led_callback);
  tim4Timer.resume();
}

void board_tim1_control_callback() {
  motion_control_on_pwm_control();
}

void board_tim1_control_init() {
  tim1Control.setup(TIM1);
  tim1Control.setPrescaleFactor(1);
  tim1Control.setOverflow(kPwmArr + 1UL);
  tim1Control.attachInterrupt(board_tim1_control_callback);
  tim1Control.resume();

  // Restore the custom center-aligned 6-PWM setup after HardwareTimer owns
  // TIM1's update interrupt registration.
  board_pwm_timer_init(&htim_mot0, TIM1);
  board_pwm_attach_pins();
}

void board_pwm_align_counters() {
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  TIM20->CR1 &= ~TIM_CR1_CEN;
  TIM1->CNT = 0;
  TIM8->CNT = 0;
  TIM20->CNT = 0;
  TIM1->EGR = TIM_EGR_UG;
  TIM8->EGR = TIM_EGR_UG;
  TIM20->EGR = TIM_EGR_UG;
  TIM1->SR = ~TIM_SR_UIF;
  TIM8->SR = ~TIM_SR_UIF;
  TIM20->SR = ~TIM_SR_UIF;
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM8->CR1 |= TIM_CR1_CEN;
  TIM20->CR1 |= TIM_CR1_CEN;
}
