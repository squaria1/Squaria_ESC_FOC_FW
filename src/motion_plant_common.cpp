/**
 * @file motion_plant_common.cpp
 * @brief Pin binding and gate-enable helper shared by both plants.
 *
 * Timer setup, dead time, and pin alternate functions stay in board_pwm.cpp.
 * Both plants only turn MOE on and write compare values.
 */
#include "motion_plant.h"

#include <Arduino.h>
#include <stm32g4xx_ll_tim.h>

const MotorBinding kMotorBind[kMotorCount] = {
    {PA0, PA6, PB1, GPIO_PIN_13, TIM1},
    {PA1, PA7, PE14, GPIO_PIN_14, TIM8},
    {PE9, PE15, PE8, GPIO_PIN_15, TIM20},
};

void motion_plant_hold_outputs(TIM_HandleTypeDef *htim) {
  TIM_TypeDef *tim = htim->Instance;
  LL_TIM_CC_EnableChannel(tim, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N | LL_TIM_CHANNEL_CH2 |
                                   LL_TIM_CHANNEL_CH2N | LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
  LL_TIM_EnableCounter(tim);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF);
  tim->BDTR = (tim->BDTR & ~(TIM_BDTR_BKE | TIM_BDTR_BK2E)) | TIM_BDTR_MOE;
}
