/**
 * @file motion_plant_simplefoc.h
 * @brief SimpleFOC-typed helpers.
 *
 * This header is C++ only. It is the piece that cannot move to a .c file until
 * the plant is reimplemented without SimpleFOC. The C API is motion_plant.h.
 */
#ifndef MOTION_PLANT_SIMPLEFOC_H
#define MOTION_PLANT_SIMPLEFOC_H

#ifdef __cplusplus

#include <SimpleFOC.h>
#include <stm32g4xx_hal.h>

#include "stm32_mcu.h"

/**
 * @brief Point a 6-PWM driver at a timer that the board already configured.
 * @param driver SimpleFOC driver. Not NULL. init() is not called.
 * @param htim Advanced-timer handle shared by all six outputs. Not NULL.
 * @param hw Driver parameter block stored by the caller. Not NULL.
 *
 * Gate outputs stay off. voltage_power_supply is the nominal pack voltage.
 */
void motion_plant_bind_driver(BLDCDriver6PWM *driver, TIM_HandleTypeDef *htim, STM32DriverParams *hw);

/**
 * @brief Link a motor to its driver and inline current sense.
 * @param motor SimpleFOC motor. Not NULL.
 * @param driver Driver bound by motion_plant_bind_driver(). Not NULL.
 * @param sense Inline sense marked initialized. Not NULL.
 *
 * The controller is left in open-loop velocity. The sensorless ISR writes the
 * phase voltage itself and does not call motor.move().
 */
void motion_plant_bind_motor(BLDCMotor *motor, BLDCDriver6PWM *driver, InlineCurrentSense *sense);

#endif

#endif
