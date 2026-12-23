/**
 * @file motion_control.h
 * @brief Public motor-control API used by setup, the receiver, and the PWM ISR.
 */
#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include <stdbool.h>

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Bind the plant, wait, calibrate current offsets, and print the banner.
 *
 * Gate outputs stay off until a USB or receiver command starts a motor.
 */
void motion_control_init(void);

/**
 * @brief Service battery-offset latch, USB commands, and CSV telemetry.
 *
 * Not called from the PWM ISR.
 */
void motion_control_loop(void);

/**
 * @brief Enable or disable every motor gate according to the stored targets.
 * @param on false stops every motor and clears armed. true starts motors whose
 *        target is non-zero and whose emergency latch is clear.
 *
 * A zero target on an already-live motor is an idle hold, not a gate-off.
 * Only motion_control_arm(false) and motion_control_stop() turn the gates off.
 */
void motion_control_arm(bool on);

/**
 * @brief TIM1 update hook.
 *
 * The control step runs from the HardwareTimer update callback, not from this
 * wrapper. The symbol is kept because the vector wrapper still calls it.
 */
void motion_control_on_tim1_update(void);

/**
 * @brief Run one sensorless step for every live motor.
 *
 * Called from the TIM1 update interrupt at the PWM rate.
 */
void motion_control_on_pwm_control(void);

/**
 * @brief Set one motor's speed and arm it.
 * @param index Motor index, 0..2. Ignored when out of range.
 * @param rad_s Mechanical command, rad/s. Zero stops that motor's run request
 *        and arms, which turns a zero-target live motor into an idle hold.
 *
 * Same path as the USB command `m <index> <rad/s>`, without printing every update.
 */
void motion_control_set_speed(int index, float rad_s);

/**
 * @brief Update a speed without repeating startup when the motor is already live.
 * @param index Motor index, 0..2. Ignored when out of range or emergency-stopped.
 * @param rad_s Mechanical command, rad/s.
 *
 * Zero speed keeps a motor that has already finished startup in closed loop,
 * so the next non-zero command does not repeat the open-loop ramp.
 */
void motion_control_hold_speed(int index, float rad_s);

/**
 * @brief Turn one motor's gates off and clear its target.
 * @param index Motor index, 0..2. Ignored when that motor is already stopped.
 */
void motion_control_stop(int index);

FOC_END_EXTERN_C

#endif
