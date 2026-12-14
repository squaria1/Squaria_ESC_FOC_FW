#pragma once

#include <stdint.h>

// Bind board timers/current-sense pins and initialize sensorless motor control.
// Gate outputs stay off until a USB spin command.
void motion_control_init();
void motion_control_loop();
void motion_control_arm(bool on);

// Called from TIM1_UP_TIM16_IRQHandler.
void motion_control_on_tim1_update();
void motion_control_on_pwm_control();
// Same path as the USB command `m <index> <rad/s>`, without printing every update.
// A zero speed stops that motor.
void motion_control_set_speed(int index, float rad_s);
// Zero speed keeps a motor that has already finished startup in closed loop,
// so the next non-zero command does not repeat the open-loop ramp.
void motion_control_hold_speed(int index, float rad_s);
void motion_control_stop(int index);
