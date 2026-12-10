#pragma once

#include <stdint.h>

// Bind board timers/current-sense pins and initialize sensorless motor control.
// Gate outputs stay off until a USB spin command.
void motion_control_init();
void motion_control_loop();
void motion_control_arm(bool on);

// Called from TIM1_UP_TIM16_IRQHandler. Samples the FS-iA6 pulse inputs.
void motion_control_on_tim1_update();
void motion_control_on_pwm_control();
