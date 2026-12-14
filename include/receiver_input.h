#pragma once

#include <stdint.h>

// FS-iA6 50 Hz PWM on RX_CH1..RX_CH6. Hardware input capture on TIM2 and TIM3.
void receiver_input_init();
// Applies RX_CH3 to motor 0. 5% duty is off, 10% duty is full speed.
void receiver_input_poll();
void receiver_input_print();
float receiver_input_duty(int channel);
bool receiver_input_valid(int channel);
