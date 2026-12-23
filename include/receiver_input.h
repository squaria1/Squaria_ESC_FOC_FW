/**
 * @file receiver_input.h
 * @brief FS-iA6 50 Hz PWM capture and throttle mapping.
 *
 * Hardware input capture is on TIM2 (RX_CH1..RX_CH4) and TIM3 (RX_CH5..RX_CH6).
 */
#ifndef RECEIVER_INPUT_H
#define RECEIVER_INPUT_H

#include <stdbool.h>

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Start both-edge capture on RX_CH1..RX_CH6.
 *
 * Tick rate is 1 MHz. Capture pins are pulled down so an open input is not a
 * valid arm or throttle frame.
 */
void receiver_input_init(void);

/**
 * @brief Apply RX_CH3 to the armed motors.
 *
 * 5% duty is off and 10% duty is full speed. CH6 arms. CH5 selects one motor
 * or all three. A capture dropout shorter than the link-loss hold does not disarm.
 */
void receiver_input_poll(void);

/**
 * @brief Print one line of channel duty, pulse width, and arm state.
 */
void receiver_input_print(void);

/**
 * @brief High-time fraction of the latest valid frame.
 * @param channel Zero-based channel, 0..5.
 * @return Duty from 0 to 1, or 0 when the channel is invalid.
 */
float receiver_input_duty(int channel);

/**
 * @brief Report whether the latest frame is still inside the link timeout.
 * @param channel Zero-based channel, 0..5.
 * @return true when a valid frame arrived within the timeout.
 */
bool receiver_input_valid(int channel);

FOC_END_EXTERN_C

#endif
