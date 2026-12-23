/**
 * @file receiver_input_internal.h
 * @brief Receiver capture helpers shared inside the receiver module.
 *
 * HardwareTimer callbacks stay in receiver_input.cpp. Their signatures use the
 * C++ HardwareTimer type. A pure-C port replaces those callbacks with HAL
 * input-capture IRQ handlers and keeps the functions declared here.
 */
#ifndef RECEIVER_INPUT_INTERNAL_H
#define RECEIVER_INPUT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_compat.h"
#include "foc_config.h"
#include "stm32g4xx_hal.h"

/** @brief Number of FS-iA6 PWM channels captured. */
#define kChannelCount 6
/** @brief Throttle channel index. RX_CH3, zero-based. */
#define kThrottleChannel 2
/** @brief Mode switch channel index. RX_CH5. */
#define kModeChannel 4
/** @brief Arm switch channel index. RX_CH6. */
#define kArmChannel 5
/** @brief Duty at or below this is throttle off. */
#define kOffDuty (0.05f)
/** @brief Duty that leaves the off detent and starts commanding speed. */
#define kThrottleStartDuty (0.055f)
/** @brief Duty treated as full stick. */
#define kFullDuty (0.10f)
/** @brief Mechanical speed at full stick, rad/s. */
#define kFullSpeedRadS (300.0f)
/** @brief Switch duty at or below this is the low endpoint. */
#define kSwitchOffDuty (0.070f)
/** @brief Switch duty at or above this is the high endpoint. */
#define kSwitchOnDuty (0.080f)
/** @brief Input-capture tick rate, Hz. */
#define kCaptureTickHz (1000000UL)
/** @brief Shortest accepted high pulse, us. */
#define kMinimumPulseUs 200
/** @brief Shortest accepted frame period, us. */
#define kMinimumPeriodUs 16000
/** @brief Longest accepted frame period, us. */
#define kMaximumPeriodUs 24000
/** @brief Frame age that makes a channel invalid, ms. */
#define kLinkTimeoutMs 80
/**
 * @brief How long a missing arm frame can last before disarm.
 *
 * A stall current spike can corrupt capture for longer than one link timeout.
 * That must not disarm every motor. An explicit CH6 low still disarms on the
 * next valid frame.
 */
#define kLinkLossHoldMs 1500
/** @brief Capture IRQ priority. Kept below the PWM control interrupt. */
#define kCaptureIrqPriority 15
/** @brief Number of new frames in the throttle average. */
#define kThrottleAverageFrames (10.0f)
/** @brief Ignore stick changes smaller than this, rad/s. */
#define kThrottleCommandHoldRadS (0.5f)

/**
 * @brief Edge-capture scratch for one receiver channel.
 */
typedef struct ReceiverChannelHardware {
  TIM_TypeDef *tim;      /**< Capture timer. */
  GPIO_TypeDef *port;    /**< Pin port read after the edge. */
  uint16_t pin;          /**< Pin mask. */
  uint32_t rise_tick;    /**< Timer stamp of the last rising edge. */
  uint32_t high_us;      /**< Measured high time, us. */
  bool have_rise;        /**< A rising edge has been seen this frame. */
  bool have_high;        /**< A falling edge has completed the high time. */
} ReceiverChannelHardware;

FOC_BEGIN_EXTERN_C

/**
 * @brief Ticks from then to now on the channel timer.
 * @param tim TIM2 is 32-bit. Any other timer is treated as 16-bit.
 * @param now Capture stamp.
 * @param then Previous stamp.
 * @return Elapsed ticks.
 */
uint32_t receiver_elapsed_ticks(const TIM_TypeDef *tim, uint32_t now, uint32_t then);

/**
 * @brief Publish one high/period pair when it looks like a 50 Hz servo frame.
 * @param index Channel index, 0..5.
 * @param high_us High time in microseconds.
 * @param period_us Frame period in microseconds.
 */
void receiver_publish_frame(int index, uint32_t high_us, uint32_t period_us);

/**
 * @brief Update one channel from a both-edge capture.
 * @param index Channel index, 0..5.
 * @param stamp Timer capture compare value.
 * @param pin_high true when the pin is high after the edge.
 * @param overcapture true to drop the partial pulse.
 */
void receiver_on_capture(int index, uint32_t stamp, bool pin_high, bool overcapture);

/**
 * @brief Averaged throttle duty, updated once per new frame.
 * @return Filtered duty, or 0 when the throttle channel is invalid.
 */
float receiver_averaged_throttle_duty(void);

/**
 * @brief Map a 5%..10% pulse to 0..full mechanical speed.
 * @param duty High-time fraction.
 * @return Speed in rad/s.
 */
float receiver_speed_from_duty(float duty);

/**
 * @brief Hysteresis read of a two-position switch channel.
 * @param channel Channel index.
 * @param previous Last accepted state, returned in the deadband or when invalid.
 * @return true when the switch is in the high endpoint.
 */
bool receiver_switch_high(int channel, bool previous);

FOC_END_EXTERN_C

#ifdef __cplusplus
#include <HardwareTimer.h>

/**
 * @brief Read one HardwareTimer capture channel and update that receiver channel.
 * @param index Channel index, 0..5.
 * @param timer Capture timer that owns the channel. Not NULL.
 * @param channel Timer channel number, 1-based.
 */
void receiver_handle_edge(int index, HardwareTimer *timer, uint32_t channel);

/** @brief TIM2 CH1 edge. RX_CH1. */
void receiver_on_rx_ch1(void);
/** @brief TIM2 CH2 edge. RX_CH2. */
void receiver_on_rx_ch2(void);
/** @brief TIM2 CH3 edge. RX_CH3, throttle. */
void receiver_on_rx_ch3(void);
/** @brief TIM2 CH4 edge. RX_CH4. */
void receiver_on_rx_ch4(void);
/** @brief TIM3 CH1 edge. RX_CH5, mode. */
void receiver_on_rx_ch5(void);
/** @brief TIM3 CH2 edge. RX_CH6, arm. */
void receiver_on_rx_ch6(void);

/**
 * @brief Program a HardwareTimer for both-edge input capture.
 * @param timer Timer object. Not NULL.
 * @param instance TIM2 or TIM3.
 * @param overflow Counter period in ticks.
 */
void receiver_start_capture(HardwareTimer *timer, TIM_TypeDef *instance, uint32_t overflow);
#endif

#endif
