/**
 * @file receiver_input.cpp
 * @brief FS-iA6 capture glue and throttle-to-speed mapping.
 *
 * HardwareTimer is the C++ dependency. The mapping functions are declared in
 * receiver_input_internal.h so a later HAL port can compile them as C.
 */
#include "receiver_input.h"
#include "receiver_input_internal.h"

#include "board.h"
#include "foc_text.h"
#include "motion_control.h"

#include <HardwareTimer.h>
#include <stm32g4xx_ll_gpio.h>

// Pinout: PD3 TIM2_CH1 RX_CH1, PD4 TIM2_CH2 RX_CH2, PD7 TIM2_CH3 RX_CH3,
// PD6 TIM2_CH4 RX_CH4, PB4 TIM3_CH1 RX_CH5, PB5 TIM3_CH2 RX_CH6.
static ReceiverChannelHardware channels[kChannelCount] = {
    {TIM2, GPIOD, GPIO_PIN_3, 0, 0, false, false},
    {TIM2, GPIOD, GPIO_PIN_4, 0, 0, false, false},
    {TIM2, GPIOD, GPIO_PIN_7, 0, 0, false, false},
    {TIM2, GPIOD, GPIO_PIN_6, 0, 0, false, false},
    {TIM3, GPIOB, GPIO_PIN_4, 0, 0, false, false},
    {TIM3, GPIOB, GPIO_PIN_5, 0, 0, false, false},
};

static volatile uint16_t published_high_us[kChannelCount];
static volatile uint16_t published_period_us[kChannelCount];
static volatile uint32_t published_frame_ms[kChannelCount];
static volatile uint8_t published_valid[kChannelCount];
static bool throttle_engaged = false;
static bool throttle_average_seeded = false;
static float throttle_duty_average = 0.0f;
static float throttle_held_rad_s = 0.0f;
static uint32_t throttle_frame_ms = 0;
static bool motors_armed = false;
static bool was_armed = false;
static bool three_motor_mode = false;
static bool arm_link_seen = false;
static uint32_t arm_invalid_since_ms = 0;
static uint32_t mode_invalid_since_ms = 0;

uint32_t receiver_elapsed_ticks(const TIM_TypeDef *tim, uint32_t now, uint32_t then) {
  if (tim == TIM2) {
    return now - then;
  }
  return static_cast<uint16_t>(now - then);
}

void receiver_publish_frame(int index, uint32_t high_us, uint32_t period_us) {
  if (high_us < kMinimumPulseUs || high_us >= period_us || period_us < kMinimumPeriodUs ||
      period_us > kMaximumPeriodUs) {
    channels[index].have_high = false;
    return;
  }
  published_high_us[index] = static_cast<uint16_t>(high_us);
  published_period_us[index] = static_cast<uint16_t>(period_us);
  published_frame_ms[index] = HAL_GetTick();
  published_valid[index] = 1U;
}

void receiver_on_capture(int index, uint32_t stamp, bool pin_high, bool overcapture) {
  ReceiverChannelHardware *channel = &channels[index];
  if (overcapture) {
    channel->have_rise = false;
    channel->have_high = false;
    return;
  }
  if (pin_high) {
    if (channel->have_rise && channel->have_high) {
      receiver_publish_frame(index, channel->high_us, receiver_elapsed_ticks(channel->tim, stamp, channel->rise_tick));
    }
    channel->rise_tick = stamp;
    channel->have_rise = true;
    channel->have_high = false;
    return;
  }
  if (!channel->have_rise) {
    return;
  }
  channel->high_us = receiver_elapsed_ticks(channel->tim, stamp, channel->rise_tick);
  channel->have_high = true;
}

static HardwareTimer rx_tim2;
static HardwareTimer rx_tim3;

/**
 * @brief Read a capture/compare register in timer ticks.
 * @param timer Capture timer.
 * @param channel HardwareTimer channel, 1..4.
 * @return CCR value. Does not call HardwareTimer::getCaptureCompare(), whose
 *         microsecond case is compiled with a double literal.
 */
static uint32_t receiver_capture_ticks(HardwareTimer *timer, uint32_t channel) {
  TIM_TypeDef *instance = timer->getHandle()->Instance;
  switch (channel) {
    case 1U:
      return LL_TIM_OC_GetCompareCH1(instance);
    case 2U:
      return LL_TIM_OC_GetCompareCH2(instance);
    case 3U:
      return LL_TIM_OC_GetCompareCH3(instance);
    case 4U:
      return LL_TIM_OC_GetCompareCH4(instance);
    default:
      return 0U;
  }
}

void receiver_handle_edge(int index, HardwareTimer *timer, uint32_t channel) {
  const uint32_t stamp = receiver_capture_ticks(timer, channel);
  const bool pin_high = (channels[index].port->IDR & channels[index].pin) != 0U;
  receiver_on_capture(index, stamp, pin_high, false);
}

void receiver_on_rx_ch1(void) { receiver_handle_edge(0, &rx_tim2, 1); }
void receiver_on_rx_ch2(void) { receiver_handle_edge(1, &rx_tim2, 2); }
void receiver_on_rx_ch3(void) { receiver_handle_edge(2, &rx_tim2, 3); }
void receiver_on_rx_ch4(void) { receiver_handle_edge(3, &rx_tim2, 4); }
void receiver_on_rx_ch5(void) { receiver_handle_edge(4, &rx_tim3, 1); }
void receiver_on_rx_ch6(void) { receiver_handle_edge(5, &rx_tim3, 2); }

void receiver_start_capture(HardwareTimer *timer, TIM_TypeDef *instance, uint32_t overflow) {
  timer->setup(instance);
  timer->setInterruptPriority(kCaptureIrqPriority, 0);
  const uint32_t prescaler = timer->getTimerClkFreq() / kCaptureTickHz;
  timer->setPrescaleFactor(prescaler == 0U ? 1U : prescaler);
  timer->setOverflow(overflow, TICK_FORMAT);
}

void receiver_input_init() {
  receiver_start_capture(&rx_tim2, TIM2, 0xFFFFFFFFUL);
  receiver_start_capture(&rx_tim3, TIM3, 0x10000UL);
  // Channel number must match the pinout timer channel, or setup traps.
  rx_tim2.setMode(1, TIMER_INPUT_CAPTURE_BOTHEDGE, PD3, FILTER_CKINT_N8);
  rx_tim2.setMode(2, TIMER_INPUT_CAPTURE_BOTHEDGE, PD4, FILTER_CKINT_N8);
  rx_tim2.setMode(3, TIMER_INPUT_CAPTURE_BOTHEDGE, PD7, FILTER_CKINT_N8);
  rx_tim2.setMode(4, TIMER_INPUT_CAPTURE_BOTHEDGE, PD6, FILTER_CKINT_N8);
  rx_tim3.setMode(1, TIMER_INPUT_CAPTURE_BOTHEDGE, PB4, FILTER_CKINT_N8);
  rx_tim3.setMode(2, TIMER_INPUT_CAPTURE_BOTHEDGE, PB5, FILTER_CKINT_N8);
  LL_GPIO_SetPinPull(GPIOD, LL_GPIO_PIN_3 | LL_GPIO_PIN_4 | LL_GPIO_PIN_6 | LL_GPIO_PIN_7,
                     LL_GPIO_PULL_DOWN);
  LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_4 | LL_GPIO_PIN_5, LL_GPIO_PULL_DOWN);
  rx_tim2.attachInterrupt(1, receiver_on_rx_ch1);
  rx_tim2.attachInterrupt(2, receiver_on_rx_ch2);
  rx_tim2.attachInterrupt(3, receiver_on_rx_ch3);
  rx_tim2.attachInterrupt(4, receiver_on_rx_ch4);
  rx_tim3.attachInterrupt(1, receiver_on_rx_ch5);
  rx_tim3.attachInterrupt(2, receiver_on_rx_ch6);
  rx_tim2.resume();
  rx_tim3.resume();
}

bool receiver_input_valid(int channel) {
  if (channel < 0 || channel >= kChannelCount || published_valid[channel] == 0U) {
    return false;
  }
  return static_cast<uint32_t>(HAL_GetTick() - published_frame_ms[channel]) <= kLinkTimeoutMs;
}

float receiver_input_duty(int channel) {
  if (!receiver_input_valid(channel) || published_period_us[channel] == 0U) {
    return 0.0f;
  }
  return static_cast<float>(published_high_us[channel]) /
         static_cast<float>(published_period_us[channel]);
}

float receiver_averaged_throttle_duty(void) {
  if (!receiver_input_valid(kThrottleChannel)) {
    throttle_average_seeded = false;
    return 0.0f;
  }
  const uint32_t frame_ms = published_frame_ms[kThrottleChannel];
  const float duty = receiver_input_duty(kThrottleChannel);
  if (!throttle_average_seeded || frame_ms != throttle_frame_ms) {
    if (!throttle_average_seeded) {
      throttle_duty_average = duty;
      throttle_average_seeded = true;
    } else {
      throttle_duty_average +=
          (duty - throttle_duty_average) / kThrottleAverageFrames;
    }
    throttle_frame_ms = frame_ms;
  }
  return throttle_duty_average;
}

float receiver_speed_from_duty(float duty) {
  if (duty <= kOffDuty) {
    return 0.0f;
  }
  if (duty >= kFullDuty) {
    return kFullSpeedRadS;
  }
  return (duty - kOffDuty) / (kFullDuty - kOffDuty) * kFullSpeedRadS;
}

bool receiver_switch_high(int channel, bool previous) {
  if (!receiver_input_valid(channel)) {
    return previous;
  }
  const float duty = receiver_input_duty(channel);
  if (duty >= kSwitchOnDuty) {
    return true;
  }
  if (duty <= kSwitchOffDuty) {
    return false;
  }
  return previous;
}

void receiver_input_poll() {
  const uint32_t now = HAL_GetTick();
  const bool arm_valid = receiver_input_valid(kArmChannel);
  if (arm_valid) {
    arm_link_seen = true;
    arm_invalid_since_ms = 0;
    motors_armed = receiver_switch_high(kArmChannel, motors_armed);
  } else if (arm_link_seen && motors_armed) {
    if (arm_invalid_since_ms == 0U) {
      arm_invalid_since_ms = now == 0U ? 1U : now;
    } else if (static_cast<uint32_t>(now - arm_invalid_since_ms) >= kLinkLossHoldMs) {
      motors_armed = false;
    }
  } else if (!arm_link_seen) {
    motors_armed = false;
  }
  if (!motors_armed) {
    if (was_armed) {
      motion_control_arm(false);
      was_armed = false;
    }
    three_motor_mode = false;
    mode_invalid_since_ms = 0;
    throttle_average_seeded = false;
    throttle_held_rad_s = 0.0f;
    return;
  }
  was_armed = true;

  if (receiver_input_valid(kModeChannel)) {
    mode_invalid_since_ms = 0;
    three_motor_mode = receiver_switch_high(kModeChannel, three_motor_mode);
  } else if (three_motor_mode) {
    if (mode_invalid_since_ms == 0U) {
      mode_invalid_since_ms = now == 0U ? 1U : now;
    } else if (static_cast<uint32_t>(now - mode_invalid_since_ms) >= kLinkLossHoldMs) {
      three_motor_mode = false;
    }
  }
  float speed = 0.0f;
  if (receiver_input_valid(kThrottleChannel)) {
    const float duty = receiver_averaged_throttle_duty();
    if (throttle_engaged) {
      if (duty <= kOffDuty) {
        throttle_engaged = false;
      }
    } else if (duty >= kThrottleStartDuty) {
      throttle_engaged = true;
    }
    if (!throttle_engaged) {
      throttle_held_rad_s = 0.0f;
    } else {
      const float filtered = receiver_speed_from_duty(duty);
      const float delta = filtered - throttle_held_rad_s;
      if (delta >= kThrottleCommandHoldRadS || delta <= -kThrottleCommandHoldRadS) {
        throttle_held_rad_s = filtered;
      }
      speed = throttle_held_rad_s;
    }
  } else {
    throttle_engaged = false;
    throttle_held_rad_s = 0.0f;
  }
  const int commanded = three_motor_mode ? kMotorCount : 1;
  for (int index = 0; index < kMotorCount; ++index) {
    if (index < commanded) {
      motion_control_hold_speed(index, speed);
    } else {
      motion_control_stop(index);
    }
  }
}

void receiver_input_print() {
  foc_printf("rx");
  for (int channel = 0; channel < kChannelCount; ++channel) {
    if (!receiver_input_valid(channel)) {
      foc_printf("  CH%u ----", (unsigned)(channel + 1));
      continue;
    }
    foc_printf("  CH%u %5.2f%% %u/%u us", (unsigned)(channel + 1), receiver_input_duty(channel) * 100.0f,
               published_high_us[channel], published_period_us[channel]);
  }
  foc_printf("  %s  %s\r\n", motors_armed ? "armed" : "safe", three_motor_mode ? "motors 3" : "motors 1");
}
