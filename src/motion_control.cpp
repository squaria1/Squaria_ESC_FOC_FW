#include "motion_control.h"

#include "board.h"

#include <SimpleFOC.h>
#include <stm32g4xx_ll_tim.h>

#include <cstring>
#include <cmath>
#include <cstdio>

#include "stm32_mcu.h"

static constexpr int kMotorCount = 3;
static constexpr int kMotor0Index = 0;
static constexpr int kMotor1Index = 1;
static constexpr int kMotor2Index = 2;
static constexpr int kPhaseCount = 3;
static constexpr int kPhaseAIndex = 0;
static constexpr int kPhaseBIndex = 1;
static constexpr int kPhaseCIndex = 2;
static constexpr int kReceiverChannelCount = 6;
static constexpr int kPwmOutputCount = 6;
static constexpr int kMotorTimerCount = 1;
static constexpr int kPwmPhaseAHighIndex = 0;
static constexpr int kPwmPhaseALowIndex = 1;
static constexpr int kPwmPhaseBHighIndex = 2;
static constexpr int kPwmPhaseBLowIndex = 3;
static constexpr int kPwmPhaseCHighIndex = 4;
static constexpr int kPwmPhaseCLowIndex = 5;
static constexpr uint8_t kTimerChannelA = 1;
static constexpr uint8_t kTimerChannelB = 2;
static constexpr uint8_t kTimerChannelC = 3;
static constexpr uint8_t kFastCaptureRingSize = 8;
static constexpr uint8_t kFastCaptureRingMask =
    static_cast<uint8_t>(kFastCaptureRingSize - 1U);
static constexpr uint8_t kFastCaptureMotorIndex = kMotor0Index;
static constexpr uint8_t kFastCaptureLeadingEmptyColumns = 54;
static constexpr size_t kTelemetryBufferCapacity = 768;
static constexpr size_t kUsbCommandBufferCapacity = 48;
static constexpr size_t kMaximumUsbCommandLength = kUsbCommandBufferCapacity - 1U;
static constexpr uint16_t kDefaultCaptureDecimation = 20;
static constexpr uint16_t kMinimumTelemetryRateHz = 5;
static constexpr uint16_t kMaximumTelemetryRateHz = 1000;
static constexpr uint16_t kDefaultTelemetryRateHz = 200;
static constexpr uint16_t kMinimumCaptureDecimation = 1;
static constexpr uint16_t kMaximumCaptureDecimation = 200;
static constexpr uint16_t kMinimumCaptureSamples = 1;
static constexpr uint16_t kMaximumCaptureSamples = 400;
static constexpr uint16_t kMinimumReceiverPulseWidthUs = 800;
static constexpr uint16_t kMaximumReceiverPulseWidthUs = 2200;
static constexpr uint32_t kCurrentCalibrationSampleDelayUs = 50;
static constexpr uint32_t kInitializationNopCount = 1000000UL;
static constexpr uint32_t kSlowTelemetryUpdatePeriodMs = 200;
static constexpr uint32_t kMillisecondsPerSecond = 1000;
static constexpr uint32_t kMicrosecondsPerSecond = 1000000UL;
static constexpr int kCurrentCalibrationSampleCount = 16;
static constexpr float kAdcReferenceVoltageV = 3.3f;
static constexpr float kAdcResolutionCounts = 4096.0f;
static constexpr float kSecondsPerNanosecond = 1.0e-9f;
static constexpr double kSecondsPerMicrosecond = 1.0e-6;
static constexpr float kRadiansPerRevolution = 6.2831853071795864769f;
static constexpr float kSqrtThree = 1.73205080757f;
static constexpr float kMinimumCalibrationBatteryVoltageV = 10.0f;
static constexpr float kCommandDeadbandRadS = 0.05f;
static constexpr float kSpeedChangeThresholdRadS = 5.0f;
static constexpr float kSpeedSettledToleranceRadS = 5.0f;
static constexpr float kAccelerationHoldCurrentA = 6.0f;
static constexpr float kBemfSpeedEstimateThresholdV = 0.08f;
static constexpr float kMechanicalVelocityPreviousSampleWeight = 0.995f;
static constexpr float kMechanicalVelocityCurrentSampleWeight = 0.005f;
static constexpr float kStartupVoltageCutPerExcessAmp = 0.00015f;
static constexpr float kStartupMinimumVoltageV = 0.15f;
static constexpr uint8_t kObserverLockMissSamplesPerDecay = 8;
static constexpr uint8_t kOvercurrentTripsWhileChangingSpeed = 40;
static constexpr uint8_t kOvercurrentTripsAtSteadySpeed = 10;
static constexpr float kObserverCorrectionLimitA = 2.0f;
static constexpr float kPhaseBTransformWeight = 2.0f;
static constexpr float kForwardDirection = 1.0f;
static constexpr float kReverseDirection = -1.0f;
static constexpr int kDecimalRadix = 10;
static constexpr float kDecimalFractionStep = 0.1f;

enum class TelemetryMode : unsigned {
  Idle = 0,
  Startup = 1,
  ClosedLoop = 2,
  Emergency = 3,
};

// For SunnySky X2216 2216 1250KV
// From https://sunnyskyusa.com/products/sunnysky-x2216-brushless-motors
static constexpr uint8_t kPolePairs = 7;
static constexpr float kPhaseResistance = 0.063f;
static constexpr float kPhaseInductanceH = 0.00005f; // Set measured phase inductance before enabling the observer.
static constexpr float kKVRating = 1250.0f;
static constexpr float kSupplyV = 12.0f;
static constexpr float kShuntOhm = 0.001f;
static constexpr float kAmpGain = 50.0f; // From INA181A2QDBVRQ1 50 V/V
static constexpr float kCurrentCalibrationGainAperV =
    1.0f / kShuntOhm / kAmpGain;
// 1 V across 63 mOhm is about 16 A at stall. 0.2 V is about 3 A.
static constexpr float kOpenLoopLimitV = 0.7f;
static constexpr float kSlowRadS = 0.5f;
static constexpr float kMaxCmdRadS = 1000.0f;
static constexpr float kAdcVPerCount = kAdcReferenceVoltageV / kAdcResolutionCounts;
static constexpr float kControlPeriodS = 1.0f / static_cast<float>(kPwmHz);
static constexpr float kPeakPhaseCurrentA = 30.0f;
// Align, then ramp from standstill. A jump to 5 rad/s with a hard current cut
// drops the voltage for about a second and the rotor cogs instead of tracking.
static constexpr float kAlignSeconds = 0.6f;
static constexpr float kStartupRampSeconds = 6.0f;
static constexpr float kAlignVoltageV = 0.45f;
static constexpr float kStartupRunVoltageV = 0.8f;
static constexpr float kStartupCurrentLimitA = 8.0f;
static constexpr float kStartupVoltageUpPerTick = 0.0001f;   // 2 V/s
static constexpr float kStartupVoltageDownPerTick = 0.001f;  // 20 V/s cap
static constexpr float kObserverBemfLockV = 0.06f;
static constexpr float kObserverLockSpeedRadS = 15.0f;
static constexpr float kSensorlessMinMechanicalRadS = 20.0f;
static constexpr float kStartupMaxMechanicalRadS = 30.0f;
static constexpr float kSpeedSlewRadS2 = 30.0f;
static constexpr float kClosedLoopVoltageLimitV = 6.0f;
static constexpr float kClosedLoopCurrentLimitA = 3.0f;
static constexpr float kObserverBemfFilterHz = 120.0f;
static constexpr float kObserverCorrectionGain = 8.0f;
static constexpr float kStartupFeedforwardMinimumV = 0.3f;
static constexpr float kStartupFeedforwardMaximumV = 2.0f;
static constexpr float kSecondsPerMinute = 60.0f;
static constexpr float kKvRadPerVolt =
    kKVRating * kRadiansPerRevolution / kSecondsPerMinute;
static constexpr uint16_t kObserverLockSamples = 400;
static constexpr uint16_t kObserverLockHoldSamples = 200;
static constexpr uint16_t kObserverLossSamples = 4000;

static STM32DriverParams mot_hw[kMotorCount];
static BLDCDriver6PWM driver0(PA8, PB13, PA9, PB14, PA10, PB15);
static BLDCDriver6PWM driver1(PB6, PC10, PC7, PC11, PB9, PC12);
static BLDCDriver6PWM driver2(PE2, PE4, PC2, PE5, PF2, PE6);
static BLDCMotor motor0(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
static BLDCMotor motor1(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
static BLDCMotor motor2(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
// CubeMX sequences one rank per ADC, so only one phase per motor is sampled.
// The other two pins stay at the SimpleFOC "not connected" sentinel.
static InlineCurrentSense current0(kShuntOhm, kAmpGain, PA0, PA6, PB1);
static InlineCurrentSense current1(kShuntOhm, kAmpGain, PA1, PA7, PE14);
static InlineCurrentSense current2(kShuntOhm, kAmpGain, PE9, PE15, PE8);

static BLDCMotor *const motors[kMotorCount] = {&motor0, &motor1, &motor2};
static BLDCDriver6PWM *const drivers[kMotorCount] = {&driver0, &driver1, &driver2};
static InlineCurrentSense *const currents[kMotorCount] = {&current0, &current1, &current2};
static TIM_HandleTypeDef *const pwm_timers[kMotorCount] = {&htim_mot0, &htim_mot1, &htim_mot2};

static volatile uint16_t rx_us[kReceiverChannelCount];
static uint8_t rx_level[kReceiverChannelCount];
static uint16_t rx_rise[kReceiverChannelCount];
static float target_rad_s[kMotorCount];
static bool motor_live[kMotorCount];
static bool armed = false;
static volatile uint16_t g_capture_remaining = 0;
static volatile uint16_t g_capture_decimation = kDefaultCaptureDecimation;
static volatile uint16_t g_telemetry_hz = kDefaultTelemetryRateHz;

struct SensorlessState {
  float estimator_i_alpha = 0.0f;
  float estimator_i_beta = 0.0f;
  float bemf_alpha = 0.0f;
  float bemf_beta = 0.0f;
  float bemf_filtered_alpha = 0.0f;
  float bemf_filtered_beta = 0.0f;
  float previous_electrical_angle = 0.0f;
  float bemf_magnitude = 0.0f;
  float electrical_angle = 0.0f;
  float electrical_velocity = 0.0f;
  float mechanical_velocity = 0.0f;
  float startup_elapsed = 0.0f;
  float startup_angle = 0.0f;
  float startup_voltage_command = 0.0f;
  float velocity_integrator = 0.0f;
  float q_current_integrator = 0.0f;
  float d_current_integrator = 0.0f;
  float q_voltage = 0.0f;
  float d_voltage = 0.0f;
  float q_current = 0.0f;
  float d_current = 0.0f;
  float q_current_reference = 0.0f;
  bool startup_complete = false;
  bool emergency_stopped = false;
  uint8_t overcurrent_count = 0;
  uint16_t observer_lock_count = 0;
  uint16_t observer_loss_count = 0;
  uint16_t bemf_hold = 0;
  uint8_t lock_miss_div = 0;
  float handoff_blend = 0.0f;
  bool handoff_seeded = false;
  float tracked_speed = 0.0f;
  float trip_ia = 0.0f;
  float trip_ib = 0.0f;
  float trip_ic = 0.0f;
  uint16_t trip_raw_a = 0;
  uint16_t trip_raw_b = 0;
  uint16_t trip_raw_c = 0;
};

static SensorlessState sensorless[kMotorCount];

struct MotorBinding {
  int pin_a;
  int pin_b;
  int pin_c;
  uint16_t gate_pin;
  TIM_TypeDef *tim;
};

static const MotorBinding kMotorBind[kMotorCount] = {
    {PA0, PA6, PB1, GPIO_PIN_13, TIM1},
    {PA1, PA7, PE14, GPIO_PIN_14, TIM8},
    {PE9, PE15, PE8, GPIO_PIN_15, TIM20},
};

struct FastSample {
  uint32_t time_us;
  float ia;
  float ib;
  float ic;
  float id;
  float iq;
  float uq;
  float theta;
  float est;
};

static FastSample g_capture[kFastCaptureRingSize];
static volatile uint8_t g_capture_write = 0;
static volatile uint8_t g_capture_read = 0;

static void queue_fast_capture(float ia, float ib, float ic, const SensorlessState &state) {
  static uint16_t divider = 0;
  if (g_capture_remaining == 0U) {
    divider = 0;
    return;
  }
  if (++divider < g_capture_decimation) {
    return;
  }
  divider = 0;
  const uint8_t next =
      static_cast<uint8_t>((g_capture_write + 1U) & kFastCaptureRingMask);
  if (next == g_capture_read) {
    return;
  }
  FastSample &sample = g_capture[g_capture_write];
  sample.time_us = micros();
  sample.ia = ia;
  sample.ib = ib;
  sample.ic = ic;
  sample.id = state.d_current;
  sample.iq = state.q_current;
  sample.uq = state.q_voltage;
  sample.theta = state.electrical_angle;
  sample.est = state.mechanical_velocity;
  g_capture_write = next;
  --g_capture_remaining;
}

struct RxPin {
  GPIO_TypeDef *port;
  uint16_t pin;
};

static const RxPin rx_pins[kReceiverChannelCount] = {
    {GPIOD, GPIO_PIN_3}, {GPIOD, GPIO_PIN_4}, {GPIOD, GPIO_PIN_7},
    {GPIOD, GPIO_PIN_6}, {GPIOB, GPIO_PIN_4}, {GPIOB, GPIO_PIN_5},
};

// Replaces SimpleFOC's weak inline reader so it uses the board ADC scan.
float _readADCVoltageInline(const int pin, const void *cs_params) {
  (void)cs_params;
  return static_cast<float>(board_adc_raw(pin)) * kAdcVPerCount;
}

static void bind_driver(BLDCDriver6PWM &driver, TIM_HandleTypeDef *htim, STM32DriverParams &hw) {
  hw = {};
  for (int i = 0; i < kPwmOutputCount; ++i) {
    hw.timers_handle[i] = htim;
  }
  hw.channels[kPwmPhaseAHighIndex] = kTimerChannelA;
  hw.channels[kPwmPhaseALowIndex] = kTimerChannelA;
  hw.channels[kPwmPhaseBHighIndex] = kTimerChannelB;
  hw.channels[kPwmPhaseBLowIndex] = kTimerChannelB;
  hw.channels[kPwmPhaseCHighIndex] = kTimerChannelC;
  hw.channels[kPwmPhaseCLowIndex] = kTimerChannelC;
  hw.llchannels[kPwmPhaseAHighIndex] = LL_TIM_CHANNEL_CH1;
  hw.llchannels[kPwmPhaseALowIndex] = LL_TIM_CHANNEL_CH1N;
  hw.llchannels[kPwmPhaseBHighIndex] = LL_TIM_CHANNEL_CH2;
  hw.llchannels[kPwmPhaseBLowIndex] = LL_TIM_CHANNEL_CH2N;
  hw.llchannels[kPwmPhaseCHighIndex] = LL_TIM_CHANNEL_CH3;
  hw.llchannels[kPwmPhaseCLowIndex] = LL_TIM_CHANNEL_CH3N;
  hw.pwm_frequency = static_cast<long>(kPwmHz);
  hw.num_timers = kMotorTimerCount;
  hw.master_timer = htim;
  hw.dead_zone = static_cast<float>(kDeadTimeNs) * kSecondsPerNanosecond *
                 static_cast<float>(kPwmHz);
  hw.interface_type = _HARDWARE_6PWM;

  driver.voltage_power_supply = kSupplyV;
  driver.voltage_limit = kSupplyV;
  driver.pwm_frequency = static_cast<long>(kPwmHz);
  driver.dead_zone = hw.dead_zone;
  driver.params = &hw;
  driver.initialized = true;
  for (int phase = 0; phase < kPhaseCount; ++phase) {
    driver.phase_state[phase] = PhaseState::PHASE_OFF;
  }
}

static void bind_motor(BLDCMotor &motor, BLDCDriver6PWM &driver, InlineCurrentSense &sense) {
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = kOpenLoopLimitV;
  motor.velocity_limit = kMaxCmdRadS;
  motor.torque_controller = TorqueControlType::voltage;
  motor.phase_inductance = kPhaseInductanceH;
  motor.axis_inductance = {kPhaseInductanceH, kPhaseInductanceH};
  motor.sensor_direction = Direction::CW;
  sense.linkDriver(&driver);
  sense.initialized = true;
  motor.linkCurrentSense(&sense);
}

static float clamp_float(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

static float wrap_pi(float angle) {
  while (angle > static_cast<float>(M_PI)) {
    angle -= kRadiansPerRevolution;
  }
  while (angle < -static_cast<float>(M_PI)) {
    angle += kRadiansPerRevolution;
  }
  return angle;
}

static void calibrate_current_offsets() {
  float sum[kMotorCount][kPhaseCount] = {};
  for (int n = 0; n < kCurrentCalibrationSampleCount; ++n) {
    delayMicroseconds(kCurrentCalibrationSampleDelayUs);
    (void)board_adc_scan();
    for (int m = 0; m < kMotorCount; ++m) {
      sum[m][kPhaseAIndex] += _readADCVoltageInline(currents[m]->pinA, nullptr);
      sum[m][kPhaseBIndex] += _readADCVoltageInline(currents[m]->pinB, nullptr);
      sum[m][kPhaseCIndex] += _readADCVoltageInline(currents[m]->pinC, nullptr);
    }
  }
  for (int m = 0; m < kMotorCount; ++m) {
    currents[m]->offset_ia = sum[m][kPhaseAIndex] / kCurrentCalibrationSampleCount;
    currents[m]->offset_ib = sum[m][kPhaseBIndex] / kCurrentCalibrationSampleCount;
    currents[m]->offset_ic = sum[m][kPhaseCIndex] / kCurrentCalibrationSampleCount;
  }
}

void motion_control_on_tim1_update() {
  const uint16_t now = static_cast<uint16_t>(TIM2->CNT);
  for (int i = 0; i < kReceiverChannelCount; ++i) {
    const uint8_t level = HAL_GPIO_ReadPin(rx_pins[i].port, rx_pins[i].pin) == GPIO_PIN_SET ? 1U : 0U;
    if (level != 0U && rx_level[i] == 0U) {
      rx_rise[i] = now;
    } else if (level == 0U && rx_level[i] != 0U) {
      const uint16_t width = static_cast<uint16_t>(now - rx_rise[i]);
      if (width >= kMinimumReceiverPulseWidthUs &&
          width <= kMaximumReceiverPulseWidthUs) {
        rx_us[i] = width;
      }
    }
    rx_level[i] = level;
  }
}

void motion_control_init() {
  bind_driver(driver0, &htim_mot0, mot_hw[kMotor0Index]);
  bind_driver(driver1, &htim_mot1, mot_hw[kMotor1Index]);
  bind_driver(driver2, &htim_mot2, mot_hw[kMotor2Index]);
  bind_motor(motor0, driver0, current0);
  bind_motor(motor1, driver1, current1);
  bind_motor(motor2, driver2, current2);

  for (uint32_t i = 0; i < kInitializationNopCount; ++i) {
    __NOP();
  }
  calibrate_current_offsets();

  printf("USB commands: spin [rad/s] | m <%u-%u> <rad/s> | rate <%u-%u> | cal | stop\r\n"
         "plots: PlotJuggler CSV on this USB CDC port. Use `rate <%u-%u>` to set the stream rate.\r\n"
         "CSV mode fields: %u=idle, %u=startup, %u=closed, %u=emergency.\r\n"
         "spin alone is %4.1f rad/s, clamped to +/- %3.1f. Gates stay off until then.\r\n"
         "V_BATT %5.2f V (PD8 ADC5_IN12)\r\n"
         "offsets V  I0 %5.3f %5.3f %5.3f  I1 %5.3f %5.3f %5.3f  I2 %5.3f %5.3f %5.3f\r\n"
         "raw counts  I0 %4u %4u %4u  I1 %4u %4u %4u  I2 %4u %4u %4u\r\n",
         static_cast<unsigned>(kMotor0Index),
         static_cast<unsigned>(kMotorCount - 1),
         static_cast<unsigned>(kMinimumTelemetryRateHz),
         static_cast<unsigned>(kMaximumTelemetryRateHz),
         static_cast<unsigned>(kMinimumTelemetryRateHz),
         static_cast<unsigned>(kMaximumTelemetryRateHz),
         static_cast<unsigned>(TelemetryMode::Idle),
         static_cast<unsigned>(TelemetryMode::Startup),
         static_cast<unsigned>(TelemetryMode::ClosedLoop),
         static_cast<unsigned>(TelemetryMode::Emergency),
         static_cast<double>(kSlowRadS), static_cast<double>(kMaxCmdRadS),
         static_cast<double>(board_battery_voltage()),
         static_cast<double>(current0.offset_ia), static_cast<double>(current0.offset_ib),
         static_cast<double>(current0.offset_ic), static_cast<double>(current1.offset_ia),
         static_cast<double>(current1.offset_ib), static_cast<double>(current1.offset_ic),
         static_cast<double>(current2.offset_ia), static_cast<double>(current2.offset_ib),
         static_cast<double>(current2.offset_ic), board_adc_raw(current0.pinA),
         board_adc_raw(current0.pinB), board_adc_raw(current0.pinC), board_adc_raw(current1.pinA),
         board_adc_raw(current1.pinB), board_adc_raw(current1.pinC), board_adc_raw(current2.pinA),
         board_adc_raw(current2.pinB), board_adc_raw(current2.pinC));
}

static void stop_motor(int index) {
  __HAL_TIM_MOE_DISABLE(pwm_timers[index]);
  motors[index]->disable();
  // Leave the counter running so TIM8 and TIM20 stay aligned with TIM1.
  LL_TIM_EnableCounter(pwm_timers[index]->Instance);
  motor_live[index] = false;
  target_rad_s[index] = 0.0f;
  motors[index]->target = 0.0f;
  sensorless[index] = SensorlessState{};
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_RESET);
}

// SimpleFOC can leave the advanced-timer outputs disabled. OSSI then holds every
// INH/INL pin low, which looks like "no switching" even though the motor is live.
static void hold_pwm_outputs(TIM_HandleTypeDef *htim) {
  TIM_TypeDef *tim = htim->Instance;
  LL_TIM_CC_EnableChannel(tim, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N | LL_TIM_CHANNEL_CH2 |
                                   LL_TIM_CHANNEL_CH2N | LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
  LL_TIM_EnableCounter(tim);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF);
  tim->BDTR = (tim->BDTR & ~(TIM_BDTR_BKE | TIM_BDTR_BK2E)) | TIM_BDTR_MOE;
}

static void start_motor(int index) {
  TIM_TypeDef *tim = pwm_timers[index]->Instance;
  tim->ARR = kPwmArr;
  motors[index]->target = target_rad_s[index];
  sensorless[index] = SensorlessState{};
  motors[index]->enable();
  drivers[index]->setPhaseState(PhaseState::PHASE_ON, PhaseState::PHASE_ON, PhaseState::PHASE_ON);
  hold_pwm_outputs(pwm_timers[index]);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF | TIM_SR_UIF);
  motor_live[index] = true;
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_SET);
}

void motion_control_arm(bool on) {
  if (!on) {
    for (int i = 0; i < kMotorCount; ++i) {
      stop_motor(i);
    }
    armed = false;
    return;
  }
  for (int i = 0; i < kMotorCount; ++i) {
    if (target_rad_s[i] == 0.0f) {
      stop_motor(i);
    } else if (!motor_live[i]) {
      start_motor(i);
    } else {
      motors[i]->target = target_rad_s[i];
    }
  }
  armed = motor_live[kMotor0Index] || motor_live[kMotor1Index] ||
          motor_live[kMotor2Index];
}

static float clamp_velocity(float value) {
  if (value > kMaxCmdRadS) {
    return kMaxCmdRadS;
  }
  if (value < -kMaxCmdRadS) {
    return -kMaxCmdRadS;
  }
  if (value > -kCommandDeadbandRadS && value < kCommandDeadbandRadS) {
    return 0.0f;
  }
  return value;
}

static bool parse_float(const char **text, float *value) {
  const char *s = *text;
  while (*s == ' ') {
    ++s;
  }
  float sign = kForwardDirection;
  if (*s == '-') {
    sign = kReverseDirection;
    ++s;
  } else if (*s == '+') {
    ++s;
  }
  if (*s < '0' || *s > '9') {
    return false;
  }
  float parsed = 0.0f;
  while (*s >= '0' && *s <= '9') {
    parsed = parsed * static_cast<float>(kDecimalRadix) +
             static_cast<float>(*s - '0');
    ++s;
  }
  if (*s == '.') {
    ++s;
    float place = kDecimalFractionStep;
    while (*s >= '0' && *s <= '9') {
      parsed += static_cast<float>(*s - '0') * place;
      place *= kDecimalFractionStep;
      ++s;
    }
  }
  *text = s;
  *value = sign * parsed;
  return true;
}

static void apply_targets() {
  motion_control_arm(true);
  printf("targets %6.2f %6.2f %6.2f rad/s  live %u%u%u\r\n",
         static_cast<double>(target_rad_s[kMotor0Index]),
         static_cast<double>(target_rad_s[kMotor1Index]),
         static_cast<double>(target_rad_s[kMotor2Index]),
         motor_live[kMotor0Index] ? 1U : 0U,
         motor_live[kMotor1Index] ? 1U : 0U,
         motor_live[kMotor2Index] ? 1U : 0U);
}

static void handle_command(char *line) {
  while (*line == ' ') {
    ++line;
  }
  for (char *c = line; *c != '\0'; ++c) {
    if (*c >= 'A' && *c <= 'Z') {
      *c = static_cast<char>(*c - 'A' + 'a');
    }
  }
  if (std::strcmp(line, "stop") == 0) {
    motion_control_arm(false);
    printf("stop\r\n");
    return;
  }
  if (std::strcmp(line, "cal") == 0) {
    if (!board_adc_scan() ||
        board_battery_voltage() < kMinimumCalibrationBatteryVoltageV) {
      printf("calibration blocked: battery must be at least 10 V\r\n");
      return;
    }
    calibrate_current_offsets();
    printf("offsets recalibrated V  I0 %5.3f %5.3f %5.3f  I1 %5.3f %5.3f %5.3f  I2 %5.3f %5.3f %5.3f\r\n",
           static_cast<double>(current0.offset_ia), static_cast<double>(current0.offset_ib),
           static_cast<double>(current0.offset_ic), static_cast<double>(current1.offset_ia),
           static_cast<double>(current1.offset_ib), static_cast<double>(current1.offset_ic),
           static_cast<double>(current2.offset_ia), static_cast<double>(current2.offset_ib),
           static_cast<double>(current2.offset_ic));
    return;
  }
  if (std::strncmp(line, "spin", sizeof("spin") - 1U) == 0) {
    const char *arg = line + sizeof("spin") - 1U;
    while (*arg == ' ') {
      ++arg;
    }
    float speed = kSlowRadS;
    if (*arg != '\0' && !parse_float(&arg, &speed)) {
      printf("use: spin [rad/s]\r\n");
      return;
    }
    speed = clamp_velocity(speed);
    target_rad_s[kMotor0Index] = target_rad_s[kMotor1Index] =
        target_rad_s[kMotor2Index] = speed;
    apply_targets();
    return;
  }
  if (std::strncmp(line, "rate ", sizeof("rate ") - 1U) == 0) {
    const char *arg = line + sizeof("rate ") - 1U;
    float value = 0.0f;
    if (!parse_float(&arg, &value) ||
        value < kMinimumTelemetryRateHz || value > kMaximumTelemetryRateHz) {
      printf("use: rate <%u-%u>\r\n",
             static_cast<unsigned>(kMinimumTelemetryRateHz),
             static_cast<unsigned>(kMaximumTelemetryRateHz));
      return;
    }
    g_telemetry_hz = static_cast<uint16_t>(value);
    printf("rate %u\r\n", static_cast<unsigned>(g_telemetry_hz));
    return;
  }
  if (std::strncmp(line, "capdiv ", sizeof("capdiv ") - 1U) == 0) {
    const char *arg = line + sizeof("capdiv ") - 1U;
    float value = 0.0f;
    if (!parse_float(&arg, &value) ||
        value < kMinimumCaptureDecimation || value > kMaximumCaptureDecimation) {
      printf("use: capdiv <%u-%u>\r\n",
             static_cast<unsigned>(kMinimumCaptureDecimation),
             static_cast<unsigned>(kMaximumCaptureDecimation));
      return;
    }
    g_capture_decimation = static_cast<uint16_t>(value);
    printf("capdiv %u\r\n", static_cast<unsigned>(g_capture_decimation));
    return;
  }
  if (std::strncmp(line, "cap ", sizeof("cap ") - 1U) == 0) {
    const char *arg = line + sizeof("cap ") - 1U;
    float value = 0.0f;
    if (!parse_float(&arg, &value) ||
        value < kMinimumCaptureSamples || value > kMaximumCaptureSamples) {
      printf("use: cap <%u-%u>\r\n",
             static_cast<unsigned>(kMinimumCaptureSamples),
             static_cast<unsigned>(kMaximumCaptureSamples));
      return;
    }
    g_capture_remaining = static_cast<uint16_t>(value);
    printf("cap %u\r\n", static_cast<unsigned>(g_capture_remaining));
    return;
  }
  if (line[0] == 'm') {
    const char *arg = line + 1;
    float motor = 0.0f;
    float speed = 0.0f;
    if (!parse_float(&arg, &motor) || !parse_float(&arg, &speed) ||
        motor < kMotor0Index || motor > kMotorCount - 1) {
      printf("use: m <%u-%u> <rad/s>\r\n",
             static_cast<unsigned>(kMotor0Index),
             static_cast<unsigned>(kMotorCount - 1));
      return;
    }
    target_rad_s[static_cast<int>(motor)] = clamp_velocity(speed);
    apply_targets();
    return;
  }
  printf("commands: spin [rad/s] | m <motor-index> <rad/s> | rate <hz> | cap <n> | capdiv <n> | stop\r\n");
}

static void run_sensorless(int index) {
  if (!motor_live[index] || sensorless[index].emergency_stopped) {
    return;
  }
  const MotorBinding &hw = kMotorBind[index];
  BLDCMotor &motor0 = *motors[index];
  InlineCurrentSense &current0 = *currents[index];
  SensorlessState &motor0_sensorless = sensorless[index];
  const float cmd = target_rad_s[index];

  const float ia = (static_cast<float>(board_adc_raw(hw.pin_a)) * kAdcVPerCount -
                    current0.offset_ia) * kCurrentCalibrationGainAperV;
  const float ib = (static_cast<float>(board_adc_raw(hw.pin_b)) * kAdcVPerCount -
                    current0.offset_ib) * kCurrentCalibrationGainAperV;
  const float ic = (static_cast<float>(board_adc_raw(hw.pin_c)) * kAdcVPerCount -
                    current0.offset_ic) * kCurrentCalibrationGainAperV;
  const float phase_current_peak = fmaxf(fabsf(ia), fmaxf(fabsf(ib), fabsf(ic)));
  const bool speed_changing =
      motor0_sensorless.startup_complete &&
      fabsf(cmd - motor0_sensorless.tracked_speed) > kSpeedChangeThresholdRadS;
  if (phase_current_peak >= kPeakPhaseCurrentA) {
    if (++motor0_sensorless.overcurrent_count >=
        (speed_changing ? kOvercurrentTripsWhileChangingSpeed
                        : kOvercurrentTripsAtSteadySpeed)) {
      motor0_sensorless.trip_ia = ia;
      motor0_sensorless.trip_ib = ib;
      motor0_sensorless.trip_ic = ic;
      motor0_sensorless.trip_raw_a = board_adc_raw(hw.pin_a);
      motor0_sensorless.trip_raw_b = board_adc_raw(hw.pin_b);
      motor0_sensorless.trip_raw_c = board_adc_raw(hw.pin_c);
      hw.tim->BDTR &= ~TIM_BDTR_MOE;
      motor0_sensorless.emergency_stopped = true;
      motor_live[index] = false;
      motor0.disable();
      target_rad_s[index] = 0.0f;
      HAL_GPIO_WritePin(GPIOD, hw.gate_pin, GPIO_PIN_RESET);
      return;
    }
  } else {
    motor0_sensorless.overcurrent_count = 0;
  }

  const float i_alpha = ia;
  const float i_beta = (ia + kPhaseBTransformWeight * ib) / kSqrtThree;

  const float phase_voltage_average =
      (motor0.Ua + motor0.Ub + motor0.Uc) / static_cast<float>(kPhaseCount);
  const float va = motor0.Ua - phase_voltage_average;
  const float vb = motor0.Ub - phase_voltage_average;
  const float v_alpha = va;
  const float v_beta = (va + kPhaseBTransformWeight * vb) / kSqrtThree;

  SensorlessState &s = motor0_sensorless;
  const float f = 1.0f - kControlPeriodS * kPhaseResistance / kPhaseInductanceH;
  const float g = kControlPeriodS / kPhaseInductanceH;
  const float correction_alpha =
      clamp_float(kObserverCorrectionGain * (s.estimator_i_alpha - i_alpha),
                  -kObserverCorrectionLimitA, kObserverCorrectionLimitA);
  const float correction_beta =
      clamp_float(kObserverCorrectionGain * (s.estimator_i_beta - i_beta),
                  -kObserverCorrectionLimitA, kObserverCorrectionLimitA);

  s.estimator_i_alpha =
      f * s.estimator_i_alpha +
      g * (v_alpha - s.bemf_alpha - correction_alpha);
  s.estimator_i_beta =
      f * s.estimator_i_beta +
      g * (v_beta - s.bemf_beta - correction_beta);

  const float bemf_filter =
      kControlPeriodS * kRadiansPerRevolution * kObserverBemfFilterHz;
  s.bemf_alpha += bemf_filter * (correction_alpha - s.bemf_alpha);
  s.bemf_beta += bemf_filter * (correction_beta - s.bemf_beta);
  s.bemf_filtered_alpha += bemf_filter * (s.bemf_alpha - s.bemf_filtered_alpha);
  s.bemf_filtered_beta += bemf_filter * (s.bemf_beta - s.bemf_filtered_beta);
  const float bemf_alpha_lpf = s.bemf_filtered_alpha;
  const float bemf_beta_lpf = s.bemf_filtered_beta;
  s.bemf_magnitude = sqrtf(bemf_alpha_lpf * bemf_alpha_lpf +
                            bemf_beta_lpf * bemf_beta_lpf);

  const float measured_angle = atan2f(bemf_beta_lpf, bemf_alpha_lpf);
  // atan2 of a tiny BEMF vector is noise. Do not let that noise become "speed".
  if (s.bemf_magnitude >= kBemfSpeedEstimateThresholdV) {
    const float angle_delta = wrap_pi(measured_angle - s.previous_electrical_angle);
    s.previous_electrical_angle = measured_angle;
    s.electrical_velocity =
        kMechanicalVelocityPreviousSampleWeight * s.electrical_velocity +
        kMechanicalVelocityCurrentSampleWeight * (angle_delta / kControlPeriodS);
    s.mechanical_velocity = s.electrical_velocity / kPolePairs;
  }

  const float direction = cmd >= 0.0f ? kForwardDirection : kReverseDirection;
  const float startup_target_speed =
      clamp_float(fabsf(cmd), kSensorlessMinMechanicalRadS, kStartupMaxMechanicalRadS);
  s.startup_elapsed += kControlPeriodS;
  float startup_mechanical = 0.0f;
  float voltage_limit = kAlignVoltageV;
  if (s.startup_elapsed >= kAlignSeconds) {
    const float ramp_t = s.startup_elapsed - kAlignSeconds;
    const float fraction = clamp_float(ramp_t / kStartupRampSeconds, 0.0f, 1.0f);
    startup_mechanical = direction * startup_target_speed * fraction;
    voltage_limit = kAlignVoltageV + (kStartupRunVoltageV - kAlignVoltageV) * fraction;
  }
  const bool ramping = s.startup_elapsed < (kAlignSeconds + kStartupRampSeconds);
  if (!s.startup_complete || ramping) {
    if (phase_current_peak > kStartupCurrentLimitA) {
      const float excess = phase_current_peak - kStartupCurrentLimitA;
      const float cut =
          fminf(excess * kStartupVoltageCutPerExcessAmp, kStartupVoltageDownPerTick);
      s.startup_voltage_command =
          fmaxf(kStartupMinimumVoltageV, s.startup_voltage_command - cut);
    } else if (s.startup_voltage_command < voltage_limit) {
      s.startup_voltage_command =
          fminf(voltage_limit, s.startup_voltage_command + kStartupVoltageUpPerTick);
    } else if (ramping) {
      s.startup_voltage_command = voltage_limit;
    }
  }

  if (!s.startup_complete) {
    if (s.startup_elapsed < kAlignSeconds) {
      s.startup_angle = 0.0f;
    } else {
      s.startup_angle =
          wrap_pi(s.startup_angle + kPolePairs * startup_mechanical * kControlPeriodS);
    }
    motor0.setPhaseVoltage(direction * s.startup_voltage_command, 0.0f, s.startup_angle);

    // A noisy BEMF magnitude used to increment and decrement equally, so lock
    // sat around a few hundred and startup never completed. Hold a good sample
    // and decay misses slowly.
    if (s.bemf_magnitude >= kObserverBemfLockV) {
      s.bemf_hold = kObserverLockHoldSamples;
    } else if (s.bemf_hold > 0U) {
      --s.bemf_hold;
    }
    const bool startup_ready = s.bemf_hold > 0U &&
                               fabsf(startup_mechanical) >= kObserverLockSpeedRadS;
    if (startup_ready) {
      if (s.observer_lock_count < kObserverLockSamples) {
        ++s.observer_lock_count;
      }
    } else if (s.observer_lock_count > 0U) {
      if (++s.lock_miss_div >= kObserverLockMissSamplesPerDecay) {
        s.lock_miss_div = 0U;
        --s.observer_lock_count;
      }
    }
    if (s.observer_lock_count >= kObserverLockSamples) {
      s.startup_complete = true;
      s.electrical_angle = s.startup_angle;
      s.q_voltage = direction * s.startup_voltage_command;
      s.d_voltage = 0.0f;
      s.q_current_integrator = 0.0f;
      s.d_current_integrator = 0.0f;
      s.q_current_reference = 0.0f;
      s.velocity_integrator = 0.0f;
      s.observer_loss_count = 0;
    }

    const float sin_angle = sinf(s.startup_angle);
    const float cos_angle = cosf(s.startup_angle);
    s.electrical_angle = s.startup_angle;
    s.d_current = i_alpha * cos_angle + i_beta * sin_angle;
    s.q_current = -i_alpha * sin_angle + i_beta * cos_angle;
    s.q_voltage = direction * s.startup_voltage_command;
    s.d_voltage = 0.0f;
    if (index == kFastCaptureMotorIndex) {
      queue_fast_capture(ia, ib, ic, s);
    }
    return;
  }

  // Lock only raises the closed flag. Until the ramp ends, keep the startup
  // trajectory. After that, 30 and 100 were both clamped to 30 rad/s, so a new
  // command did not change the field speed. Slew to the command instead.
  if (ramping) {
    s.tracked_speed = startup_mechanical;
  } else {
    float desired = clamp_float(cmd, -kMaxCmdRadS, kMaxCmdRadS);
    // High current means the rotor is lagging the field. Do not accelerate
    // further or the poles slip, the motor vibrates, and the current trips.
    if (phase_current_peak > kAccelerationHoldCurrentA &&
        fabsf(desired) > fabsf(s.tracked_speed)) {
      desired = s.tracked_speed;
    }
    const float step = kSpeedSlewRadS2 * kControlPeriodS;
    s.tracked_speed += clamp_float(desired - s.tracked_speed, -step, step);
    s.mechanical_velocity = s.tracked_speed;
  }
  s.startup_angle = wrap_pi(s.startup_angle + kPolePairs * s.tracked_speed * kControlPeriodS);
  s.electrical_angle = s.startup_angle;
  if (ramping) {
    const float sin_angle = sinf(s.electrical_angle);
    const float cos_angle = cosf(s.electrical_angle);
    s.d_current = i_alpha * cos_angle + i_beta * sin_angle;
    s.q_current = -i_alpha * sin_angle + i_beta * cos_angle;
    s.q_voltage = direction * s.startup_voltage_command;
    s.d_voltage = 0.0f;
    motor0.setPhaseVoltage(s.q_voltage, s.d_voltage, s.electrical_angle);
    if (index == kFastCaptureMotorIndex) {
      queue_fast_capture(ia, ib, ic, s);
    }
    return;
  }
  const bool speed_settled =
      fabsf(cmd - s.tracked_speed) < kSpeedSettledToleranceRadS;
  if (speed_settled && s.bemf_magnitude < kObserverBemfLockV) {
    if (s.observer_loss_count < kObserverLossSamples) {
      ++s.observer_loss_count;
    }
    if (s.observer_loss_count >= kObserverLossSamples) {
      hw.tim->BDTR &= ~TIM_BDTR_MOE;
      s.emergency_stopped = true;
      motor_live[index] = false;
      motor0.disable();
      target_rad_s[index] = 0.0f;
      HAL_GPIO_WritePin(GPIOD, hw.gate_pin, GPIO_PIN_RESET);
      return;
    }
  } else {
    s.observer_loss_count = 0;
  }

  const float sin_angle = sinf(s.electrical_angle);
  const float cos_angle = cosf(s.electrical_angle);
  s.d_current = i_alpha * cos_angle + i_beta * sin_angle;
  s.q_current = -i_alpha * sin_angle + i_beta * cos_angle;

  const float extra_bemf =
      fmaxf(0.0f, fabsf(s.tracked_speed) - kStartupMaxMechanicalRadS) / kKvRadPerVolt;
  const float feedforward_magnitude =
      clamp_float(kStartupRunVoltageV + extra_bemf,
                  kStartupFeedforwardMinimumV, kStartupFeedforwardMaximumV);
  s.q_voltage =
      (s.tracked_speed >= 0.0f ? kForwardDirection : kReverseDirection) *
      feedforward_magnitude;
  s.d_voltage = 0.0f;
  s.q_current_reference = 0.0f;
  motor0.setPhaseVoltage(s.q_voltage, s.d_voltage, s.electrical_angle);
  if (index == kFastCaptureMotorIndex) {
    queue_fast_capture(ia, ib, ic, s);
  }
}

void motion_control_on_pwm_control() {
  // Inactive motors return before any observer or PWM math.
  for (int index = 0; index < kMotorCount; ++index) {
    if (motor_live[index]) {
      run_sensorless(index);
    }
  }
}

static const char kCsvHeader[] =
    "time,cmd0,est0,cmd1,est1,cmd2,est2,"
    "i0a,i0b,i0c,i1a,i1b,i1c,i2a,i2b,i2c,"
    "vd0,vd1,vd2,vq0,vq1,vq2,vstart0,vstart1,vstart2,"
    "id0,id1,id2,iq0,iq1,iq2,iqref0,iqref1,iqref2,"
    "bemf0,bemf1,bemf2,vbat,lock0,loss0,lock1,loss1,lock2,loss2,"
    "startup0,emergency0,mode0,startup1,emergency1,mode1,"
    "startup2,emergency2,mode2,adc_hz,telem_hz,"
    "fast_ia,fast_ib,fast_ic,fast_id,fast_iq,fast_uq,fast_theta,fast_est\n";

static TelemetryMode telemetry_mode(int index) {
  if (sensorless[index].emergency_stopped) {
    return TelemetryMode::Emergency;
  }
  if (!motor_live[index]) {
    return TelemetryMode::Idle;
  }
  if (!sensorless[index].startup_complete) {
    return TelemetryMode::Startup;
  }
  return TelemetryMode::ClosedLoop;
}

static void poll_usb() {
  static char line[kUsbCommandBufferCapacity];
  static uint8_t length = 0;
  while (SerialUSB.available() > 0) {
    const char c = static_cast<char>(SerialUSB.read());
    if (c == '\r' || c == '\n') {
      if (length > 0U) {
        line[length] = '\0';
        handle_command(line);
        length = 0;
      }
      continue;
    }
    if (length < kMaximumUsbCommandLength) {
      line[length++] = c;
    }
  }
}

void motion_control_loop() {
  poll_usb();

  static uint32_t last_telemetry_us = 0;
  static bool csv_header_sent = false;
  static uint32_t last_slow_ms = 0;
  static uint32_t last_sample_count = 0;
  static uint32_t rate_window_us = 0;
  static uint16_t frames_in_window = 0;
  static uint16_t telem_hz = 0;
  static uint32_t adc_hz = 0;
  static float slow_vbat = 0.0f;
  static char telemetry[kTelemetryBufferCapacity];
  static const char *pending = nullptr;
  static size_t pending_length = 0;
  static size_t pending_offset = 0;
  const uint32_t now = millis();
  const uint32_t now_us = micros();
  const bool dtr = SerialUSB.dtr();
  if (dtr && (last_slow_ms == 0U ||
              (now - last_slow_ms) >= kSlowTelemetryUpdatePeriodMs)) {
    const uint32_t previous_slow_ms = last_slow_ms;
    last_slow_ms = now;
    if (board_adc_scan()) {
      slow_vbat = board_battery_voltage();
      const uint32_t sample_count = board_motor0_sample_count();
      if (previous_slow_ms != 0U && (now - previous_slow_ms) > 0U) {
        adc_hz = (sample_count - last_sample_count) * kMillisecondsPerSecond /
                 (now - previous_slow_ms);
      }
      last_sample_count = sample_count;
    }
  }
  if (!dtr) {
    pending = nullptr;
    pending_length = 0;
    pending_offset = 0;
    csv_header_sent = false;
    last_telemetry_us = 0;
  } else if (pending == nullptr || pending_offset >= pending_length) {
    pending = nullptr;
    pending_length = 0;
    pending_offset = 0;
    if (!csv_header_sent) {
      pending = kCsvHeader;
      pending_length = sizeof(kCsvHeader) - 1U;
      csv_header_sent = true;
    } else {
      const uint16_t hz =
          g_telemetry_hz < kMinimumTelemetryRateHz
              ? kMinimumTelemetryRateHz
              : (g_telemetry_hz > kMaximumTelemetryRateHz
                     ? kMaximumTelemetryRateHz
                     : g_telemetry_hz);
      const uint32_t period_us = kMicrosecondsPerSecond / hz;
      if (last_telemetry_us == 0U || (now_us - last_telemetry_us) >= period_us) {
        last_telemetry_us = now_us;
        if (rate_window_us == 0U) {
          rate_window_us = now_us;
        }
        ++frames_in_window;
        if ((now_us - rate_window_us) >= kMicrosecondsPerSecond) {
          telem_hz = frames_in_window;
          frames_in_window = 0;
          rate_window_us = now_us;
        }
        const PhaseCurrent_s i0 = current0.getPhaseCurrents();
        const PhaseCurrent_s i1 = current1.getPhaseCurrents();
        const PhaseCurrent_s i2 = current2.getPhaseCurrents();
        const int length = snprintf(
            telemetry, sizeof(telemetry),
            "%.6f,"
            "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.1f,%u,%u,%u,%u,%u,%u,"
            "%u,%u,%u,%u,%u,%u,%u,%u,%u,%.0f,%.0f,,,,,,,,\n",
            static_cast<double>(now_us) * kSecondsPerMicrosecond,
            static_cast<double>(target_rad_s[kMotor0Index]),
            static_cast<double>(sensorless[kMotor0Index].mechanical_velocity),
            static_cast<double>(target_rad_s[kMotor1Index]),
            static_cast<double>(sensorless[kMotor1Index].mechanical_velocity),
            static_cast<double>(target_rad_s[kMotor2Index]),
            static_cast<double>(sensorless[kMotor2Index].mechanical_velocity),
            static_cast<double>(i0.a), static_cast<double>(i0.b), static_cast<double>(i0.c),
            static_cast<double>(i1.a), static_cast<double>(i1.b), static_cast<double>(i1.c),
            static_cast<double>(i2.a), static_cast<double>(i2.b), static_cast<double>(i2.c),
            static_cast<double>(sensorless[kMotor0Index].d_voltage),
            static_cast<double>(sensorless[kMotor1Index].d_voltage),
            static_cast<double>(sensorless[kMotor2Index].d_voltage),
            static_cast<double>(sensorless[kMotor0Index].q_voltage),
            static_cast<double>(sensorless[kMotor1Index].q_voltage),
            static_cast<double>(sensorless[kMotor2Index].q_voltage),
            static_cast<double>(sensorless[kMotor0Index].startup_voltage_command),
            static_cast<double>(sensorless[kMotor1Index].startup_voltage_command),
            static_cast<double>(sensorless[kMotor2Index].startup_voltage_command),
            static_cast<double>(sensorless[kMotor0Index].d_current),
            static_cast<double>(sensorless[kMotor1Index].d_current),
            static_cast<double>(sensorless[kMotor2Index].d_current),
            static_cast<double>(sensorless[kMotor0Index].q_current),
            static_cast<double>(sensorless[kMotor1Index].q_current),
            static_cast<double>(sensorless[kMotor2Index].q_current),
            static_cast<double>(sensorless[kMotor0Index].q_current_reference),
            static_cast<double>(sensorless[kMotor1Index].q_current_reference),
            static_cast<double>(sensorless[kMotor2Index].q_current_reference),
            static_cast<double>(sensorless[kMotor0Index].bemf_magnitude),
            static_cast<double>(sensorless[kMotor1Index].bemf_magnitude),
            static_cast<double>(sensorless[kMotor2Index].bemf_magnitude),
            static_cast<double>(slow_vbat),
            static_cast<unsigned>(sensorless[kMotor0Index].observer_lock_count),
            static_cast<unsigned>(sensorless[kMotor0Index].observer_loss_count),
            static_cast<unsigned>(sensorless[kMotor1Index].observer_lock_count),
            static_cast<unsigned>(sensorless[kMotor1Index].observer_loss_count),
            static_cast<unsigned>(sensorless[kMotor2Index].observer_lock_count),
            static_cast<unsigned>(sensorless[kMotor2Index].observer_loss_count),
            sensorless[kMotor0Index].startup_complete ? 1U : 0U,
            sensorless[kMotor0Index].emergency_stopped ? 1U : 0U,
            static_cast<unsigned>(telemetry_mode(kMotor0Index)),
            sensorless[kMotor1Index].startup_complete ? 1U : 0U,
            sensorless[kMotor1Index].emergency_stopped ? 1U : 0U,
            static_cast<unsigned>(telemetry_mode(kMotor1Index)),
            sensorless[kMotor2Index].startup_complete ? 1U : 0U,
            sensorless[kMotor2Index].emergency_stopped ? 1U : 0U,
            static_cast<unsigned>(telemetry_mode(kMotor2Index)),
            static_cast<double>(adc_hz), static_cast<double>(telem_hz));
        if (length > 0 && static_cast<size_t>(length) < sizeof(telemetry)) {
          pending = telemetry;
          pending_length = static_cast<size_t>(length);
          pending_offset = 0;
        }
      }
    }
  }

  if (dtr && (pending == nullptr || pending_offset >= pending_length) &&
      g_capture_read != g_capture_write) {
    const FastSample sample = g_capture[g_capture_read];
    g_capture_read =
        static_cast<uint8_t>((g_capture_read + 1U) & kFastCaptureRingMask);
    int length = snprintf(telemetry, sizeof(telemetry), "%.6f",
                          static_cast<double>(sample.time_us) * kSecondsPerMicrosecond);
    for (uint8_t i = 0; i < kFastCaptureLeadingEmptyColumns && length > 0 &&
                         static_cast<size_t>(length) + 1U < sizeof(telemetry);
         ++i) {
      telemetry[length++] = ',';
    }
    if (length > 0 && static_cast<size_t>(length) < sizeof(telemetry)) {
      const int extra = snprintf(
          telemetry + length, sizeof(telemetry) - static_cast<size_t>(length),
          "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n",
          static_cast<double>(sample.ia), static_cast<double>(sample.ib),
          static_cast<double>(sample.ic), static_cast<double>(sample.id),
          static_cast<double>(sample.iq), static_cast<double>(sample.uq),
          static_cast<double>(sample.theta), static_cast<double>(sample.est));
      if (extra > 0 && static_cast<size_t>(length + extra) < sizeof(telemetry)) {
        length += extra;
      } else {
        length = -1;
      }
    }
    if (length > 0 && static_cast<size_t>(length) < sizeof(telemetry)) {
      pending = telemetry;
      pending_length = static_cast<size_t>(length);
      pending_offset = 0;
    }
  }

  if (dtr && pending != nullptr && pending_offset < pending_length) {
    const int available = SerialUSB.availableForWrite();
    if (available > 0) {
      const size_t remaining = pending_length - pending_offset;
      const size_t chunk =
          static_cast<size_t>(available) < remaining ? static_cast<size_t>(available) : remaining;
      const size_t written = SerialUSB.write(
          reinterpret_cast<const uint8_t *>(pending + pending_offset), chunk);
      pending_offset += written;
    }
  }
}
