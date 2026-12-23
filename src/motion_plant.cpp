/**
 * @file motion_plant.cpp
 * @brief SimpleFOC objects and the C plant API.
 *
 * The sensorless loop never names a SimpleFOC type. Replacing this file is the
 * port step that removes the C++ motor library.
 */
#include "motion_plant.h"
#include "motion_plant_simplefoc.h"
#include "motion_state.h"

#include <Arduino.h>
#include <SimpleFOC.h>
#include <stm32g4xx_ll_tim.h>
#include <string.h>

#include "stm32_mcu.h"

/**
 * @brief SimpleFOC inline ADC hook. Reads the board DMA scan instead of a new conversion.
 * @param pin Arduino analog pin.
 * @param cs_params Unused. SimpleFOC passes its sense parameters.
 * @return Pin voltage in volts.
 *
 * Declared by SimpleFOC's hardware_api.h. Linkage stays C++ because that is how
 * SimpleFOC calls it.
 */
float _readADCVoltageInline(const int pin, const void *cs_params) {
  (void)cs_params;
  return static_cast<float>(board_adc_raw(pin)) * kAdcVPerCount;
}

static STM32DriverParams mot_hw[kMotorCount];
static BLDCDriver6PWM driver0(PA8, PB13, PA9, PB14, PA10, PB15);
static BLDCDriver6PWM driver1(PB6, PC10, PC7, PC11, PB9, PC12);
static BLDCDriver6PWM driver2(PE2, PE4, PC2, PE5, PF2, PE6);
static BLDCMotor motor0(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
static BLDCMotor motor1(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
static BLDCMotor motor2(kPolePairs, kPhaseResistance, kKVRating, _NC, _NC);
static InlineCurrentSense current0(kShuntOhm, kAmpGain, PA0, PA6, PB1);
static InlineCurrentSense current1(kShuntOhm, kAmpGain, PA1, PA7, PE14);
static InlineCurrentSense current2(kShuntOhm, kAmpGain, PE9, PE15, PE8);

static BLDCMotor *const motors[kMotorCount] = {&motor0, &motor1, &motor2};
static BLDCDriver6PWM *const drivers[kMotorCount] = {&driver0, &driver1, &driver2};
static InlineCurrentSense *const currents[kMotorCount] = {&current0, &current1, &current2};
static TIM_HandleTypeDef *const pwm_timers[kMotorCount] = {&htim_mot0, &htim_mot1, &htim_mot2};

const MotorBinding kMotorBind[kMotorCount] = {
    {PA0, PA6, PB1, GPIO_PIN_13, TIM1},
    {PA1, PA7, PE14, GPIO_PIN_14, TIM8},
    {PE9, PE15, PE8, GPIO_PIN_15, TIM20},
};

void motion_plant_bind_driver(BLDCDriver6PWM *driver, TIM_HandleTypeDef *htim, STM32DriverParams *hw) {
  *hw = {};
  for (int i = 0; i < kPwmOutputCount; ++i) {
    hw->timers_handle[i] = htim;
  }
  hw->channels[kPwmPhaseAHighIndex] = kTimerChannelA;
  hw->channels[kPwmPhaseALowIndex] = kTimerChannelA;
  hw->channels[kPwmPhaseBHighIndex] = kTimerChannelB;
  hw->channels[kPwmPhaseBLowIndex] = kTimerChannelB;
  hw->channels[kPwmPhaseCHighIndex] = kTimerChannelC;
  hw->channels[kPwmPhaseCLowIndex] = kTimerChannelC;
  hw->llchannels[kPwmPhaseAHighIndex] = LL_TIM_CHANNEL_CH1;
  hw->llchannels[kPwmPhaseALowIndex] = LL_TIM_CHANNEL_CH1N;
  hw->llchannels[kPwmPhaseBHighIndex] = LL_TIM_CHANNEL_CH2;
  hw->llchannels[kPwmPhaseBLowIndex] = LL_TIM_CHANNEL_CH2N;
  hw->llchannels[kPwmPhaseCHighIndex] = LL_TIM_CHANNEL_CH3;
  hw->llchannels[kPwmPhaseCLowIndex] = LL_TIM_CHANNEL_CH3N;
  hw->pwm_frequency = static_cast<long>(kPwmHz);
  hw->num_timers = kMotorTimerCount;
  hw->master_timer = htim;
  hw->dead_zone = static_cast<float>(kDeadTimeNs) * kSecondsPerNanosecond *
                 static_cast<float>(kPwmHz);
  hw->interface_type = _HARDWARE_6PWM;

  driver->voltage_power_supply = kSupplyV;
  driver->voltage_limit = kSupplyV;
  driver->pwm_frequency = static_cast<long>(kPwmHz);
  driver->dead_zone = hw->dead_zone;
  driver->params = hw;
  driver->initialized = true;
  for (int phase = 0; phase < kPhaseCount; ++phase) {
    driver->phase_state[phase] = PhaseState::PHASE_OFF;
  }
}

void motion_plant_bind_motor(BLDCMotor *motor, BLDCDriver6PWM *driver, InlineCurrentSense *sense) {
  motor->linkDriver(driver);
  motor->controller = MotionControlType::velocity_openloop;
  motor->voltage_limit = kOpenLoopLimitV;
  motor->velocity_limit = kMaxCmdRadS;
  motor->torque_controller = TorqueControlType::voltage;
  motor->phase_inductance = kPhaseInductanceH;
  motor->axis_inductance = {kPhaseInductanceH, kPhaseInductanceH};
  motor->sensor_direction = Direction::CW;
  sense->linkDriver(driver);
  sense->initialized = true;
  motor->linkCurrentSense(sense);
}

void motion_plant_hold_outputs(TIM_HandleTypeDef *htim) {
  TIM_TypeDef *tim = htim->Instance;
  LL_TIM_CC_EnableChannel(tim, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N | LL_TIM_CHANNEL_CH2 |
                                   LL_TIM_CHANNEL_CH2N | LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
  LL_TIM_EnableCounter(tim);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF);
  tim->BDTR = (tim->BDTR & ~(TIM_BDTR_BKE | TIM_BDTR_BK2E)) | TIM_BDTR_MOE;
}

void motion_plant_calibrate_offsets(void) {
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


void motion_plant_init(void) {
  motion_plant_bind_driver(&driver0, &htim_mot0, &mot_hw[kMotor0Index]);
  motion_plant_bind_driver(&driver1, &htim_mot1, &mot_hw[kMotor1Index]);
  motion_plant_bind_driver(&driver2, &htim_mot2, &mot_hw[kMotor2Index]);
  motion_plant_bind_motor(&motor0, &driver0, &current0);
  motion_plant_bind_motor(&motor1, &driver1, &current1);
  motion_plant_bind_motor(&motor2, &driver2, &current2);
}

void motion_plant_stop(int index) {
  if (index < 0 || index >= kMotorCount) {
    return;
  }
  __HAL_TIM_MOE_DISABLE(pwm_timers[index]);
  motors[index]->disable();
  LL_TIM_EnableCounter(pwm_timers[index]->Instance);
  motor_live[index] = false;
  target_rad_s[index] = 0.0f;
  motors[index]->target = 0.0f;
  memset(&sensorless[index], 0, sizeof(sensorless[index]));
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_RESET);
}

void motion_plant_start(int index) {
  TIM_TypeDef *tim;
  if (index < 0 || index >= kMotorCount) {
    return;
  }
  tim = pwm_timers[index]->Instance;
  tim->ARR = kPwmArr;
  motors[index]->target = target_rad_s[index];
  memset(&sensorless[index], 0, sizeof(sensorless[index]));
  motors[index]->enable();
  drivers[index]->setPhaseState(PhaseState::PHASE_ON, PhaseState::PHASE_ON, PhaseState::PHASE_ON);
  motion_plant_hold_outputs(pwm_timers[index]);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF | TIM_SR_UIF);
  motor_live[index] = true;
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_SET);
}

void motion_plant_disable(int index) {
  if (index < 0 || index >= kMotorCount) {
    return;
  }
  motors[index]->disable();
}

void motion_plant_set_target(int index, float rad_s) {
  if (index < 0 || index >= kMotorCount) {
    return;
  }
  motors[index]->target = rad_s;
}

void motion_plant_phase_terminals(int index, float *ua, float *ub, float *uc) {
  if (ua == NULL || ub == NULL || uc == NULL || index < 0 || index >= kMotorCount) {
    return;
  }
  *ua = motors[index]->Ua;
  *ub = motors[index]->Ub;
  *uc = motors[index]->Uc;
}

void motion_plant_set_phase_voltage(int index, float uq, float ud, float electrical_angle) {
  if (index < 0 || index >= kMotorCount) {
    return;
  }
  motors[index]->setPhaseVoltage(uq, ud, electrical_angle);
}

void motion_plant_current_offsets(int index, float *offset_a, float *offset_b, float *offset_c) {
  if (offset_a == NULL || offset_b == NULL || offset_c == NULL || index < 0 ||
      index >= kMotorCount) {
    return;
  }
  *offset_a = currents[index]->offset_ia;
  *offset_b = currents[index]->offset_ib;
  *offset_c = currents[index]->offset_ic;
}

float motion_plant_offset_volts(int index, int phase) {
  if (index < 0 || index >= kMotorCount) {
    return 0.0f;
  }
  if (phase == kPhaseAIndex) {
    return currents[index]->offset_ia;
  }
  if (phase == kPhaseBIndex) {
    return currents[index]->offset_ib;
  }
  if (phase == kPhaseCIndex) {
    return currents[index]->offset_ic;
  }
  return 0.0f;
}

int motion_plant_sense_pin(int index, int phase) {
  if (index < 0 || index >= kMotorCount) {
    return -1;
  }
  if (phase == kPhaseAIndex) {
    return currents[index]->pinA;
  }
  if (phase == kPhaseBIndex) {
    return currents[index]->pinB;
  }
  if (phase == kPhaseCIndex) {
    return currents[index]->pinC;
  }
  return -1;
}

void motion_plant_phase_currents(int index, float *ia, float *ib, float *ic) {
  PhaseCurrent_s sample;
  if (ia == NULL || ib == NULL || ic == NULL || index < 0 || index >= kMotorCount) {
    return;
  }
  sample = currents[index]->getPhaseCurrents();
  *ia = sample.a;
  *ib = sample.b;
  *ic = sample.c;
}
