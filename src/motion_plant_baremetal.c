/**
 * @file motion_plant_baremetal.c
 * @brief Sine-PWM 3-phase inverter. No SimpleFOC.
 *
 * Built only when MOTION_PLANT_BAREMETAL is defined. The board already programs
 * TIM1, TIM8, and TIM20 as center-aligned complementary PWM with dead time.
 * This file clears the compare registers and, on each set_phase_voltage call,
 * runs the same centered sine PWM SimpleFOC uses by default:
 * inverse Park, inverse Clarke, then add supply/2.
 *
 * The open-loop angle ramp stays in motion_sensorless.c. This plant does not
 * integrate speed and does not configure hall sensors, encoders, or trapezoidal
 * commutation. Current feedback is the existing inline ADC scan.
 */
#include "motion_plant_select.h"

#ifdef MOTION_PLANT_BAREMETAL

#include "motion_plant.h"

#include "board.h"
#include "foc_config.h"
#include "motion_state.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stm32g4xx_ll_tim.h>

/** @brief Sine-table length. One electrical revolution. */
#define PLANT_SINE_SIZE 256
/** @brief Index mask for PLANT_SINE_SIZE. */
#define PLANT_SINE_MASK 255
/** @brief Table entries in a quarter turn. Cosine is sine shifted by this. */
#define PLANT_SINE_QUARTER 64
/** @brief Two pi, matching the sensorless wrap. */
#define PLANT_TWO_PI (6.28318530718f)
/** @brief Table steps per radian. */
#define PLANT_SINE_PER_RAD (256.0f / PLANT_TWO_PI)

/**
 * @brief Sine samples for one turn, index 0 at angle 0.
 */
static const float plant_sine[PLANT_SINE_SIZE] = {
    0.00000000f, 0.02454123f, 0.04906767f, 0.07356456f,
    0.09801714f, 0.12241068f, 0.14673047f, 0.17096189f,
    0.19509032f, 0.21910124f, 0.24298018f, 0.26671276f,
    0.29028468f, 0.31368174f, 0.33688985f, 0.35989504f,
    0.38268343f, 0.40524131f, 0.42755509f, 0.44961133f,
    0.47139674f, 0.49289819f, 0.51410274f, 0.53499762f,
    0.55557023f, 0.57580819f, 0.59569930f, 0.61523159f,
    0.63439328f, 0.65317284f, 0.67155895f, 0.68954054f,
    0.70710678f, 0.72424708f, 0.74095113f, 0.75720885f,
    0.77301045f, 0.78834643f, 0.80320753f, 0.81758481f,
    0.83146961f, 0.84485357f, 0.85772861f, 0.87008699f,
    0.88192126f, 0.89322430f, 0.90398929f, 0.91420976f,
    0.92387953f, 0.93299280f, 0.94154407f, 0.94952818f,
    0.95694034f, 0.96377607f, 0.97003125f, 0.97570213f,
    0.98078528f, 0.98527764f, 0.98917651f, 0.99247953f,
    0.99518473f, 0.99729046f, 0.99879546f, 0.99969882f,
    1.00000000f, 0.99969882f, 0.99879546f, 0.99729046f,
    0.99518473f, 0.99247953f, 0.98917651f, 0.98527764f,
    0.98078528f, 0.97570213f, 0.97003125f, 0.96377607f,
    0.95694034f, 0.94952818f, 0.94154407f, 0.93299280f,
    0.92387953f, 0.91420976f, 0.90398929f, 0.89322430f,
    0.88192126f, 0.87008699f, 0.85772861f, 0.84485357f,
    0.83146961f, 0.81758481f, 0.80320753f, 0.78834643f,
    0.77301045f, 0.75720885f, 0.74095113f, 0.72424708f,
    0.70710678f, 0.68954054f, 0.67155895f, 0.65317284f,
    0.63439328f, 0.61523159f, 0.59569930f, 0.57580819f,
    0.55557023f, 0.53499762f, 0.51410274f, 0.49289819f,
    0.47139674f, 0.44961133f, 0.42755509f, 0.40524131f,
    0.38268343f, 0.35989504f, 0.33688985f, 0.31368174f,
    0.29028468f, 0.26671276f, 0.24298018f, 0.21910124f,
    0.19509032f, 0.17096189f, 0.14673047f, 0.12241068f,
    0.09801714f, 0.07356456f, 0.04906767f, 0.02454123f,
    0.00000000f, -0.02454123f, -0.04906767f, -0.07356456f,
    -0.09801714f, -0.12241068f, -0.14673047f, -0.17096189f,
    -0.19509032f, -0.21910124f, -0.24298018f, -0.26671276f,
    -0.29028468f, -0.31368174f, -0.33688985f, -0.35989504f,
    -0.38268343f, -0.40524131f, -0.42755509f, -0.44961133f,
    -0.47139674f, -0.49289819f, -0.51410274f, -0.53499762f,
    -0.55557023f, -0.57580819f, -0.59569930f, -0.61523159f,
    -0.63439328f, -0.65317284f, -0.67155895f, -0.68954054f,
    -0.70710678f, -0.72424708f, -0.74095113f, -0.75720885f,
    -0.77301045f, -0.78834643f, -0.80320753f, -0.81758481f,
    -0.83146961f, -0.84485357f, -0.85772861f, -0.87008699f,
    -0.88192126f, -0.89322430f, -0.90398929f, -0.91420976f,
    -0.92387953f, -0.93299280f, -0.94154407f, -0.94952818f,
    -0.95694034f, -0.96377607f, -0.97003125f, -0.97570213f,
    -0.98078528f, -0.98527764f, -0.98917651f, -0.99247953f,
    -0.99518473f, -0.99729046f, -0.99879546f, -0.99969882f,
    -1.00000000f, -0.99969882f, -0.99879546f, -0.99729046f,
    -0.99518473f, -0.99247953f, -0.98917651f, -0.98527764f,
    -0.98078528f, -0.97570213f, -0.97003125f, -0.96377607f,
    -0.95694034f, -0.94952818f, -0.94154407f, -0.93299280f,
    -0.92387953f, -0.91420976f, -0.90398929f, -0.89322430f,
    -0.88192126f, -0.87008699f, -0.85772861f, -0.84485357f,
    -0.83146961f, -0.81758481f, -0.80320753f, -0.78834643f,
    -0.77301045f, -0.75720885f, -0.74095113f, -0.72424708f,
    -0.70710678f, -0.68954054f, -0.67155895f, -0.65317284f,
    -0.63439328f, -0.61523159f, -0.59569930f, -0.57580819f,
    -0.55557023f, -0.53499762f, -0.51410274f, -0.49289819f,
    -0.47139674f, -0.44961133f, -0.42755509f, -0.40524131f,
    -0.38268343f, -0.35989504f, -0.33688985f, -0.31368174f,
    -0.29028468f, -0.26671276f, -0.24298018f, -0.21910124f,
    -0.19509032f, -0.17096189f, -0.14673047f, -0.12241068f,
    -0.09801714f, -0.07356456f, -0.04906767f, -0.02454123f,
};

static TIM_HandleTypeDef *const plant_timers[kMotorCount] = {&htim_mot0, &htim_mot1, &htim_mot2};
static float plant_offset_v[kMotorCount][kPhaseCount];
static float plant_ua[kMotorCount];
static float plant_ub[kMotorCount];
static float plant_uc[kMotorCount];
static float plant_target[kMotorCount];

/**
 * @brief Report whether a motor index is 0..2.
 * @param index Motor index.
 * @return true when the index is in range.
 */
static bool plant_index_ok(int index) {
  return index >= 0 && index < kMotorCount;
}

/**
 * @brief Clamp a float.
 * @param value Sample.
 * @param low Inclusive lower bound.
 * @param high Inclusive upper bound.
 * @return The clamped sample.
 */
static float plant_clamp(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

/**
 * @brief Busy-wait used only while calibrating offsets.
 * @param us Delay in microseconds. Not exact; calibration averages it out.
 */
static void plant_delay_us(uint32_t us) {
  volatile uint32_t cycles = (kSysClkHz / 1000000UL) * us / 5U;
  while (cycles != 0U) {
    --cycles;
  }
}

/**
 * @brief Sine and cosine from the table, with linear interpolation.
 * @param angle_rad Electrical angle, radians. Wrapped into one turn.
 * @param sin_out Sine. Not NULL.
 * @param cos_out Cosine. Not NULL.
 */
static void plant_sincos(float angle_rad, float *sin_out, float *cos_out) {
  float scaled;
  float frac;
  int index;
  int next;
  int cos_index;
  int cos_next;
  /* One adjustment covers the (-pi, pi] angles the sensorless loop passes. */
  if (angle_rad < 0.0f) {
    angle_rad += PLANT_TWO_PI;
  } else if (angle_rad >= PLANT_TWO_PI) {
    angle_rad -= PLANT_TWO_PI;
  }
  scaled = angle_rad * PLANT_SINE_PER_RAD;
  index = (int)scaled;
  frac = scaled - (float)index;
  index &= PLANT_SINE_MASK;
  next = (index + 1) & PLANT_SINE_MASK;
  cos_index = (index + PLANT_SINE_QUARTER) & PLANT_SINE_MASK;
  cos_next = (cos_index + 1) & PLANT_SINE_MASK;
  *sin_out = plant_sine[index] + frac * (plant_sine[next] - plant_sine[index]);
  *cos_out = plant_sine[cos_index] + frac * (plant_sine[cos_next] - plant_sine[cos_index]);
}

/**
 * @brief Convert a phase terminal voltage to a compare value.
 * @param tim Advanced timer. ARR is kPwmArr.
 * @param volts Phase voltage after centering, volts.
 * @return CCR in 0..ARR. Hardware dead time makes the low side.
 */
static uint32_t plant_volts_to_ccr(const TIM_TypeDef *tim, float volts) {
  float limited = plant_clamp(volts, 0.0f, kSupplyV);
  float counts = (limited / kSupplyV) * (float)(tim->ARR + 1U);
  uint32_t ccr = (uint32_t)counts;
  if (ccr > tim->ARR) {
    ccr = tim->ARR;
  }
  return ccr;
}

/**
 * @brief Write three compare registers so they load on the same update.
 * @param tim Advanced timer. Not NULL.
 * @param ua Phase A terminal voltage, V.
 * @param ub Phase B terminal voltage, V.
 * @param uc Phase C terminal voltage, V.
 */
static void plant_write_pwm(TIM_TypeDef *tim, float ua, float ub, float uc) {
  LL_TIM_DisableUpdateEvent(tim);
  tim->CCR1 = plant_volts_to_ccr(tim, ua);
  tim->CCR2 = plant_volts_to_ccr(tim, ub);
  tim->CCR3 = plant_volts_to_ccr(tim, uc);
  LL_TIM_EnableUpdateEvent(tim);
}

/**
 * @brief Zero one timer's compare values. Does not change dead time or MOE.
 * @param tim Advanced timer. Not NULL.
 */
static void plant_pwm_clear(TIM_TypeDef *tim) {
  tim->ARR = kPwmArr;
  plant_write_pwm(tim, 0.0f, 0.0f, 0.0f);
}

/**
 * @brief Read one scanned ADC pin as volts.
 * @param pin Arduino pin number from kMotorBind.
 * @return ADC voltage, 0..3.3 V.
 */
static float plant_adc_volts(int pin) {
  return (float)board_adc_raw(pin) * kAdcVPerCount;
}

void motion_plant_init(void) {
  int index;
  for (index = 0; index < kMotorCount; ++index) {
    plant_pwm_clear(plant_timers[index]->Instance);
    plant_ua[index] = 0.0f;
    plant_ub[index] = 0.0f;
    plant_uc[index] = 0.0f;
    plant_target[index] = 0.0f;
  }
}

void motion_plant_calibrate_offsets(void) {
  int sample;
  int motor;
  for (motor = 0; motor < kMotorCount; ++motor) {
    plant_offset_v[motor][kPhaseAIndex] = 0.0f;
    plant_offset_v[motor][kPhaseBIndex] = 0.0f;
    plant_offset_v[motor][kPhaseCIndex] = 0.0f;
  }
  for (sample = 0; sample < kCurrentCalibrationSampleCount; ++sample) {
    plant_delay_us(kCurrentCalibrationSampleDelayUs);
    (void)board_adc_scan();
    for (motor = 0; motor < kMotorCount; ++motor) {
      plant_offset_v[motor][kPhaseAIndex] += plant_adc_volts(kMotorBind[motor].pin_a);
      plant_offset_v[motor][kPhaseBIndex] += plant_adc_volts(kMotorBind[motor].pin_b);
      plant_offset_v[motor][kPhaseCIndex] += plant_adc_volts(kMotorBind[motor].pin_c);
    }
  }
  for (motor = 0; motor < kMotorCount; ++motor) {
    plant_offset_v[motor][kPhaseAIndex] /= (float)kCurrentCalibrationSampleCount;
    plant_offset_v[motor][kPhaseBIndex] /= (float)kCurrentCalibrationSampleCount;
    plant_offset_v[motor][kPhaseCIndex] /= (float)kCurrentCalibrationSampleCount;
  }
}

void motion_plant_stop(int index) {
  if (!plant_index_ok(index)) {
    return;
  }
  __HAL_TIM_MOE_DISABLE(plant_timers[index]);
  plant_pwm_clear(plant_timers[index]->Instance);
  LL_TIM_EnableCounter(plant_timers[index]->Instance);
  motor_live[index] = false;
  target_rad_s[index] = 0.0f;
  plant_target[index] = 0.0f;
  plant_ua[index] = 0.0f;
  plant_ub[index] = 0.0f;
  plant_uc[index] = 0.0f;
  memset(&sensorless[index], 0, sizeof(sensorless[index]));
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_RESET);
}

void motion_plant_start(int index) {
  TIM_TypeDef *tim;
  if (!plant_index_ok(index)) {
    return;
  }
  tim = plant_timers[index]->Instance;
  tim->ARR = kPwmArr;
  plant_target[index] = target_rad_s[index];
  plant_ua[index] = 0.0f;
  plant_ub[index] = 0.0f;
  plant_uc[index] = 0.0f;
  plant_write_pwm(tim, 0.0f, 0.0f, 0.0f);
  memset(&sensorless[index], 0, sizeof(sensorless[index]));
  motion_plant_hold_outputs(plant_timers[index]);
  tim->SR = ~(TIM_SR_BIF | TIM_SR_B2IF | TIM_SR_UIF);
  motor_live[index] = true;
  HAL_GPIO_WritePin(GPIOD, kMotorBind[index].gate_pin, GPIO_PIN_SET);
}

void motion_plant_disable(int index) {
  if (!plant_index_ok(index)) {
    return;
  }
  plant_pwm_clear(plant_timers[index]->Instance);
}

void motion_plant_set_target(int index, float rad_s) {
  if (!plant_index_ok(index)) {
    return;
  }
  plant_target[index] = rad_s;
}

void motion_plant_phase_terminals(int index, float *ua, float *ub, float *uc) {
  if (!plant_index_ok(index) || ua == NULL || ub == NULL || uc == NULL) {
    return;
  }
  *ua = plant_ua[index];
  *ub = plant_ub[index];
  *uc = plant_uc[index];
}

void motion_plant_set_phase_voltage(int index, float uq, float ud, float electrical_angle) {
  float sin_angle;
  float cos_angle;
  float u_alpha;
  float u_beta;
  float ua;
  float ub;
  float uc;
  float half_sqrt3;
  if (!plant_index_ok(index)) {
    return;
  }
  if (!isfinite(uq) || !isfinite(ud) || !isfinite(electrical_angle)) {
    plant_write_pwm(plant_timers[index]->Instance, 0.0f, 0.0f, 0.0f);
    return;
  }
  plant_sincos(electrical_angle, &sin_angle, &cos_angle);
  u_alpha = cos_angle * ud - sin_angle * uq;
  u_beta = sin_angle * ud + cos_angle * uq;
  half_sqrt3 = kSqrtThree * 0.5f;
  ua = u_alpha;
  ub = -0.5f * u_alpha + half_sqrt3 * u_beta;
  uc = -0.5f * u_alpha - half_sqrt3 * u_beta;
  ua += kSupplyV * 0.5f;
  ub += kSupplyV * 0.5f;
  uc += kSupplyV * 0.5f;
  plant_ua[index] = ua;
  plant_ub[index] = ub;
  plant_uc[index] = uc;
  plant_write_pwm(plant_timers[index]->Instance, ua, ub, uc);
}

void motion_plant_current_offsets(int index, float *offset_a, float *offset_b, float *offset_c) {
  if (!plant_index_ok(index) || offset_a == NULL || offset_b == NULL || offset_c == NULL) {
    return;
  }
  *offset_a = plant_offset_v[index][kPhaseAIndex];
  *offset_b = plant_offset_v[index][kPhaseBIndex];
  *offset_c = plant_offset_v[index][kPhaseCIndex];
}

float motion_plant_offset_volts(int index, int phase) {
  if (!plant_index_ok(index) || phase < 0 || phase >= kPhaseCount) {
    return 0.0f;
  }
  return plant_offset_v[index][phase];
}

int motion_plant_sense_pin(int index, int phase) {
  if (!plant_index_ok(index)) {
    return -1;
  }
  if (phase == kPhaseAIndex) {
    return kMotorBind[index].pin_a;
  }
  if (phase == kPhaseBIndex) {
    return kMotorBind[index].pin_b;
  }
  if (phase == kPhaseCIndex) {
    return kMotorBind[index].pin_c;
  }
  return -1;
}

void motion_plant_phase_currents(int index, float *ia, float *ib, float *ic) {
  if (!plant_index_ok(index) || ia == NULL || ib == NULL || ic == NULL) {
    return;
  }
  *ia = (plant_adc_volts(kMotorBind[index].pin_a) - plant_offset_v[index][kPhaseAIndex]) *
        kCurrentCalibrationGainAperV;
  *ib = (plant_adc_volts(kMotorBind[index].pin_b) - plant_offset_v[index][kPhaseBIndex]) *
        kCurrentCalibrationGainAperV;
  *ic = (plant_adc_volts(kMotorBind[index].pin_c) - plant_offset_v[index][kPhaseCIndex]) *
        kCurrentCalibrationGainAperV;
}

#endif /* MOTION_PLANT_BAREMETAL */
