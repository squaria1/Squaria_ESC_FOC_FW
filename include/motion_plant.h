/**
 * @file motion_plant.h
 * @brief C plant API used by the sensorless loop.
 *
 * Two implementations provide these functions. motion_plant.cpp is the
 * SimpleFOC plant. motion_plant_baremetal.c is the sine-PWM plant. Select one
 * with MOTION_PLANT_BAREMETAL in motion_plant_select.h. The sensorless loop
 * does not include either implementation.
 */
#ifndef MOTION_PLANT_H
#define MOTION_PLANT_H

#include <stdint.h>

#include "foc_compat.h"
#include "foc_config.h"
#include "stm32g4xx_hal.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief ADC pins, gate LED, and advanced timer for one motor.
 */
typedef struct MotorBinding {
  int pin_a;             /**< Arduino analog pin for phase A current. */
  int pin_b;             /**< Arduino analog pin for phase B current. */
  int pin_c;             /**< Arduino analog pin for phase C current. */
  uint16_t gate_pin;     /**< GPIOD pin that shows the gate-enable LED. */
  TIM_TypeDef *tim;      /**< Advanced timer that drives the six switches. */
} MotorBinding;

/** @brief Pin and timer binding for motors 0..2. Defined in motion_plant.cpp. */
extern const MotorBinding kMotorBind[kMotorCount];

/**
 * @brief Enable the six PWM channels, the counter, and MOE.
 * @param htim Advanced-timer handle. Not NULL.
 *
 * SimpleFOC can leave the advanced-timer outputs disabled. OSSI then holds
 * every INH/INL pin low, which looks like "no switching" even though the motor
 * is live.
 */
void motion_plant_hold_outputs(TIM_HandleTypeDef *htim);

/**
 * @brief Attach the three SimpleFOC drivers to the board timers.
 *
 * Does not enable the gate outputs and does not calibrate current offsets.
 */
void motion_plant_init(void);

/**
 * @brief Average the inline current-sense offsets while the phases are off.
 *
 * Caller must already have a valid ADC scan. Sixteen samples are taken.
 */
void motion_plant_calibrate_offsets(void);

/**
 * @brief Disable one motor, clear its command, and zero its sensorless record.
 * @param index Motor index, 0..2. Ignored when out of range.
 */
void motion_plant_stop(int index);

/**
 * @brief Enable one motor and force its phase state on.
 * @param index Motor index, 0..2. Ignored when out of range.
 *
 * The sensorless record is zeroed. The timer counter is left running.
 */
void motion_plant_start(int index);

/**
 * @brief Force the phase compare values to zero without clearing command state.
 * @param index Motor index, 0..2.
 */
void motion_plant_disable(int index);

/**
 * @brief Store the mechanical target used as plant bookkeeping.
 * @param index Motor index, 0..2.
 * @param rad_s Mechanical target in rad/s.
 *
 * The sensorless loop owns the angle. This does not start an integrator.
 */
void motion_plant_set_target(int index, float rad_s);

/**
 * @brief Read the last phase terminal voltages applied by SimpleFOC.
 * @param index Motor index, 0..2.
 * @param ua Phase A terminal voltage, V. Not NULL.
 * @param ub Phase B terminal voltage, V. Not NULL.
 * @param uc Phase C terminal voltage, V. Not NULL.
 */
void motion_plant_phase_terminals(int index, float *ua, float *ub, float *uc);

/**
 * @brief Apply a polar voltage with centered sine PWM.
 * @param index Motor index, 0..2.
 * @param uq Q-axis voltage, V.
 * @param ud D-axis voltage, V.
 * @param electrical_angle Electrical angle, rad.
 *
 * SimpleFOC and the bare-metal plant both use inverse Park, inverse Clarke,
 * then add supply/2. The reported terminal voltages are those centered values.
 */
void motion_plant_set_phase_voltage(int index, float uq, float ud, float electrical_angle);

/**
 * @brief Copy the calibrated current-sense voltage offsets.
 * @param index Motor index, 0..2.
 * @param offset_a Phase A offset, V. Not NULL.
 * @param offset_b Phase B offset, V. Not NULL.
 * @param offset_c Phase C offset, V. Not NULL.
 */
void motion_plant_current_offsets(int index, float *offset_a, float *offset_b, float *offset_c);

/**
 * @brief Read one calibrated offset.
 * @param index Motor index, 0..2.
 * @param phase Phase index, 0=A, 1=B, 2=C.
 * @return Offset in volts, or 0 when the indexes are out of range.
 */
float motion_plant_offset_volts(int index, int phase);

/**
 * @brief Arduino pin number of one current-sense input.
 * @param index Motor index, 0..2.
 * @param phase Phase index, 0=A, 1=B, 2=C.
 * @return Pin number, or -1 when the indexes are out of range.
 */
int motion_plant_sense_pin(int index, int phase);

/**
 * @brief Read the three phase currents from the SimpleFOC sense object.
 * @param index Motor index, 0..2.
 * @param ia Phase A current, A. Not NULL.
 * @param ib Phase B current, A. Not NULL.
 * @param ic Phase C current, A. Not NULL.
 */
void motion_plant_phase_currents(int index, float *ia, float *ib, float *ic);

FOC_END_EXTERN_C

#endif
