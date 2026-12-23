/**
 * @file motion_sensorless.h
 * @brief Sensorless observer, startup ramp, stall recovery, and torque handoff.
 *
 * The PWM ISR calls motion_sensorless_run() once per live motor. The other
 * functions are the pieces of that step. They take pointers, not C++ references,
 * so the same declarations can be compiled as C after SimpleFOC is removed
 * from the plant boundary.
 */
#ifndef MOTION_SENSORLESS_H
#define MOTION_SENSORLESS_H

#include "foc_compat.h"
#include "sensorless_types.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Start a coast-and-reacquire sequence without repeating the 6 s ramp.
 * @param state Motor record. Ignored when NULL, already recovering, or still in startup.
 */
void motion_sensorless_begin_recovery(SensorlessState *state);

/**
 * @brief Latch a motor off and keep the trip visible to telemetry.
 * @param index Motor index, 0..2.
 *
 * Clears MOE, disables the plant, and drives the gate LED off. The emergency
 * flag stays set until the next explicit start.
 */
void motion_sensorless_latch_emergency(int index);

/**
 * @brief One Euler step of the damped flux observer.
 * @param state Observer record. Not NULL.
 * @param v_alpha Applied alpha voltage, V.
 * @param v_beta Applied beta voltage, V.
 * @param i_alpha Measured alpha current, A.
 * @param i_beta Measured beta current, A.
 *
 * A current-sample spike is ignored. A large prediction residual is still
 * applied, or a bad BEMF estimate would never recover.
 */
void motion_sensorless_update_flux(SensorlessState *state, float v_alpha, float v_beta,
                                   float i_alpha, float i_beta);

/**
 * @brief Track the flux vector with a limited PLL.
 * @param state Observer record. Not NULL.
 * @param direction +1 or -1, matching the speed command sign.
 */
void motion_sensorless_update_pll(SensorlessState *state, float direction);

/**
 * @brief Closed-loop torque voltage step used after angle agreement.
 * @param index Motor index, 0..2.
 * @param state Observer record. Not NULL.
 * @param cmd Mechanical speed command, rad/s.
 * @param i_alpha Measured alpha current, A.
 * @param i_beta Measured beta current, A.
 * @param ia Phase A current, A.
 * @param ib Phase B current, A.
 * @param ic Phase C current, A.
 * @param phase_peak Peak of the three phase currents, A.
 */
void motion_sensorless_apply_torque(int index, SensorlessState *state, float cmd, float i_alpha,
                                    float i_beta, float ia, float ib, float ic, float phase_peak);

/**
 * @brief One sensorless control step for a live motor.
 * @param index Motor index, 0..2.
 *
 * Returns immediately when the motor is not live or is emergency-stopped.
 * Inactive motors must not be passed in if the caller wants to skip the math;
 * the function also checks motor_live.
 */
void motion_sensorless_run(int index);

FOC_END_EXTERN_C

#endif
