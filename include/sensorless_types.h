/**
 * @file sensorless_types.h
 * @brief Plain sensorless-control records.
 *
 * No constructors, methods, or default member initializers. Zero the record
 * with memset before the first sample. That is the C equivalent of the old
 * SensorlessState{} value initialization.
 */
#ifndef SENSORLESS_TYPES_H
#define SENSORLESS_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief PlotJuggler CSV mode column.
 *
 * The numeric values are part of the USB telemetry contract.
 */
typedef enum TelemetryMode {
  TELEMETRY_MODE_IDLE = 0,        /**< Gates off or motor not live. */
  TELEMETRY_MODE_STARTUP = 1,     /**< Open-loop align or ramp. */
  TELEMETRY_MODE_CLOSED_LOOP = 2, /**< Forced-angle closed speed loop. */
  TELEMETRY_MODE_EMERGENCY = 3,   /**< Latched overcurrent or observer loss. */
  TELEMETRY_MODE_TORQUE = 4       /**< Current/torque loop after angle agreement. */
} TelemetryMode;

/**
 * @brief Per-motor sensorless observer, startup, and stall state.
 *
 * One record exists for each motor. The PWM ISR is the only writer while that
 * motor is live.
 */
typedef struct SensorlessState {
  float estimator_i_alpha;           /**< Current-observer alpha current, A. */
  float estimator_i_beta;            /**< Current-observer beta current, A. */
  float bemf_alpha;                  /**< Raw alpha back-EMF estimate, V. */
  float bemf_beta;                   /**< Raw beta back-EMF estimate, V. */
  float bemf_filtered_alpha;         /**< Filtered alpha back-EMF, V. */
  float bemf_filtered_beta;          /**< Filtered beta back-EMF, V. */
  float previous_electrical_angle;   /**< Last atan2 angle used for speed, rad. */
  float bemf_magnitude;              /**< Filtered back-EMF magnitude, V. */
  float electrical_angle;            /**< Angle written to the modulator, rad. */
  float electrical_velocity;         /**< Electrical speed estimate, rad/s. */
  float mechanical_velocity;         /**< Mechanical speed estimate, rad/s. */
  float startup_elapsed;             /**< Time since enable, s. */
  float startup_angle;               /**< Forced open-loop electrical angle, rad. */
  float startup_voltage_command;     /**< Open-loop voltage magnitude, V. */
  float velocity_integrator;         /**< Speed-loop integrator, A. */
  float q_current_integrator;        /**< Q-axis current integrator, unused hold. */
  float d_current_integrator;        /**< D-axis current integrator, unused hold. */
  float q_voltage;                   /**< Applied Q voltage, V. */
  float d_voltage;                   /**< Applied D voltage, V. */
  float q_current;                   /**< Measured Q current, A. */
  float d_current;                   /**< Measured D current, A. */
  float q_current_reference;         /**< Q current or equivalent command, A. */
  bool startup_complete;             /**< Observer lock has finished the open-loop entry. */
  bool emergency_stopped;            /**< Latched trip. Cleared only by a new start. */
  uint8_t overcurrent_count;         /**< Consecutive samples at or above the trip. */
  uint16_t observer_lock_count;      /**< Startup lock progress, samples. */
  uint16_t observer_loss_count;      /**< Closed-loop flux-loss progress, samples. */
  uint16_t bemf_hold;                /**< Samples left to hold a good BEMF lock. */
  uint8_t lock_miss_div;             /**< Divider so lock misses decay slowly. */
  float handoff_blend;               /**< Reserved blend from forced angle to observer. */
  bool handoff_seeded;               /**< Reserved handoff-seeded flag. */
  float tracked_speed;               /**< Forced-field mechanical speed, rad/s. */
  float flux_i_alpha;                /**< Flux-observer alpha current, A. */
  float flux_i_beta;                 /**< Flux-observer beta current, A. */
  float flux_e_alpha;                /**< Flux-observer alpha BEMF, V. */
  float flux_e_beta;                 /**< Flux-observer beta BEMF, V. */
  float pll_angle;                   /**< Rotor PLL angle, rad. */
  float pll_speed;                   /**< Rotor PLL electrical speed, rad/s. */
  float voltage_trim;                /**< Load or current voltage trim, V. */
  float angle_error;                 /**< PLL tracking error, rad. */
  float speed_estimate;              /**< Filtered PLL mechanical speed, rad/s. */
  float peak_filtered;               /**< Filtered phase-current peak, A. */
  float current_baseline;            /**< Learned no-load slow current, A. */
  float current_slow;                /**< Slow current average, A. */
  float current_floor;               /**< Recent current floor, A. */
  float current_high_frac;           /**< Fraction of samples above the high-current mark. */
  float floor_baseline;              /**< Learned current floor, A. */
  float high_frac_baseline;          /**< Learned high-current fraction. */
  bool baseline_frozen;              /**< Baseline learning has finished at this speed. */
  float debug_voltage;               /**< Last alpha-beta voltage magnitude, V. */
  float debug_current;               /**< Last alpha-beta current magnitude, A. */
  float flux_magnitude;              /**< Flux-observer BEMF magnitude, V. */
  float previous_i_alpha;            /**< Previous alpha current, for spike reject. */
  float previous_i_beta;             /**< Previous beta current, for spike reject. */
  uint16_t angle_agree_count;        /**< Samples the forced and PLL angles have agreed. */
  uint16_t current_settled_count;    /**< Samples since the speed command settled. */
  uint16_t stall_samples;            /**< Samples the stall pattern has stayed true. */
  uint16_t recovery_clear_samples;   /**< Samples since the last recovery completed. */
  float recovery_elapsed;            /**< Time inside the active recovery, s. */
  uint8_t recovery_attempts;         /**< Recoveries since the last long clear window. */
  bool recovering;                   /**< Stall recovery sequence is running. */
  bool load_boost;                   /**< Load-boost latch. */
  bool torque_enabled;               /**< Torque loop is allowed to replace forced angle. */
  float trip_ia;                     /**< Phase A current at the latched trip, A. */
  float trip_ib;                     /**< Phase B current at the latched trip, A. */
  float trip_ic;                     /**< Phase C current at the latched trip, A. */
  uint16_t trip_raw_a;               /**< Phase A ADC counts at the latched trip. */
  uint16_t trip_raw_b;               /**< Phase B ADC counts at the latched trip. */
  uint16_t trip_raw_c;               /**< Phase C ADC counts at the latched trip. */
} SensorlessState;

/**
 * @brief One decimated ISR sample queued for the USB fast columns.
 */
typedef struct FastSample {
  uint32_t time_us; /**< micros() stamp. */
  float ia;         /**< Phase A current, A. */
  float ib;         /**< Phase B current, A. */
  float ic;         /**< Phase C current, A. */
  float id;         /**< D-axis current, A. */
  float iq;         /**< Q-axis current, A. */
  float uq;         /**< Q-axis voltage, V. */
  float theta;      /**< Electrical angle, rad. */
  float est;        /**< Mechanical speed estimate, rad/s. */
} FastSample;

#endif
