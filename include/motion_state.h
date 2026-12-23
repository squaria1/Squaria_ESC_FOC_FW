/**
 * @file motion_state.h
 * @brief Shared motor, capture, and command state.
 *
 * These objects used to be file-scope statics in motion_control.cpp. They are
 * plain C objects so the sensorless ISR, the USB poll, and the command parser
 * can share them without a C++ class.
 */
#ifndef MOTION_STATE_H
#define MOTION_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_compat.h"
#include "foc_config.h"
#include "sensorless_types.h"

FOC_BEGIN_EXTERN_C

/** @brief Commanded mechanical speed of each motor, rad/s. */
extern float target_rad_s[kMotorCount];

/** @brief True while that motor's gates are enabled and the ISR should run. */
extern bool motor_live[kMotorCount];

/** @brief True when at least one motor is live. */
extern bool armed;

/** @brief Sensorless record for each motor. */
extern SensorlessState sensorless[kMotorCount];

/** @brief Fast-capture samples still to store. The ISR decrements this. */
extern volatile uint16_t g_capture_remaining;

/** @brief ISR decimation for the fast-capture ring. */
extern volatile uint16_t g_capture_decimation;

/** @brief Requested PlotJuggler rate, Hz. */
extern volatile uint16_t g_telemetry_hz;

/** @brief USB `torque 1` allows the observer torque handoff. */
extern volatile bool g_torque_allowed;

/** @brief USB `recover` requests one stall recovery on motor 0. */
extern volatile bool g_force_recovery;

/** @brief Current-offset calibration has been taken with the pack connected. */
extern bool battery_offset_latched;

/** @brief Fast-capture ring written by the ISR and drained by USB telemetry. */
extern FastSample g_capture[kFastCaptureRingSize];

/** @brief Next write index in g_capture. */
extern volatile uint8_t g_capture_write;

/** @brief Next read index in g_capture. */
extern volatile uint8_t g_capture_read;

FOC_END_EXTERN_C

#endif
