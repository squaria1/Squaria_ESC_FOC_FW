/**
 * @file motion_state.c
 * @brief Definitions for the shared motor and telemetry state.
 *
 * This file is already C. The matching declarations are in motion_state.h.
 */
#include "motion_state.h"

float target_rad_s[kMotorCount];
bool motor_live[kMotorCount];
bool armed = false;
SensorlessState sensorless[kMotorCount];
volatile uint16_t g_capture_remaining = 0;
volatile uint16_t g_capture_decimation = kDefaultCaptureDecimation;
volatile uint16_t g_telemetry_hz = kDefaultTelemetryRateHz;
volatile bool g_torque_allowed = false;
volatile bool g_force_recovery = false;
bool battery_offset_latched = false;
FastSample g_capture[kFastCaptureRingSize];
volatile uint8_t g_capture_write = 0;
volatile uint8_t g_capture_read = 0;
