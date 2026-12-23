/**
 * @file motion_telemetry.cpp
 * @brief PlotJuggler CSV publisher and the ISR fast-capture ring.
 *
 * micros()/millis() are the remaining C++ dependencies. USB bytes go through
 * board_debug_write(). The published columns and mode numbers are unchanged.
 */
#include "motion_telemetry.h"

#include "board.h"
#include "board_debug.h"
#include "foc_config.h"
#include "foc_text.h"
#include "motion_plant.h"
#include "motion_state.h"

#include <Arduino.h>

static const char kCsvHeader[] =
    "time,cmd0,est0,cmd1,est1,cmd2,est2,"
    "i0a,i0b,i0c,i1a,i1b,i1c,i2a,i2b,i2c,"
    "vq0,vq1,vq2,vstart0,vstart1,vstart2,"
    "vbat,startup0,emergency0,mode0,startup1,emergency1,mode1,"
    "startup2,emergency2,mode2,adc_hz,telem_hz,"
    "fast_ia,fast_ib,fast_ic,fast_id,fast_iq,fast_uq,fast_theta,fast_est\n";

void motion_telemetry_queue_fast(float ia, float ib, float ic, const SensorlessState *state) {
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
      (uint8_t)((g_capture_write + 1U) & kFastCaptureRingMask);
  if (next == g_capture_read) {
    return;
  }
  FastSample &sample = g_capture[g_capture_write];
  sample.time_us = micros();
  sample.ia = ia;
  sample.ib = ib;
  sample.ic = ic;
  sample.id = state->d_current;
  sample.iq = state->q_current;
  sample.uq = state->q_voltage;
  sample.theta = state->electrical_angle;
  sample.est = state->mechanical_velocity;
  g_capture_write = next;
  --g_capture_remaining;
}

TelemetryMode motion_telemetry_mode(int index) {
  if (sensorless[index].emergency_stopped) {
    return TELEMETRY_MODE_EMERGENCY;
  }
  if (!motor_live[index]) {
    return TELEMETRY_MODE_IDLE;
  }
  if (!sensorless[index].startup_complete) {
    return TELEMETRY_MODE_STARTUP;
  }
  if (sensorless[index].torque_enabled) {
    return TELEMETRY_MODE_TORQUE;
  }
  return TELEMETRY_MODE_CLOSED_LOOP;
}

void motion_telemetry_poll_battery(void) {
  const float battery = board_battery_voltage();
  if (battery < kBatteryRemovedVoltageV) {
    battery_offset_latched = false;
    return;
  }
  if (battery_offset_latched || battery < kMinimumCalibrationBatteryVoltageV) {
    return;
  }
  if (motor_live[kMotor0Index] || motor_live[kMotor1Index] || motor_live[kMotor2Index]) {
    return;
  }
  motion_plant_calibrate_offsets();
  battery_offset_latched = true;
  foc_printf("battery %4.1f V  current offsets calibrated\r\n", battery);
}

void motion_telemetry_publish(void) {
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
  static const char *pending = NULL;
  static size_t pending_length = 0;
  static size_t pending_offset = 0;
  const uint32_t now = millis();
  const uint32_t now_us = micros();
  const bool dtr = board_usb_dtr();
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
    pending = NULL;
    pending_length = 0;
    pending_offset = 0;
    csv_header_sent = false;
    last_telemetry_us = 0;
  } else if (pending == NULL || pending_offset >= pending_length) {
    pending = NULL;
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
        float i0a = 0.0f;
        float i0b = 0.0f;
        float i0c = 0.0f;
        float i1a = 0.0f;
        float i1b = 0.0f;
        float i1c = 0.0f;
        float i2a = 0.0f;
        float i2b = 0.0f;
        float i2c = 0.0f;
        motion_plant_phase_currents(kMotor0Index, &i0a, &i0b, &i0c);
        motion_plant_phase_currents(kMotor1Index, &i1a, &i1b, &i1c);
        motion_plant_phase_currents(kMotor2Index, &i2a, &i2b, &i2c);
        const size_t length = foc_snprintf(
            telemetry, sizeof(telemetry),
            "%.6f,"
            "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.1f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.0f,%.0f,,,,,,,,\n",
            (float)now_us * kSecondsPerMicrosecond, target_rad_s[kMotor0Index],
            sensorless[kMotor0Index].mechanical_velocity, target_rad_s[kMotor1Index],
            sensorless[kMotor1Index].mechanical_velocity, target_rad_s[kMotor2Index],
            sensorless[kMotor2Index].mechanical_velocity, i0a, i0b, i0c, i1a, i1b, i1c, i2a, i2b, i2c,
            sensorless[kMotor0Index].q_voltage, sensorless[kMotor1Index].q_voltage,
            sensorless[kMotor2Index].q_voltage, sensorless[kMotor0Index].startup_voltage_command,
            sensorless[kMotor1Index].startup_voltage_command, sensorless[kMotor2Index].startup_voltage_command,
            slow_vbat, sensorless[kMotor0Index].startup_complete ? 1U : 0U,
            sensorless[kMotor0Index].emergency_stopped ? 1U : 0U, (unsigned)motion_telemetry_mode(kMotor0Index),
            sensorless[kMotor1Index].startup_complete ? 1U : 0U, sensorless[kMotor1Index].emergency_stopped ? 1U : 0U,
            (unsigned)motion_telemetry_mode(kMotor1Index), sensorless[kMotor2Index].startup_complete ? 1U : 0U,
            sensorless[kMotor2Index].emergency_stopped ? 1U : 0U, (unsigned)motion_telemetry_mode(kMotor2Index),
            (float)adc_hz, (float)telem_hz);
        if (length > 0U && length + 1U < sizeof(telemetry)) {
          pending = telemetry;
          pending_length = length;
          pending_offset = 0;
        }
      }
    }
  }

  if (dtr && (pending == NULL || pending_offset >= pending_length) &&
      g_capture_read != g_capture_write) {
    const FastSample sample = g_capture[g_capture_read];
    g_capture_read =
        (uint8_t)((g_capture_read + 1U) & kFastCaptureRingMask);
    const size_t length = foc_snprintf(
        telemetry, sizeof(telemetry),
        "%.6f,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n",
        (float)sample.time_us * kSecondsPerMicrosecond, sample.ia, sample.ib, sample.ic, sample.id, sample.iq,
        sample.uq, sample.theta, sample.est);
    if (length > 0U && length + 1U < sizeof(telemetry)) {
      pending = telemetry;
      pending_length = length;
      pending_offset = 0;
    }
  }

  if (dtr && pending != NULL && pending_offset < pending_length) {
    const size_t written = board_debug_write(
        reinterpret_cast<const uint8_t *>(pending + pending_offset),
        (uint32_t)(pending_length - pending_offset));
    pending_offset += written;
  }
}
