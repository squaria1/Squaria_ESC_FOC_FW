/**
 * @file motion_telemetry.cpp
 * @brief PlotJuggler CSV publisher and the ISR fast-capture ring.
 *
 * SerialUSB and micros()/millis() are the C++ dependencies. The published
 * columns and mode numbers are unchanged.
 */
#include "motion_telemetry.h"

#include "board.h"
#include "foc_config.h"
#include "motion_plant.h"
#include "motion_state.h"

#include <Arduino.h>
#include <stdio.h>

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
  printf("battery %4.1f V  current offsets calibrated\r\n", (double)(battery));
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
        const int length = snprintf(
            telemetry, sizeof(telemetry),
            "%.6f,"
            "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.1f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.0f,%.0f,,,,,,,,\n",
            (double)(now_us) * kSecondsPerMicrosecond,
            (double)(target_rad_s[kMotor0Index]),
            (double)(sensorless[kMotor0Index].mechanical_velocity),
            (double)(target_rad_s[kMotor1Index]),
            (double)(sensorless[kMotor1Index].mechanical_velocity),
            (double)(target_rad_s[kMotor2Index]),
            (double)(sensorless[kMotor2Index].mechanical_velocity),
            (double)(i0a), (double)(i0b), (double)(i0c),
            (double)(i1a), (double)(i1b), (double)(i1c),
            (double)(i2a), (double)(i2b), (double)(i2c),
            (double)(sensorless[kMotor0Index].q_voltage),
            (double)(sensorless[kMotor1Index].q_voltage),
            (double)(sensorless[kMotor2Index].q_voltage),
            (double)(sensorless[kMotor0Index].startup_voltage_command),
            (double)(sensorless[kMotor1Index].startup_voltage_command),
            (double)(sensorless[kMotor2Index].startup_voltage_command),
            (double)(slow_vbat),
            sensorless[kMotor0Index].startup_complete ? 1U : 0U,
            sensorless[kMotor0Index].emergency_stopped ? 1U : 0U,
            (unsigned)(motion_telemetry_mode(kMotor0Index)),
            sensorless[kMotor1Index].startup_complete ? 1U : 0U,
            sensorless[kMotor1Index].emergency_stopped ? 1U : 0U,
            (unsigned)(motion_telemetry_mode(kMotor1Index)),
            sensorless[kMotor2Index].startup_complete ? 1U : 0U,
            sensorless[kMotor2Index].emergency_stopped ? 1U : 0U,
            (unsigned)(motion_telemetry_mode(kMotor2Index)),
            (double)(adc_hz), (double)(telem_hz));
        if (length > 0 && (size_t)(length) < sizeof(telemetry)) {
          pending = telemetry;
          pending_length = (size_t)(length);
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
    int length = snprintf(telemetry, sizeof(telemetry), "%.6f",
                          (double)(sample.time_us) * kSecondsPerMicrosecond);
    for (uint8_t i = 0; i < kFastCaptureLeadingEmptyColumns && length > 0 &&
                         (size_t)(length) + 1U < sizeof(telemetry);
         ++i) {
      telemetry[length++] = ',';
    }
    if (length > 0 && (size_t)(length) < sizeof(telemetry)) {
      const int extra = snprintf(
          telemetry + length, sizeof(telemetry) - (size_t)(length),
          "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n",
          (double)(sample.ia), (double)(sample.ib),
          (double)(sample.ic), (double)(sample.id),
          (double)(sample.iq), (double)(sample.uq),
          (double)(sample.theta), (double)(sample.est));
      if (extra > 0 && (size_t)(length + extra) < sizeof(telemetry)) {
        length += extra;
      } else {
        length = -1;
      }
    }
    if (length > 0 && (size_t)(length) < sizeof(telemetry)) {
      pending = telemetry;
      pending_length = (size_t)(length);
      pending_offset = 0;
    }
  }

  if (dtr && pending != NULL && pending_offset < pending_length) {
    const int available = SerialUSB.availableForWrite();
    if (available > 0) {
      const size_t remaining = pending_length - pending_offset;
      const size_t chunk =
          (size_t)(available) < remaining ? (size_t)(available) : remaining;
      const size_t written = SerialUSB.write(
          reinterpret_cast<const uint8_t *>(pending + pending_offset), chunk);
      pending_offset += written;
    }
  }
}
