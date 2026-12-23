/**
 * @file motion_command.cpp
 * @brief USB CDC line parser.
 *
 * Command bytes come from the USB CDC receive queue. The parse and command
 * functions are declared with C linkage.
 */
#include "motion_command.h"

#include "board.h"
#include "board_debug.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_text.h"
#include "motion_control.h"
#include "motion_plant.h"
#include "motion_state.h"
#include "receiver_input.h"

#include <string.h>

bool motion_parse_float(const char **text, float *value) {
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
    parsed = parsed * (float)(kDecimalRadix) +
             (float)(*s - '0');
    ++s;
  }
  if (*s == '.') {
    ++s;
    float place = kDecimalFractionStep;
    while (*s >= '0' && *s <= '9') {
      parsed += (float)(*s - '0') * place;
      place *= kDecimalFractionStep;
      ++s;
    }
  }
  *text = s;
  *value = sign * parsed;
  return true;
}

void motion_command_apply_targets(void) {
  motion_control_arm(true);
  foc_printf("targets %6.2f %6.2f %6.2f rad/s  live %u%u%u\r\n", target_rad_s[kMotor0Index],
             target_rad_s[kMotor1Index], target_rad_s[kMotor2Index], motor_live[kMotor0Index] ? 1U : 0U,
             motor_live[kMotor1Index] ? 1U : 0U, motor_live[kMotor2Index] ? 1U : 0U);
}

void motion_command_handle(char *line) {
  while (*line == ' ') {
    ++line;
  }
  for (char *c = line; *c != '\0'; ++c) {
    if (*c >= 'A' && *c <= 'Z') {
      *c = (char)(*c - 'A' + 'a');
    }
  }
  if (strcmp(line, "stop") == 0) {
    motion_control_arm(false);
    foc_printf("stop\r\n");
    return;
  }
  if (strcmp(line, "cal") == 0) {
    if (!board_adc_scan() ||
        board_battery_voltage() < kMinimumCalibrationBatteryVoltageV) {
      foc_printf("calibration blocked: battery must be at least 10 V\r\n");
      return;
    }
    motion_plant_calibrate_offsets();
    foc_printf("offsets recalibrated V  I0 %5.3f %5.3f %5.3f  I1 %5.3f %5.3f %5.3f  I2 %5.3f %5.3f %5.3f\r\n",
               motion_plant_offset_volts(0, 0), motion_plant_offset_volts(0, 1), motion_plant_offset_volts(0, 2),
               motion_plant_offset_volts(1, 0), motion_plant_offset_volts(1, 1), motion_plant_offset_volts(1, 2),
               motion_plant_offset_volts(2, 0), motion_plant_offset_volts(2, 1), motion_plant_offset_volts(2, 2));
    return;
  }
  if (strncmp(line, "spin", sizeof("spin") - 1U) == 0) {
    const char *arg = line + sizeof("spin") - 1U;
    while (*arg == ' ') {
      ++arg;
    }
    float speed = kSlowRadS;
    if (*arg != '\0' && !motion_parse_float(&arg, &speed)) {
      foc_printf("use: spin [rad/s]\r\n");
      return;
    }
    speed = clamp_velocity(speed);
    target_rad_s[kMotor0Index] = target_rad_s[kMotor1Index] =
        target_rad_s[kMotor2Index] = speed;
    motion_command_apply_targets();
    return;
  }
  if (strncmp(line, "rate ", sizeof("rate ") - 1U) == 0) {
    const char *arg = line + sizeof("rate ") - 1U;
    float value = 0.0f;
    if (!motion_parse_float(&arg, &value) ||
        value < kMinimumTelemetryRateHz || value > kMaximumTelemetryRateHz) {
      foc_printf("use: rate <%u-%u>\r\n", kMinimumTelemetryRateHz, kMaximumTelemetryRateHz);
      return;
    }
    g_telemetry_hz = (uint16_t)(value);
    foc_printf("rate %u\r\n", g_telemetry_hz);
    return;
  }
  if (strncmp(line, "capdiv ", sizeof("capdiv ") - 1U) == 0) {
    const char *arg = line + sizeof("capdiv ") - 1U;
    float value = 0.0f;
    if (!motion_parse_float(&arg, &value) ||
        value < kMinimumCaptureDecimation || value > kMaximumCaptureDecimation) {
      foc_printf("use: capdiv <%u-%u>\r\n", kMinimumCaptureDecimation, kMaximumCaptureDecimation);
      return;
    }
    g_capture_decimation = (uint16_t)(value);
    foc_printf("capdiv %u\r\n", g_capture_decimation);
    return;
  }
  if (strncmp(line, "cap ", sizeof("cap ") - 1U) == 0) {
    const char *arg = line + sizeof("cap ") - 1U;
    float value = 0.0f;
    if (!motion_parse_float(&arg, &value) ||
        value < kMinimumCaptureSamples || value > kMaximumCaptureSamples) {
      foc_printf("use: cap <%u-%u>\r\n", kMinimumCaptureSamples, kMaximumCaptureSamples);
      return;
    }
    g_capture_remaining = (uint16_t)(value);
    foc_printf("cap %u\r\n", g_capture_remaining);
    return;
  }
  if (line[0] == 'm') {
    const char *arg = line + 1;
    float motor = 0.0f;
    float speed = 0.0f;
    if (!motion_parse_float(&arg, &motor) || !motion_parse_float(&arg, &speed) ||
        motor < kMotor0Index || motor > kMotorCount - 1) {
      foc_printf("use: m <%u-%u> <rad/s>\r\n", kMotor0Index, kMotorCount - 1);
      return;
    }
    target_rad_s[(int)(motor)] = clamp_velocity(speed);
    motion_command_apply_targets();
    return;
  }
  if (strcmp(line, "rx") == 0) {
    receiver_input_print();
    return;
  }
  if (strcmp(line, "recover") == 0) {
    g_force_recovery = true;
    foc_printf("recover\r\n");
    return;
  }
  if (strncmp(line, "torque ", sizeof("torque ") - 1U) == 0) {
    const char *arg = line + sizeof("torque ") - 1U;
    float value = 0.0f;
    if (!motion_parse_float(&arg, &value) || (value != 0.0f && value != 1.0f)) {
      foc_printf("use: torque <0|1>\r\n");
      return;
    }
    g_torque_allowed = value != 0.0f;
    foc_printf("torque %u\r\n", g_torque_allowed ? 1U : 0U);
    return;
  }
  foc_printf(
      "commands: spin [rad/s] | m <motor-index> <rad/s> | rate <hz> | cap <n> | capdiv <n> | rx | recover | torque <0|1> | stop\r\n");
}

void motion_command_poll(void) {
  static char line[kUsbCommandBufferCapacity];
  static uint8_t length = 0;
  for (;;) {
    const int next = board_usb_getc();
    if (next < 0) {
      break;
    }
    const char c = (char)next;
    if (c == '\r' || c == '\n') {
      if (length > 0U) {
        line[length] = '\0';
        motion_command_handle(line);
        length = 0;
      }
      continue;
    }
    if (length < kMaximumUsbCommandLength) {
      line[length++] = c;
    }
  }
}
