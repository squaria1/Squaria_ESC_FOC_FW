/**
 * @file motion_control.cpp
 * @brief Public command API. The algorithm lives in motion_sensorless.cpp.
 */
#include "motion_control.h"

#include "board.h"
#include "foc_config.h"
#include "foc_math.h"
#include "motion_command.h"
#include "motion_plant.h"
#include "motion_sensorless.h"
#include "motion_state.h"
#include "motion_telemetry.h"
#include "sensorless_types.h"

#include <math.h>
#include <stdio.h>

void motion_control_init(void) {
  motion_plant_init();

  for (uint32_t i = 0; i < kInitializationNopCount; ++i) {
    __NOP();
  }
  motion_plant_calibrate_offsets();
  if (board_battery_voltage() >= kMinimumCalibrationBatteryVoltageV) {
    battery_offset_latched = true;
  }

  printf("USB commands: spin [rad/s] | m <%u-%u> <rad/s> | rate <%u-%u> | rx | cal | stop\r\n"
         "plots: PlotJuggler CSV on this USB CDC port. Use `rate <%u-%u>` to set the stream rate.\r\n"
         "CSV mode fields: %u=idle, %u=startup, %u=closed, %u=emergency, %u=torque.\r\n"
         "spin alone is %4.1f rad/s, clamped to +/- %3.1f. Gates stay off until then.\r\n"
         "V_BATT %5.2f V (PD8 ADC5_IN12)\r\n"
         "offsets V  I0 %5.3f %5.3f %5.3f  I1 %5.3f %5.3f %5.3f  I2 %5.3f %5.3f %5.3f\r\n"
         "raw counts  I0 %4u %4u %4u  I1 %4u %4u %4u  I2 %4u %4u %4u\r\n",
         (unsigned)(kMotor0Index),
         (unsigned)(kMotorCount - 1),
         (unsigned)(kMinimumTelemetryRateHz),
         (unsigned)(kMaximumTelemetryRateHz),
         (unsigned)(kMinimumTelemetryRateHz),
         (unsigned)(kMaximumTelemetryRateHz),
         (unsigned)(TELEMETRY_MODE_IDLE),
         (unsigned)(TELEMETRY_MODE_STARTUP),
         (unsigned)(TELEMETRY_MODE_CLOSED_LOOP),
         (unsigned)(TELEMETRY_MODE_EMERGENCY),
         (unsigned)(TELEMETRY_MODE_TORQUE),
         (double)(kSlowRadS), (double)(kMaxCmdRadS),
         (double)(board_battery_voltage()),
         (double)(motion_plant_offset_volts(0, 0)), (double)(motion_plant_offset_volts(0, 1)),
         (double)(motion_plant_offset_volts(0, 2)), (double)(motion_plant_offset_volts(1, 0)),
         (double)(motion_plant_offset_volts(1, 1)), (double)(motion_plant_offset_volts(1, 2)),
         (double)(motion_plant_offset_volts(2, 0)), (double)(motion_plant_offset_volts(2, 1)),
         (double)(motion_plant_offset_volts(2, 2)), board_adc_raw(motion_plant_sense_pin(0, 0)),
         board_adc_raw(motion_plant_sense_pin(0, 1)), board_adc_raw(motion_plant_sense_pin(0, 2)), board_adc_raw(motion_plant_sense_pin(1, 0)),
         board_adc_raw(motion_plant_sense_pin(1, 1)), board_adc_raw(motion_plant_sense_pin(1, 2)), board_adc_raw(motion_plant_sense_pin(2, 0)),
         board_adc_raw(motion_plant_sense_pin(2, 1)), board_adc_raw(motion_plant_sense_pin(2, 2)));
}

void motion_control_arm(bool on) {
  if (!on) {
    for (int i = 0; i < kMotorCount; ++i) {
      motion_plant_stop(i);
    }
    armed = false;
    return;
  }
  for (int i = 0; i < kMotorCount; ++i) {
    // A latched trip must stay visible. Starting here would wipe the flag and
    // begin the open-loop align before telemetry can show emergency.
    if (sensorless[i].emergency_stopped) {
      continue;
    }
    // A zero command is idle, not a stop. Only motion_control_arm(false) and
    // motion_control_stop() turn the gates off.
    if (target_rad_s[i] == 0.0f) {
      if (motor_live[i]) {
        motion_plant_set_target(i, 0.0f);
      }
    } else if (!motor_live[i]) {
      motion_plant_start(i);
    } else {
      motion_plant_set_target(i, target_rad_s[i]);
    }
  }
  armed = motor_live[kMotor0Index] || motor_live[kMotor1Index] ||
          motor_live[kMotor2Index];
}

void motion_control_set_speed(int index, float rad_s) {
  if (index < kMotor0Index || index >= kMotorCount) {
    return;
  }
  rad_s = clamp_velocity(rad_s);
  const bool should_run = rad_s != 0.0f;
  if (fabsf(rad_s - target_rad_s[index]) < 0.25f && motor_live[index] == should_run) {
    return;
  }
  target_rad_s[index] = rad_s;
  motion_control_arm(true);
}

void motion_control_stop(int index) {
  if (index < kMotor0Index || index >= kMotorCount ||
      (!motor_live[index] && target_rad_s[index] == 0.0f)) {
    return;
  }
  motion_plant_stop(index);
  armed = motor_live[kMotor0Index] || motor_live[kMotor1Index] || motor_live[kMotor2Index];
}

void motion_control_hold_speed(int index, float rad_s) {
  if (index < kMotor0Index || index >= kMotorCount) {
    return;
  }
  if (sensorless[index].emergency_stopped) {
    return;
  }
  rad_s = clamp_velocity(rad_s);
  if (rad_s == 0.0f) {
    if (!motor_live[index] || target_rad_s[index] == 0.0f) {
      return;
    }
    target_rad_s[index] = 0.0f;
    motion_plant_set_target(index, 0.0f);
    return;
  }
  target_rad_s[index] = rad_s;
  if (!motor_live[index]) {
    motion_plant_start(index);
  } else {
    motion_plant_set_target(index, rad_s);
  }
  armed = true;
}

void motion_control_on_tim1_update(void) {}

void motion_control_on_pwm_control() {
  // Inactive motors return before any observer or PWM math.
  for (int index = 0; index < kMotorCount; ++index) {
    if (motor_live[index]) {
      motion_sensorless_run(index);
    }
  }
}

void motion_control_loop(void) {
  motion_telemetry_poll_battery();
  motion_command_poll();
  motion_telemetry_publish();
}
