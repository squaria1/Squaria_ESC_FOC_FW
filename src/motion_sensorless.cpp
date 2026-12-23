/**
 * @file motion_sensorless.cpp
 * @brief Sensorless startup, observer, stall recovery, and torque handoff.
 *
 * The numeric sequence is the previous run_sensorless path. SimpleFOC access
 * goes through motion_plant_* so this file has no C++ class, reference, or
 * template. The remaining C++ is the translation unit; the API is C.
 */
#include "motion_sensorless.h"

#include "board.h"
#include "foc_config.h"
#include "foc_math.h"
#include "motion_plant.h"
#include "motion_state.h"
#include "motion_telemetry.h"

#include <math.h>

void motion_sensorless_begin_recovery(SensorlessState *state) {
  if (state->recovering || !state->startup_complete) {
    return;
  }
  state->recovering = true;
  state->recovery_elapsed = 0.0f;
  state->stall_samples = 0;
  state->recovery_clear_samples = 0;
  state->load_boost = false;
  state->torque_enabled = false;
  if (state->recovery_attempts < 255U) {
    ++state->recovery_attempts;
  }
}

void motion_sensorless_latch_emergency(int index) {
  const MotorBinding *hw = &kMotorBind[index];
  hw->tim->BDTR &= ~TIM_BDTR_MOE;
  sensorless[index].emergency_stopped = true;
  motor_live[index] = false;
  motion_plant_disable(index);
  target_rad_s[index] = 0.0f;
  HAL_GPIO_WritePin(GPIOD, hw->gate_pin, GPIO_PIN_RESET);
}

void motion_sensorless_update_flux(SensorlessState *s, float v_alpha, float v_beta,
                                 float i_alpha, float i_beta) {
  const float pred_alpha =
      s->flux_i_alpha +
      (kControlPeriodS / kPhaseInductanceH) *
          (v_alpha - kPhaseResistance * s->flux_i_alpha - s->flux_e_alpha);
  const float pred_beta =
      s->flux_i_beta +
      (kControlPeriodS / kPhaseInductanceH) *
          (v_beta - kPhaseResistance * s->flux_i_beta - s->flux_e_beta);
  const float raw_alpha = i_alpha - pred_alpha;
  const float raw_beta = i_beta - pred_beta;
  // Reject a sample only when the measured current itself jumps. A large
  // prediction residual must still correct the BEMF, or a bad estimate never
  // recovers.
  const bool current_spike = fabsf(i_alpha - s->previous_i_alpha) > kCurrentSpikeRejectA ||
                             fabsf(i_beta - s->previous_i_beta) > kCurrentSpikeRejectA;
  s->previous_i_alpha = i_alpha;
  s->previous_i_beta = i_beta;
  if (!current_spike) {
    const float residual_alpha = clamp_float(raw_alpha, -kFluxResidualLimitA, kFluxResidualLimitA);
    const float residual_beta = clamp_float(raw_beta, -kFluxResidualLimitA, kFluxResidualLimitA);
    s->flux_e_alpha = clamp_float(s->flux_e_alpha - kFluxObserverGainVperA * residual_alpha,
                                 -kFluxEstimateLimitV, kFluxEstimateLimitV);
    s->flux_e_beta = clamp_float(s->flux_e_beta - kFluxObserverGainVperA * residual_beta,
                                -kFluxEstimateLimitV, kFluxEstimateLimitV);
  }
  s->flux_i_alpha = pred_alpha + kFluxObserverBlend * (i_alpha - pred_alpha);
  s->flux_i_beta = pred_beta + kFluxObserverBlend * (i_beta - pred_beta);
  s->debug_voltage = sqrtf(v_alpha * v_alpha + v_beta * v_beta);
  s->debug_current = sqrtf(i_alpha * i_alpha + i_beta * i_beta);
  s->flux_magnitude = sqrtf(s->flux_e_alpha * s->flux_e_alpha + s->flux_e_beta * s->flux_e_beta);
  if (!isfinite(s->flux_e_alpha) || !isfinite(s->flux_e_beta) ||
      !isfinite(s->flux_i_alpha) || !isfinite(s->flux_i_beta) ||
      !isfinite(s->pll_angle) || !isfinite(s->pll_speed)) {
    s->flux_e_alpha = 0.0f;
    s->flux_e_beta = 0.0f;
    s->flux_i_alpha = 0.0f;
    s->flux_i_beta = 0.0f;
    s->pll_angle = 0.0f;
    s->pll_speed = 0.0f;
    s->flux_magnitude = 0.0f;
    s->angle_agree_count = 0;
    s->torque_enabled = false;
  }
}

void motion_sensorless_update_pll(SensorlessState *s, float direction) {
  const float magnitude = sqrtf(s->flux_e_alpha * s->flux_e_alpha +
                                s->flux_e_beta * s->flux_e_beta);
  if (magnitude < kFluxTrustMinV) {
    s->angle_error = kHalfPi;
  } else {
    const float flux_angle =
        wrap_pi(atan2f(s->flux_e_beta, s->flux_e_alpha) - direction * kHalfPi);
    const float tracking_error =
        clamp_float(wrap_pi(flux_angle - s->pll_angle), -kPllErrorLimitRad, kPllErrorLimitRad);
    s->pll_speed += kPllIntegralGain * tracking_error * kControlPeriodS;
    const float speed_limit = kMaxCmdRadS * (float)(kPolePairs) * kPllSpeedLimitScale;
    s->pll_speed = clamp_float(s->pll_speed, -speed_limit, speed_limit);
    s->pll_angle = wrap_pi(s->pll_angle +
                          (s->pll_speed + kPllProportionalGain * tracking_error) *
                              kControlPeriodS);
    s->angle_error = s->torque_enabled ? wrap_pi(flux_angle - s->pll_angle)
                                     : wrap_pi(s->pll_angle - s->startup_angle);
  }
  const float mechanical = s->pll_speed / (float)(kPolePairs);
  s->speed_estimate += kSpeedEstimateBlend * (mechanical - s->speed_estimate);
  if (!s->torque_enabled && s->startup_complete && magnitude >= kFluxTrustMinV &&
      fabsf(s->angle_error) <= kAngleAgreeRad) {
    if (s->angle_agree_count < kAngleAgreeSamples) {
      ++s->angle_agree_count;
    }
  } else if (!s->torque_enabled && s->angle_agree_count > 0U) {
    --s->angle_agree_count;
  }
}

void motion_sensorless_apply_torque(int index, SensorlessState *s, float cmd,
                              float i_alpha, float i_beta, float ia, float ib, float ic,
                              float phase_peak) {
  const float sin_angle = sinf(s->pll_angle);
  const float cos_angle = cosf(s->pll_angle);
  s->electrical_angle = s->pll_angle;
  s->d_current = i_alpha * cos_angle + i_beta * sin_angle;
  s->q_current = -i_alpha * sin_angle + i_beta * cos_angle;
  s->mechanical_velocity = s->speed_estimate;
  s->peak_filtered = kPeakFilterKeep * s->peak_filtered + kPeakFilterBlend * phase_peak;

  const float speed_error = cmd - s->speed_estimate;
  const bool voltage_saturated =
      fabsf(s->q_voltage) >= (kClosedLoopVoltageLimitV - kVoltageSaturationMarginV) &&
      speed_error * s->q_voltage > 0.0f;
  if (!voltage_saturated && s->peak_filtered < kFoldbackStartA) {
    s->velocity_integrator += kSpeedIntegralGainAperRad * speed_error * kControlPeriodS;
  }
  s->velocity_integrator = clamp_float(s->velocity_integrator, -kClosedLoopCurrentLimitA,
                                      kClosedLoopCurrentLimitA);
  s->q_current_reference = clamp_float(
      kSpeedProportionalGainAperRadS * speed_error + s->velocity_integrator,
      -kClosedLoopCurrentLimitA, kClosedLoopCurrentLimitA);
  if (fabsf(s->d_current) > kMisalignedDCurrentA &&
      fabsf(s->d_current) > fabsf(s->q_current)) {
    s->velocity_integrator *= kMisalignedIntegratorKeep;
    s->q_current_reference *= kMisalignedCurrentReferenceKeep;
  }
  if (s->peak_filtered < kFoldbackStartA) {
    s->voltage_trim += kCurrentTrimGainVperAs * (s->q_current_reference - s->q_current) *
                      kControlPeriodS;
  }
  s->voltage_trim = clamp_float(s->voltage_trim, -kCurrentTrimLimitV, kCurrentTrimLimitV);

  const float bemf_voltage = s->speed_estimate / kKvRadPerVolt;
  float target = kPhaseResistance * s->q_current_reference + bemf_voltage + s->voltage_trim;
  target = clamp_float(target, -kClosedLoopVoltageLimitV, kClosedLoopVoltageLimitV);
  if (s->peak_filtered > kFoldbackStartA) {
    const float keep = clamp_float(
        (kFoldbackZeroA - s->peak_filtered) / (kFoldbackZeroA - kFoldbackStartA), 0.0f, 1.0f);
    target *= keep;
    s->q_voltage *= keep;
    s->voltage_trim *= keep;
    if (speed_error * s->q_current_reference > 0.0f) {
      s->velocity_integrator *= kFoldbackIntegratorKeep;
    }
  }
  s->q_voltage += clamp_float(target - s->q_voltage, -kTorqueVoltageSlewPerTickV,
                             kTorqueVoltageSlewPerTickV);
  s->d_voltage = 0.0f;

  const float flux_magnitude = sqrtf(s->flux_e_alpha * s->flux_e_alpha +
                                     s->flux_e_beta * s->flux_e_beta);
  if (fabsf(cmd) >= kTorqueMinMechanicalRadS && flux_magnitude < kFluxTrustMinV) {
    if (s->observer_loss_count < kObserverLossSamples) {
      ++s->observer_loss_count;
    }
  } else if (s->observer_loss_count > 0U) {
    --s->observer_loss_count;
  }
  if (s->observer_loss_count >= kObserverLossSamples) {
    motion_sensorless_latch_emergency(index);
    return;
  }

  s->startup_angle = s->pll_angle;
  s->tracked_speed = s->speed_estimate;
  motion_plant_set_phase_voltage(index, s->q_voltage, s->d_voltage, s->electrical_angle);
  if (index == kFastCaptureMotorIndex) {
    motion_telemetry_queue_fast(ia, ib, ic, s);
  }
}

void motion_sensorless_run(int index) {
  if (!motor_live[index] || sensorless[index].emergency_stopped) {
    return;
  }
  const MotorBinding *hw = &kMotorBind[index];
  SensorlessState *motor0_sensorless = &sensorless[index];
  float offset_ia = 0.0f;
  float offset_ib = 0.0f;
  float offset_ic = 0.0f;
  float ua = 0.0f;
  float ub = 0.0f;
  float uc = 0.0f;
  const float cmd = target_rad_s[index];
  motion_plant_current_offsets(index, &offset_ia, &offset_ib, &offset_ic);
  motion_plant_phase_terminals(index, &ua, &ub, &uc);

  const float ia = (((float)board_adc_raw(hw->pin_a)) * kAdcVPerCount -
                    offset_ia) * kCurrentCalibrationGainAperV;
  const float ib = (((float)board_adc_raw(hw->pin_b)) * kAdcVPerCount -
                    offset_ib) * kCurrentCalibrationGainAperV;
  const float ic = (((float)board_adc_raw(hw->pin_c)) * kAdcVPerCount -
                    offset_ic) * kCurrentCalibrationGainAperV;
  const float phase_current_peak = fmaxf(fabsf(ia), fmaxf(fabsf(ib), fabsf(ic)));
  const bool speed_changing =
      motor0_sensorless->startup_complete &&
      fabsf(cmd - motor0_sensorless->tracked_speed) > kSpeedChangeThresholdRadS;
  const float trip_current = motor0_sensorless->torque_enabled ? kClosedLoopEmergencyA
                                                              : kPeakPhaseCurrentA;
  const uint8_t trip_samples =
      motor0_sensorless->torque_enabled
          ? kClosedLoopEmergencySamples
          : (speed_changing ? kOvercurrentTripsWhileChangingSpeed
                            : kOvercurrentTripsAtSteadySpeed);
  // 30 A for 1 ms was the old latch. At 200 rad/s the command is already 1.75 V,
  // so a light touch reaches that for a millisecond and was stopping the motor.
  // 2 V cannot sustain 42 A through the winding. Only a real runaway latches.
  const bool severe = phase_current_peak >= kSevereOvercurrentA &&
                      motor0_sensorless->overcurrent_count + 1U >= kSevereOvercurrentSamples;
  if (phase_current_peak >= trip_current || severe) {
    if (++motor0_sensorless->overcurrent_count >= trip_samples || severe) {
      motor0_sensorless->trip_ia = ia;
      motor0_sensorless->trip_ib = ib;
      motor0_sensorless->trip_ic = ic;
      motor0_sensorless->trip_raw_a = board_adc_raw(hw->pin_a);
      motor0_sensorless->trip_raw_b = board_adc_raw(hw->pin_b);
      motor0_sensorless->trip_raw_c = board_adc_raw(hw->pin_c);
      motion_sensorless_latch_emergency(index);
      return;
    }
  } else {
    motor0_sensorless->overcurrent_count = 0;
  }

  const float i_alpha = ia;
  const float i_beta = (ia + kPhaseBTransformWeight * ib) / kSqrtThree;

  const float phase_voltage_average = (ua + ub + uc) / (float)kPhaseCount;
  const float va = ua - phase_voltage_average;
  const float vb = ub - phase_voltage_average;
  SensorlessState *s = motor0_sensorless;
  // The forced-voltage loop only needs the current magnitude. The flux
  // observer, BEMF atan2 and PLL stay off after the ramp unless torque mode
  // is enabled, so three motors fit in a 10 kHz period.
  s->debug_current = sqrtf(i_alpha * i_alpha + i_beta * i_beta);
  const float direction = cmd >= 0.0f ? kForwardDirection : kReverseDirection;
  if (g_torque_allowed || !s->startup_complete) {
  const float v_alpha = va;
  const float v_beta = (va + kPhaseBTransformWeight * vb) / kSqrtThree;
  motion_sensorless_update_flux(s, v_alpha, v_beta, i_alpha, i_beta);

  const float f = 1.0f - kControlPeriodS * kPhaseResistance / kPhaseInductanceH;
  const float g = kControlPeriodS / kPhaseInductanceH;
  const float correction_alpha =
      clamp_float(kObserverCorrectionGain * (s->estimator_i_alpha - i_alpha),
                  -kObserverCorrectionLimitA, kObserverCorrectionLimitA);
  const float correction_beta =
      clamp_float(kObserverCorrectionGain * (s->estimator_i_beta - i_beta),
                  -kObserverCorrectionLimitA, kObserverCorrectionLimitA);

  s->estimator_i_alpha =
      f * s->estimator_i_alpha +
      g * (v_alpha - s->bemf_alpha - correction_alpha);
  s->estimator_i_beta =
      f * s->estimator_i_beta +
      g * (v_beta - s->bemf_beta - correction_beta);

  const float bemf_filter =
      kControlPeriodS * kRadiansPerRevolution * kObserverBemfFilterHz;
  s->bemf_alpha += bemf_filter * (correction_alpha - s->bemf_alpha);
  s->bemf_beta += bemf_filter * (correction_beta - s->bemf_beta);
  s->bemf_filtered_alpha += bemf_filter * (s->bemf_alpha - s->bemf_filtered_alpha);
  s->bemf_filtered_beta += bemf_filter * (s->bemf_beta - s->bemf_filtered_beta);
  const float bemf_alpha_lpf = s->bemf_filtered_alpha;
  const float bemf_beta_lpf = s->bemf_filtered_beta;
  s->bemf_magnitude = sqrtf(bemf_alpha_lpf * bemf_alpha_lpf +
                            bemf_beta_lpf * bemf_beta_lpf);

  const float measured_angle = atan2f(bemf_beta_lpf, bemf_alpha_lpf);
  // atan2 of a tiny BEMF vector is noise. Do not let that noise become "speed".
  if (s->bemf_magnitude >= kBemfSpeedEstimateThresholdV) {
    const float angle_delta = wrap_pi(measured_angle - s->previous_electrical_angle);
    s->previous_electrical_angle = measured_angle;
    s->electrical_velocity =
        kMechanicalVelocityPreviousSampleWeight * s->electrical_velocity +
        kMechanicalVelocityCurrentSampleWeight * (angle_delta / kControlPeriodS);
    s->mechanical_velocity = s->electrical_velocity / kPolePairs;
  }

  motion_sensorless_update_pll(s, direction);
  }
  if (g_force_recovery && index == kMotor0Index && s->startup_complete && !s->recovering) {
    g_force_recovery = false;
    motion_sensorless_begin_recovery(s);
  }
  if (s->recovering) {
    // Keep the present angle. A full align-and-6 s ramp is what made recovery
    // feel stuck. Coast briefly, then slew the field back to the command.
    s->recovery_elapsed += kControlPeriodS;
    s->q_current_reference = 0.0f;
    s->d_voltage = 0.0f;
    if (s->recovery_elapsed < kRecoveryVoltageDropSeconds) {
      // Drop voltage before stopping the field. Freezing the angle at 1.7 V
      // while the rotor is still near 200 rad/s is a 30 A spike. This phase
      // is timed, so the ramp voltage is allowed to rise above 0.55 V later.
      const float coast_target = direction * kRecoveryCoastVoltageV;
      s->q_voltage += clamp_float(coast_target - s->q_voltage, -kRecoveryVoltageDropPerTickV,
                                 kRecoveryVoltageRisePerTickV);
      s->startup_angle =
          wrap_pi(s->startup_angle + kPolePairs * s->tracked_speed * kControlPeriodS);
    } else if (s->recovery_elapsed < kRecoveryFieldStopSeconds) {
      s->tracked_speed = 0.0f;
      s->q_voltage += clamp_float(direction * kRecoveryCoastVoltageV - s->q_voltage,
                                 -kRecoveryStopVoltageSlewPerTickV, kRecoveryVoltageRisePerTickV);
    } else {
      const float step = kRecoveryAccelRadS2 * kControlPeriodS;
      s->tracked_speed += clamp_float(cmd - s->tracked_speed, -step, step);
      s->startup_angle =
          wrap_pi(s->startup_angle + kPolePairs * s->tracked_speed * kControlPeriodS);
      // 1.2 V is only enough to about 125 rad/s-> Above that the field outruns
      // the rotor and the climb feels like it dies. Follow BEMF up to the cap.
      const float recovery_margin =
          kRecoveryBaseMarginV +
          fminf(fmaxf(0.0f, fabsf(s->tracked_speed) - kTorqueMarginStartRadS) * kRecoveryMarginPerRadS,
                kRecoveryMarginMaxExtraV);
      float voltage = fabsf(s->tracked_speed) / kKvRadPerVolt + recovery_margin;
      if (phase_current_peak > kRecoveryCurrentCutStartA) {
        voltage -= fminf((phase_current_peak - kRecoveryCurrentCutStartA) * kRecoveryVoltageCutPerAmp,
                         kRecoveryVoltageCutMaxV);
      }
      voltage = clamp_float(voltage, kRecoveryMinimumVoltageV, kRecoveryMaximumVoltageV);
      s->q_voltage = direction * voltage;
      const float recovery_limit = fabsf(cmd) / kRecoveryAccelRadS2 + kRecoveryTimeoutMarginS;
      if (fabsf(cmd - s->tracked_speed) < kSpeedSettledToleranceRadS ||
          s->recovery_elapsed > recovery_limit) {
        s->recovering = false;
        s->stall_samples = 0;
        s->recovery_clear_samples = 0;
        s->voltage_trim = 0.0f;
        s->current_baseline = 0.0f;
        s->current_slow = 0.0f;
        s->current_floor = 0.0f;
        s->current_high_frac = 0.0f;
        s->floor_baseline = 0.0f;
        s->high_frac_baseline = 0.0f;
        s->baseline_frozen = false;
        s->current_settled_count = 0;
      }
    }
    s->mechanical_velocity = s->tracked_speed;
    s->electrical_angle = s->startup_angle;
    motion_plant_set_phase_voltage(index, s->q_voltage, s->d_voltage, s->startup_angle);
    if (index == kFastCaptureMotorIndex) {
      motion_telemetry_queue_fast(ia, ib, ic, s);
    }
    return;
  }
  if (!g_torque_allowed) {
    if (s->torque_enabled) {
      s->startup_angle = s->pll_angle;
      s->tracked_speed = s->speed_estimate;
    }
    s->torque_enabled = false;
    s->angle_agree_count = 0;
  }
  const float startup_target_speed =
      clamp_float(fabsf(cmd), kSensorlessMinMechanicalRadS, kStartupMaxMechanicalRadS);
  s->startup_elapsed += kControlPeriodS;
  float startup_mechanical = 0.0f;
  float voltage_limit = kAlignVoltageV;
  if (s->startup_elapsed >= kAlignSeconds) {
    const float ramp_t = s->startup_elapsed - kAlignSeconds;
    const float fraction = clamp_float(ramp_t / kStartupRampSeconds, 0.0f, 1.0f);
    startup_mechanical = direction * startup_target_speed * fraction;
    voltage_limit = kAlignVoltageV + (kStartupRunVoltageV - kAlignVoltageV) * fraction;
  }
  const bool ramping = s->startup_elapsed < (kAlignSeconds + kStartupRampSeconds);
  if (s->torque_enabled && !ramping) {
    motion_sensorless_apply_torque(index, s, cmd, i_alpha, i_beta, ia, ib, ic,
                      phase_current_peak);
    return;
  }
  if (!s->startup_complete || ramping) {
    if (phase_current_peak > kStartupCurrentLimitA) {
      const float excess = phase_current_peak - kStartupCurrentLimitA;
      const float cut =
          fminf(excess * kStartupVoltageCutPerExcessAmp, kStartupVoltageDownPerTick);
      s->startup_voltage_command =
          fmaxf(kStartupMinimumVoltageV, s->startup_voltage_command - cut);
    } else if (s->startup_voltage_command < voltage_limit) {
      s->startup_voltage_command =
          fminf(voltage_limit, s->startup_voltage_command + kStartupVoltageUpPerTick);
    } else if (ramping) {
      s->startup_voltage_command = voltage_limit;
    }
  }

  if (!s->startup_complete) {
    if (s->startup_elapsed < kAlignSeconds) {
      s->startup_angle = 0.0f;
    } else {
      s->startup_angle =
          wrap_pi(s->startup_angle + kPolePairs * startup_mechanical * kControlPeriodS);
    }
    motion_plant_set_phase_voltage(index, direction * s->startup_voltage_command, 0.0f, s->startup_angle);

    // A noisy BEMF magnitude used to increment and decrement equally, so lock
    // sat around a few hundred and startup never completed. Hold a good sample
    // and decay misses slowly.
    if (s->bemf_magnitude >= kObserverBemfLockV) {
      s->bemf_hold = kObserverLockHoldSamples;
    } else if (s->bemf_hold > 0U) {
      --s->bemf_hold;
    }
    const bool startup_ready = s->bemf_hold > 0U &&
                               fabsf(startup_mechanical) >= kObserverLockSpeedRadS;
    if (startup_ready) {
      if (s->observer_lock_count < kObserverLockSamples) {
        ++s->observer_lock_count;
      }
    } else if (s->observer_lock_count > 0U) {
      if (++s->lock_miss_div >= kObserverLockMissSamplesPerDecay) {
        s->lock_miss_div = 0U;
        --s->observer_lock_count;
      }
    }
    if (s->observer_lock_count >= kObserverLockSamples) {
      s->startup_complete = true;
      s->tracked_speed = startup_mechanical;
      s->electrical_angle = s->startup_angle;
      s->q_voltage = direction * s->startup_voltage_command;
      s->d_voltage = 0.0f;
      s->q_current_integrator = 0.0f;
      s->d_current_integrator = 0.0f;
      s->q_current_reference = 0.0f;
      s->velocity_integrator = 0.0f;
      s->observer_loss_count = 0;
    }

    const float sin_angle = sinf(s->startup_angle);
    const float cos_angle = cosf(s->startup_angle);
    s->electrical_angle = s->startup_angle;
    s->d_current = i_alpha * cos_angle + i_beta * sin_angle;
    s->q_current = -i_alpha * sin_angle + i_beta * cos_angle;
    s->q_voltage = direction * s->startup_voltage_command;
    s->d_voltage = 0.0f;
    if (index == kFastCaptureMotorIndex) {
      motion_telemetry_queue_fast(ia, ib, ic, s);
    }
    return;
  }

  // Lock only raises the closed flag. Until the ramp ends, keep the startup
  // trajectory. After that, 30 and 100 were both clamped to 30 rad/s, so a new
  // command did not change the field speed. Slew to the command instead.
  if (ramping) {
    s->tracked_speed = startup_mechanical;
  } else {
    s->peak_filtered =
        kRunningPeakFilterKeep * s->peak_filtered + kRunningPeakFilterBlend * s->debug_current;
    const float desired = clamp_float(cmd, -kMaxCmdRadS, kMaxCmdRadS);
    const float step = kSpeedSlewRadS2 * kControlPeriodS;
    s->tracked_speed += clamp_float(desired - s->tracked_speed, -step, step);
    s->mechanical_velocity = s->tracked_speed;
  }
  s->startup_angle = wrap_pi(s->startup_angle + kPolePairs * s->tracked_speed * kControlPeriodS);
  s->electrical_angle = s->startup_angle;
  if (ramping) {
    const float sin_angle = sinf(s->electrical_angle);
    const float cos_angle = cosf(s->electrical_angle);
    s->d_current = i_alpha * cos_angle + i_beta * sin_angle;
    s->q_current = -i_alpha * sin_angle + i_beta * cos_angle;
    s->q_voltage = direction * s->startup_voltage_command;
    s->d_voltage = 0.0f;
    motion_plant_set_phase_voltage(index, s->q_voltage, s->d_voltage, s->electrical_angle);
    if (index == kFastCaptureMotorIndex) {
      motion_telemetry_queue_fast(ia, ib, ic, s);
    }
    return;
  }
  const bool speed_settled =
      fabsf(cmd - s->tracked_speed) < kSpeedSettledToleranceRadS;
  // Instantaneous current falls below 6 A every electrical cycle while the
  // rotor is turning, so an 80 ms average at 100 rad/s sits near 11 A and a
  // 15 A peak check never stays true. A stopped rotor holds the vector up.
  s->current_slow += kCurrentSlowFilter * (s->debug_current - s->current_slow);
  if (s->debug_current < s->current_floor) {
    s->current_floor = s->debug_current;
  } else {
    s->current_floor = fminf(s->debug_current, s->current_floor + kCurrentFloorRisePerTickA);
  }
  const float high_sample = s->debug_current > kStallHighCurrentA ? 1.0f : 0.0f;
  s->current_high_frac += kStallHighFractionFilter * (high_sample - s->current_high_frac);
  if (!speed_settled) {
    s->current_settled_count = 0;
    s->baseline_frozen = false;
    s->floor_baseline = 0.0f;
    s->high_frac_baseline = 0.0f;
  } else if (s->current_settled_count < kSpeedSettledCountLimit) {
    ++s->current_settled_count;
  }
  if (speed_settled && !s->baseline_frozen) {
    if (s->current_baseline < kCurrentBaselineMinimumA) {
      s->current_baseline = s->current_slow;
    }
    s->current_baseline += kCurrentBaselineLearnFilter * (s->current_slow - s->current_baseline);
    if (s->current_floor > s->floor_baseline) {
      s->floor_baseline += kFloorBaselineRiseFilter * (s->current_floor - s->floor_baseline);
    } else {
      s->floor_baseline += kFloorBaselineFallFilter * (s->current_floor - s->floor_baseline);
    }
    s->high_frac_baseline += kHighFractionLearnFilter * (s->current_high_frac - s->high_frac_baseline);
    if (s->current_settled_count >= kBaselineFreezeSamples) {
      s->baseline_frozen = true;
    }
  } else if (s->baseline_frozen && s->current_slow + kBaselineFollowDownGapA < s->current_baseline) {
    s->current_baseline += kBaselineFollowDownFilter * (s->current_slow - s->current_baseline);
  }
  const float load_amps =
      s->baseline_frozen ? fmaxf(0.0f, s->current_slow - s->current_baseline) : 0.0f;
  const bool stall_window_open =
      s->recovery_clear_samples >= kStallArmAfterRecoverySamples &&
      s->current_settled_count >= kStallArmSettledSamples;
  const bool fast_enough = fabsf(s->tracked_speed) >= kStallFloorMinSpeed;
  // A fixed "current stopped dipping" check is a stall at 100 rad/s and a
  // normal spin at 200 rad/s, where the vector no longer falls below 6 A.
  // Compare with the signature learned at this speed, after it has settled.
  const bool pattern_stall =
      fast_enough && s->baseline_frozen &&
      (load_amps > kStallRiseA || s->current_floor > s->floor_baseline + kStallFloorRiseA ||
       (s->high_frac_baseline < kStallHighFractionHeadroom &&
        s->current_high_frac > s->high_frac_baseline + kStallHighFractionRise));
  const bool stalled = speed_settled && (s->current_slow > kStallCurrentA || pattern_stall);
  // A zero throttle command is an idle, not a stall. Recovering here would
  // throw away the closed-loop field the stick is about to use again.
  if (stall_window_open && stalled && fabsf(cmd) >= kStallFloorMinSpeed) {
    if (s->stall_samples < kStallDetectSamples) {
      ++s->stall_samples;
    }
  } else if (s->stall_samples > 0U) {
    s->stall_samples = s->stall_samples > kStallSampleDecay
                          ? (uint16_t)(s->stall_samples - kStallSampleDecay)
                          : 0U;
  }
  if (s->stall_samples >= kStallDetectSamples) {
    if (s->recovery_attempts >= kMaximumStallRecoveries) {
      motion_sensorless_latch_emergency(index);
      return;
    }
    motion_sensorless_begin_recovery(s);
    return;
  }
  if (s->recovery_clear_samples < kRecoveryClearCountLimit) {
    ++s->recovery_clear_samples;
  }
  if (s->recovery_clear_samples >= kRecoveryAttemptResetSamples) {
    s->recovery_attempts = 0;
  }

  if (g_torque_allowed) {
    const float sin_angle = sinf(s->electrical_angle);
    const float cos_angle = cosf(s->electrical_angle);
    s->d_current = i_alpha * cos_angle + i_beta * sin_angle;
    s->q_current = -i_alpha * sin_angle + i_beta * cos_angle;
  }

  // The old schedule applied a fixed voltage for the commanded speed, so the
  // phase current stayed near (V - BEMF) / R with or without a load. Regulate
  // that magnitude toward a small holding current, and raise it only while the
  // field is still behind the command. Voltage slews; it cannot step.
  const float speed_gap = fabsf(cmd) - fabsf(s->tracked_speed);
  // A load lifts the 80 ms average. Follow it with voltage. Do not follow the
  // once-per-cycle peak: that peak is already 16 A at no load, and cutting on
  // it is why the phase current would not rise when the shaft was loaded.
  const bool holding_load =
      s->baseline_frozen && s->current_floor > s->floor_baseline + kLoadHoldFloorRiseA;
  if (s->baseline_frozen && load_amps > kLoadBoostStartA && s->current_slow < kStallCurrentA) {
    const float trim_cap =
        fabsf(s->tracked_speed) > kHighSpeedTrimRadS ? kHighSpeedTrimMaxV : kLoadTrimMaxV;
    const float target_trim = fminf(trim_cap, (load_amps - kLoadTrimOffsetA) * kLoadTrimVoltsPerAmp);
    if (s->voltage_trim < target_trim) {
      s->voltage_trim = fminf(target_trim, s->voltage_trim + kLoadTrimRisePerTickV);
    }
  }
  if (!holding_load && s->voltage_trim > 0.0f) {
    s->voltage_trim = fmaxf(0.0f, s->voltage_trim - kLoadTrimDecayPerTickV);
  }
  const float i_command = clamp_float(
      kHoldingCurrentA + fminf(speed_gap * kSpeedGapCurrentGainAperRadS, kSpeedGapCurrentMaxA) +
          fminf(load_amps, kLoadCurrentCommandMaxA),
      kHoldingCurrentA, kHoldingCurrentMaxA);
  const float bemf_voltage = fabsf(s->tracked_speed) / kKvRadPerVolt;
  // 0.22 V above BEMF was about 19 A and too easy to stall. 0.60 V was about
  // 30 A. Sit between them. The extra starts only above 80 rad/s->
  const float torque_margin =
      kBaseTorqueMarginV +
      fminf(fmaxf(0.0f, fabsf(s->tracked_speed) - kTorqueMarginStartRadS) * kTorqueMarginPerRadS,
            kTorqueMarginMaxExtraV);
  float voltage_magnitude = bemf_voltage + torque_margin + s->voltage_trim;
  // Do not step from the 0.5 V ramp exit up to the 0.7 V floor. That step is
  // the current spike after the ramp. Grow the floor only once settled.
  const float running_floor =
      fabsf(cmd) < kIdleCommandRadS ? kIdleHoldVoltageV : kMinimumRunningVoltageV;
  const float settled_floor =
      speed_settled ? fminf(running_floor,
                            kSettledFloorStartV +
                                s->recovery_clear_samples * kControlPeriodS * kSettledFloorRisePerSecondV)
                    : kUnsettledVoltageFloorV;
  const float voltage_floor = fmaxf(settled_floor, bemf_voltage + kBemfVoltageFloorMarginV);
  if (phase_current_peak > kPeakVoltageCutStartA) {
    voltage_magnitude -=
        fminf((phase_current_peak - kPeakVoltageCutStartA) * kPeakVoltageCutPerAmp, kPeakVoltageCutMaxV);
  }
  if (s->current_slow > kFoldbackCurrentA) {
    voltage_magnitude -=
        fminf((s->current_slow - kFoldbackCurrentA) * kFoldbackVoltsPerAmp, kFoldbackMaxCutV);
  }
  voltage_magnitude = clamp_float(voltage_magnitude, voltage_floor, kRunningVoltageMaxV);
  const float voltage_sign =
      s->tracked_speed >= 0.0f ? kForwardDirection : kReverseDirection;
  const float voltage_target = voltage_sign * voltage_magnitude;
  const float voltage_down =
      s->current_slow > kStallCurrentA ? kVoltageDownStallPerTickV : kVoltageDownPerTickV;
  const float voltage_up = load_amps > kLoadBoostStartA || fabsf(s->tracked_speed) > kFastVoltageSlewMinRadS
                               ? kVoltageUpFastPerTickV
                               : kVoltageUpPerTickV;
  s->q_voltage += clamp_float(voltage_target - s->q_voltage, -voltage_down, voltage_up);
  s->d_voltage = 0.0f;
  s->q_current_reference = voltage_sign * i_command;
  motion_plant_set_phase_voltage(index, s->q_voltage, s->d_voltage, s->electrical_angle);
  if (g_torque_allowed && s->angle_agree_count >= kAngleAgreeSamples &&
      fabsf(cmd) >= kTorqueMinMechanicalRadS &&
      fabsf(s->tracked_speed) >= kObserverLockSpeedRadS &&
      fabsf(s->angle_error) <= kAngleAgreeRad && s->peak_filtered < kAccelerationHoldCurrentA) {
    float seed = s->q_current;
    if (seed * direction < 0.0f) {
      seed = 0.0f;
    }
    s->torque_enabled = true;
    s->pll_angle = s->startup_angle;
    s->pll_speed = s->tracked_speed * (float)(kPolePairs);
    s->speed_estimate = s->tracked_speed;
    s->velocity_integrator =
        clamp_float(seed, -kClosedLoopCurrentLimitA, kClosedLoopCurrentLimitA);
    s->voltage_trim = 0.0f;
    s->q_current_reference = s->velocity_integrator;
    s->peak_filtered = phase_current_peak;
    s->observer_loss_count = 0;
  }
  if (index == kFastCaptureMotorIndex) {
    motion_telemetry_queue_fast(ia, ib, ic, s);
  }
}
