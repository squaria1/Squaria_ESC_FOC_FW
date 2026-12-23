/**
 * @file foc_config.h
 * @brief Motor, observer, startup, and telemetry constants.
 *
 * Macros, not C++ constexpr, so a .c file can include this header. Values match
 * the previous motion_control.cpp constants. kPwmHz comes from board.h.
 */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#include "board.h"

/**
 * @brief kMotorCount
 */
#define kMotorCount (3)

/**
 * @brief kMotor0Index
 */
#define kMotor0Index (0)

/**
 * @brief kMotor1Index
 */
#define kMotor1Index (1)

/**
 * @brief kMotor2Index
 */
#define kMotor2Index (2)

/**
 * @brief kPhaseCount
 */
#define kPhaseCount (3)

/**
 * @brief kPhaseAIndex
 */
#define kPhaseAIndex (0)

/**
 * @brief kPhaseBIndex
 */
#define kPhaseBIndex (1)

/**
 * @brief kPhaseCIndex
 */
#define kPhaseCIndex (2)

/**
 * @brief kPwmOutputCount
 */
#define kPwmOutputCount (6)

/**
 * @brief kMotorTimerCount
 */
#define kMotorTimerCount (1)

/**
 * @brief kPwmPhaseAHighIndex
 */
#define kPwmPhaseAHighIndex (0)

/**
 * @brief kPwmPhaseALowIndex
 */
#define kPwmPhaseALowIndex (1)

/**
 * @brief kPwmPhaseBHighIndex
 */
#define kPwmPhaseBHighIndex (2)

/**
 * @brief kPwmPhaseBLowIndex
 */
#define kPwmPhaseBLowIndex (3)

/**
 * @brief kPwmPhaseCHighIndex
 */
#define kPwmPhaseCHighIndex (4)

/**
 * @brief kPwmPhaseCLowIndex
 */
#define kPwmPhaseCLowIndex (5)

/**
 * @brief kTimerChannelA
 */
#define kTimerChannelA (1)

/**
 * @brief kTimerChannelB
 */
#define kTimerChannelB (2)

/**
 * @brief kTimerChannelC
 */
#define kTimerChannelC (3)

/**
 * @brief kFastCaptureRingSize
 */
#define kFastCaptureRingSize (8)

/**
 * @brief kFastCaptureRingMask
 */
#define kFastCaptureRingMask (((uint8_t)(kFastCaptureRingSize - 1U)))

/**
 * @brief kFastCaptureMotorIndex
 */
#define kFastCaptureMotorIndex (kMotor0Index)

/**
 * @brief kFastCaptureLeadingEmptyColumns
 */
#define kFastCaptureLeadingEmptyColumns (34)

/**
 * @brief kTelemetryBufferCapacity
 */
#define kTelemetryBufferCapacity (768)

/**
 * @brief kUsbCommandBufferCapacity
 */
#define kUsbCommandBufferCapacity (48)

/**
 * @brief kMaximumUsbCommandLength
 */
#define kMaximumUsbCommandLength (kUsbCommandBufferCapacity - 1U)

/**
 * @brief kDefaultCaptureDecimation
 */
#define kDefaultCaptureDecimation (20)

/**
 * @brief kMinimumTelemetryRateHz
 */
#define kMinimumTelemetryRateHz (5)

/**
 * @brief kMaximumTelemetryRateHz
 */
#define kMaximumTelemetryRateHz (1000)

/**
 * @brief kDefaultTelemetryRateHz
 */
#define kDefaultTelemetryRateHz (200)

/**
 * @brief kMinimumCaptureDecimation
 */
#define kMinimumCaptureDecimation (1)

/**
 * @brief kMaximumCaptureDecimation
 */
#define kMaximumCaptureDecimation (200)

/**
 * @brief kMinimumCaptureSamples
 */
#define kMinimumCaptureSamples (1)

/**
 * @brief kMaximumCaptureSamples
 */
#define kMaximumCaptureSamples (400)

/**
 * @brief kCurrentCalibrationSampleDelayUs
 */
#define kCurrentCalibrationSampleDelayUs (50)

/**
 * @brief kInitializationNopCount
 */
#define kInitializationNopCount (1000000UL)

/**
 * @brief kSlowTelemetryUpdatePeriodMs
 */
#define kSlowTelemetryUpdatePeriodMs (200)

/**
 * @brief kMillisecondsPerSecond
 */
#define kMillisecondsPerSecond (1000)

/**
 * @brief kMicrosecondsPerSecond
 */
#define kMicrosecondsPerSecond (1000000UL)

/**
 * @brief kCurrentCalibrationSampleCount
 */
#define kCurrentCalibrationSampleCount (16)

/**
 * @brief kAdcReferenceVoltageV
 */
#define kAdcReferenceVoltageV (3.3f)

/**
 * @brief kAdcResolutionCounts
 */
#define kAdcResolutionCounts (4096.0f)

/**
 * @brief kSecondsPerNanosecond
 */
#define kSecondsPerNanosecond (1.0e-9f)

/**
 * @brief kSecondsPerMicrosecond
 */
#define kSecondsPerMicrosecond (1.0e-6f)

/**
 * @brief kRadiansPerRevolution
 */
#define kRadiansPerRevolution (6.2831853071795864769f)

/**
 * @brief kSqrtThree
 */
#define kSqrtThree (1.73205080757f)

/**
 * @brief kMinimumCalibrationBatteryVoltageV
 */
#define kMinimumCalibrationBatteryVoltageV (10.0f)

/**
 * @brief kBatteryRemovedVoltageV
 */
#define kBatteryRemovedVoltageV (8.0f)

/**
 * @brief kCommandDeadbandRadS
 */
#define kCommandDeadbandRadS (0.05f)

/**
 * @brief kSpeedChangeThresholdRadS
 */
#define kSpeedChangeThresholdRadS (5.0f)

/**
 * @brief kSpeedSettledToleranceRadS
 */
#define kSpeedSettledToleranceRadS (5.0f)

/**
 * @brief kAccelerationHoldCurrentA
 */
#define kAccelerationHoldCurrentA (6.0f)

/**
 * @brief kBemfSpeedEstimateThresholdV
 */
#define kBemfSpeedEstimateThresholdV (0.08f)

/**
 * @brief kMechanicalVelocityPreviousSampleWeight
 */
#define kMechanicalVelocityPreviousSampleWeight (0.995f)

/**
 * @brief kMechanicalVelocityCurrentSampleWeight
 */
#define kMechanicalVelocityCurrentSampleWeight (0.005f)

/**
 * @brief kStartupVoltageCutPerExcessAmp
 */
#define kStartupVoltageCutPerExcessAmp (0.00015f)

/**
 * @brief kStartupMinimumVoltageV
 */
#define kStartupMinimumVoltageV (0.15f)

/**
 * @brief kObserverLockMissSamplesPerDecay
 */
#define kObserverLockMissSamplesPerDecay (8)

/**
 * @brief kOvercurrentTripsWhileChangingSpeed
 */
#define kOvercurrentTripsWhileChangingSpeed (40)

/**
 * @brief kOvercurrentTripsAtSteadySpeed
 */
#define kOvercurrentTripsAtSteadySpeed (30)

/**
 * @brief kObserverCorrectionLimitA
 */
#define kObserverCorrectionLimitA (2.0f)

/**
 * @brief kPhaseBTransformWeight
 */
#define kPhaseBTransformWeight (2.0f)

/**
 * @brief kForwardDirection
 */
#define kForwardDirection (1.0f)

/**
 * @brief kReverseDirection
 */
#define kReverseDirection (-1.0f)

/**
 * @brief kDecimalRadix
 */
#define kDecimalRadix (10)

/**
 * @brief kDecimalFractionStep
 */
#define kDecimalFractionStep (0.1f)

/**
 * @brief For SunnySky X2216 2216 1250KV
 * From https://sunnyskyusa.com/products/sunnysky-x2216-brushless-motors
 */
#define kPolePairs (7)

/**
 * @brief kPhaseResistance
 */
#define kPhaseResistance (0.063f)

/**
 * @brief Set measured phase inductance before enabling the observer.
 */
#define kPhaseInductanceH (0.00005f)

/**
 * @brief kKVRating
 */
#define kKVRating (1250.0f)

/**
 * @brief kSupplyV
 */
#define kSupplyV (12.0f)

/**
 * @brief kShuntOhm
 */
#define kShuntOhm (0.001f)

/**
 * @brief From INA181A2QDBVRQ1 50 V/V
 */
#define kAmpGain (50.0f)

/**
 * @brief kCurrentCalibrationGainAperV
 */
#define kCurrentCalibrationGainAperV (1.0f / kShuntOhm / kAmpGain)

/**
 * @brief 1 V across 63 mOhm is about 16 A at stall. 0.2 V is about 3 A.
 */
#define kOpenLoopLimitV (0.7f)

/**
 * @brief kSlowRadS
 */
#define kSlowRadS (0.5f)

/**
 * @brief kMaxCmdRadS
 */
#define kMaxCmdRadS (1000.0f)

/**
 * @brief kAdcVPerCount
 */
#define kAdcVPerCount (kAdcReferenceVoltageV / kAdcResolutionCounts)

/**
 * @brief kControlPeriodS
 */
#define kControlPeriodS (1.0f / ((float)(kPwmHz)))

/**
 * @brief kPeakPhaseCurrentA
 */
#define kPeakPhaseCurrentA (42.0f)

/**
 * @brief kSevereOvercurrentA
 */
#define kSevereOvercurrentA (55.0f)

/**
 * @brief kSevereOvercurrentSamples
 */
#define kSevereOvercurrentSamples (4)

/**
 * @brief Align, then ramp from standstill. A jump to 5 rad/s with a hard current cut
 * drops the voltage for about a second and the rotor cogs instead of tracking.
 */
#define kAlignSeconds (0.6f)

/**
 * @brief kStartupRampSeconds
 */
#define kStartupRampSeconds (6.0f)

/**
 * @brief A propeller stalls 0.45 V / 8 A before the rotor moves. These are the
 * open-loop start knobs. Raise them if a prop still will not break free.
 * 1.3 V across 63 mOhm is about 20 A, still under the 42 A trip.
 */
#define kAlignVoltageV (0.85f)

/**
 * @brief kStartupRunVoltageV
 */
#define kStartupRunVoltageV (1.30f)

/**
 * @brief kStartupCurrentLimitA
 */
#define kStartupCurrentLimitA (18.0f)

/**
 * @brief 2 V/s
 */
#define kStartupVoltageUpPerTick (0.0001f)

/**
 * @brief 20 V/s cap
 */
#define kStartupVoltageDownPerTick (0.001f)

/**
 * @brief kObserverBemfLockV
 */
#define kObserverBemfLockV (0.06f)

/**
 * @brief kObserverLockSpeedRadS
 */
#define kObserverLockSpeedRadS (15.0f)

/**
 * @brief kSensorlessMinMechanicalRadS
 */
#define kSensorlessMinMechanicalRadS (20.0f)

/**
 * @brief kStartupMaxMechanicalRadS
 */
#define kStartupMaxMechanicalRadS (30.0f)

/**
 * @brief kSpeedSlewRadS2
 */
#define kSpeedSlewRadS2 (60.0f)

/**
 * @brief 6 V across 63 mOhm is a stall current well above 30 A. The torque loop may
 * use at most 3 V, and only by slewing a few tens of millivolts per sample.
 */
#define kClosedLoopVoltageLimitV (3.0f)

/**
 * @brief kClosedLoopCurrentLimitA
 */
#define kClosedLoopCurrentLimitA (5.0f)

/**
 * @brief kTorqueVoltageSlewPerTickV
 */
#define kTorqueVoltageSlewPerTickV (0.012f)

/**
 * @brief kCurrentTrimGainVperAs
 */
#define kCurrentTrimGainVperAs (0.6f)

/**
 * @brief kCurrentTrimLimitV
 */
#define kCurrentTrimLimitV (0.25f)

/**
 * @brief kSpeedProportionalGainAperRadS
 */
#define kSpeedProportionalGainAperRadS (0.035f)

/**
 * @brief kSpeedIntegralGainAperRad
 */
#define kSpeedIntegralGainAperRad (0.6f)

/**
 * @brief kFoldbackStartA
 */
#define kFoldbackStartA (8.0f)

/**
 * @brief kFoldbackZeroA
 */
#define kFoldbackZeroA (12.0f)

/**
 * @brief kClosedLoopEmergencyA
 */
#define kClosedLoopEmergencyA (16.0f)

/**
 * @brief kClosedLoopEmergencySamples
 */
#define kClosedLoopEmergencySamples (4)

/**
 * @brief kFluxObserverGainVperA
 */
#define kFluxObserverGainVperA (0.05f)

/**
 * @brief kFluxObserverBlend
 */
#define kFluxObserverBlend (0.3f)

/**
 * @brief kFluxResidualLimitA
 */
#define kFluxResidualLimitA (1.5f)

/**
 * @brief kFluxEstimateLimitV
 */
#define kFluxEstimateLimitV (8.0f)

/**
 * @brief kPllProportionalGain
 */
#define kPllProportionalGain (60.0f)

/**
 * @brief kPllIntegralGain
 */
#define kPllIntegralGain (800.0f)

/**
 * @brief kPllErrorLimitRad
 */
#define kPllErrorLimitRad (0.2f)

/**
 * @brief kAngleAgreeRad
 */
#define kAngleAgreeRad (0.40f)

/**
 * @brief kAngleAgreeSamples
 */
#define kAngleAgreeSamples (2000)

/**
 * @brief kFluxTrustMinV
 */
#define kFluxTrustMinV (0.08f)

/**
 * @brief kTorqueMinMechanicalRadS
 */
#define kTorqueMinMechanicalRadS (25.0f)

/**
 * @brief kHalfPi
 */
#define kHalfPi (1.57079632679f)

/**
 * @brief kSpeedEstimateBlend
 */
#define kSpeedEstimateBlend (0.02f)

/**
 * @brief kMisalignedDCurrentA
 */
#define kMisalignedDCurrentA (4.0f)

/**
 * @brief kHoldingCurrentA
 */
#define kHoldingCurrentA (3.5f)

/**
 * @brief kHoldingCurrentMaxA
 */
#define kHoldingCurrentMaxA (8.0f)

/**
 * @brief kMinimumRunningVoltageV
 */
#define kMinimumRunningVoltageV (0.70f)

/**
 * @brief kIdleHoldVoltageV
 */
#define kIdleHoldVoltageV (0.35f)

/**
 * @brief kIdleCommandRadS
 */
#define kIdleCommandRadS (1.0f)

/**
 * @brief Stall knobs. Raise these if a normal spin is called a stall. Lower them if a
 * real finger stall is missed. kStallDetectSamples is the time, in 100 us
 * control steps, that the condition must stay true.
 */
#define kStallCurrentA (30.0f)

/**
 * @brief kFoldbackCurrentA
 */
#define kFoldbackCurrentA (28.0f)

/**
 * @brief kStallFloorRiseA
 */
#define kStallFloorRiseA (6.0f)

/**
 * @brief kStallFloorMinSpeed
 */
#define kStallFloorMinSpeed (45.0f)

/**
 * @brief kStallHighCurrentA
 */
#define kStallHighCurrentA (9.0f)

/**
 * @brief kStallHighFractionRise
 */
#define kStallHighFractionRise (0.45f)

/**
 * @brief kStallRiseA
 */
#define kStallRiseA (7.0f)

/**
 * @brief kStallDetectSamples
 */
#define kStallDetectSamples (2500)

/**
 * @brief kMaximumStallRecoveries
 */
#define kMaximumStallRecoveries (6)

/**
 * @brief kRecoveryCoastSeconds
 */
#define kRecoveryCoastSeconds (0.04f)

/**
 * @brief kRecoveryAccelRadS2
 */
#define kRecoveryAccelRadS2 (90.0f)

/**
 * @brief kObserverBemfFilterHz
 */
#define kObserverBemfFilterHz (120.0f)

/**
 * @brief kObserverCorrectionGain
 */
#define kObserverCorrectionGain (8.0f)

/**
 * @brief kStartupFeedforwardMinimumV
 */
#define kStartupFeedforwardMinimumV (0.3f)

/**
 * @brief kStartupFeedforwardMaximumV
 */
#define kStartupFeedforwardMaximumV (2.0f)

/**
 * @brief kRunningVoltageMaxV
 */
#define kRunningVoltageMaxV (2.60f)

/**
 * @brief kPllSpeedLimitScale
 */
#define kPllSpeedLimitScale (1.2f)

/**
 * @brief kCurrentSpikeRejectA
 */
#define kCurrentSpikeRejectA (1.5f)

/**
 * @brief kPeakFilterKeep
 */
#define kPeakFilterKeep (0.7f)

/**
 * @brief kPeakFilterBlend
 */
#define kPeakFilterBlend (0.3f)

/**
 * @brief kRunningPeakFilterKeep
 */
#define kRunningPeakFilterKeep (0.8f)

/**
 * @brief kRunningPeakFilterBlend
 */
#define kRunningPeakFilterBlend (0.2f)

/**
 * @brief kVoltageSaturationMarginV
 */
#define kVoltageSaturationMarginV (0.05f)

/**
 * @brief kMisalignedIntegratorKeep
 */
#define kMisalignedIntegratorKeep (0.98f)

/**
 * @brief kMisalignedCurrentReferenceKeep
 */
#define kMisalignedCurrentReferenceKeep (0.5f)

/**
 * @brief kFoldbackIntegratorKeep
 */
#define kFoldbackIntegratorKeep (0.9f)

/**
 * @brief kCurrentSlowFilter
 */
#define kCurrentSlowFilter (0.00125f)

/**
 * @brief kCurrentFloorRisePerTickA
 */
#define kCurrentFloorRisePerTickA (0.006f)

/**
 * @brief kStallHighFractionFilter
 */
#define kStallHighFractionFilter (0.005f)

/**
 * @brief kSpeedSettledCountLimit
 */
#define kSpeedSettledCountLimit (20000)

/**
 * @brief kCurrentBaselineMinimumA
 */
#define kCurrentBaselineMinimumA (0.2f)

/**
 * @brief kCurrentBaselineLearnFilter
 */
#define kCurrentBaselineLearnFilter (0.004f)

/**
 * @brief kFloorBaselineRiseFilter
 */
#define kFloorBaselineRiseFilter (0.02f)

/**
 * @brief kFloorBaselineFallFilter
 */
#define kFloorBaselineFallFilter (0.001f)

/**
 * @brief kHighFractionLearnFilter
 */
#define kHighFractionLearnFilter (0.004f)

/**
 * @brief kBaselineFreezeSamples
 */
#define kBaselineFreezeSamples (5000)

/**
 * @brief kBaselineFollowDownGapA
 */
#define kBaselineFollowDownGapA (0.4f)

/**
 * @brief kBaselineFollowDownFilter
 */
#define kBaselineFollowDownFilter (0.001f)

/**
 * @brief kStallArmAfterRecoverySamples
 */
#define kStallArmAfterRecoverySamples (3000)

/**
 * @brief kStallArmSettledSamples
 */
#define kStallArmSettledSamples (1500)

/**
 * @brief kStallHighFractionHeadroom
 */
#define kStallHighFractionHeadroom (0.72f)

/**
 * @brief kStallSampleDecay
 */
#define kStallSampleDecay (4)

/**
 * @brief kRecoveryClearCountLimit
 */
#define kRecoveryClearCountLimit (100000)

/**
 * @brief kRecoveryAttemptResetSamples
 */
#define kRecoveryAttemptResetSamples (80000)

/**
 * @brief kLoadHoldFloorRiseA
 */
#define kLoadHoldFloorRiseA (1.5f)

/**
 * @brief kLoadBoostStartA
 */
#define kLoadBoostStartA (1.1f)

/**
 * @brief kHighSpeedTrimRadS
 */
#define kHighSpeedTrimRadS (150.0f)

/**
 * @brief kHighSpeedTrimMaxV
 */
#define kHighSpeedTrimMaxV (0.12f)

/**
 * @brief kLoadTrimMaxV
 */
#define kLoadTrimMaxV (0.35f)

/**
 * @brief kLoadTrimOffsetA
 */
#define kLoadTrimOffsetA (0.8f)

/**
 * @brief kLoadTrimVoltsPerAmp
 */
#define kLoadTrimVoltsPerAmp (0.22f)

/**
 * @brief kLoadTrimRisePerTickV
 */
#define kLoadTrimRisePerTickV (0.0005f)

/**
 * @brief kLoadTrimDecayPerTickV
 */
#define kLoadTrimDecayPerTickV (0.00004f)

/**
 * @brief kSpeedGapCurrentGainAperRadS
 */
#define kSpeedGapCurrentGainAperRadS (0.08f)

/**
 * @brief kSpeedGapCurrentMaxA
 */
#define kSpeedGapCurrentMaxA (4.0f)

/**
 * @brief kLoadCurrentCommandMaxA
 */
#define kLoadCurrentCommandMaxA (4.0f)

/**
 * @brief kBaseTorqueMarginV
 */
#define kBaseTorqueMarginV (0.22f)

/**
 * @brief kTorqueMarginStartRadS
 */
#define kTorqueMarginStartRadS (80.0f)

/**
 * @brief kTorqueMarginPerRadS
 */
#define kTorqueMarginPerRadS (0.0014f)

/**
 * @brief kTorqueMarginMaxExtraV
 */
#define kTorqueMarginMaxExtraV (0.20f)

/**
 * @brief kUnsettledVoltageFloorV
 */
#define kUnsettledVoltageFloorV (0.45f)

/**
 * @brief kSettledFloorStartV
 */
#define kSettledFloorStartV (0.50f)

/**
 * @brief kSettledFloorRisePerSecondV
 */
#define kSettledFloorRisePerSecondV (0.4f)

/**
 * @brief kBemfVoltageFloorMarginV
 */
#define kBemfVoltageFloorMarginV (0.18f)

/**
 * @brief kPeakVoltageCutStartA
 */
#define kPeakVoltageCutStartA (24.5f)

/**
 * @brief kPeakVoltageCutPerAmp
 */
#define kPeakVoltageCutPerAmp (0.02f)

/**
 * @brief kPeakVoltageCutMaxV
 */
#define kPeakVoltageCutMaxV (0.12f)

/**
 * @brief kFoldbackVoltsPerAmp
 */
#define kFoldbackVoltsPerAmp (0.05f)

/**
 * @brief kFoldbackMaxCutV
 */
#define kFoldbackMaxCutV (0.20f)

/**
 * @brief kVoltageDownStallPerTickV
 */
#define kVoltageDownStallPerTickV (0.002f)

/**
 * @brief kVoltageDownPerTickV
 */
#define kVoltageDownPerTickV (0.0004f)

/**
 * @brief kFastVoltageSlewMinRadS
 */
#define kFastVoltageSlewMinRadS (120.0f)

/**
 * @brief kVoltageUpFastPerTickV
 */
#define kVoltageUpFastPerTickV (0.0004f)

/**
 * @brief kVoltageUpPerTickV
 */
#define kVoltageUpPerTickV (0.0002f)

/**
 * @brief kRecoveryVoltageDropSeconds
 */
#define kRecoveryVoltageDropSeconds (0.025f)

/**
 * @brief kRecoveryFieldStopSeconds
 */
#define kRecoveryFieldStopSeconds (0.055f)

/**
 * @brief kRecoveryCoastVoltageV
 */
#define kRecoveryCoastVoltageV (0.40f)

/**
 * @brief kRecoveryVoltageDropPerTickV
 */
#define kRecoveryVoltageDropPerTickV (0.08f)

/**
 * @brief kRecoveryVoltageRisePerTickV
 */
#define kRecoveryVoltageRisePerTickV (0.02f)

/**
 * @brief kRecoveryStopVoltageSlewPerTickV
 */
#define kRecoveryStopVoltageSlewPerTickV (0.04f)

/**
 * @brief kRecoveryBaseMarginV
 */
#define kRecoveryBaseMarginV (0.28f)

/**
 * @brief kRecoveryMarginPerRadS
 */
#define kRecoveryMarginPerRadS (0.0008f)

/**
 * @brief kRecoveryMarginMaxExtraV
 */
#define kRecoveryMarginMaxExtraV (0.12f)

/**
 * @brief kRecoveryCurrentCutStartA
 */
#define kRecoveryCurrentCutStartA (24.0f)

/**
 * @brief kRecoveryVoltageCutPerAmp
 */
#define kRecoveryVoltageCutPerAmp (0.03f)

/**
 * @brief kRecoveryVoltageCutMaxV
 */
#define kRecoveryVoltageCutMaxV (0.18f)

/**
 * @brief kRecoveryMinimumVoltageV
 */
#define kRecoveryMinimumVoltageV (0.45f)

/**
 * @brief kRecoveryMaximumVoltageV
 */
#define kRecoveryMaximumVoltageV (2.05f)

/**
 * @brief kRecoveryTimeoutMarginS
 */
#define kRecoveryTimeoutMarginS (0.8f)

/**
 * @brief kSecondsPerMinute
 */
#define kSecondsPerMinute (60.0f)

/**
 * @brief kKvRadPerVolt
 */
#define kKvRadPerVolt (kKVRating * kRadiansPerRevolution / kSecondsPerMinute)

/**
 * @brief kObserverLockSamples
 */
#define kObserverLockSamples (400)

/**
 * @brief kObserverLockHoldSamples
 */
#define kObserverLockHoldSamples (200)

/**
 * @brief kObserverLossSamples
 */
#define kObserverLossSamples (4000)

#endif
