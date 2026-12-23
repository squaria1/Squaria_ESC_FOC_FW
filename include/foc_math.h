/**
 * @file foc_math.h
 * @brief Small numeric helpers shared by the control and command modules.
 *
 * The bodies are static inline so a C and a C++ translation unit can include
 * this header without a separate object file, and so the 20 kHz loop can
 * inline them.
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include "foc_config.h"

/**
 * @brief Clamp a float into a closed interval.
 * @param value Sample to limit.
 * @param low Inclusive lower bound.
 * @param high Inclusive upper bound.
 * @return low, high, or value when it is already inside the interval.
 */
static inline float clamp_float(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

/**
 * @brief Wrap an angle into (-pi, pi].
 * @param angle Angle in radians, any number of turns.
 * @return Equivalent angle in radians.
 */
static inline float wrap_pi(float angle) {
  while (angle > 3.14159265358979323846f) {
    angle -= kRadiansPerRevolution;
  }
  while (angle < -3.14159265358979323846f) {
    angle += kRadiansPerRevolution;
  }
  return angle;
}

/**
 * @brief Clamp a mechanical speed command and apply the zero deadband.
 * @param value Requested speed in rad/s.
 * @return Speed limited to +/- kMaxCmdRadS, or 0 inside the deadband.
 */
static inline float clamp_velocity(float value) {
  if (value > kMaxCmdRadS) {
    return kMaxCmdRadS;
  }
  if (value < -kMaxCmdRadS) {
    return -kMaxCmdRadS;
  }
  if (value > -kCommandDeadbandRadS && value < kCommandDeadbandRadS) {
    return 0.0f;
  }
  return value;
}

#endif
