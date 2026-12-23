/**
 * @file motion_telemetry.h
 * @brief PlotJuggler CSV stream and the decimated ISR capture ring.
 */
#ifndef MOTION_TELEMETRY_H
#define MOTION_TELEMETRY_H

#include "foc_compat.h"
#include "sensorless_types.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Queue one decimated sample for motor 0.
 * @param ia Phase A current, A.
 * @param ib Phase B current, A.
 * @param ic Phase C current, A.
 * @param state Observer record copied into the ring. Not NULL.
 *
 * Does nothing unless a `cap` command left samples remaining. A full ring
 * drops the new sample rather than blocking the ISR.
 */
void motion_telemetry_queue_fast(float ia, float ib, float ic, const SensorlessState *state);

/**
 * @brief CSV mode column for one motor.
 * @param index Motor index, 0..2.
 * @return TelemetryMode value printed in the CSV stream.
 */
TelemetryMode motion_telemetry_mode(int index);

/**
 * @brief Recalibrate current offsets after the pack is reconnected and idle.
 */
void motion_telemetry_poll_battery(void);

/**
 * @brief Format and write the non-blocking CSV stream.
 *
 * Call after the USB command poll. A host that has dropped DTR resets the
 * header and the pending chunk.
 */
void motion_telemetry_publish(void);

FOC_END_EXTERN_C

#endif
