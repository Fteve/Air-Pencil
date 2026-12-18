/**
 * @file tracing.h
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 *
 * The board acts as a laser pointer along its body +Z axis. The virtual plane is
 * horizontal (perpendicular to gravity) at distance TRACE_PLANE_DIST. The heading
 * (yaw) of the board is removed, so the trace is expressed in the board's own
 * heading frame: turning around while writing does not distort the digit.
 */
#ifndef TRACING_H_
#define TRACING_H_

#include "task_imu.h"
#include <stdbool.h>

/**
 * @brief Define the virtual plane from the current orientation. Subsequent points are
 *        relative to where the laser hits the plane at this moment (origin).
 * @return true on success, false if the board is tilted too steeply to define a plane.
 */
bool tracing_set_plane(const struct imu_sample *s);

/** @brief True once tracing_set_plane() succeeded. */
bool tracing_plane_is_set(void);

/**
 * @brief Project the current orientation onto the plane, relative to the plane origin.
 * @param x,y Output: plane coordinates (x right, y up, in units of the plane distance).
 * @return false if the sample is unusable (tilted too far, bad quaternion, no plane).
 */
bool tracing_get_point(const struct imu_sample *s, float *x, float *y);

#endif /* TRACING_H_ */
