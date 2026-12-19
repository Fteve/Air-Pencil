/**
 * @file tracing.h
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 *
 * When the plane is set (in ANY board orientation), the laser is defined as the body
 * axis that points straight down (towards gravity) at that moment. The plane is the
 * horizontal plane at distance TRACE_PLANE_DIST below. Afterwards the laser stays
 * fixed in the board's body frame, and tilting the board moves the spot on the plane.
 *
 * The spot is expressed in a heading frame that turns with the board about the vertical
 * axis, so turning around while writing does not distort the digit.
 */
#ifndef TRACING_H_
#define TRACING_H_

#include "task_imu.h"
#include <stdbool.h>

/**
 * @brief Define the laser/plane from the current orientation (any orientation works).
 * @return true on success, false only if the quaternion sample is invalid.
 */
bool tracing_set_plane(const struct imu_sample *s);

/** @brief True once tracing_set_plane() succeeded. */
bool tracing_plane_is_set(void);

/**
 * @brief Project the current orientation onto the plane. The origin (0,0) is the spot
 *        straight below the board at the moment the plane was set.
 * @param x,y Output: plane coordinates (in units of the plane distance).
 * @return false if the sample is unusable (laser tilted > 60deg from vertical,
 *         bad quaternion, no plane set).
 */
bool tracing_get_point(const struct imu_sample *s, float *x, float *y);

/**
 * @brief Debug aid. Angle (deg) between the gravity direction predicted by the quaternion
 *        (using the plane's stored world vertical) and the one measured by the accelerometer.
 *        Only meaningful with the board held still. ~0-3deg: quaternion convention OK.
 *        Large and changing with tilt: set IMU_QUAT_CONJUGATE in task_imu.c.
 * @return angle in degrees, or -1 if no plane is set / sample invalid.
 */
float tracing_gravity_error_deg(const struct imu_sample *s);

#endif /* TRACING_H_ */