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
#ifndef WORLD_FRAME_TEST_H_
#define WORLD_FRAME_TEST_H_

#include "task_imu.h"
#include <stdbool.h>

struct quat {
  float w, x, y, z;
};

/**
 * @brief Sample the quaternion.
 * @return true on success, false only if the quaternion sample is invalid.
 */
bool log_quat(const struct imu_sample *s, struct quat *q);
#endif