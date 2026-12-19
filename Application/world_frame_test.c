/**
 * @file tracing.c
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 */
#include "world_frame_test.h"
#include <math.h>

// ==== Configuration ==========================================================


// ==== State ==================================================================

// ==== Math ===================================================================

bool log_quat(const struct imu_sample *s, struct quat *q) {
  float n2 = s->qw * s->qw + s->qx * s->qx + s->qy * s->qy + s->qz * s->qz;
  if (!isfinite(n2) || !(n2 > 0.5f)) return false;
  float inv = 1.0f / sqrtf(n2);
  q->w = s->qw * inv;
  q->x = s->qx * inv;
  q->y = s->qy * inv;
  q->z = s->qz * inv;
  return true;
}