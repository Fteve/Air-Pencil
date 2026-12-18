/**
 * @file tracing.c
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 */
#include "tracing.h"
#include <math.h>
#include <stdio.h>

// ==== Configuration ==========================================================

#define TRACE_PLANE_DIST 1.0f // Distance to plane. Only scales the trace (and the
                              // strength of the perspective distortion).
#define TRACE_MIN_RZ     0.5f // Reject orientations tilted more than 60deg from level.

// If a tilt moves the trace the wrong way, flip the sign here:
#define TRACE_SIGN_X 1.0f
#define TRACE_SIGN_Y 1.0f

// ==== State ==================================================================

static bool plane_set = false;
static float ref_x = 0;
static float ref_y = 0;

// ==== Math ===================================================================

/**
 * Absolute projection. With R = rotation matrix of q (body -> world):
 *
 *   laser   r = R * e_z = (2(xz+wy), 2(yz-wx), 1-2(x^2+y^2))   (body +Z in world)
 *   body x  c = R * e_x = (1-2(y^2+z^2), 2(xy+wz), ...)        (its horizontal part is the heading)
 *
 * Yaw removal: rotate r about the world Z axis by -heading, with
 * heading = atan2(c_y, c_x). Done as a 2D rotation with the (normalised) heading
 * vector, so no trig is needed. The plane is horizontal, so the hit point is
 * (r_x', r_y') * D / r_z.
 */
static bool project(const struct imu_sample *s, float *px, float *py) {
  float w = s->qw, x = s->qx, y = s->qy, z = s->qz;

  float norm2 = w * w + x * x + y * y + z * z;
  if (!(norm2 > 0.5f) || !isfinite(norm2)) return false;
  float inv = 1.0f / sqrtf(norm2);
  w *= inv;
  x *= inv;
  y *= inv;
  z *= inv;

  float rx = 2.0f * (x * z + w * y);
  float ry = 2.0f * (y * z - w * x);
  float rz = 1.0f - 2.0f * (x * x + y * y);

  float cx = 1.0f - 2.0f * (y * y + z * z);
  float cy = 2.0f * (x * y + w * z);
  float n = sqrtf(cx * cx + cy * cy);

  if (rz < TRACE_MIN_RZ || n < 1e-3f) return false;

  float hx = (rx * cx + ry * cy) / n;
  float hy = (-rx * cy + ry * cx) / n;

  *px = TRACE_SIGN_X * TRACE_PLANE_DIST * hx / rz;
  *py = TRACE_SIGN_Y * TRACE_PLANE_DIST * hy / rz;
  return true;
}

// ==== Public =================================================================

bool tracing_set_plane(const struct imu_sample *s) {
  float x, y;
  if (!project(s, &x, &y)) return false;
  ref_x = x;
  ref_y = y;
  plane_set = true;
  return true;
}

bool tracing_plane_is_set(void) {
  return plane_set;
}

bool tracing_get_point(const struct imu_sample *s, float *x, float *y) {
  if (!plane_set) return false;
  float px, py;
  if (!project(s, &px, &py)) return false;
  *x = px - ref_x;
  *y = py - ref_y;

  return true;
}
