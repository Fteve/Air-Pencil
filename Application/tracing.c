/**
 * @file tracing.c
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 */
#include "tracing.h"
#include <math.h>

// ==== Configuration ==========================================================

#define TRACE_PLANE_DIST 1.0f // Only scales the trace / strength of perspective distortion.
#define TRACE_MIN_LZ     0.5f // Reject when the laser is > 60deg away from straight down.

// With a laser pointing DOWN, the spot moves opposite to the edge that is lowered.
// -1/-1 flips this so the spot moves towards the lowered edge (like the golf ball).
// Both -1 is a point reflection (no mirroring). Flip a single one only to mirror.
#define TRACE_SIGN_X (-1.0f)
#define TRACE_SIGN_Y (-1.0f)

// ==== State ==================================================================

static bool plane_set = false;
static float laser_b[3];   // Laser direction, in BODY coordinates (fixed after setup).
static float heading_b[3]; // Body axis defining the "x" direction of the trace (perpendicular to laser).

// ==== Math ===================================================================

struct mat3 {
  float m[3][3];
};

// Normalise quaternion and build body->world rotation matrix. False if invalid.
static bool quat_to_mat(const struct imu_sample *s, struct mat3 *R) {
  float w = s->qw, x = s->qx, y = s->qy, z = s->qz;
  float norm2 = w * w + x * x + y * y + z * z;
  if (!isfinite(norm2) || !(norm2 > 0.5f)) return false;
  float inv = 1.0f / sqrtf(norm2);
  w *= inv;
  x *= inv;
  y *= inv;
  z *= inv;

  R->m[0][0] = 1.0f - 2.0f * (y * y + z * z);
  R->m[0][1] = 2.0f * (x * y - w * z);
  R->m[0][2] = 2.0f * (x * z + w * y);
  R->m[1][0] = 2.0f * (x * y + w * z);
  R->m[1][1] = 1.0f - 2.0f * (x * x + z * z);
  R->m[1][2] = 2.0f * (y * z - w * x);
  R->m[2][0] = 2.0f * (x * z - w * y);
  R->m[2][1] = 2.0f * (y * z + w * x);
  R->m[2][2] = 1.0f - 2.0f * (x * x + y * y);
  return true;
}

static void mat_vec(const struct mat3 *R, const float v[3], float out[3]) {
  for (int i = 0; i < 3; i++) {
    out[i] = R->m[i][0] * v[0] + R->m[i][1] * v[1] + R->m[i][2] * v[2];
  }
}

/**
 * Setup:
 *   The world "down" vector (0,0,-1) expressed in body coordinates is the negated
 *   bottom ROW of R (i.e. R^T * down). That body axis is the laser, `b`.
 *
 *   The trace's x axis is the board's X axis with its component along the laser removed
 *   (any body vector perpendicular to the laser is horizontal in the world at setup).
 *   If the laser is (almost) parallel to board X, board Y is used instead.
 */
bool tracing_set_plane(const struct imu_sample *s) {
  struct mat3 R;
  if (!quat_to_mat(s, &R)) return false;

  float b[3] = {-R.m[2][0], -R.m[2][1], -R.m[2][2]};

  for (int k = 0; k < 2; k++) {
    float e[3] = {0, 0, 0};
    e[k] = 1.0f;
    float d = e[0] * b[0] + e[1] * b[1] + e[2] * b[2]; // = b[k]
    float a[3] = {e[0] - d * b[0], e[1] - d * b[1], e[2] - d * b[2]};
    float len = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (len > 0.3f) { // Not (nearly) parallel to the laser.
      for (int i = 0; i < 3; i++) {
        laser_b[i] = b[i];
        heading_b[i] = a[i] / len;
      }
      plane_set = true;
      return true;
    }
  }
  return false; // Unreachable for a unit vector b (it can't be near-parallel to both X and Y).
}

bool tracing_plane_is_set(void) {
  return plane_set;
}

/**
 * Per sample:
 *   L = R * laser_b      laser direction in the world
 *   c = R * heading_b    heading axis in the world; its horizontal part is the "board heading"
 *
 * Yaw removal: measure L along the heading direction h = (cx,cy)/n and along the
 * direction 90deg to its left, instead of along the world X/Y axes:
 *   hx = (Lx*cx + Ly*cy) / n
 *   hy = (-Lx*cy + Ly*cx) / n
 *
 * Hit the horizontal plane z = -D (laser points down, so Lz < 0):
 *   p = D * (hx, hy) / (-Lz)
 */
bool tracing_get_point(const struct imu_sample *s, float *x, float *y) {
  if (!plane_set) return false;

  struct mat3 R;
  if (!quat_to_mat(s, &R)) return false;

  float L[3], c[3];
  mat_vec(&R, laser_b, L);
  mat_vec(&R, heading_b, c);

  float lz = -L[2];
  float n = sqrtf(c[0] * c[0] + c[1] * c[1]);
  if (lz < TRACE_MIN_LZ || n < 1e-3f) return false;

  float hx = (L[0] * c[0] + L[1] * c[1]) / n;
  float hy = (-L[0] * c[1] + L[1] * c[0]) / n;

  *x = TRACE_SIGN_X * TRACE_PLANE_DIST * hx / lz;
  *y = TRACE_SIGN_Y * TRACE_PLANE_DIST * hy / lz;
  return true;
}