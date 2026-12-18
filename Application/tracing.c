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

struct quat {
  float w, x, y, z;
};

static bool plane_set = false;
static struct quat q0_conj;  // Conjugate of the orientation at setup.
static float h0x, h0y;       // Horizontal unit vector (world), the plane's x direction.

// ==== Math ===================================================================

static bool normalise(const struct imu_sample *s, struct quat *q) {
  float n2 = s->qw * s->qw + s->qx * s->qx + s->qy * s->qy + s->qz * s->qz;
  if (!isfinite(n2) || !(n2 > 0.5f)) return false;
  float inv = 1.0f / sqrtf(n2);
  q->w = s->qw * inv;
  q->x = s->qx * inv;
  q->y = s->qy * inv;
  q->z = s->qz * inv;
  return true;
}

static struct quat qmul(struct quat a, struct quat b) {
  struct quat r = {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
  return r;
}

/**
 * Setup:
 *  1. Remember q0 (orientation at setup). The laser is "world down" at this moment.
 *  2. Choose the plane's x direction: the horizontal part of the board's X axis in the
 *     world (board's Y axis if X is nearly vertical). This cannot fail: the horizontal
 *     lengths of X and Y satisfy len_x^2 + len_y^2 >= 1, so one is always >= 0.7.
 *     It is evaluated once and frozen as a WORLD direction (h0).
 */
bool tracing_set_plane(const struct imu_sample *s) {
  struct quat q;
  if (!normalise(s, &q)) return false;

  // Board X / Y axes in the world = first / second column of R(q0), horizontal parts:
  float cxx = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  float cxy = 2.0f * (q.x * q.y + q.w * q.z);
  float cyx = 2.0f * (q.x * q.y - q.w * q.z);
  float cyy = 1.0f - 2.0f * (q.x * q.x + q.z * q.z);

  float lx = sqrtf(cxx * cxx + cxy * cxy);
  if (lx >= 0.5f) {
    h0x = cxx / lx;
    h0y = cxy / lx;
  } else {
    float ly = sqrtf(cyx * cyx + cyy * cyy);
    h0x = cyx / ly;
    h0y = cyy / ly;
  }

  q0_conj.w = q.w;
  q0_conj.x = -q.x;
  q0_conj.y = -q.y;
  q0_conj.z = -q.z;
  plane_set = true;
  return true;
}

bool tracing_plane_is_set(void) {
  return plane_set;
}

/**
 * Per sample:
 *  d = q * conj(q0)      Rotation of the board since setup, in WORLD coordinates.
 *  L = R(d) * down       Laser direction (down at setup, then rotates with the board).
 *
 * Yaw removal: d contains some rotation about the vertical axis, delta = 2*atan2(dz, dw)
 * (the "twist" of d about world Z). Undo it by rotating the spot by -delta about the
 * vertical axis. cos/sin of delta come straight from dw, dz (no trig needed).
 *
 * Plane hit (laser points down, Lz < 0), then express in the (h0, left-of-h0) frame:
 *   s = D * (Lx, Ly) / (-Lz),   s' = Rz(-delta) * s
 *   x = s' . h0,                y = s' . perp(h0)
 */
bool tracing_get_point(const struct imu_sample *s, float *x, float *y) {
  if (!plane_set) return false;

  struct quat q;
  if (!normalise(s, &q)) return false;
  struct quat d = qmul(q, q0_conj);

  // L = R(d) * (0,0,-1) = -(third column of R(d)):
  float lx = -2.0f * (d.x * d.z + d.w * d.y);
  float ly = -2.0f * (d.y * d.z - d.w * d.x);
  float down = 1.0f - 2.0f * (d.x * d.x + d.y * d.y); // = -Lz
  if (down < TRACE_MIN_LZ) return false;

  float m = d.w * d.w + d.z * d.z;
  if (m < 0.01f) return false; // Yaw undefined (rotation ~180deg from start).
  float cd = (d.w * d.w - d.z * d.z) / m; // cos(delta)
  float sd = 2.0f * d.w * d.z / m;        // sin(delta)

  float sx = TRACE_PLANE_DIST * (cd * lx + sd * ly) / down;
  float sy = TRACE_PLANE_DIST * (-sd * lx + cd * ly) / down;

  *x = TRACE_SIGN_X * (sx * h0x + sy * h0y);
  *y = TRACE_SIGN_Y * (-sx * h0y + sy * h0x);
  return true;
}