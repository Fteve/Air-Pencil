/**
 * @file tracing.c
 * @brief Quaternion -> virtual projection plane ("laser pointer") math.
 */
#include "tracing.h"
#include <math.h>

// ==== Configuration ==========================================================

#define TRACE_PLANE_DIST 1.0f // Only scales the trace / strength of perspective distortion.
#define TRACE_MIN_LZ     0.9f // Reject when the laser is > 60deg away from straight down.

// With a laser pointing DOWN, the spot moves opposite to the edge that is lowered.
// -1/-1 flips this so the spot moves towards the lowered edge (like the golf ball).
// Both -1 is a point reflection (no mirroring). Flip a single one only to mirror.
#define TRACE_SIGN_X (1.0f)
#define TRACE_SIGN_Y (1.0f)

// ==== State ==================================================================

struct quat {
  float w, x, y, z;
};

struct vec3 {
  float x, y, z;
};

static bool plane_set = false;
static struct quat q0_conj;  // Conjugate of the orientation at setup.
// static float h0x, h0y;       // Horizontal unit vector (world), the plane's x direction.
static struct vec3 up_w;    // Vertical (up), in the quaternion's WORLD frame.
static struct vec3 ex_w;    // Plane x axis (horizontal, world frame).
static struct vec3 ey_w;    // Plane y axis (horizontal, world frame) = up x ex.

// ==== Math ===================================================================
static float dot(struct vec3 a, struct vec3 b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static struct vec3 cross(struct vec3 a, struct vec3 b) {
  struct vec3 r = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
  return r;
}

static struct vec3 axpy(float k, struct vec3 a, struct vec3 b) { // k*a + b
  struct vec3 r = {k * a.x + b.x, k * a.y + b.y, k * a.z + b.z};
  return r;
}

static bool unit(struct vec3 *v, float min_len) {
  float l = sqrtf(dot(*v, *v));
  if (!isfinite(l) || l < min_len) return false;
  v->x /= l;
  v->y /= l;
  v->z /= l;
  return true;
}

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

// Rotate vector v by quaternion q (= R(q) * v).
static struct vec3 qrot(struct quat q, struct vec3 v) {
  struct vec3 u = {q.x, q.y, q.z};
  struct vec3 t = cross(u, v);
  t.x *= 2.0f;
  t.y *= 2.0f;
  t.z *= 2.0f;
  struct vec3 r = axpy(q.w, t, v);
  return axpy(1.0f, cross(u, t), r);
}

// ==== Public =================================================================
/**
 * Setup:
 *  1. Gravity: the SFLP gravity vector gives "up" in the BODY frame (u_b). Rotating it with q0
 *     gives the vertical in the quaternion's WORLD frame: up_w = R(q0) * u_b.
 *     The laser is "down" = -up_w at this moment.
 *  2. Plane x axis: horizontal part of the board's X axis in the world (board Y if X is
 *     nearly vertical). Cannot fail: horizontal lengths satisfy len_x^2 + len_y^2 >= 1.
 *     Frozen as a WORLD direction. Plane y axis = up x x.
 */
bool tracing_set_plane(const struct imu_sample *s) {
  struct quat q;
  if (!normalise(s, &q)) return false;

  struct vec3 u_b = {s->ux, s->uy, s->uz};
  if (!unit(&u_b, 0.5f)) return false;

  struct vec3 up = qrot(q, u_b);
  if (!unit(&up, 0.5f)) return false;

  struct vec3 ex_b = {1, 0, 0}, ey_b = {0, 1, 0};
  struct vec3 cands[2] = {qrot(q, ex_b), qrot(q, ey_b)};

  struct vec3 h = {0, 0, 0};
  for (int i = 0; i < 2; i++) {
    h = axpy(-dot(cands[i], up), up, cands[i]); // Remove vertical component.
    if (unit(&h, 0.5f)) break;
  }

  up_w = up;
  ex_w = h;
  ey_w = cross(up_w, ex_w);


  // // Board X / Y axes in the world = first / second column of R(q0), horizontal parts:
  // float cxx = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  // float cxy = 2.0f * (q.x * q.y + q.w * q.z);
  // float cyx = 2.0f * (q.x * q.y - q.w * q.z);
  // float cyy = 1.0f - 2.0f * (q.x * q.x + q.z * q.z);

  // float lx = sqrtf(cxx * cxx + cxy * cxy);
  // if (lx >= 0.5f) {
  //   h0x = cxx / lx;
  //   h0y = cxy / lx;
  // } else {
  //   float ly = sqrtf(cyx * cyx + cyy * cyy);
  //   h0x = cyx / ly;
  //   h0y = cyy / ly;
  // }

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
 *  L = R(d) * (-up_w)    Laser: straight down at setup, then rotates with the board.
 *
 * Yaw removal: the twist of d about the vertical axis is delta = 2*atan2(d_vec . up, dw).
 * The spot is rotated back by -delta about `up` (cos/sin from dw and d_vec.up, no trig).
 *
 * Plane hit (down = -L.up > 0), horizontal part Lh = L - (L.up) up:
 *   p = D * Lh / down,   p' = Rot(up, -delta) p,   x = p'.ex,  y = p'.ey
 */
bool tracing_get_point(const struct imu_sample *s, float *x, float *y) {
  if (!plane_set) return false;

  struct quat q;
  if (!normalise(s, &q)) return false;
  struct quat d = qmul(q, q0_conj);

  struct vec3 neg_up = {-up_w.x, -up_w.y, -up_w.z};
  struct vec3 L = qrot(d, neg_up);

  // // L = R(d) * (0,0,-1) = -(third column of R(d)):
  // float lx = -2.0f * (d.x * d.z + d.w * d.y);
  // float ly = -2.0f * (d.y * d.z - d.w * d.x);
  // float down = 1.0f - 2.0f * (d.x * d.x + d.y * d.y); // = -Lz
  float lu = dot(L, up_w);
  float down = -lu;
  if (down < TRACE_MIN_LZ) return false;

  struct vec3 dv = {d.x, d.y, d.z};
  float dz = dot(dv, up_w);
  float m = d.w * d.w + d.z * d.z;
  if (m < 0.01f) return false; // Yaw undefined (rotation ~180deg from start).
  float cd = (d.w * d.w - d.z * d.z) / m; // cos(delta)
  float sd = 2.0f * d.w * d.z / m;        // sin(delta)

  struct vec3 p = axpy(-lu, up_w, L);
  float k = TRACE_PLANE_DIST / down;
  p.x *= k;
  p.y *= k;
  p.z *= k;

  // Rodrigues, angle -delta, p perpendicular to up:  p' = p*cos(d) - (up x p)*sin(d)
  struct vec3 pr = axpy(-sd, cross(up_w, p), (struct vec3){cd * p.x, cd * p.y, cd * p.z});

  // float sx = TRACE_PLANE_DIST * (cd * lx + sd * ly) / down;
  // float sy = TRACE_PLANE_DIST * (-sd * lx + cd * ly) / down;
  // // float sx = TRACE_PLANE_DIST * lx / down;
  // // float sy = TRACE_PLANE_DIST * ly / down;

  // *x = TRACE_SIGN_X * (sx * h0x + sy * h0y);
  // *y = TRACE_SIGN_Y * (-sx * h0y + sy * h0x);
  *x = TRACE_SIGN_X * dot(pr, ex_w);
  *y = TRACE_SIGN_Y * dot(pr, ey_w);
  return true;
}

float tracing_gravity_error_deg(const struct imu_sample *s) {
  if (!plane_set) return -1.0f;
  struct quat q;
  if (!normalise(s, &q)) return -1.0f;
  struct vec3 u_b = {s->ux, s->uy, s->uz};
  if (!unit(&u_b, 0.5f)) return -1.0f;
  struct vec3 up_now = qrot(q, u_b);
  float c = dot(up_now, up_w) / sqrtf(dot(up_now, up_now));
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  return acosf(c) * 57.29578f;
}