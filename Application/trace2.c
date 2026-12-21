/**
 * @file trace2.c
 * @brief Translation-based tracing: the board is moved like a pen over a world surface.
 */
#include "trace2.h"

#include <math.h>
#include <string.h>

// ==== Configuration ==========================================================

#define G_MS2 9.80665f

// Longest segment (one pen-down or pen-up phase): samples. 720 = 6s at 120Hz. RAM: 2 * 4 * this.
#define TRACE2_MAX_SAMPLES 720

// 0: horizontal surface (like moving the board across a table; x = board heading, y = 90deg left).
// 1: vertical surface (like writing on a wall: x = horizontal board heading, y = up).
#ifndef TRACE2_VERTICAL_SURFACE
#define TRACE2_VERTICAL_SURFACE 0
#endif

// Flip a sign to mirror that axis of the output.
#define TRACE2_SIGN_X 1.0f
#define TRACE2_SIGN_Y 1.0f

// Output unit scale: positions are in metres * TRACE2_UNITS_PER_METER. (canvas.h's CANVAS_MIN_STEP is
// in the same units: 0.004 = 4mm when this is 1.0.)
#define TRACE2_UNITS_PER_METER 1.0f

// Estimate a constant acceleration offset while the board is still, subtract it while writing.
#ifndef TRACE2_USE_BIAS
#define TRACE2_USE_BIAS 1
#endif

// Force velocity to zero at the end of a segment (if the board is at rest there).
#ifndef TRACE2_ZUPT
#define TRACE2_ZUPT 1
#endif

#define STILL_N    30     // Samples in the stillness window (0.25s at 120Hz).
#define STILL_STD  0.05f  // m/s^2: std-dev of the acceleration below which the board counts as still.
#define END_N      12     // Samples at the end of a segment checked for "at rest" (0.1s).
#define REST_ACC   0.25f  // m/s^2: mean |a| over those samples below which the board is at rest.
#define MIN_SEG    6      // Segments shorter than this are ignored.
#define MAX_GAP    8      // Max. lost samples that are filled in (by holding the last acceleration).

// ==== Types / State ==========================================================

struct quat {
  float w, x, y, z;
};
struct vec3 {
  float x, y, z;
};

static bool surface_set = false;
static struct vec3 up_w; // Vertical, in the quaternion's world frame.
static struct vec3 e1_w; // Surface axis 1 (world frame).
static struct vec3 e2_w; // Surface axis 2 (world frame).

static float bias1 = 0, bias2 = 0;
static bool bias_valid = false;
static float win1[STILL_N], win2[STILL_N];
static int win_pos = 0, win_cnt = 0;

static trace2_emit_fn emit_fn = 0;
static bool started = false;
static bool seg_open = false;
static bool seg_pen = false;
static bool seg_overflow = false;
static float pos1 = 0, pos2 = 0; // Position at the start of the current segment.
static float s1[TRACE2_MAX_SAMPLES], s2[TRACE2_MAX_SAMPLES];
static size_t n = 0;
static uint32_t last_seq = 0;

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

// R(q) * v
static struct vec3 qrot(struct quat q, struct vec3 v) {
  struct vec3 u = {q.x, q.y, q.z};
  struct vec3 t = cross(u, v);
  t.x *= 2.0f;
  t.y *= 2.0f;
  t.z *= 2.0f;
  struct vec3 r = axpy(q.w, t, v);
  return axpy(1.0f, cross(u, t), r);
}

/**
 * Linear acceleration on the surface axes, in m/s^2:
 *   a_lin (body) = a_measured - up            (g; the board reads +1g along "up" when not accelerating)
 *   a_world      = R(q) * a_lin
 *   (a1, a2)     = (a_world . e1, a_world . e2)
 */
static bool accel_surface(const struct imu_sample *s, float *a1, float *a2) {
  struct quat q;
  if (!normalise(s, &q)) return false;
  struct vec3 lin_b = {s->ax - s->ux, s->ay - s->uy, s->az - s->uz};
  struct vec3 lin_w = qrot(q, lin_b);
  *a1 = G_MS2 * dot(lin_w, e1_w);
  *a2 = G_MS2 * dot(lin_w, e2_w);
  return isfinite(*a1) && isfinite(*a2);
}

// ==== Surface ================================================================

bool trace2_set_surface(const struct imu_sample *s) {
  struct quat q;
  if (!normalise(s, &q)) return false;

  struct vec3 u_b = {s->ux, s->uy, s->uz};
  if (!unit(&u_b, 0.5f)) return false;

  struct vec3 up = qrot(q, u_b);
  if (!unit(&up, 0.5f)) return false;

  // x axis: horizontal part of the board's X axis (board Y if X is nearly vertical).
  // Cannot fail: len_x^2 + len_y^2 >= 1, so one of them is >= 0.7.
  struct vec3 ex_b = {1, 0, 0}, ey_b = {0, 1, 0};
  struct vec3 cands[2] = {qrot(q, ex_b), qrot(q, ey_b)};
  struct vec3 h = {0, 0, 0};
  for (int i = 0; i < 2; i++) {
    h = axpy(-dot(cands[i], up), up, cands[i]);
    if (unit(&h, 0.5f)) break;
  }

  up_w = up;
  e1_w = h;
#if TRACE2_VERTICAL_SURFACE
  e2_w = up;
#else
  e2_w = cross(up, h);
#endif

  surface_set = true;
  bias_valid = false;
  bias1 = bias2 = 0;
  win_pos = win_cnt = 0;
  started = false;
  seg_open = false;
  return true;
}

bool trace2_surface_is_set(void) {
  return surface_set;
}

// ==== Idle: offset estimation ================================================

void trace2_idle(const struct imu_sample *s) {
  if (!surface_set) return;
  float a1, a2;
  if (!accel_surface(s, &a1, &a2)) return;

  win1[win_pos] = a1;
  win2[win_pos] = a2;
  win_pos = (win_pos + 1) % STILL_N;
  if (win_cnt < STILL_N) win_cnt++;
  if (win_cnt < STILL_N) return;

  float m1 = 0, m2 = 0;
  for (int i = 0; i < STILL_N; i++) {
    m1 += win1[i];
    m2 += win2[i];
  }
  m1 /= STILL_N;
  m2 /= STILL_N;
  float var = 0;
  for (int i = 0; i < STILL_N; i++) {
    var += (win1[i] - m1) * (win1[i] - m1) + (win2[i] - m2) * (win2[i] - m2);
  }
  var /= STILL_N;

  if (var < 2.0f * STILL_STD * STILL_STD) { // Still: the mean is the offset (should be 0 if not accelerating).
    bias1 = m1;
    bias2 = m2;
    bias_valid = true;
  }
}

// ==== Segments ===============================================================

static void push(float a1, float a2) {
  if (n >= TRACE2_MAX_SAMPLES) {
    seg_overflow = true;
    return;
  }
  s1[n] = a1;
  s2[n] = a2;
  n++;
}

/**
 * Integrate the buffered accelerations of the current segment (v0 = 0, p0 = 0), optionally force
 * v_end = 0, then emit the path (pen down) and advance the segment start position.
 */
static void close_segment(void) {
  size_t count = n;
  n = 0;
  if (count < MIN_SEG) return;
  if (seg_overflow && !seg_pen) return; // Pen-up move too long to be tracked: displacement unknown.

  const float dt = 1.0f / IMU_SAMPLE_RATE_HZ;

  // At rest at the end? (acceleration ~ 0 over the last END_N samples)
  bool rest = false;
  if (count >= END_N) {
    float acc = 0;
    for (size_t i = count - END_N; i < count; i++) acc += sqrtf(s1[i] * s1[i] + s2[i] * s2[i]);
    rest = (acc / END_N) < REST_ACC;
  }

  // Acceleration -> velocity (trapezoid), in place:
  float a_prev1 = s1[0], a_prev2 = s2[0];
  float v1 = 0, v2 = 0;
  s1[0] = 0;
  s2[0] = 0;
  for (size_t i = 1; i < count; i++) {
    float c1 = s1[i], c2 = s2[i];
    v1 += 0.5f * (a_prev1 + c1) * dt;
    v2 += 0.5f * (a_prev2 + c2) * dt;
    a_prev1 = c1;
    a_prev2 = c2;
    s1[i] = v1;
    s2[i] = v2;
  }

#if TRACE2_ZUPT
  if (rest) { // Remove the linear velocity drift: v_end -> 0.
    float e1 = s1[count - 1], e2 = s2[count - 1];
    for (size_t i = 0; i < count; i++) {
      float k = (float)i / (float)(count - 1);
      s1[i] -= e1 * k;
      s2[i] -= e2 * k;
    }
  }
#else
  (void)rest;
#endif

  // Velocity -> position (trapezoid), in place:
  float vp1 = 0, vp2 = 0, p1 = 0, p2 = 0;
  s1[0] = 0;
  s2[0] = 0;
  for (size_t i = 1; i < count; i++) {
    float c1 = s1[i], c2 = s2[i];
    p1 += 0.5f * (vp1 + c1) * dt;
    p2 += 0.5f * (vp2 + c2) * dt;
    vp1 = c1;
    vp2 = c2;
    s1[i] = p1;
    s2[i] = p2;
  }

  if (seg_pen && emit_fn) {
    for (size_t i = 0; i < count; i++) {
      emit_fn(TRACE2_SIGN_X * TRACE2_UNITS_PER_METER * (pos1 + s1[i]),
              TRACE2_SIGN_Y * TRACE2_UNITS_PER_METER * (pos2 + s2[i]), i == 0);
    }
  }
  pos1 += s1[count - 1];
  pos2 += s2[count - 1];
}

void trace2_start(trace2_emit_fn emit) {
  emit_fn = emit;
  started = true;
  seg_open = false;
  seg_overflow = false;
  n = 0;
  pos1 = pos2 = 0;
}

bool trace2_feed(const struct imu_sample *s, bool pen_down) {
  if (!surface_set || !started) return false;

  float a1, a2;
  if (!accel_surface(s, &a1, &a2)) return true; // Skip an unusable sample.

#if TRACE2_USE_BIAS
  if (bias_valid) {
    a1 -= bias1;
    a2 -= bias2;
  }
#endif

  if (!seg_open) {
    seg_open = true;
    seg_pen = pen_down;
    seg_overflow = false;
    n = 0;
  } else if (pen_down != seg_pen) {
    close_segment();
    seg_pen = pen_down;
    seg_overflow = false;
  }

  // Lost samples: hold the last acceleration so that the time base stays correct.
  if (n > 0) {
    uint32_t gap = s->seq - last_seq;
    if (gap > 1) {
      gap -= 1;
      if (gap > MAX_GAP) gap = MAX_GAP;
      float h1 = s1[n - 1], h2 = s2[n - 1];
      for (uint32_t k = 0; k < gap; k++) push(h1, h2);
    }
  }

  push(a1, a2);
  last_seq = s->seq;
  return !seg_overflow;
}

void trace2_finish(void) {
  if (seg_open && seg_pen) close_segment();
  seg_open = false;
  started = false;
  n = 0;
}
