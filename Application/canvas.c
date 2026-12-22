/**
 * @file canvas.c
 * @brief Stroke storage, rasterisation to a 28x28 image, and ASCII rendering.
 */
#include "canvas.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static float pts_x[CANVAS_MAX_POINTS];
static float pts_y[CANVAS_MAX_POINTS];
static bool pts_start[CANVAS_MAX_POINTS]; // True if the point is the first of its stroke.
static size_t n_pts = 0;
static size_t n_strokes = 0;
static bool next_starts_stroke = true;

void canvas_reset(void) {
  n_pts = 0;
  n_strokes = 0;
  next_starts_stroke = true;
}

void canvas_new_stroke(void) {
  next_starts_stroke = true;
}

bool canvas_add_point(float x, float y) {
  // Skip points that barely moved: a held-still pen must not fill the buffer.
  // (Not applied to the first point of a stroke, which is always kept.)
  if (n_pts > 0 && !next_starts_stroke) {
    float dx = x - pts_x[n_pts - 1];
    float dy = y - pts_y[n_pts - 1];
    if (dx * dx + dy * dy < CANVAS_MIN_STEP * CANVAS_MIN_STEP) return true;
  }
  if (n_pts >= CANVAS_MAX_POINTS) return false;
  pts_x[n_pts] = x;
  pts_y[n_pts] = y;
  pts_start[n_pts] = next_starts_stroke;
  if (next_starts_stroke) n_strokes++;
  next_starts_stroke = false;
  n_pts++;
  return true;
}

size_t canvas_num_points(void) {
  return n_pts;
}

size_t canvas_num_strokes(void) {
  return n_strokes;
}

static void plot(uint8_t *img, int x, int y) {
  if (x < 0 || y < 0 || x >= CANVAS_SIZE || y >= CANVAS_SIZE) return;
  img[y * CANVAS_SIZE + x] = 255;
}

// Bresenham line.
static void line(uint8_t *img, int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0);
  int dy = -abs(y1 - y0);
  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;

  while (1) {
    plot(img, x0, y0);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

int canvas_rasterize(uint8_t *img) {
  if (n_pts < CANVAS_MIN_POINTS) return -1;

  float min_x = pts_x[0], max_x = pts_x[0];
  float min_y = pts_y[0], max_y = pts_y[0];
  for (size_t i = 1; i < n_pts; i++) {
    if (pts_x[i] < min_x) min_x = pts_x[i];
    if (pts_x[i] > max_x) max_x = pts_x[i];
    if (pts_y[i] < min_y) min_y = pts_y[i];
    if (pts_y[i] > max_y) max_y = pts_y[i];
  }

  float side = fmaxf(max_x - min_x, max_y - min_y);
  if (side < 1e-3f) return -1; // Basically no movement.

  float scale = (float)(CANVAS_INNER - 1) / side;
  float cx = 0.5f * (min_x + max_x);
  float cy = 0.5f * (min_y + max_y);
  float mid = 0.5f * (float)(CANVAS_SIZE - 1);

  memset(img, 0, CANVAS_SIZE * CANVAS_SIZE);

  int px = 0, py = 0;
  for (size_t i = 0; i < n_pts; i++) {
    int nx = (int)lroundf(mid + (pts_x[i] - cx) * scale);
    int ny = (int)lroundf(mid - (pts_y[i] - cy) * scale); // Image rows grow downwards.
    if (pts_start[i]) {
      plot(img, nx, ny); // New stroke: no line from the previous stroke's last point.
    } else {
      line(img, px, py, nx, ny);
    }
    px = nx;
    py = ny;
  }
  return 0;
}

size_t canvas_format_ascii(const uint8_t *img, char *out) {
  size_t idx = 0;

  // // Clear screen & cursor home (7 bytes):
  // memcpy(out + idx, "\033[2J\033[H", 7);
  idx += 7;

  // Top border:
  out[idx++] = '+';
  for (int x = 0; x < 2 * CANVAS_SIZE; x++) out[idx++] = '-';
  out[idx++] = '+';
  out[idx++] = '\r';
  out[idx++] = '\n';

  for (int y = 0; y < CANVAS_SIZE; y++) {
    out[idx++] = '|';
    for (int x = 0; x < CANVAS_SIZE; x++) {
      char c = img[y * CANVAS_SIZE + x] ? '#' : ' ';
      out[idx++] = c; // Two characters per pixel to roughly compensate character aspect ratio.
      out[idx++] = c;
    }
    out[idx++] = '|';
    out[idx++] = '\r';
    out[idx++] = '\n';
  }

  // Bottom border:
  out[idx++] = '+';
  for (int x = 0; x < 2 * CANVAS_SIZE; x++) out[idx++] = '-';
  out[idx++] = '+';
  out[idx++] = '\r';
  out[idx++] = '\n';

  return idx;
}