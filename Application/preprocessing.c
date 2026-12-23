/**
 * @file preprocessing.c
 * @brief Preprocessing functions for SVM and LDA classifiers.
 */
#include "preprocessing.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#define COM_TARGET 14.0f    //Centre of mass target
#define SIZE 28*28

void thicken(const uint8_t *img, uint8_t *thick) {
  for (int y = 0; y < 28; y++) {
    for (int x = 0; x < 28; x++) {
      int s = 0;
      for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
          int yy = y + dy, xx = x + dx;
          if (yy >= 0 && yy < 28 && xx >= 0 && xx < 28 && img[yy * 28 + xx] > 127) s++;
        }
      }
      int v = s * 85;
      thick[y * 28 + x] = (uint8_t)(v > 255 ? 255 : v);
    }
  }
}

// Returns 0 on success, -1 if the image is empty.
int centre_on_mass(uint8_t *thick, uint8_t *centred) {
  int32_t m = 0, sx = 0, sy = 0;
  for (int y = 0; y < 28; y++) {
    for (int x = 0; x < 28; x++) {
      int v = thick[y * 28 + x];
      m += v;
      sx += v * x;
      sy += v * y;
    }
  }
  if (m == 0) return -1;

  float cx = (float)sx / (float)m;
  float cy = (float)sy / (float)m;
  int dx = (int)floorf(COM_TARGET - cx + 0.5f);
  int dy = (int)floorf(COM_TARGET - cy + 0.5f);

  memset(centred, 0, SIZE);
  for (int y = 0; y < 28; y++) {
    int ny = y + dy;
    if (ny < 0 || ny >= 28) continue;
    for (int x = 0; x < 28; x++) {
      int nx = x + dx;
      if (nx < 0 || nx >= 28) continue;
      centred[ny * 28 + nx] = thick[y * 28 + x];
    }
  }
  return 0;
}

void pool_2x2(uint8_t *centred, float *pooled) {
  for (int y = 0; y < 14; y++) {
    for (int x = 0; x < 14; x++) {
      int s = centred[(2 * y) * 28 + 2 * x] + centred[(2 * y) * 28 + 2 * x + 1] + centred[(2 * y + 1) * 28 + 2 * x] +
              centred[(2 * y + 1) * 28 + 2 * x + 1];
      pooled[y * 14 + x] = (float)s / 1020.0f;
    }
  }
}
