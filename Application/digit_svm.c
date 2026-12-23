/**
 * @file digit_svm.c
 * @brief MNIST-trained SVM digit classifier for the 28x28 canvas image.
 *
 * Steps (must stay identical to svm_common.py used for training):
 *   1. Binarise (> 127), 3x3 box sum x85 clipped to 255   -> thickens 1px lines to MNIST-like strokes
 *   2. Shift so the centre of mass sits at (14.0, 14.0)    -> same centering as MNIST
 *   3. 2x2 average pooling to 14x14, scaled to 0..1
 *   4. PCA to 30 dimensions, divided by a global scale
 *   5. Degree-2 polynomial features (30 + 465 = 495)
 *   6. 10 one-vs-rest linear SVMs, pick the largest decision value
 */
#include "digit_svm.h"
#include "digit_svm_model.h"
#include "arm_math.h"

#include <math.h>
#include <string.h>

// ==== Configuration ==========================================================

// Return -1 (unknown) if the winning decision value is <= MIN_SCORE or the lead over the
// runner-up is <= MIN_MARGIN. On MNIST-like test data this costs ~2% of good digits and
// raises the accuracy of the accepted ones from 97.5% to ~98.3%. It does NOT reliably
// reject scribbles: an SVM has no notion of "not a digit".
#define DIGIT_SVM_MIN_SCORE  0.0f
#define DIGIT_SVM_MIN_MARGIN 0.1f

#define COM_TARGET 14.0f

// Set to 1 for CMSIS-DSP based calculations
#define CMSIS_DSP 1

// ==== Static work buffers (keeps the task stack small) =======================

static uint8_t thick[28 * 28];
static uint8_t centred[28 * 28];
static float pooled[196];
static float feat[SVM_N_FEAT];

// ==== Preprocessing ==========================================================

static void thicken(const uint8_t *img) {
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
static int centre_on_mass(void) {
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

  memset(centred, 0, sizeof(centred));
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

static void pool_2x2(void) {
  for (int y = 0; y < 14; y++) {
    for (int x = 0; x < 14; x++) {
      int s = centred[(2 * y) * 28 + 2 * x] + centred[(2 * y) * 28 + 2 * x + 1] + centred[(2 * y + 1) * 28 + 2 * x] +
              centred[(2 * y + 1) * 28 + 2 * x + 1];
      pooled[y * 14 + x] = (float)s / 1020.0f;
    }
  }
}

// ==== Classifier =============================================================

int digit_svm_predict(const uint8_t *img, float *score, float *margin) {
  thicken(img);
  if (centre_on_mass() != 0) return -1;
  pool_2x2();

  // PCA:
#if CMSIS_DSP
  float32_t centered[SVM_N_PC_COEFF];
  float32_t projected[SVM_N_PC];

  arm_sub_f32(pooled, svm_pca_mean, centered, SVM_N_PC_COEFF);

  arm_matrix_instance_f32 P;
  arm_matrix_instance_f32 X;
  arm_matrix_instance_f32 Z;

  arm_mat_init_f32(&P, SVM_N_PC, 196, svm_pca_comp);
  arm_mat_init_f32(&X, 196, 1, centered);
  arm_mat_init_f32(&Z, SVM_N_PC, 1, projected);

  // Calculate PCA projection
  arm_mat_mult_f32(&P, &X, &Z);

  // Apply the original PCA scaling
  arm_scale_f32(projected, 1.0f / svm_pca_scale, projected, SVM_N_PC);
  
#else
  float projected[SVM_N_PC];
  for (int k = 0; k < SVM_N_PC; k++) {
    const float *comp = &svm_pca_comp[k * 196];
    float acc = 0.0f;
    for (int j = 0; j < 196; j++) acc += (pooled[j] - svm_pca_mean[j]) * comp[j];
    projected[k] = acc / svm_pca_scale;
  }
#endif

  // Degree-2 polynomial features (same order as numpy.triu_indices):
  int idx = 0;
  for (int i = 0; i < SVM_N_PC; i++) feat[idx++] = projected[i];
  for (int i = 0; i < SVM_N_PC; i++) {
    for (int j = i; j < SVM_N_PC; j++) feat[idx++] = projected[i] * projected[j];
  }

  // One-vs-rest linear SVMs:
  float best = -1e30f, second = -1e30f;
  int best_cls = -1;
  
  for (int c = 0; c < SVM_N_CLS; c++) {
    const float *w = &svm_w[c * SVM_N_FEAT];

#if CMSIS_DSP
    float32_t dot;
    arm_dot_prod_f32(feat, w, SVM_N_FEAT, &dot);

    float s = dot + svm_b[c];

#else
    float s = svm_b[c];
    for (int f = 0; f < SVM_N_FEAT; f++) s += w[f] * feat[f];
#endif

    if (s > best) {
      second = best;
      best = s;
      best_cls = c;
    } else if (s > second) {
      second = s;
    }
  }

  if (score) *score = best;
  if (margin) *margin = best - second;

  if (best <= DIGIT_SVM_MIN_SCORE || (best - second) <= DIGIT_SVM_MIN_MARGIN) return -1;
  return best_cls;
}
