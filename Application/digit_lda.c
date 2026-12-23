/**
 * @file digit_lda.c
 * @brief MNIST-trained LDA digit classifier for the 28x28 canvas image.
 *
 * Preprocessing (identical to digit_svm.c and svm_common.py used for training):
 *   1. Binarise (> 127), 3x3 box sum x85 clipped to 255   -> thickens 1px lines to MNIST-like strokes
 *   2. Shift so the centre of mass sits at (14.0, 14.0)    -> same centering as MNIST
 *   3. 2x2 average pooling to 14x14, scaled to 0..1
 * Features:
 *   DIGIT_LDA_POLY2 = 1: PCA to 30 dims / global scale, then degree-2 polynomial features (495)
 *   DIGIT_LDA_POLY2 = 0: the 196 pooled pixels directly
 * LDA (canonical form):
 *   z = feat . S (9 dims);  class = argmax_c( -0.5*|z - mu_c|^2 + log prior_c )
 *   rejected if |z - mu_class| > LDA_REJECT_DIST (Mahalanobis-like distance in the discriminant space).
 */
#include "digit_lda.h"
#include "digit_lda_model.h"

#include <math.h>
#include <string.h>

// ==== Configuration ==========================================================

// LDA_REJECT_DIST (in digit_lda_model.h) was chosen so that 95% of correctly classified MNIST
// test digits are accepted. Raise it to accept more (and more wrong answers / scribbles),
// lower it to be stricter. Uncomment to override:

#define COM_TARGET 14.0f

// ==== Static work buffers (keeps the task stack small) =======================

static uint8_t thick[28 * 28];
static uint8_t centred[28 * 28];
static float pooled[196];
#if DIGIT_LDA_POLY2
static float feat[LDA_N_FEAT];
#endif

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

int digit_lda_predict(const uint8_t *img, float *dist, float *margin) {
  thicken(img);
  if (centre_on_mass() != 0) return -1;
  pool_2x2();

#if DIGIT_LDA_POLY2
  // PCA:
  float z_pc[LDA_N_PC];
  for (int k = 0; k < LDA_N_PC; k++) {
    const float *comp = &lda_pca_comp[k * 196];
    float acc = 0.0f;
    for (int j = 0; j < 196; j++) acc += (pooled[j] - lda_pca_mean[j]) * comp[j];
    z_pc[k] = acc / lda_pca_scale;
  }

  // Degree-2 polynomial features (same order as numpy.triu_indices):
  int idx = 0;
  for (int i = 0; i < LDA_N_PC; i++) feat[idx++] = z_pc[i];
  for (int i = 0; i < LDA_N_PC; i++) {
    for (int j = i; j < LDA_N_PC; j++) feat[idx++] = z_pc[i] * z_pc[j];
  }
  const float *f = feat;
#else
  const float *f = pooled;
#endif

  // Project into the 9-dimensional discriminant space:
  float z[LDA_N_DIM];
  for (int k = 0; k < LDA_N_DIM; k++) {
    const float *s = &lda_s[k * LDA_N_FEAT];
    float acc = 0.0f;
    for (int i = 0; i < LDA_N_FEAT; i++) acc += f[i] * s[i];
    z[k] = acc;
  }

  // Squared distances to the class means; LDA decision = largest (-0.5*d^2 + log prior).
  float d2[LDA_N_CLS];
  int best = 0;
  float best_score = -1e30f;
  for (int c = 0; c < LDA_N_CLS; c++) {
    float acc = 0.0f;
    for (int k = 0; k < LDA_N_DIM; k++) {
      float d = z[k] - lda_mu[c * LDA_N_DIM + k];
      acc += d * d;
    }
    d2[c] = acc;
    float score = -0.5f * acc + lda_logprior[c];
    if (score > best_score) {
      best_score = score;
      best = c;
    }
  }

  float d_best = sqrtf(d2[best]);
  if (dist) *dist = d_best;
  if (margin) {
    float second = 1e30f;
    for (int c = 0; c < LDA_N_CLS; c++) {
      if (c != best && d2[c] < second) second = d2[c];
    }
    *margin = sqrtf(second) - d_best;
  }

  if (d_best > LDA_REJECT_DIST) return -1;
  return best;
}
