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
#include "preprocessing.h"

#include <math.h>
#include <string.h>

// ==== Configuration ==========================================================

// LDA_REJECT_DIST (in digit_lda_model.h) was chosen so that 95% of correctly classified MNIST
// test digits are accepted. Raise it to accept more (and more wrong answers / scribbles),
// lower it to be stricter. Uncomment to override:

// ==== Static work buffers ====================================================

static uint8_t thick[28 * 28];
static uint8_t centred[28 * 28];
static float pooled[196];
#if DIGIT_LDA_POLY2
static float feat[LDA_N_FEAT];
#endif

// ==== Classifier =============================================================

int digit_lda_predict(const uint8_t *img, float *dist, float *margin) {
  thicken(img, thick);
  if (centre_on_mass(thick, centred) != 0) return -1;
  pool_2x2(centred, pooled);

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
