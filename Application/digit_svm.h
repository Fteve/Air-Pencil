/**
 * @file digit_svm.h
 * @brief MNIST-trained SVM digit classifier for the 28x28 canvas image.
 */
#ifndef DIGIT_SVM_H_
#define DIGIT_SVM_H_

#include <stdint.h>

/**
 * @brief Classify a 28x28 image (row-major, as produced by canvas_rasterize(): 0 = background,
 *        non-zero = stroke, 1-pixel-wide lines).
 *
 * Preprocessing (thickening, centering on the centre of mass, 14x14 pooling) is done inside.
 * The image is expected upright and unmirrored, as it appears in the ASCII rendering.
 *
 * @param img     784 bytes.
 * @param score   Optional (may be NULL): decision value of the winning class.
 * @param margin  Optional (may be NULL): winning decision value minus the runner-up.
 * @return digit 0-9, or -1 if empty / not confident enough (see DIGIT_SVM_MIN_SCORE/MARGIN).
 */
int digit_svm_predict(const uint8_t *img, float *score, float *margin);

#endif /* DIGIT_SVM_H_ */
