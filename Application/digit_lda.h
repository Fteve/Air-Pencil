/**
 * @file digit_lda.h
 * @brief MNIST-trained LDA digit classifier for the 28x28 canvas image.
 */
#ifndef DIGIT_LDA_H_
#define DIGIT_LDA_H_

#include <stdint.h>

/**
 * @brief Classify a 28x28 image (row-major, as produced by canvas_rasterize(): 0 = background,
 *        non-zero = stroke, 1-pixel-wide lines). Same preprocessing as digit_svm_predict().
 *
 * The image is expected upright and unmirrored, as it appears in the ASCII rendering.
 *
 * @param img     784 bytes.
 * @param dist    Optional (may be NULL): distance of the image to the winning class mean in the
 *                discriminant space. Small = typical digit; large = unusual / not a digit.
 * @param margin  Optional (may be NULL): second-nearest class distance minus nearest class
 *                distance. Small = ambiguous between two digits.
 * @return digit 0-9, or -1 if empty or the distance exceeds LDA_REJECT_DIST.
 */
int digit_lda_predict(const uint8_t *img, float *dist, float *margin);

#endif /* DIGIT_LDA_H_ */
