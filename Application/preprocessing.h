/**
 * @file preprocessing.h
 * @brief Preprocessing functions for SVM and LDA classifiers.
 */
#ifndef PREPROCESSING_H_
#define PREPROCESSING_H_

#include <stdint.h>

void thicken(const uint8_t *img, uint8_t *thick);

int centre_on_mass(uint8_t *thick, uint8_t *centred);

void pool_2x2(uint8_t *centred, float *pooled);

#endif /* PREPROCESSING_H_ */