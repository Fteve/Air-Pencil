/**
 * @file canvas.h
 * @brief Stroke storage, rasterisation to a 28x28 image, and ASCII rendering.
 */
#ifndef CANVAS_H_
#define CANVAS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CANVAS_SIZE       28  // MNIST-style 28x28 output.
#define CANVAS_INNER      20  // Digit is scaled to fit a 20x20 box, centered in the image.
#define CANVAS_MAX_POINTS 512 // ~8.5s of writing at 60Hz.
#define CANVAS_MIN_POINTS 8

// Output buffer size needed by canvas_format_ascii():
#define CANVAS_ASCII_LEN (7 + (2 * CANVAS_SIZE + 4) * (CANVAS_SIZE + 2))

/** @brief Discard the current stroke. */
void canvas_reset(void);

/** @brief Append a point (plane coordinates). Returns false if the stroke buffer is full. */
bool canvas_add_point(float x, float y);

/** @brief Number of points in the current stroke. */
size_t canvas_num_points(void);

/**
 * @brief Rasterise the stroke into `img` (CANVAS_SIZE*CANVAS_SIZE bytes, row-major, 0/255).
 *        The stroke is scaled uniformly (aspect ratio kept) and centered on its bounding box.
 * @return 0 on success, -1 if the stroke is too short/small.
 */
int canvas_rasterize(uint8_t *img);

/**
 * @brief Format `img` as an ASCII picture (with clear-screen escape) for a VT100 terminal.
 * @return number of bytes written to `out` (capacity must be >= CANVAS_ASCII_LEN).
 */
size_t canvas_format_ascii(const uint8_t *img, char *out);

#endif /* CANVAS_H_ */
