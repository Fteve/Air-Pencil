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
#define CANVAS_MAX_POINTS 512 // Points over all strokes (~8.5s of writing at 60Hz).
#define CANVAS_MIN_POINTS 8
#define CANVAS_MIN_STEP   0.004f // Min. distance (plane units) between stored points.

// Output buffer size needed by canvas_format_ascii():
#define CANVAS_ASCII_LEN (7 + (2 * CANVAS_SIZE + 4) * (CANVAS_SIZE + 2))

/** @brief Discard all strokes. The next point starts the first stroke. */
void canvas_reset(void);

/**
 * @brief Mark that the next point starts a new stroke ("pen up"): no line is drawn from the
 *        previous point to it. Call this when the WRITE button is pressed again. Harmless
 *        if called several times in a row or right after canvas_reset().
 */
void canvas_new_stroke(void);

/** @brief Append a point (plane coordinates). Points closer than CANVAS_MIN_STEP to the
 *         previous one within the same stroke are ignored (returns true).
 *         Returns false if the buffer is full. */
bool canvas_add_point(float x, float y);

/** @brief Total number of stored points (all strokes). */
size_t canvas_num_points(void);

/** @brief Number of strokes that have at least one point. */
size_t canvas_num_strokes(void);

/**
 * @brief Rasterise all strokes into `img` (CANVAS_SIZE*CANVAS_SIZE bytes, row-major, 0/255).
 *        All strokes are scaled together, uniformly (aspect ratio kept), and centered on their
 *        common bounding box. Points are joined by lines only within a stroke.
 * @return 0 on success, -1 if the drawing is too short/small.
 */
int canvas_rasterize(uint8_t *img);

/**
 * @brief Format `img` as an ASCII picture (with clear-screen escape) for a VT100 terminal.
 * @return number of bytes written to `out` (capacity must be >= CANVAS_ASCII_LEN).
 */
size_t canvas_format_ascii(const uint8_t *img, char *out);

#endif /* CANVAS_H_ */