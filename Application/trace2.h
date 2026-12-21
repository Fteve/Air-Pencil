/**
 * @file trace2.h
 * @brief Translation-based tracing: the board is moved like a pen over a world surface.
 *
 * Instead of tilt (tracing.c), this uses the board's acceleration:
 *   1. gravity is removed using the SFLP gravity vector:   a_lin = a_measured - up        (body frame, g)
 *   2. the quaternion rotates a_lin into the WORLD frame:  a_world = R(q) * a_lin
 *   3. a_world is projected onto the two axes of a world surface (default: the horizontal plane,
 *      i.e. perpendicular to gravity; optionally a vertical plane) and integrated twice.
 * The board's own axes and how it is turned or tilted while moving do not matter any more.
 *
 * Double integration drifts quickly. It is controlled by working in short SEGMENTS (one per
 * pen-down or pen-up phase of a stroke):
 *   - velocity starts at zero at the start of a segment (the board is assumed to be still when
 *     WRITE is pressed or released),
 *   - a constant acceleration offset (e.g. from attitude error) is estimated while the board is
 *     still (trace2_idle) and subtracted,
 *   - if the board is at rest at the end of the segment, the velocity is forced to zero there
 *     (removes the remaining constant offset).
 * Pen-up segments are integrated too, to keep the relative position of consecutive strokes.
 *
 * Typical use (see task_digit.c):
 *   - on PLANE:                     trace2_set_surface(&sample)
 *   - every sample while idle:      trace2_idle(&sample)
 *   - on first WRITE press:         trace2_start(emit)
 *   - every sample while writing:   trace2_feed(&sample, write_button_held)
 *   - on SEND:                      trace2_finish()    (emits the last stroke through emit())
 */
#ifndef TRACE2_H_
#define TRACE2_H_

#include "task_imu.h"
#include <stdbool.h>

/** Called for every point of a pen-down stroke, in order. `first` is true for the first point of a stroke. */
typedef void (*trace2_emit_fn)(float x, float y, bool first);

/**
 * @brief Define the world surface from the current pose (any pose works). The surface x axis is
 *        the horizontal direction of the board's X axis (or Y if X is nearly vertical) at this moment.
 * @return false if the sample is invalid.
 */
bool trace2_set_surface(const struct imu_sample *s);

bool trace2_surface_is_set(void);

/** @brief Feed samples while NOT writing: estimates the acceleration offset whenever the board is still. */
void trace2_idle(const struct imu_sample *s);

/** @brief Begin a new digit. Position starts at (0,0). `emit` receives the stroke points. */
void trace2_start(trace2_emit_fn emit);

/**
 * @brief Feed one sample while writing.
 * @param pen_down true while the WRITE button is held (ink), false between strokes (pen up).
 * @return false if the segment buffer is full (samples are being dropped).
 */
bool trace2_feed(const struct imu_sample *s, bool pen_down);

/** @brief End of the digit: closes and emits the current stroke if the pen is down. */
void trace2_finish(void);

#endif /* TRACE2_H_ */
