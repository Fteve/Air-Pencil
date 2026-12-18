/**
 * @file task_digit.c
 * @brief FreeRTOS task: button handling, plane definition, stroke capture, rendering.
 *
 * Usage:
 *   1. Hold the board still in the starting pose (flat is recommended), press PLANE.
 *   2. Hold WRITE and draw the digit by tilting the board.
 *   3. Release WRITE: the stroke is rasterised to 28x28 and printed over UART.
 */
#include "task_digit.h"

#include "canvas.h"
#include "main.h"
#include "rtos_uart.h"
#include "task_imu.h"
#include "tracing.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

// ==== Configuration ==========================================================

#define BTN_ACTIVE     GPIO_PIN_RESET // Level when pressed (RESET for pull-up + button to GND).

#define DEBOUNCE_SAMPLES 3 // Samples (~16ms each @60Hz) a level must be stable.
#define UART_TIMEOUT     1000

// ==== Static Variables =======================================================

#define STACK_SIZE 1000
TaskHandle_t task_digit = 0;              // Task handle.
StaticTask_t task_digit_tcb = {0};        // Task tcb.
StackType_t task_digit_stack[STACK_SIZE]; // Task stack.

// Rendering a frame blocks this task for ~150ms (UART), during which the IMU keeps
// producing samples (and drops them if the queue is full), so leave headroom.
#define DIGIT_QUEUE_LEN 32
QueueHandle_t queue_digit = 0;
StaticQueue_t queue_buf_digit = {0};
uint8_t queue_storage_digit[DIGIT_QUEUE_LEN * sizeof(struct imu_sample)];

static uint8_t image[CANVAS_SIZE * CANVAS_SIZE];
static char ascii_buf[CANVAS_ASCII_LEN];
static char msg_buf[96];

enum state {
  STATE_NO_PLANE, // Waiting for the plane to be defined.
  STATE_READY,    // Plane defined, waiting for WRITE.
  STATE_WRITING,  // WRITE held: capturing stroke.
};

struct button {
  bool stable;   // Debounced state (true = pressed).
  bool prev;     // Debounced state of previous sample.
  uint8_t count; // Consecutive samples differing from `stable`.
};

// ==== Utils ==================================================================

static void say(const char *msg) {
  int n = snprintf(msg_buf, sizeof(msg_buf), "%s\r\n", msg);
  if (n > 0) rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)n, 100);
}

// Sample-synchronous debounce. Returns the debounced pressed state.
static bool button_update(struct button *b, GPIO_TypeDef *port, uint16_t pin) {
  bool raw = (HAL_GPIO_ReadPin(port, pin) == BTN_ACTIVE);
  b->prev = b->stable;
  if (raw == b->stable) {
    b->count = 0;
  } else if (++b->count >= DEBOUNCE_SAMPLES) {
    b->stable = raw;
    b->count = 0;
  }
  return b->stable;
}

static bool pressed_edge(const struct button *b) {
  return b->stable && !b->prev;
}
static bool released_edge(const struct button *b) {
  return !b->stable && b->prev;
}

// Placeholder for a classifier: takes the 28x28 image, returns digit 0-9 or -1 if unknown.
static int classify(const uint8_t *img) {
  (void)img;
  return -1; // TODO: template matching / small NN.
}

static void finish_stroke(void) {
  if (canvas_rasterize(image) != 0) {
    say("Stroke too short, try again.");
    return;
  }

  size_t len = canvas_format_ascii(image, ascii_buf);
  rtos_uart2_transmit((uint8_t *)ascii_buf, (uint32_t)len, UART_TIMEOUT);

  int digit = classify(image);
  if (digit >= 0) {
    snprintf(msg_buf, sizeof(msg_buf), "Digit: %d  (%u points)\r\n", digit, (unsigned)canvas_num_points());
  } else {
    snprintf(msg_buf, sizeof(msg_buf), "Digit: ?  (%u points)\r\n", (unsigned)canvas_num_points());
  }
  rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
}

// ==== Entry Point ============================================================

static void task_digit_entry(void *args) {
  UNUSED(args);

  enum state state = STATE_NO_PLANE;
  struct button btn_plane = {0};
  struct button btn_write = {0};
  struct button btn_send = {0};

  say("Press PLANE to define the writing plane.");

  while (1) {
    struct imu_sample sample;
    if (xQueueReceive(queue_digit, &sample, portMAX_DELAY) != pdTRUE) continue;

    button_update(&btn_plane, BTN_PLANE_GPIO_Port, BTN_PLANE_Pin);
    button_update(&btn_write, BTN_WRITE_GPIO_Port, BTN_WRITE_Pin);
    button_update(&btn_send, BTN_SEND_GPIO_Port, BTN_SEND_Pin);

    switch (state) {
      case STATE_NO_PLANE:
        if (pressed_edge(&btn_plane)) {
          if (tracing_set_plane(&sample)) {
            state = STATE_READY;
            say("Plane set. Hold WRITE and draw.");
          } else {
            say("Board tilted too far, level it and retry.");
          }
        } else if (pressed_edge(&btn_write)) {
          say("Define the plane first (PLANE button).");
        }
        break;

      case STATE_READY:
        if (pressed_edge(&btn_write)) {
          state = STATE_WRITING;
          canvas_reset();
          say("Writing...");
        }

        if (pressed_edge(&btn_plane)) {
          if (tracing_set_plane(&sample)) {
            say("Plane reset.");
          } else {
            say("Failed to reset plane.");
          }
        }
        break;

      case STATE_WRITING: {
        float x, y;
        bool full = false;
        if (btn_write.stable && tracing_get_point(&sample, &x, &y)) {
          say("Got point!");
          full = !canvas_add_point(x, y);
        }

        if (pressed_edge(&btn_send) || full) {
          state = STATE_READY;
          finish_stroke();
          xQueueReset(queue_digit); // Drop samples that piled up during rendering.
          // Require WRITE to be released before the next stroke:
          if (full) say("Stroke buffer full.");
        }
        break;
      }
    }
  }
}

// ==== Setup ==================================================================

/**
 * @brief Initial setup for digit task.
 *
 * @return 0 if successful, non-zero otherwise
 */
int task_digit_setup(void) {
  queue_digit = xQueueCreateStatic(DIGIT_QUEUE_LEN,          // Number of items the queue can hold
                                   sizeof(struct imu_sample), // Size of each item in the queue
                                   queue_storage_digit,       // Array where items are stored
                                   &queue_buf_digit);         // Pointer to the queue data structure
  if (queue_digit == 0) return 1;

  tband_freertos_queue_name(queue_digit, "queue_digit");

  task_digit = xTaskCreateStatic(task_digit_entry, // Function that implements the task.
                                 "digit",          // Text name for the task.
                                 STACK_SIZE,       // Number of indexes in the stack array.
                                 0,                // Parameter passed into the task.
                                 2,                // Priority at which the task is created.
                                 task_digit_stack, // Array to use as the task's stack.
                                 &task_digit_tcb); // Variable to hold the task's TCB.
  if (task_digit == 0) return 1;

  return 0;
}
