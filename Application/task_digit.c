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
#include "world_frame_test.h"
#include "digit_svm.h"
#include "digit_lda.h"

#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_pwr.h"
#include "stm32l4xx_hal_pwr_ex.h"
#include "stm32l4xx_hal_gpio.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

// ==== Configuration ==========================================================

#define BTN_ACTIVE     GPIO_PIN_RESET // Level when pressed (RESET for pull-up + button to GND).

#define DEBOUNCE_SAMPLES 3 // Samples (~16ms each @60Hz) a level must be stable.
#define UART_TIMEOUT     1000

// Set to 1 to print (while idle) the gravity vector's "up" direction in the board frame
// (x100; board flat, sensor Z up: expect uz = +100, else flip IMU_GRAVITY_SIGN in
// task_imu.c), and (plane set) how well quaternion and gravity vector agree on "up".
// Tilt the board slowly to different poses: the angle should stay small (< ~5deg).
// If not, flip IMU_QUAT_CONJUGATE in task_imu.c.
#define DIGIT_DEBUG_GRAVITY 0

// Set to 0 for SVM classification, 1 for LDA.
#define CLASSIFIER 0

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
  bool pressed; 
  bool changed;
  // uint8_t count; // Consecutive samples differing from `stable`.
};

volatile struct button btn_plane = {0};
volatile struct button btn_write = {0};
volatile struct button btn_send = {0};

// ==== Utils ==================================================================

static void say(const char *msg) {
  int n = snprintf(msg_buf, sizeof(msg_buf), "%s\r\n", msg);
  if (n > 0) rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)n, 100);
}

// // Sample-synchronous debounce. Returns the debounced pressed state.
// static bool button_update(struct button *b, GPIO_TypeDef *port, uint16_t pin) {
//   bool raw = (HAL_GPIO_ReadPin(port, pin) == BTN_ACTIVE);
//   b->prev = b->stable;
//   if (raw == b->stable) {
//     b->count = 0;
//   } else if (++b->count >= DEBOUNCE_SAMPLES) {
//     b->stable = raw;
//     b->count = 0;
//   }
//   return b->stable;
// }

// static bool pressed_edge(const struct button *b) {
//   return b->stable && !b->prev;
// }
// static bool released_edge(const struct button *b) {
//   return !b->stable && b->prev;
// }

// Placeholder for a classifier: takes the 28x28 image, returns digit 0-9 or -1 if unknown.
static int classify(const uint8_t *img) {
  // (void)img;
  // return -1; // Placeholder for testing without classifier

#if CLASSIFIER==0
  float score = 0;
  float margin = 0;
  uint32_t start_classify = DWT->CYCCNT;
  int prediction = digit_svm_predict(img, &score, &margin);
  uint32_t stop_classify = DWT->CYCCNT;
  snprintf(msg_buf, sizeof(msg_buf), "SVM classification: %" PRIu32 " cycles\r\nScore: %f                  Margin: %f\r\n", stop_classify - start_classify, score, margin);
  rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);

#elif CLASSIFIER==1
  uint32_t start_classify = DWT->CYCCNT;
  int prediction = digit_lda_predict(img, NULL, NULL);
  uint32_t stop_classify = DWT->CYCCNT;
  snprintf(msg_buf, sizeof(msg_buf), "LDA classification: %" PRIu32 " cycles\r\n", stop_classify - start_classify);
  rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);

#else
  return -1;
#endif

  return prediction;
}

static void finish_stroke(void) {
  if (canvas_rasterize(image) != 0) {
    say("Stroke too short, try again.");
    return;
  }

  snprintf(msg_buf, sizeof(msg_buf), "(%u accepted points)\r\n", (unsigned)canvas_num_points());
  rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);

  size_t len = canvas_format_ascii(image, ascii_buf);
  rtos_uart2_transmit((uint8_t *)ascii_buf, (uint32_t)len, UART_TIMEOUT);

  int digit = classify(image);

  if (digit >= 0) {
    snprintf(msg_buf, sizeof(msg_buf), "Predicted digit: %d\r\n", digit);
  } else {
    snprintf(msg_buf, sizeof(msg_buf), "Predicted digit: ?\r\n");
  }
  rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
}

static void sleep_until_interrupt(void) {
  HAL_SuspendTick();
  HAL_PWR_EnterSLEEPMode(PWR_LOWPOWERREGULATOR_ON, PWR_SLEEPENTRY_WFI);
  HAL_ResumeTick();
  task_imu_request_flush();  // discard old samples in the sensor FIFO
  xQueueReset(queue_digit);  // discard old samples in the queue
  say("Woke up!");
}

// ==== Entry Point ============================================================

static void task_digit_entry(void *args) {
  UNUSED(args);

  enum state state = STATE_NO_PLANE;
  // struct button btn_plane = {0};
  // struct button btn_write = {0};
  // struct button btn_send = {0};

  int pnt_cnt = 0;
  int stroke_pnt_cnt = 0;
  uint32_t start_capture = 0;

  while (1) {
    struct imu_sample sample;
    if (xQueueReceive(queue_digit, &sample, portMAX_DELAY) != pdTRUE) continue;

    // button_update(&btn_plane, BTN_PLANE_GPIO_Port, BTN_PLANE_Pin);
    // button_update(&btn_write, BTN_WRITE_GPIO_Port, BTN_WRITE_Pin);
    // button_update(&btn_send, BTN_SEND_GPIO_Port, BTN_SEND_Pin);

    switch (state) {
      case STATE_NO_PLANE:
        if (btn_plane.changed) {
          if (tracing_set_plane(&sample)) {
            state = STATE_READY;
            say("Plane set. Hold WRITE and draw.");
            
            //Enter sleep mode
            sleep_until_interrupt();
            
          } else {
            say("Invalid orientation sample, retry.");
          }
        } else if (btn_write.pressed && btn_write.changed) {
          say("Define the plane first (PLANE button).");
          btn_write.changed = false;
        }

        // struct quat q;
        // if (log_quat(&sample, &q)) {
        //   snprintf(msg_buf, sizeof(msg_buf), "quat.w: %ld\r\nquat.x: %ld\r\nquat.y: %ld\r\nquat.z: %ld\r\n", (long)(sample.qw* 10000.0f), (long)(sample.qx* 10000.0f), (long)(sample.qy* 10000.0f), (long)(sample.qz* 10000.0f));
        //   rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
        // }
        break;

      case STATE_READY:
#if DIGIT_DEBUG_GRAVITY
        {
          static unsigned dbg_cnt = 0;
          if (++dbg_cnt % 30 == 0) {
            char dbg[64];
            snprintf(dbg, sizeof(dbg), "up_b x100: %d %d %d  err: %d deg", (int)(sample.ux * 100.0f),
                     (int)(sample.uy * 100.0f), (int)(sample.uz * 100.0f),
                     (int)tracing_gravity_error_deg(&sample));
            say(dbg);
          }
        }
        // printf("q: %f %f %f %f\n", q.w, q.x, q.y, q.z);
        // printf("gravity body: %f %f %f\n", u_b.x, u_b.y, u_b.z);
        // printf("gravity world: %f %f %f\n", up.x, up.y, up.z);
#endif

        if (btn_write.pressed && btn_write.changed) {
          state = STATE_WRITING;
          canvas_reset();
          pnt_cnt = 0;
          stroke_pnt_cnt = pnt_cnt;
          say("Writing...");
          start_capture = DWT->CYCCNT;
          snprintf(msg_buf, sizeof(msg_buf), "\r\n");
          rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
          btn_write.changed = false;
        }

        if (btn_plane.changed) {
          if (tracing_set_plane(&sample)) {
            say("Plane reset.");
          } else {
            say("Failed to reset plane.");
          }

          //Enter sleep mode
          sleep_until_interrupt();
        }
        break;

      case STATE_WRITING: {
        float x, y;
        bool full = false;
        
        if (btn_write.pressed && btn_write.changed) {
          canvas_new_stroke(); // Pen down: start a new stroke.
          start_capture = DWT->CYCCNT;
          stroke_pnt_cnt = pnt_cnt;
        } 

        if (btn_write.pressed && tracing_get_point(&sample, &x, &y)) {
          pnt_cnt++;
          if (!btn_write.changed) {
            snprintf(msg_buf, sizeof(msg_buf), "\033[A\033[2KGot point!: %i\r\n", pnt_cnt);
          } else{
            snprintf(msg_buf, sizeof(msg_buf), "Got point!: %i\r\n", pnt_cnt);
          }
          rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
          full = !canvas_add_point(x, y);
        }

        if (!btn_write.pressed && btn_write.changed) {
          uint32_t stop_capture = DWT->CYCCNT;
          uint32_t cycles_per_point = (uint32_t)(stop_capture - start_capture)/(pnt_cnt - stroke_pnt_cnt);
          snprintf(msg_buf, sizeof(msg_buf), "Stroke capture: %" PRIu32 " cycles,         %i points\r\n%" PRIu32 " cycles per point\r\n", stop_capture - start_capture, pnt_cnt - stroke_pnt_cnt, cycles_per_point);
          rtos_uart2_transmit((uint8_t *)msg_buf, (uint32_t)strlen(msg_buf), 100);
        }

        btn_write.changed = false;
        
        if (btn_send.changed || full) {
          // pnt_cnt = 0;
          state = STATE_READY;
          finish_stroke();
          // xQueueReset(queue_digit); // Drop samples that piled up during rendering.
          // Require WRITE to be released before the next stroke:
          if (full) say("Stroke buffer full.");
          
          //Enter sleep mode
          sleep_until_interrupt();
        }

        
        break;
      }
    }

    btn_plane.changed = false;
    btn_send.changed = false;

  }
}

// ==== Callbacks ==============================================================
void write_btn_IRQHandler(uint16_t GPIO_Pin) {
  /* EXTI line interrupt detected */
  if (__HAL_GPIO_EXTI_GET_IT(GPIO_Pin) != 0x00u) {
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    HAL_ResumeTick();
    // Write button interrupt set to both falling and rising edge.
    btn_write.pressed = (HAL_GPIO_ReadPin(BTN_WRITE_GPIO_Port, BTN_WRITE_Pin) == BTN_ACTIVE);
    btn_write.changed = true;
  }
}

void plane_btn_IRQHandler(uint16_t GPIO_Pin) {
  /* EXTI line interrupt detected */
  if (__HAL_GPIO_EXTI_GET_IT(GPIO_Pin) != 0x00u) {
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    HAL_ResumeTick();
    // Plane button interrupt set to falling-edge only.
    btn_plane.changed = true;
  }
}

void send_btn_IRQHandler(uint16_t GPIO_Pin) {
  /* EXTI line interrupt detected */
  if (__HAL_GPIO_EXTI_GET_IT(GPIO_Pin) != 0x00u) {
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    // Send button interrupt set to falling-edge only.
    btn_send.changed = true;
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
