/**
 * @file rtos_uart.c
 * @brief RTOS-safe UART interface.
 * @author Philipp Schilk, 2024
 */

#include "rtos_uart.h"

#include "semphr.h"

// ==== Static Variables =======================================================

SemaphoreHandle_t semph_uart2_done = 0;       // Semaphore handle.
StaticSemaphore_t semph_uart2_done_buf = {0}; // Semaphore buffer.

SemaphoreHandle_t mutex_uart2 = 0;       // Mutex handle.
StaticSemaphore_t mutex_uart2_buf = {0}; // Mutex buffer.

// ==== Interrupt Callbacks ====================================================

// UART transmit done callback: Sets semaphore to inform waiting task.
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart2) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(semph_uart2_done, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// ==== UART Transmit ==========================================================

/**
 * @brief RTOS-compatible UART2 transmit
 *
 * @param data buffer of data that is to be transmitted.
 * @param len length of data buffer `data`
 * @param wait_option FreeRTOS timeout behavior. Period in ticks, or `portMAX_DELAY`
 * @return 0 if successful, non-zero otherwise
 */
int rtos_uart2_transmit(uint8_t *data, uint32_t len, TickType_t wait_option) {
  int err = pdTRUE;

  // Lock UART mutex to prevent colliding access to the UART peripheral:
  err = xSemaphoreTake(mutex_uart2, wait_option);
  if (err != pdTRUE) return -1;

  // Start UART transmission with interrupt on completion:
  if (HAL_UART_Transmit_IT(&huart2, data, len) != HAL_OK) {
    xSemaphoreGive(mutex_uart2);
    return -1;
  }

  // Wait for semaphore indicating transmission done:
  err = xSemaphoreTake(semph_uart2_done, wait_option);
  if (err != pdTRUE) {
    HAL_UART_AbortTransmit_IT(&huart2);
    xSemaphoreGive(mutex_uart2);
    return -1;
  }

  // Return mutex:
  xSemaphoreGive(mutex_uart2);

  return 0;
}

// ==== Initial Setup ==========================================================

/**
 * @brief Initial setup for RTOS-compatible UART2 transmission.
 *
 * @return 0 if successful, non-zero otherwise
 */
int rtos_uart2_setup(void) {
  // === Transmission Done Semaphore ===
  semph_uart2_done = xSemaphoreCreateCountingStatic(1,                      // Maximum count.
                                                    0,                      // Initial count.
                                                    &semph_uart2_done_buf); // Variable to hold semaphore's buffer.

  if (semph_uart2_done == 0) return 1; // Check for error

  tband_freertos_counting_semaphore_name(semph_uart2_done, "semph_uart2_done");

  // === Peripheral Mutex ===

  mutex_uart2 = xSemaphoreCreateMutexStatic(&mutex_uart2_buf);
  if (mutex_uart2 == 0) return 1;

  // Name mutex for tracer:
  tband_freertos_mutex_name(mutex_uart2, "mutex_uart2");

  return 0;
}
