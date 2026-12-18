/**
 * @file rtos_uart.h
 * @brief RTOS-safe UART interface.
 * @author Philipp Schilk, 2024
 */
#ifndef RTOS_UART_H_
#define RTOS_UART_H_

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

/**
 * @brief RTOS-compatible UART2 transmit
 *
 * @param data buffer of data that is to be transmitted.
 * @param len length of data buffer `data`
 * @param wait_option FreeRTOS timeout behavior. Period in ticks, or `portMAX_DELAY`
 * @return 0 if successful, non-zero otherwise
 */
int rtos_uart2_transmit(uint8_t *data, uint32_t len, TickType_t wait_option);

/**
 * @brief Initial setup for RTOS-compatible UART2 transmission.
 *
 * @return 0 if successful, non-zero otherwise
 */
int rtos_uart2_setup(void);

#endif /* RTOS_UART_H_ */
