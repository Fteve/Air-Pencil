/**
 * @file task_digit.h
 * @brief FreeRTOS task that turns orientation samples into a written digit.
 */
#ifndef TASK_DIGIT_H_
#define TASK_DIGIT_H_

#include "FreeRTOS.h"
#include "queue.h"

/**
 * @brief Initial setup for digit task (creates its queue and task).
 *        Must be called before task_imu_setup().
 *
 * @return 0 if successful, non-zero otherwise
 */
int task_digit_setup(void);

// Queue of `struct imu_sample`, filled by the IMU task.
extern QueueHandle_t queue_digit;

void write_btn_IRQHandler(uint16_t GPIO_Pin);
void plane_btn_IRQHandler(uint16_t GPIO_Pin);
void send_btn_IRQHandler(uint16_t GPIO_Pin);

#endif /* TASK_DIGIT_H_ */
