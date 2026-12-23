/**
 * @file task_imu.h
 * @brief FreeRTOS task retrieve orientation (SFLP game rotation vector) from IMU.
 */
#ifndef TASK_IMU_H_
#define TASK_IMU_H_

#include <stdint.h>

/**
 * @brief Orientation sample: unit quaternion (body -> world), produced by the
 *        IMU's sensor-fusion low-power (SFLP) block.
 */
struct imu_sample {
  float qw;
  float qx;
  float qy;
  float qz;
  float ux;
  float uy;
  float uz;
};

/**
 * @brief Initial setup for imu task.
 *
 * @return 0 if successful, non-zero otherwise
 */
int task_imu_setup(void);

void task_imu_request_flush(void);

#endif /* TASK_IMU_H_ */
