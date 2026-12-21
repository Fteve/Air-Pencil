/**
 * @file task_imu.h
 * @brief FreeRTOS task retrieve orientation (SFLP game rotation vector) from IMU.
 */
#ifndef TASK_IMU_H_
#define TASK_IMU_H_

#include <stdint.h>

// Sample rate of the SFLP / accelerometer / gyro (must match the ODR set in task_imu.c).
#define IMU_SAMPLE_RATE_HZ 120.0f

/**
 * @brief Orientation sample from the IMU's sensor-fusion low-power (SFLP) block:
 *        game rotation vector (quaternion, body -> world) and gravity vector, plus the raw
 *        accelerometer reading and a sample counter.
 *
 * (ax, ay, az) is the accelerometer reading in g, BODY frame (includes gravity: about +1 g
 * along "up" when the board is not accelerating). seq increases by 1 for every sample, so
 * a gap means samples were lost (needed when integrating acceleration).
 *
 * (ux, uy, uz) is the unit "up" direction in the BODY frame: the direction opposite to
 * gravity, i.e. +Z when the board lies flat with the sensor's Z axis pointing up. It is
 * used to find out which direction is vertical in the quaternion's world frame, so no
 * assumption about the SFLP's world-axis convention is needed.
 */
struct imu_sample {
  float qw;
  float qx;
  float qy;
  float qz;
  float ux;
  float uy;
  float uz;
  float ax;
  float ay;
  float az;
  uint32_t seq;
};

/**
 * @brief Initial setup for imu task.
 *
 * @return 0 if successful, non-zero otherwise
 */
int task_imu_setup(void);

#endif /* TASK_IMU_H_ */