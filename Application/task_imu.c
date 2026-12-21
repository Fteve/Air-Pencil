/**
 * @file task_imu.c
 * @brief FreeRTOS task retrieve orientation quaternions from the IMU's SFLP block.
 */
#include "task_imu.h"

#include "lsm6dsv16bx.h"
#include "main.h"
#include "rtos_spi.h"
#include "task_digit.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>

// ==== Configuration ==========================================================

// Enumerators checked against lsm6dsv16bx_enums.h / lsm6dsv16bx_emb_enums.h.
// Note: SFLP ODR must not exceed the accel/gyro ODR. 120Hz matches IMU_SAMPLE_RATE_HZ (task_imu.h).
#define IMU_ODR_XL     LSM6DSV16BX_ODR_XL_120HZ
#define IMU_ODR_G      LSM6DSV16BX_ODR_G_120HZ
#define IMU_OPMODE_G   LSM6DSV16BX_OP_MODE_G_HIGH_PERF
#define IMU_FS_G       LSM6DSV16BX_FS_G_2000DPS
#define IMU_SFLP_ODR   LSM6DSV16BX_EMB_SFLP_GAME_ODR_120_HZ

// Some SFLP builds report the inverse rotation. If tilting the board moves the
// trace the wrong way on BOTH axes, set this to 1 (or flip signs in tracing.c).
#define IMU_QUAT_CONJUGATE 0

// SFLP gravity vector: sign applied to get "up" (opposite of gravity) in the body frame.
// The datasheet does not state whether the FIFO value points along gravity or against it.
// Check with the board lying flat, sensor Z up: the printed uz (DIGIT_DEBUG_GRAVITY in
// task_digit.c) must be about +100. If it is -100, set this to -1.0f.
#define IMU_GRAVITY_SIGN 1.0f

// Order of the three int16 words in the gravity vector FIFO entry. The datasheet states the
// accelerometer is stored Z,Y,X, but not the order for the SFLP gravity vector. If the printed
// "up" is large on the wrong axis AND the gravity "err" in the debug print grows when you tilt
// the board, set this to 1 (words read as Z,Y,X instead of X,Y,Z).
#define IMU_GRAVITY_ZYX_ORDER 0

// Accelerometer sensitivity at +/-4g (0.122 mg/LSB), used for the raw accelerometer in the sample.
#define IMU_XL_LSB_PER_G   8196.7f

#define IMU_PERIOD_MS      10 // Task period. Must be faster than the SFLP ODR!
#define IMU_MAX_DRAIN      16 // Max. FIFO entries read per period.
#define IMU_SETTLE_MS      500

// ==== Static Variables/Definitions ===========================================

#define STACK_SIZE 1000
TaskHandle_t task_imu = 0;              // Task handle.
StaticTask_t task_imu_tcb = {0};        // Task tcb.
StackType_t task_imu_stack[STACK_SIZE]; // Task stack.

static void imu_init(void);
static int imu_retrieve_sample(struct imu_sample *sample);
static float half_to_float(uint16_t h);
static lsm6dsv16bx_err_t read_regs(uint8_t reg_adr, uint32_t n, uint8_t *buf);
static lsm6dsv16bx_err_t write_regs(uint8_t reg_adr, uint32_t n, const uint8_t *buf);

static float up_b[3] = {0, 0, 1}; // Latest SFLP gravity vector, as unit "up" in the body frame.
static bool up_valid = false;
static float acc_b[3] = {0, 0, 0}; // Latest accelerometer reading (g, body frame).
static bool acc_valid = false;
static uint32_t sample_seq = 0;

static struct lsm6dsv16bx_h h = {
    .write_regs = &write_regs,
    .read_regs = &read_regs,
};

// ==== Entry Point ============================================================

static void task_imu_entry(void *args) {
  UNUSED(args);

  imu_init();

  TickType_t last_wake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_PERIOD_MS));

    // Drain the FIFO: the SFLP runs faster than a single read per period could keep up with.
    struct lsm6dsv16bx_fifo_status fifo_status;
    if (lsm6dsv16bx_fifo_get_status(&h, &fifo_status) != E_LSM6DSV16BX_SUCCESS) continue;

    uint32_t n = fifo_status.fifo_fill;
    if (n > IMU_MAX_DRAIN) n = IMU_MAX_DRAIN;

    for (uint32_t i = 0; i < n; i++) {
      struct imu_sample sample;
      int r = imu_retrieve_sample(&sample);
      if (r < 0) break;   // Communication error.
      if (r == 0) continue; // Entry consumed, but not a quaternion.

      // Never block: if the digit task is busy (e.g. rendering), drop the sample.
      xQueueSend(queue_digit, &sample, 0);
    }
  }
}

// ==== IMU ====================================================================

static void imu_init(void) {
  struct lsm6dsv16bx_global_conf conf_global = {
      .disable_i2c_i3c = false,
      .spi_mode = LSM6DSV16BX_SIM_4WIRE,
      .sdo_pu_en = false,
      .sda_pu_en = false,
      .tdm_wclk_pu_disable = true,
      .tdm_out_pu_enable = false,
      .fifo_mode = LSM6DSV16BX_FIFO_MODE_CONTINOUS,
      .fifo_wtm = 20,
      .fifo_stop_on_wtm = false,
      .fifo_enable_odr_change = false,
      .ts_en = false,
      .fifo_ts_batch_rate = LSM6DSV16BX_DEC_TS_BATCH_FALSE,
  };

  if (lsm6dsv16bx_init(&h, &conf_global) != E_LSM6DSV16BX_SUCCESS) {
    Error_Handler();
  }

  // SFLP needs BOTH sensors running. The accelerometer is also batched into the FIFO (raw
  // acceleration for the translation tracer); gyro data is not (batch_rate = 0: not a named
  // enumerator, but the register value for "not batched").
  struct lsm6dsv16bx_xl_conf conf_xl = {
      .mode = LSM6DSV16BX_OP_MODE_XL_HIGH_PERF,
      .odr = IMU_ODR_XL,
      .fs_xl = LSM6DSV16BX_FS_XL_4G,
      .hp_slope_xl_en = false,
      .lpf2_xl_en = false,
      .hp_lpf2_xl_bw = 0,
      .offset_enable = false,
      .offset_weight = LSM6DSV16BX_USR_OFF_W_2_NEG10,
      .offset_x = 0,
      .offset_y = 0,
      .offset_z = 0,
      .batch_rate = LSM6DSV16BX_BDR_GY_XL_120HZ,
  };
  if (lsm6dsv16bx_config_xl(&h, &conf_xl) != E_LSM6DSV16BX_SUCCESS) {
    Error_Handler();
  }

  struct lsm6dsv16bx_g_conf conf_g = {
      .mode = IMU_OPMODE_G,
      .odr = IMU_ODR_G,
      .fs = IMU_FS_G, // 2000dps: hand motion can be fast, don't saturate the gyro.
      .lpf1_en = false,
      .lpf1_bw = 0,
      .batch_rate = 0,
  };
  if (lsm6dsv16bx_config_g(&h, &conf_g) != E_LSM6DSV16BX_SUCCESS) {
    Error_Handler();
  }

  // Sensor-fusion: game rotation vector + gravity vector (6DoF fusion, no magnetometer ->
  // yaw drifts slowly, which is irrelevant here because yaw is removed in tracing.c).
  struct lsm6dsv16bx_sflp_conf conf_sflp = {
      .sflp_en = true,
      .sflp_game_fifo_en = true,
      .sflp_grav_fifo_en = true,
      .sflp_gyro_bias_fifo_en = false,
      .sflp_odr = IMU_SFLP_ODR,
  };
  if (lsm6dsv16bx_config_sflp(&h, &conf_sflp) != E_LSM6DSV16BX_SUCCESS) {
    Error_Handler();
  }

  // Let the fusion settle (board should be still), then discard stale entries:
  vTaskDelay(pdMS_TO_TICKS(IMU_SETTLE_MS));
  if (lsm6dsv16bx_fifo_flush(&h) != E_LSM6DSV16BX_SUCCESS) {
    Error_Handler();
  }
}

/**
 * @brief Read and decode one FIFO entry.
 * @return 1: `sample` holds a new quaternion. 0: entry consumed, but not a quaternion.
 *         -1: communication error.
 */
static int imu_retrieve_sample(struct imu_sample *sample) {
  struct lsm6dsv16bx_sample buf;
  if (lsm6dsv16bx_fifo_read(&h, &buf) != E_LSM6DSV16BX_SUCCESS) return -1;

  if (buf.tag == LSM6DSV16BX_TAG_SENSOR_XL_NC) {
    acc_b[0] = (float)buf.x / IMU_XL_LSB_PER_G;
    acc_b[1] = (float)buf.y / IMU_XL_LSB_PER_G;
    acc_b[2] = (float)buf.z / IMU_XL_LSB_PER_G;
    acc_valid = true;
    return 0;
  }

  if (buf.tag == LSM6DSV16BX_TAG_SENSOR_SFLP_GRAVITY_VECTOR) {
    // Payload: three little-endian int16 (x, y, z). The datasheet does not specify the
    // scale (ST's reference driver uses 0.061mg/LSB); only the direction is used here.
    const uint8_t *raw = (const uint8_t *)buf.raw;
    float w0 = (float)(int16_t)(raw[0] | (raw[1] << 8));
    float w1 = (float)(int16_t)(raw[2] | (raw[3] << 8));
    float w2 = (float)(int16_t)(raw[4] | (raw[5] << 8));
#if IMU_GRAVITY_ZYX_ORDER
    float g[3] = {w2, w1, w0};
#else
    float g[3] = {w0, w1, w2};
#endif
    float m = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    if (m > 1.0f) {
      for (int i = 0; i < 3; i++) up_b[i] = IMU_GRAVITY_SIGN * g[i] / m;
      up_valid = true;
    }
    return 0;
  }

  if (buf.tag != LSM6DSV16BX_TAG_SENSOR_SFLP_GAME_ROTATION_VECTOR) return 0;
  if (!up_valid || !acc_valid) return 0; // No gravity / acceleration reference yet.

  // Payload: three IEEE-754 half floats (qx, qy, qz), little endian.
  // The scalar part is not transmitted; it is recovered from |q| = 1 (w >= 0).
  const uint8_t *raw = (const uint8_t *)buf.raw;
  float qx = half_to_float((uint16_t)(raw[0] | (raw[1] << 8)));
  float qy = half_to_float((uint16_t)(raw[2] | (raw[3] << 8)));
  float qz = half_to_float((uint16_t)(raw[4] | (raw[5] << 8)));

  float sumsq = qx * qx + qy * qy + qz * qz;
  if (!isfinite(sumsq)) return 0;

  float qw = sqrtf(fmaxf(0.0f, 1.0f - sumsq));

#if IMU_QUAT_CONJUGATE
  qx = -qx;
  qy = -qy;
  qz = -qz;
#endif

  sample->qw = qw;
  sample->qx = qx;
  sample->qy = qy;
  sample->qz = qz;
  sample->ux = up_b[0];
  sample->uy = up_b[1];
  sample->uz = up_b[2];
  sample->ax = acc_b[0];
  sample->ay = acc_b[1];
  sample->az = acc_b[2];
  sample->seq = sample_seq++;
  return 1;
}

static float half_to_float(uint16_t hf) {
  uint32_t sign = (hf >> 15) & 0x1;
  uint32_t exp = (hf >> 10) & 0x1F;
  uint32_t man = hf & 0x3FF;

  float v;
  if (exp == 0) {
    v = ldexpf((float)man, -24); // Subnormal
  } else if (exp == 31) {
    v = (man == 0) ? INFINITY : NAN;
  } else {
    v = ldexpf((float)(man | 0x400), (int)exp - 25);
  }
  return sign ? -v : v;
}

static lsm6dsv16bx_err_t read_regs(uint8_t reg_adr, uint32_t n, uint8_t *buf) {
  reg_adr |= 0x80;
  if (rtos_spi2_transmit_receive(IMU_CS_GPIO_Port, IMU_CS_Pin, &reg_adr, 1, buf, n, 10) != 0) {
    return E_LSM6DSV16BX_COM_ERR;
  }
  return E_LSM6DSV16BX_SUCCESS;
}

static lsm6dsv16bx_err_t write_regs(uint8_t reg_adr, uint32_t n, const uint8_t *buf) {
  for (uint8_t i = 0; i < n; i++) {
    uint8_t tx[2] = {(reg_adr + i), buf[i]};
    if (rtos_spi2_transmit(IMU_CS_GPIO_Port, IMU_CS_Pin, tx, 2, 10) != 0) {
      return E_LSM6DSV16BX_COM_ERR;
    }
  }
  return E_LSM6DSV16BX_SUCCESS;
}

// ==== Setup ==================================================================

/**
 * @brief Initial setup for imu task.
 *
 * @return 0 if successful, non-zero otherwise
 */
int task_imu_setup(void) {
  task_imu = xTaskCreateStatic(task_imu_entry, // Function that implements the task.
                               "imu",          // Text name for the task.
                               STACK_SIZE,     // Number of indexes in the stack array.
                               0,              // Parameter passed into the task.
                               3,              // Priority: above the digit task, so sampling never stalls.
                               task_imu_stack, // Array to use as the task's stack.
                               &task_imu_tcb); // Variable to hold the task's TCB.

  if (task_imu == 0) return 1;
  return 0;
}