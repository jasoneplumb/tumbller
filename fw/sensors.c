/*
 * Converts raw driver readings into the control core's sensor frame.
 *
 * Axis mapping, measured on this board: the robot's forward axis is the
 * chip's -Y for the accelerometer (a forward lean raises Y), up is +Z, pitch
 * rate is gyro +X and yaw rate is gyro +Z.
 */
#include "hal.h"
#include "../core/robot.h"

#include <math.h>

#define GRAVITY 9.80665f
#define ACCEL_SCALE (GRAVITY / (float)IMU_ACCEL_LSB_PER_G)      /* m/s^2 per count */
#define GYRO_SCALE (0.01745329252f / IMU_GYRO_LSB_PER_DPS)       /* rad/s per count */
#define ENC_SCALE (6.283185307f / (float)TB_ENCODER_EDGES_PER_REV) /* rad per edge */

/* Wheel direction inference (see tb_wheel_t): the voltage must oppose for
 * 3 periods (15 ms), and the wheel must be below 4 edges per period, which is
 * about 8.7 rad/s. */
#define WHEEL_PERSIST 3U
#define WHEEL_RATE_LIMIT 4.0f

#define CAL_SAMPLES 200U   /* one second */
#define CAL_MAX_SPREAD 200 /* gyro counts, about 3 deg/s peak to peak */

enum { PITCH_AXIS = 0, YAW_AXIS = 2 };

/* Start-up values measured at rest on 2026-11-16; replaced by calibration. */
static int16_t gyro_offset[3] = {-241, 147, 70};

static tb_wheel_t wheel_left, wheel_right;

static cal_status_t cal_status;
static uint8_t cal_remaining;
static int32_t cal_sum[3];
static int16_t cal_min[3], cal_max[3];

void sensors_init(void)
{
    tb_wheel_init(&wheel_left, WHEEL_PERSIST, WHEEL_RATE_LIMIT);
    tb_wheel_init(&wheel_right, WHEEL_PERSIST, WHEEL_RATE_LIMIT);
    cal_status = CAL_IDLE;
}

void sensors_calibrate(void)
{
    for (uint8_t i = 0; i < 3; i++) {
        cal_sum[i] = 0;
        cal_min[i] = INT16_MAX;
        cal_max[i] = INT16_MIN;
    }
    cal_remaining = CAL_SAMPLES;
    cal_status = CAL_BUSY;
}

cal_status_t sensors_calibration(void)
{
    return cal_status;
}

static void calibration_sample(const int16_t gyro[3])
{
    for (uint8_t i = 0; i < 3; i++) {
        cal_sum[i] += gyro[i];
        if (gyro[i] < cal_min[i]) {
            cal_min[i] = gyro[i];
        }
        if (gyro[i] > cal_max[i]) {
            cal_max[i] = gyro[i];
        }
    }
    if (--cal_remaining) {
        return;
    }
    for (uint8_t i = 0; i < 3; i++) {
        if ((int32_t)cal_max[i] - cal_min[i] > CAL_MAX_SPREAD) {
            cal_status = CAL_MOVED;
            return;
        }
    }
    for (uint8_t i = 0; i < 3; i++) {
        gyro_offset[i] = (int16_t)(cal_sum[i] / (int32_t)CAL_SAMPLES);
    }
    cal_status = CAL_DONE;
}

bool sensors_read(float volts_left, float volts_right, tb_sensors_t *out)
{
    uint16_t left, right;
    imu_raw_t raw;

    encoder_take(&left, &right);
    tb_wheel_update(&wheel_left, left, volts_left);
    tb_wheel_update(&wheel_right, right, volts_right);
    out->enc_left = (float)wheel_left.edges * ENC_SCALE;
    out->enc_right = (float)wheel_right.edges * ENC_SCALE;
    out->vbat = (float)battery_millivolts() * 0.001f;

    if (!imu_read(&raw)) {
        out->accel_x = out->accel_z = NAN;
        out->gyro_pitch = out->gyro_yaw = NAN;
        return false;
    }
    if (cal_status == CAL_BUSY) {
        calibration_sample(raw.gyro);
    }

    out->accel_x = -(float)raw.accel[1] * ACCEL_SCALE;
    out->accel_z = (float)raw.accel[2] * ACCEL_SCALE;
    /* Subtract as float: the difference of two int16 values can overflow int. */
    out->gyro_pitch = ((float)raw.gyro[PITCH_AXIS] - (float)gyro_offset[PITCH_AXIS]) * GYRO_SCALE;
    out->gyro_yaw = ((float)raw.gyro[YAW_AXIS] - (float)gyro_offset[YAW_AXIS]) * GYRO_SCALE;
    return true;
}
