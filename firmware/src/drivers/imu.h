/*
 * imu.h - LSM6DSOX gyro on the I2C bus: setup, 104 Hz yaw rate, bias calibration.
 *
 * The driver is a small state machine that does one short step per call of
 * imu_task(), so it never holds up the main loop. It keeps retrying if the
 * sensor is missing. It only talks to the bus through twi.h, which lets the
 * unit tests run it against a fake bus.
 */
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { IMU_STARTING, IMU_CALIBRATING, IMU_READY, IMU_FAULT } imu_state_t;

typedef struct {
    imu_state_t state;
    int16_t raw_z;
    int16_t bias_z;
    int32_t yaw_mdps; /* millidegrees/s, corrected; valid only in IMU_READY */
    uint32_t sample_ms;
    uint16_t samples;
    uint16_t calibration_samples;
    uint16_t errors;
} imu_status_t;

void imu_init(void);
/* Call every main-loop pass. stationary must mean motors idle AND no encoder
 * movement; movement restarts the two-second bias calibration window.
 */
void imu_task(uint32_t now_ms, bool stationary);
void imu_start_calibration(uint32_t now_ms);
const imu_status_t *imu_status(void);

#endif
