#include "imu.h"

#include "config.h"
#include "gyro_bias.h"
#include "twi.h"

/* ST LSM6DSOX datasheet DS12814: 104Hz, +/-250deg/s, BDU and IF_INC.
 * https://www.st.com/resource/en/datasheet/lsm6dsox.pdf
 */
#define REG_WHO_AM_I    0x0fu
#define REG_CTRL2_G     0x11u
#define REG_CTRL3_C     0x12u
#define REG_STATUS      0x1eu
#define REG_OUTX_L_G    0x22u
#define WHO_AM_I_VALUE  0x6cu
#define GYRO_DATA_READY 0x02u
#define RETRY_MS        1000ul
#define WARMUP_MS       100ul

typedef enum { WAIT_BOOT, READ_ID, SET_CTRL3, SET_GYRO, WAIT_GYRO, READ_STATUS, READ_GYRO, WAIT_POLL, WAIT_RETRY } imu_phase_t;

static imu_status_t status;
static gyro_bias_t bias;
static imu_phase_t phase;
static uint32_t wait_started;
static bool pending;

void
imu_init(void) {
    twi_init();
    status = (imu_status_t){0};
    status.state = IMU_STARTING;
    gyro_bias_start(&bias, 0u);
    phase = WAIT_BOOT;
    wait_started = 0u;
    pending = false;
}

void
imu_start_calibration(uint32_t now_ms) {
    gyro_bias_start(&bias, now_ms);
    status.bias_z = 0;
    status.yaw_mdps = 0;
    status.calibration_samples = 0;
    if (status.state == IMU_READY) {
        status.state = IMU_CALIBRATING;
    }
}

static void
fault(uint32_t now_ms) {
    status.state = IMU_FAULT;
    status.yaw_mdps = 0;
    status.errors++;
    pending = false;
    wait_started = now_ms;
    phase = WAIT_RETRY;
    gyro_bias_start(&bias, now_ms);
}

static void
consume(uint32_t now_ms, bool stationary) {
    switch (phase) {
    case READ_ID:
        if (twi_data(0) != WHO_AM_I_VALUE) {
            fault(now_ms);
        } else {
            phase = SET_CTRL3;
        }
        break;
    case SET_CTRL3:
        phase = SET_GYRO;
        break;
    case SET_GYRO:
        wait_started = now_ms;
        phase = WAIT_GYRO;
        break;
    case READ_STATUS:
        phase = (twi_data(0) & GYRO_DATA_READY) ? READ_GYRO : WAIT_POLL;
        wait_started = now_ms;
        break;
    case READ_GYRO: {
        uint16_t bits = (uint16_t) ((uint16_t) twi_data(4) | ((uint16_t) twi_data(5) << 8));
        status.raw_z = (int16_t) bits;
        status.sample_ms = now_ms;
        status.samples++;
        gyro_bias_push(&bias, status.raw_z, now_ms, stationary);
        status.calibration_samples = bias.count;
        status.bias_z = bias.bias_raw;
        status.yaw_mdps = gyro_bias_rate_mdps(&bias, status.raw_z);
        status.state = bias.ready ? IMU_READY : IMU_CALIBRATING;
        wait_started = now_ms;
        phase = WAIT_POLL;
        break;
    }
    default:
        fault(now_ms);
        break;
    }
}

void
imu_task(uint32_t now_ms, bool stationary) {
    if (!stationary && !bias.ready) {
        gyro_bias_start(&bias, now_ms);
        status.calibration_samples = 0;
    }
    twi_task(now_ms); /* at most one byte/phase per invocation */
    if (pending) {
        if (twi_result() == TWI_FAILED) {
            fault(now_ms);
            return;
        }
        if (twi_result() != TWI_DONE) {
            return;
        }
        pending = false;
        consume(now_ms, stationary);
        return;
    }
    if ((status.state == IMU_CALIBRATING || status.state == IMU_READY) && now_ms - status.sample_ms >= IMU_STALE_MS) {
        fault(now_ms);
        return;
    }
    switch (phase) {
    case WAIT_BOOT:
        if (now_ms - wait_started >= 20ul) {
            phase = READ_ID;
        }
        break;
    case READ_ID:
        pending = twi_read_register(IMU_ADDRESS, REG_WHO_AM_I, 1u, now_ms);
        break;
    case SET_CTRL3:
        pending = twi_write_register(IMU_ADDRESS, REG_CTRL3_C, 0x44u, now_ms);
        break;
    case SET_GYRO:
        pending = twi_write_register(IMU_ADDRESS, REG_CTRL2_G, 0x40u, now_ms);
        break;
    case WAIT_GYRO:
        if (now_ms - wait_started >= WARMUP_MS) {
            imu_start_calibration(now_ms);
            status.sample_ms = now_ms;
            status.state = IMU_CALIBRATING;
            phase = READ_STATUS;
        }
        break;
    case READ_STATUS:
        pending = twi_read_register(IMU_ADDRESS, REG_STATUS, 1u, now_ms);
        break;
    case READ_GYRO:
        /* Drain all three axes so BDU and data-ready release a complete
         * gyro sample, even though Sprint1 only consumes yaw (Z).
         */
        pending = twi_read_register(IMU_ADDRESS, REG_OUTX_L_G, 6u, now_ms);
        break;
    case WAIT_POLL:
        if (now_ms - wait_started >= 2ul) {
            phase = READ_STATUS;
        }
        break;
    case WAIT_RETRY:
        if (now_ms - wait_started >= RETRY_MS) {
            twi_init();
            status.state = IMU_STARTING;
            phase = READ_ID;
        }
        break;
    }
}

const imu_status_t *
imu_status(void) {
    return &status;
}
