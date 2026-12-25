/**
  ******************************************************************************
  * @file           : telemetry_proto.h
  * @brief          : Packed binary telemetry frame (68 bytes, little-endian)
  *                   and CRC-16/CCITT-FALSE integrity check.
  ******************************************************************************
  */

#ifndef INC_TELEMETRY_PROTO_H_
#define INC_TELEMETRY_PROTO_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>

#define TELEM_SYNC0           0xAAU
#define TELEM_SYNC1           0x55U
#define TELEM_PROTO_VERSION   0x01U
#define TELEM_PAYLOAD_LEN     62U

/* Telemetry status flag bits (TelemetryFrame_t.flags) */
#define TELEM_FLAG_MOTORS_ARMED   (1U << 0)
#define TELEM_FLAG_ROBOT_FLIPPED  (1U << 1)
#define TELEM_FLAG_IMU_READY      (1U << 2)
#define TELEM_FLAG_HEADING_TEST   (1U << 3)
#define TELEM_FLAG_JOYSTICK_MODE  (1U << 4)
#define TELEM_FLAG_TESTMODE       (1U << 5)
#define TELEM_FLAG_TOF_VALID      (1U << 6)
#define TELEM_FLAG_NAV_VALID      (1U << 7)

typedef struct __attribute__((packed)) {
    uint8_t  sync0;              /* 0xAA */
    uint8_t  sync1;              /* 0x55 */
    uint8_t  version;            /* 0x01 */
    uint8_t  payload_len;        /* 62 (bytes from seq through reserved) */
    uint16_t seq;                /* Rolling sequence counter */
    uint32_t ts_ms;              /* HAL_GetTick() timestamp in ms */
    int16_t  tof_l_mm;           /* Left ToF (y_left, mm) */
    int16_t  tof_f_mm;           /* Front ToF (x_front, mm) */
    int16_t  tof_r_mm;           /* Right ToF (y_right, mm) */
    float    pose_x;             /* Odometry X (m) */
    float    pose_y;             /* Odometry Y (m) */
    float    pose_theta;         /* Odometry heading (rad) */
    float    pose_v;             /* Linear velocity (m/s) */
    float    pose_omega;         /* Angular velocity (rad/s) */
    float    imu_heading_rad;    /* Drift-free IMU heading (rad) */
    float    target_heading_rad; /* Active target heading (rad) */
    float    gyro_z_rads;        /* Calibrated gyro Z rate (rad/s) */
    float    y_err;              /* Wall lateral error (mm) */
    float    v_cmd;              /* Nav linear velocity command (m/s) */
    float    omega_cmd;          /* Nav angular velocity command (rad/s) */
    int16_t  enc_a;              /* Latest 10 ms encoder delta A (ticks) */
    int16_t  enc_b;              /* Latest 10 ms encoder delta B (ticks) */
    uint8_t  flags;              /* TELEM_FLAG_* bitmask */
    uint8_t  reserved;           /* 0 */
    uint16_t crc16;              /* CRC-16/CCITT-FALSE over bytes [2 .. 65] */
} TelemetryFrame_t;

_Static_assert(sizeof(TelemetryFrame_t) == 68U, "TelemetryFrame_t size mismatch");
_Static_assert((sizeof(TelemetryFrame_t) - 6U) == TELEM_PAYLOAD_LEN, "TELEM_PAYLOAD_LEN mismatch");

/* CRC-16/CCITT-FALSE: poly = 0x1021, init = 0xFFFF, refin = false, refout = false, xorout = 0x0000 */
static inline uint16_t Telemetry_CRC16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* INC_TELEMETRY_PROTO_H_ */
