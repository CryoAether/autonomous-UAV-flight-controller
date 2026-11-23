#ifndef FC_TYPES_H
#define FC_TYPES_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float ax, ay, az;   /* m/s^2 (body frame, 10 Hz LPF applied) */
    float gx, gy, gz;   /* rad/s (body frame, notch + soft LPF applied) */
} imu_sample_t;

typedef struct {
    float altitude_m;   /* Relative to boot ground pressure */
    float pressure_pa;
    float temp_c;
    uint32_t seq;
} baro_sample_t;

typedef struct {
    float mx, my, mz;   /* Normalized / calibrated Gauss */
    uint32_t seq;
} mag_sample_t;

/* Single-point latched snapshot shared identically by Kalman and Mahony */
typedef struct {
    uint32_t tick_ms;
    imu_sample_t imu;
    baro_sample_t baro;
    mag_sample_t mag;
    bool baro_fresh;
    bool mag_fresh;
} sensor_snapshot_t;

typedef struct {
    float z;            /* Estimated altitude (m) */
    float v;            /* Estimated vertical velocity (m/s) */
    float P00, P01;
    float P10, P11;
} kalman_alt_t;

typedef struct {
    float q0, q1, q2, q3;
    float int_ex, int_ey, int_ez;
    float roll, pitch, yaw; /* Euler angles in radians */
} mahony_state_t;

typedef struct {
    float alt_m;
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    bool armed;
} flight_setpoint_t;

typedef struct {
    float throttle;
    float roll;
    float pitch;
    float yaw;
} mixer_cmd_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* 0x4D415031 ("MAP1") */
    uint32_t timestamp_us;
    float roll;
    float pitch;
    float yaw;
    float altitude_m;
    uint16_t lidar_dist_cm;
    uint16_t lidar_strength;
    uint16_t flags;
    uint16_t crc16;
} map_packet_t;

#endif