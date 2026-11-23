#ifndef FC_CONFIG_H
#define FC_CONFIG_H

#include <stdint.h>

// timing + physics
#define FC_LOOP_HZ 1000U
#define FC_DT_SEC 0.001f
#define GRAVITY_MPS2 9.80665f
#define DEG_TO_RAD 0.017453292519943295f

//  IMU registers
#define BMI323_CHIP_ID_EXPECTED 0x0043U
#define BMI323_ACC_SCALE_MPS2 (GRAVITY_MPS2 / 4096.0f)
#define BMI323_GYR_SCALE_RADS (DEG_TO_RAD / 16.384f)

#define ACCEL_LPF_HZ 10.0f
#define GYRO_NOTCH_INIT_HZ 180.0f
#define GYRO_NOTCH_MIN_HZ 80.0f
#define GYRO_NOTCH_MAX_HZ 380.0f
#define GYRO_NOTCH_Q 4.0f
#define GYRO_SOFT_LPF_HZ 120.0f

#define MS5611_I2C_ADDR 0x77U
#define QMC5883L_I2C_ADDR 0x0DU
#define I2C_STAGGER_PERIOD_MS 20U

// kalman
#define KF_Q_ALT 0.002f
#define KF_Q_VEL 0.080f
#define KF_R_BARO 0.350f

// mahony
#define MAHONY_TWO_KP 1.0f
#define MAHONY_TWO_KI 0.010f

// altitude PID
#define ALT_PID_KP 0.35f
#define ALT_PID_KI 0.08f
#define ALT_PID_KD 0.22f
#define ALT_PID_I_MAX 0.20f
#define HOVER_THROTTLE_BASE 0.42f //base hover
#define THROTTLE_MIN_ARMED 0.08f
#define THROTTLE_MAX_CMD 0.92f

// cascaded attitude PID
#define ANG_KP_ROLL 4.5f
#define ANG_KP_PITCH 4.5f
#define ANG_KP_YAW 2.8f
#define MAX_RATE_RP_RADS (280.0f * DEG_TO_RAD)
#define MAX_RATE_YAW_RADS (180.0f * DEG_TO_RAD)

#define RATE_KP_ROLL 0.14f
#define RATE_KI_ROLL 0.09f
#define RATE_KD_ROLL 0.0028f

#define RATE_KP_PITCH 0.14f
#define RATE_KI_PITCH 0.09f
#define RATE_KD_PITCH 0.0028f

#define RATE_KP_YAW 0.22f
#define RATE_KI_YAW 0.12f
#define RATE_KD_YAW 0.0005f

#define RATE_I_MAX 0.25f
#define RATE_OUT_MAX 0.40f
#define RATE_D_LPF_ALPHA 0.35f

// dshot values
#define DSHOT_PWM_PERIOD_TICKS 250U
#define DSHOT_BIT0_TICKS 94U  // 37.5% = 0.625 us
#define DSHOT_BIT1_TICKS 188U // 75.0% = 1.250 us 
#define DSHOT_FRAME_SLOTS 18U 
#define DSHOT_MIN_THROTTLE 48U
#define DSHOT_MAX_THROTTLE 2047U

// mapping ring buffer / sd
#define MAP_RING_CAPACITY 256U
#define SD_LOG_START_SECTOR 2048U

#endif 