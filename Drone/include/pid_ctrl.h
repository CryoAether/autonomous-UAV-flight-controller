#ifndef PID_CTRL_H
#define PID_CTRL_H

#include "fc_types.h"

typedef struct
{
    float alt_i_term;
    float rate_i[3];
    float prev_gyro[3];
    float d_filt[3];
} pid_state_t;

void pid_init(pid_state_t *st);
void pid_reset_integrators(pid_state_t *st);

float pid_altitude_step(pid_state_t *st, float z_setpoint,
                        const kalman_alt_t *kf, float dt);

void pid_cascaded_attitude_step(pid_state_t *st, const flight_setpoint_t *sp,
                                const mahony_state_t *ahrs, const imu_sample_t *imu,
                                float dt, mixer_cmd_t *out);

#endif