#include "pid_ctrl.h"
#include "fc_config.h"

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

static inline float wrap_pi(float a)
{
    while (a > 3.14159265359f)
        a -= 6.28318530718f;
    while (a < -3.14159265359f)
        a += 6.28318530718f;
    return a;
}

void pid_init(pid_state_t *st)
{
    pid_reset_integrators(st);
    for (int i = 0; i < 3; i++)
    {
        st->prev_gyro[i] = 0.0f;
        st->d_filt[i] = 0.0f;
    }
}

void pid_reset_integrators(pid_state_t *st)
{
    st->alt_i_term = 0.0f;
    st->rate_i[0] = 0.0f;
    st->rate_i[1] = 0.0f;
    st->rate_i[2] = 0.0f;
}

float pid_altitude_step(pid_state_t *st, float z_setpoint,
                        const kalman_alt_t *kf, float dt)
{
    /* Error term: e_k = z_setpoint - z_kalman */
    float err = z_setpoint - kf->z;

    /* Proportional term */
    float p_term = ALT_PID_KP * err;

    /* Integral term with hard anti-windup clamp */
    st->alt_i_term += ALT_PID_KI * err * dt;
    st->alt_i_term = clampf(st->alt_i_term, -ALT_PID_I_MAX, ALT_PID_I_MAX);

    /* Derivative term directly from Kalman vertical velocity (zero derivative kick) */
    float d_term = -ALT_PID_KD * kf->v;

    /* Hover throttle offset + PID -> thrust output */
    float thrust = HOVER_THROTTLE_BASE + p_term + st->alt_i_term + d_term;
    return clampf(thrust, THROTTLE_MIN_ARMED, THROTTLE_MAX_CMD);
}

static float rate_axis_pid(pid_state_t *st, int axis, float rate_sp, float gyro_meas,
                           float kp, float ki, float kd, float dt)
{
    float err = rate_sp - gyro_meas;
    float p = kp * err;

    st->rate_i[axis] = clampf(st->rate_i[axis] + ki * err * dt, -RATE_I_MAX, RATE_I_MAX);

    /* Derivative on measurement with 1-pole LPF */
    float d_raw = -(gyro_meas - st->prev_gyro[axis]) / dt;
    st->prev_gyro[axis] = gyro_meas;
    st->d_filt[axis] += RATE_D_LPF_ALPHA * (d_raw - st->d_filt[axis]);
    float d = kd * st->d_filt[axis];

    return clampf(p + st->rate_i[axis] + d, -RATE_OUT_MAX, RATE_OUT_MAX);
}

void pid_cascaded_attitude_step(pid_state_t *st, const flight_setpoint_t *sp,
                                const mahony_state_t *ahrs, const imu_sample_t *imu,
                                float dt, mixer_cmd_t *out)
{
    /* Outer Loop: Attitude Angle Error -> Target Angular Velocity */
    float err_roll = sp->roll_rad - ahrs->roll;
    float err_pitch = sp->pitch_rad - ahrs->pitch;
    float err_yaw = wrap_pi(sp->yaw_rad - ahrs->yaw);

    float rate_sp_r = clampf(ANG_KP_ROLL * err_roll, -MAX_RATE_RP_RADS, MAX_RATE_RP_RADS);
    float rate_sp_p = clampf(ANG_KP_PITCH * err_pitch, -MAX_RATE_RP_RADS, MAX_RATE_RP_RADS);
    float rate_sp_y = clampf(ANG_KP_YAW * err_yaw, -MAX_RATE_YAW_RADS, MAX_RATE_YAW_RADS);

    /* Inner Loop: Angular Rate PID -> Roll/Pitch/Yaw Mixer Outputs */
    out->roll = rate_axis_pid(st, 0, rate_sp_r, imu->gx, RATE_KP_ROLL, RATE_KI_ROLL, RATE_KD_ROLL, dt);
    out->pitch = rate_axis_pid(st, 1, rate_sp_p, imu->gy, RATE_KP_PITCH, RATE_KI_PITCH, RATE_KD_PITCH, dt);
    out->yaw = rate_axis_pid(st, 2, rate_sp_y, imu->gz, RATE_KP_YAW, RATE_KI_YAW, RATE_KD_YAW, dt);
}