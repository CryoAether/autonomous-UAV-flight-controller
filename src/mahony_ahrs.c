#include "mahony_ahrs.h"
#include "fc_config.h"
#include <math.h>

void mahony_init(mahony_state_t *st)
{
    st->q0 = 1.0f;
    st->q1 = 0.0f;
    st->q2 = 0.0f;
    st->q3 = 0.0f;
    st->int_ex = 0.0f;
    st->int_ey = 0.0f;
    st->int_ez = 0.0f;
    st->roll = 0.0f;
    st->pitch = 0.0f;
    st->yaw = 0.0f;
}

void mahony_update(mahony_state_t *st, const imu_sample_t *imu,
                   const mag_sample_t *mag, bool use_mag, float dt)
{
    float q0 = st->q0, q1 = st->q1, q2 = st->q2, q3 = st->q3;
    float gx = imu->gx, gy = imu->gy, gz = imu->gz;

    float ex = 0.0f, ey = 0.0f, ez = 0.0f;

    // Accelerometer gravity vector correction (fixes roll/pitch drift) 
    float a_norm_sq = imu->ax * imu->ax + imu->ay * imu->ay + imu->az * imu->az;
    if (a_norm_sq > 1e-6f)
    {
        float inv_a = 1.0f / sqrtf(a_norm_sq);
        float ax = imu->ax * inv_a;
        float ay = imu->ay * inv_a;
        float az = imu->az * inv_a;

        // Estimated direction of gravity in body frame (half-vector) 
        float halfvx = q1 * q3 - q0 * q2;
        float halfvy = q0 * q1 + q2 * q3;
        float halfvz = q0 * q0 - 0.5f + q3 * q3;

        // Error = cross(measured_gravity, estimated_gravity) 
        ex += (ay * halfvz - az * halfvy);
        ey += (az * halfvx - ax * halfvz);
        ez += (ax * halfvy - ay * halfvx);
    }
    // magnetoemter (non-fatal)
    if (use_mag)
    {
        float m_norm_sq = mag->mx * mag->mx + mag->my * mag->my + mag->mz * mag->mz;
        if (m_norm_sq > 1e-6f)
        {
            float inv_m = 1.0f / sqrtf(m_norm_sq);
            float mx = mag->mx * inv_m;
            float my = mag->my * inv_m;
            float mz = mag->mz * inv_m;

            float q0q0 = q0 * q0, q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
            float q1q1 = q1 * q1, q1q2 = q1 * q2, q1q3 = q1 * q3;
            float q2q2 = q2 * q2, q2q3 = q2 * q3, q3q3 = q3 * q3;

            float hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
            float hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
            float halfbx = 0.5f * sqrtf(hx * hx + hy * hy);
            float halfbz = (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));

            float halfwx = halfbx * (0.5f - q2q2 - q3q3) + halfbz * (q1q3 - q0q2);
            float halfwy = halfbx * (q1q2 - q0q3) + halfbz * (q0q1 + q2q3);
            float halfwz = halfbx * (q0q2 + q1q3) + halfbz * (0.5f - q1q1 - q2q2);

            ex += (my * halfwz - mz * halfwy);
            ey += (mz * halfwx - mx * halfwz);
            ez += (mx * halfwy - my * halfwx);
        }
    }

    // Built-in PI error loop: Omega_corr = Omega_raw + Kp*e + Ki*integral(e dt)
    if (MAHONY_TWO_KI > 0.0f)
    {
        st->int_ex += MAHONY_TWO_KI * ex * dt;
        st->int_ey += MAHONY_TWO_KI * ey * dt;
        st->int_ez += MAHONY_TWO_KI * ez * dt;
        gx += st->int_ex;
        gy += st->int_ey;
        gz += st->int_ez;
    }
    gx += MAHONY_TWO_KP * ex;
    gy += MAHONY_TWO_KP * ey;
    gz += MAHONY_TWO_KP * ez;

    float half_dt = 0.5f * dt;
    float dq0 = (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    float dq1 = (q0 * gx + q2 * gz - q3 * gy) * half_dt;
    float dq2 = (q0 * gy - q1 * gz + q3 * gx) * half_dt;
    float dq3 = (q0 * gz + q1 * gy - q2 * gx) * half_dt;

    q0 += dq0;
    q1 += dq1;
    q2 += dq2;
    q3 += dq3;

    // Normalize quaternion 
    float inv_q = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    st->q0 = q0 * inv_q;
    st->q1 = q1 * inv_q;
    st->q2 = q2 * inv_q;
    st->q3 = q3 * inv_q;

    // Extract Roll, Pitch, Yaw (ZYX aerospace convention) 
    float sinr_cosp = 2.0f * (st->q0 * st->q1 + st->q2 * st->q3);
    float cosr_cosp = 1.0f - 2.0f * (st->q1 * st->q1 + st->q2 * st->q2);
    st->roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (st->q0 * st->q2 - st->q3 * st->q1);
    if (sinp >= 1.0f)
        st->pitch = 1.57079632679f;
    else if (sinp <= -1.0f)
        st->pitch = -1.57079632679f;
    else
        st->pitch = asinf(sinp);

    float siny_cosp = 2.0f * (st->q0 * st->q3 + st->q1 * st->q2);
    float cosy_cosp = 1.0f - 2.0f * (st->q2 * st->q2 + st->q3 * st->q3);
    st->yaw = atan2f(siny_cosp, cosy_cosp);
}