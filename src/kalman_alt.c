#include "kalman_alt.h"
#include "fc_config.h"

void kalman_alt_init(kalman_alt_t *kf, float initial_z) {
    kf->z   = initial_z;
    kf->v   = 0.0f;
    kf->P00 = 1.0f;
    kf->P01 = 0.0f;
    kf->P10 = 0.0f;
    kf->P11 = 1.0f;
}

void kalman_alt_predict(kalman_alt_t *kf, const imu_sample_t *imu,
                        const mahony_state_t *ahrs, float dt) {
    float q0 = ahrs->q0, q1 = ahrs->q1, q2 = ahrs->q2, q3 = ahrs->q3;
    float az_earth = 2.0f * (q1 * q3 - q0 * q2) * imu->ax
                   + 2.0f * (q2 * q3 + q0 * q1) * imu->ay
                   + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * imu->az;

    float net_accel = az_earth - GRAVITY_MPS2;

    // 1. State projection: x_k = F * x_{k-1} + B * u_k 
    kf->z = kf->z + (kf->v * dt) + (0.5f * net_accel * dt * dt);
    kf->v = kf->v + (net_accel * dt);

    /* 2. Error covariance projection: P_{k|k-1} = F * P * F^T + Q
          with F = [1, dt; 0, 1] */
    float p00 = kf->P00;
    float p01 = kf->P01;
    float p10 = kf->P10;
    float p11 = kf->P11;

    kf->P00 = p00 + dt * (p10 + p01) + dt * dt * p11 + KF_Q_ALT;
    kf->P01 = p01 + dt * p11;
    kf->P10 = p10 + dt * p11;
    kf->P11 = p11 + KF_Q_VEL;
}

void kalman_alt_update_baro(kalman_alt_t *kf, float baro_alt_m) {
    /* Measurement matrix H = [1, 0] */
    float y = baro_alt_m - kf->z;
    float S = kf->P00 + KF_R_BARO;
    float S_inv = 1.0f / S;

    /* Kalman gain K = P * H^T * S^-1 */
    float K0 = kf->P00 * S_inv;
    float K1 = kf->P10 * S_inv;

    /* State update */
    kf->z += K0 * y;
    kf->v += K1 * y;

    /* Joseph-form covariance update for guaranteed symmetry & PSD stability */
    float one_m_k0 = 1.0f - K0;
    float p00 = kf->P00, p01 = kf->P01, p10 = kf->P10, p11 = kf->P11;

    kf->P00 = one_m_k0 * one_m_k0 * p00 + K0 * K0 * KF_R_BARO;
    kf->P01 = one_m_k0 * (p01 - K1 * p00) + K0 * K1 * KF_R_BARO;
    kf->P10 = kf->P01;
    kf->P11 = p11 - K1 * (p01 + p10) + K1 * K1 * (p00 + KF_R_BARO);
}