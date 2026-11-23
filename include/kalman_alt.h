#ifndef KALMAN_ALT_H
#define KALMAN_ALT_H

#include "fc_types.h"

void kalman_alt_init(kalman_alt_t *kf, float initial_z);
void kalman_alt_predict(kalman_alt_t *kf, const imu_sample_t *imu,
                        const mahony_state_t *ahrs, float dt);
void kalman_alt_update_baro(kalman_alt_t *kf, float baro_alt_m);

#endif 