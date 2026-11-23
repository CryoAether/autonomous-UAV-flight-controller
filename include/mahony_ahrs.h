#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#include "fc_types.h"
#include <stdbool.h>

void mahony_init(mahony_state_t *st);
void mahony_update(mahony_state_t *st, const imu_sample_t *imu,
                   const mag_sample_t *mag, bool use_mag, float dt);

#endif 