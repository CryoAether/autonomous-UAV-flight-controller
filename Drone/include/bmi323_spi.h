#ifndef BMI323_SPI_H
#define BMI323_SPI_H

#include "fc_types.h"
#include <stdbool.h>

bool bmi323_init(void);
void bmi323_read_and_filter(imu_sample_t *out, float current_throttle);

#endif 