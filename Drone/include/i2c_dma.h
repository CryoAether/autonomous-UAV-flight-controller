#ifndef I2C_DMA_H
#define I2C_DMA_H

#include "fc_types.h"
#include <stdbool.h>
#include <stdint.h>

bool i2c_dma_init(void);

void i2c_dma_service_1khz(uint32_t tick_ms);

bool i2c_dma_latch_baro(baro_sample_t *out);
bool i2c_dma_latch_mag(mag_sample_t *out);

#endif 