#ifndef SDCARD_SPI_H
#define SDCARD_SPI_H

#include "ringbuf_map.h"
#include <stdbool.h>

bool sdcard_init(void);

void sdcard_service_logger(map_ringbuf_t *rb);

#endif