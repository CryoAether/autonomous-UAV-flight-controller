#ifndef LIDAR_UART_H
#define LIDAR_UART_H

#include "ringbuf_map.h"
#include "fc_types.h"

void lidar_uart_init(map_ringbuf_t *ringbuf);

void lidar_update_pose(float roll, float pitch, float yaw, float altitude_m);

#endif