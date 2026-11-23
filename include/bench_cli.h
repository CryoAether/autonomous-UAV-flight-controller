#ifndef BENCH_CLI_H
#define BENCH_CLI_H

#include "fc_types.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BENCH_MODE_OPEN = 0, // bypass PID for benchtest
    BENCH_MODE_PID  = 1 // full
} bench_mode_t;

typedef struct {
    bench_mode_t mode;
    float open_throttle;
    uint32_t last_tx_ms;
} bench_cli_t;

void bench_cli_init(bench_cli_t *cli);

void bench_cli_service(bench_cli_t *cli,
                       uint32_t tick_ms,
                       flight_setpoint_t *sp,
                       const kalman_alt_t *kf,
                       const mahony_state_t *ahrs,
                       const mixer_cmd_t *cmd);

#endif