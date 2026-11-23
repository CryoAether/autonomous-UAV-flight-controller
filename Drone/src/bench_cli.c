#include "bench_cli.h"
#include "fc_config.h"
#include <usb_serial.h>
#include <stdio.h>

#define BENCH_OPEN_THR_MAX 0.30f  // bench testing throttle capped
#define BENCH_TELEM_PERIOD 50U
#define RAD_TO_DEG 57.295779513f

static inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void cli_write_nb(const char *s, int len) {
    if (!usb_configuration || len <= 0) return;

    if (usb_serial_write_buffer_free() >= len) {
        usb_serial_write(s, (uint32_t)len);
    }
}

void bench_cli_init(bench_cli_t *cli) {
    cli->mode          = BENCH_MODE_OPEN;
    cli->open_throttle = 0.05f;
    cli->last_tx_ms    = 0U;
}

void bench_cli_service(bench_cli_t *cli,
                       uint32_t tick_ms,
                       flight_setpoint_t *sp,
                       const kalman_alt_t *kf,
                       const mahony_state_t *ahrs,
                       const mixer_cmd_t *cmd) {
    if (!usb_configuration) return;

    while (usb_serial_available() > 0) {
        int ch = usb_serial_getchar();
        if (ch < 0) break;

        switch (ch) {
            case ' ':
            case 'x':
            case 'X':
                sp->armed = false;
                break;

            case 'a':
            case 'A':
                sp->yaw_rad = ahrs->yaw;
                sp->alt_m   = kf->z;
                sp->armed   = true;
                break;

            case 'm':
            case 'M':
                sp->armed = false;
                cli->mode = (cli->mode == BENCH_MODE_OPEN) ? BENCH_MODE_PID : BENCH_MODE_OPEN;
                break;

            case 'w':
            case 'W':
                if (cli->mode == BENCH_MODE_OPEN) {
                    cli->open_throttle = clampf(cli->open_throttle + 0.02f, 0.0f, BENCH_OPEN_THR_MAX);
                } else {
                    sp->alt_m += 0.10f;
                }
                break;

            case 's':
            case 'S':
                if (cli->mode == BENCH_MODE_OPEN) {
                    cli->open_throttle = clampf(cli->open_throttle - 0.02f, 0.0f, BENCH_OPEN_THR_MAX);
                } else {
                    sp->alt_m -= 0.10f;
                }
                break;

            case 'q':
            case 'Q':
                sp->roll_rad = clampf(sp->roll_rad - 5.0f * DEG_TO_RAD, -25.0f * DEG_TO_RAD, 25.0f * DEG_TO_RAD);
                break;

            case 'e':
            case 'E':
                sp->roll_rad = clampf(sp->roll_rad + 5.0f * DEG_TO_RAD, -25.0f * DEG_TO_RAD, 25.0f * DEG_TO_RAD);
                break;

            case 'r':
            case 'R':
                sp->pitch_rad = clampf(sp->pitch_rad + 5.0f * DEG_TO_RAD, -25.0f * DEG_TO_RAD, 25.0f * DEG_TO_RAD);
                break;

            case 'f':
            case 'F':
                sp->pitch_rad = clampf(sp->pitch_rad - 5.0f * DEG_TO_RAD, -25.0f * DEG_TO_RAD, 25.0f * DEG_TO_RAD);
                break;

            case 'z':
            case 'Z':
                sp->roll_rad       = 0.0f;
                sp->pitch_rad      = 0.0f;
                sp->yaw_rad        = ahrs->yaw;
                sp->alt_m          = kf->z;
                cli->open_throttle = 0.05f;
                break;

            default:
                break;
        }
    }

    if ((uint32_t)(tick_ms - cli->last_tx_ms) >= BENCH_TELEM_PERIOD) {
        cli->last_tx_ms = tick_ms;

        int r_d10 = (int)(ahrs->roll  * RAD_TO_DEG * 10.0f);
        int p_d10 = (int)(ahrs->pitch * RAD_TO_DEG * 10.0f);
        int y_d10 = (int)(ahrs->yaw   * RAD_TO_DEG * 10.0f);
        int z_cm  = (int)(kf->z * 100.0f);
        int v_cms = (int)(kf->v * 100.0f);
        int t_pct = (int)(cmd->throttle * 100.0f);
        float m1  = cmd->throttle - cmd->roll + cmd->pitch + cmd->yaw;
        int m1_pct = (int)(clampf(m1, 0.0f, 1.0f) * 100.0f);

        char line[128];
        int n = snprintf(line, sizeof(line),
            "%s %s | R:%+4d.%d P:%+4d.%d Y:%+4d.%d | Z:%+4dcm V:%+4dcm/s | T:%2d%% M1:%2d%%\r\n",
            (cli->mode == BENCH_MODE_OPEN) ? "OPEN" : "PID ",
            sp->armed ? "ARM " : "SAFE",
            r_d10 / 10, (r_d10 < 0 ? -r_d10 : r_d10) % 10,
            p_d10 / 10, (p_d10 < 0 ? -p_d10 : p_d10) % 10,
            y_d10 / 10, (y_d10 < 0 ? -y_d10 : y_d10) % 10,
            z_cm, v_cms, t_pct, m1_pct);
        cli_write_nb(line, n);
    }
}