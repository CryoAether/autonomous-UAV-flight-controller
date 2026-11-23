#include <imxrt.h>
#include <stdbool.h>
#include <stdint.h>

#include "bench_cli.h"
#include "fc_config.h"
#include "fc_types.h"
#include "sys_clock.h"
#include "bmi323_spi.h"
#include "i2c_dma.h"
#include "kalman_alt.h"
#include "mahony_ahrs.h"
#include "pid_ctrl.h"
#include "dshot_mixer.h"
#include "ringbuf_map.h"
#include "lidar_uart.h"
#include "sdcard_spi.h"

static bench_cli_t       g_cli;
static map_ringbuf_t     g_map_ring;
static kalman_alt_t      g_kf_alt;
static mahony_state_t    g_mahony;
static pid_state_t       g_pid;
static sensor_snapshot_t g_snap;
static mixer_cmd_t       g_mixer_cmd;
static flight_setpoint_t g_setpoint;

static void fc_fault_halt(void) {
    mixer_cmd_t zero = {0};
    while (1) {
        dshot_mixer_write(&zero, false);
        sys_delay_ms(2);
    }
}

int main(void) {
    sys_clock_init();
    dshot_mixer_init();
    bench_cli_init(&g_cli);

    // init lock free buffer for SD card (non-fatal if not present)
    map_ring_init(&g_map_ring);
    (void)sdcard_init();

    // init IMU and barom
    if (!bmi323_init()) {
        fc_fault_halt();
    }
    if (!i2c_dma_init()) {
        fc_fault_halt();
    }

    // init lidar (wip)
    lidar_uart_init(&g_map_ring);

    
    kalman_alt_init(&g_kf_alt, 0.0f);
    mahony_init(&g_mahony);
    pid_init(&g_pid);

    // setpoint values
    g_setpoint.alt_m     = 0.0f;
    g_setpoint.roll_rad  = 0.0f;
    g_setpoint.pitch_rad = 0.0f;
    g_setpoint.yaw_rad   = 0.0f;
    g_setpoint.armed     = false;

    dshot_mixer_arm_sequence(); // esc arming
    sys_pit_1khz_start();

    uint32_t tick_ms = 0;
    while (1) {
        if (sys_consume_1khz_tick(&tick_ms)) {
            i2c_dma_service_1khz(tick_ms);

            g_snap.tick_ms = tick_ms;
            bmi323_read_and_filter(&g_snap.imu, g_mixer_cmd.throttle);
            g_snap.baro_fresh = i2c_dma_latch_baro(&g_snap.baro);
            g_snap.mag_fresh  = i2c_dma_latch_mag(&g_snap.mag);

            mahony_update(&g_mahony, &g_snap.imu, &g_snap.mag,
                          g_snap.mag_fresh, FC_DT_SEC);

            kalman_alt_predict(&g_kf_alt, &g_snap.imu, &g_mahony, FC_DT_SEC);
            if (g_snap.baro_fresh) {
                kalman_alt_update_baro(&g_kf_alt, g_snap.baro.altitude_m);
            }

            lidar_update_pose(g_mahony.roll, g_mahony.pitch, g_mahony.yaw, g_kf_alt.z);

            // control loops feed to motor mixer
            if (g_setpoint.armed) {
                if (g_cli.mode == BENCH_MODE_OPEN) {
                    pid_reset_integrators(&g_pid);
                    g_mixer_cmd.throttle = g_cli.open_throttle;
                    g_mixer_cmd.roll     = 0.0f;
                    g_mixer_cmd.pitch    = 0.0f;
                    g_mixer_cmd.yaw      = 0.0f;
                } else {
                    g_mixer_cmd.throttle = pid_altitude_step(&g_pid, g_setpoint.alt_m,
                                                             &g_kf_alt, FC_DT_SEC);
                    pid_cascaded_attitude_step(&g_pid, &g_setpoint, &g_mahony,
                                               &g_snap.imu, FC_DT_SEC, &g_mixer_cmd);
                }
            } else {
                pid_reset_integrators(&g_pid);
                g_mixer_cmd.throttle = 0.0f;
                g_mixer_cmd.roll     = 0.0f;
                g_mixer_cmd.pitch    = 0.0f;
                g_mixer_cmd.yaw      = 0.0f;
            }

            dshot_mixer_write(&g_mixer_cmd, g_setpoint.armed);
        } else {
            bench_cli_service(&g_cli, tick_ms, &g_setpoint, &g_kf_alt, &g_mahony, &g_mixer_cmd);
            sdcard_service_logger(&g_map_ring);
        }
    }
} 