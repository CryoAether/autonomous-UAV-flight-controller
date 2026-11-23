#include "lidar_uart.h"
#include "sys_clock.h"
#include <imxrt.h>

typedef struct {
    float roll, pitch, yaw, alt;
} pose_snap_t;

static pose_snap_t      g_pose_buf[2];
static volatile uint8_t g_pose_idx = 0;

static map_ringbuf_t *g_map_rb = 0;
static uint8_t g_rx_frame[9];
static uint8_t g_rx_pos = 0;

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void lpuart4_rx_isr(void) {
    if (LPUART4_STAT & (LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF)) {
        LPUART4_STAT = LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF;
    }

    while (LPUART4_STAT & LPUART_STAT_RDRF) {
        uint8_t byte = (uint8_t)(LPUART4_DATA & 0xFFU);

        if (g_rx_pos == 0U) {
            if (byte == 0x59U) g_rx_frame[g_rx_pos++] = byte;
        } else if (g_rx_pos == 1U) {
            if (byte == 0x59U) g_rx_frame[g_rx_pos++] = byte;
            else g_rx_pos = (byte == 0x59U) ? 1U : 0U;
        } else {
            g_rx_frame[g_rx_pos++] = byte;
            if (g_rx_pos == 9U) {
                uint8_t sum = 0;
                for (int i = 0; i < 8; i++) sum = (uint8_t)(sum + g_rx_frame[i]);

                if (sum == g_rx_frame[8] && g_map_rb != 0) {
                    pose_snap_t p = g_pose_buf[g_pose_idx];
                    map_packet_t pkt;
                    pkt.magic          = 0x4D415031UL; // "MAP1"
                    pkt.timestamp_us   = sys_micros();
                    pkt.roll           = p.roll;
                    pkt.pitch          = p.pitch;
                    pkt.yaw            = p.yaw;
                    pkt.altitude_m     = p.alt;
                    pkt.lidar_dist_cm  = (uint16_t)(g_rx_frame[2] | ((uint16_t)g_rx_frame[3] << 8));
                    pkt.lidar_strength = (uint16_t)(g_rx_frame[4] | ((uint16_t)g_rx_frame[5] << 8));
                    pkt.flags          = 0x0001U;
                    pkt.crc16          = crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - 2U);
                    (void)map_ring_push(g_map_rb, &pkt);
                }
                g_rx_pos = 0U;
            }
        }
    }
    __asm__ volatile ("dsb" ::: "memory");
}

void lidar_uart_init(map_ringbuf_t *ringbuf) {
    g_map_rb = ringbuf;

    CCM_CSCDR1 = (CCM_CSCDR1 & ~(CCM_CSCDR1_UART_CLK_PODF(0x3F)))
                 | CCM_CSCDR1_UART_CLK_SEL;

    CCM_CCGR3 |= CCM_CCGR3_LPUART4(CCM_CCGR_ON);

    // Pin 7, Pin 8 
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_01 = 2U;
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_00 = 2U;
    IOMUXC_LPUART4_RX_SELECT_INPUT   = 2U;

    IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_01 = IOMUXC_PAD_PKE | IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3) | IOMUXC_PAD_SPEED(2);
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B1_00 = IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(2);

    LPUART4_GLOBAL = LPUART_GLOBAL_RST;
    LPUART4_GLOBAL = 0;

    LPUART4_BAUD = LPUART_BAUD_OSR(15) | LPUART_BAUD_SBR(13);
    LPUART4_FIFO = LPUART_FIFO_RXFE | LPUART_FIFO_TXFE;
    LPUART4_WATER = 0;

    attachInterruptVector(IRQ_LPUART4, lpuart4_rx_isr);
    NVIC_SET_PRIORITY(IRQ_LPUART4, 96); 
    NVIC_ENABLE_IRQ(IRQ_LPUART4);

    LPUART4_CTRL = LPUART_CTRL_RE | LPUART_CTRL_TE | LPUART_CTRL_RIE;
}

void lidar_update_pose(float roll, float pitch, float yaw, float altitude_m) {
    uint8_t next = (uint8_t)(g_pose_idx ^ 1U);
    g_pose_buf[next].roll  = roll;
    g_pose_buf[next].pitch = pitch;
    g_pose_buf[next].yaw   = yaw;
    g_pose_buf[next].alt   = altitude_m;
    __asm__ volatile ("dmb" ::: "memory");
    g_pose_idx = next;
}