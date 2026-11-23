#include "dshot_mixer.h"
#include "fc_config.h"
#include "sys_clock.h"
#include <imxrt.h>

typedef struct __attribute__((packed, aligned(32)))
{
    volatile uint32_t SADDR;
    volatile int16_t SOFF;
    volatile uint16_t ATTR;
    volatile uint32_t NBYTES;
    volatile int32_t SLAST;
    volatile uint32_t DADDR;
    volatile int16_t DOFF;
    volatile uint16_t CITER;
    volatile int32_t DLASTSGA;
    volatile uint16_t CSR;
    volatile uint16_t BITER;
} edma_tcd_t;

#define EDMA_TCD(ch) ((volatile edma_tcd_t *)(0x400E9000UL + ((uint32_t)(ch) * 32UL)))


static uint16_t __attribute__((aligned(32))) g_dshot_buf[4][DSHOT_FRAME_SLOTS];
static uint16_t __attribute__((aligned(32))) g_ldok_masks[4] = {
    FLEXPWM_MCTRL_LDOK(1U << 2),
    FLEXPWM_MCTRL_LDOK(1U << 0),
    FLEXPWM_MCTRL_LDOK(1U << 1),
    FLEXPWM_MCTRL_LDOK(1U << 2) 
};

static uint16_t dshot_encode_packet(uint16_t throttle_11bit, bool telemetry)
{
    uint16_t pkt = (uint16_t)((throttle_11bit << 1) | (telemetry ? 1U : 0U));
    uint16_t crc = (pkt ^ (pkt >> 4) ^ (pkt >> 8)) & 0x0FU;
    return (uint16_t)((pkt << 4) | crc);
}

static void dshot_fill_dma_slots(uint16_t *dst, uint16_t packet)
{
    for (int bit = 0; bit < 16; bit++)
    {
        dst[bit] = (packet & (1U << (15 - bit))) ? DSHOT_BIT1_TICKS : DSHOT_BIT0_TICKS;
    }
    dst[16] = 0U;
    dst[17] = 0U;
}

static void flexpwm_setup_sm(IMXRT_FLEXPWM_t *pwm, uint8_t sm)
{
    pwm->MCTRL &= ~FLEXPWM_MCTRL_RUN(1U << sm);
    pwm->MCTRL |= FLEXPWM_MCTRL_CLDOK(1U << sm);

    pwm->SM[sm].CTRL2 = FLEXPWM_SMCTRL2_INDEP | FLEXPWM_SMCTRL2_WAITEN | FLEXPWM_SMCTRL2_DBGEN;
    pwm->SM[sm].CTRL = FLEXPWM_SMCTRL_FULL | FLEXPWM_SMCTRL_PRSC(0); 
    pwm->SM[sm].INIT = 0;
    pwm->SM[sm].VAL0 = 0;
    pwm->SM[sm].VAL1 = DSHOT_PWM_PERIOD_TICKS - 1U;
    pwm->SM[sm].VAL2 = 0;
    pwm->SM[sm].VAL3 = 0; 

    pwm->SM[sm].OCTRL = 0;
    pwm->SM[sm].DISMAP[0] = 0; 
    pwm->SM[sm].DMAEN = FLEXPWM_SMDMAEN_VALDE;

    pwm->OUTEN |= FLEXPWM_OUTEN_PWMA_EN(1U << sm);
    pwm->MCTRL |= FLEXPWM_MCTRL_LDOK(1U << sm);
    pwm->MCTRL |= FLEXPWM_MCTRL_RUN(1U << sm);
}

static void setup_dshot_dma_pair(uint8_t val_ch, uint8_t ldok_ch, uint8_t dmamux_src,
                                 const uint16_t *src_buf, volatile uint16_t *val3_reg,
                                 const uint16_t *ldok_val, volatile uint16_t *mctrl_reg)
{
    volatile edma_tcd_t *t_ld = EDMA_TCD(ldok_ch);
    t_ld->SADDR = (uint32_t)ldok_val;
    t_ld->SOFF = 0;
    t_ld->ATTR = 0x0101;
    t_ld->NBYTES = 2U;
    t_ld->SLAST = 0;
    t_ld->DADDR = (uint32_t)mctrl_reg;
    t_ld->DOFF = 0;
    t_ld->CITER = 1U;
    t_ld->BITER = 1U;
    t_ld->DLASTSGA = 0;
    t_ld->CSR = 0;

    volatile edma_tcd_t *t_val = EDMA_TCD(val_ch);
    t_val->SADDR = (uint32_t)src_buf;
    t_val->SOFF = 2;
    t_val->ATTR = 0x0101; // 16-bit src & dst 
    t_val->NBYTES = 2U;
    t_val->SLAST = -(int32_t)(DSHOT_FRAME_SLOTS * 2U);
    t_val->DADDR = (uint32_t)val3_reg;
    t_val->DOFF = 0;
    t_val->CITER = DMA_TCD_CITER_ELINKYES_ELINK | DMA_TCD_CITER_ELINKYES_LINKCH(ldok_ch) | DSHOT_FRAME_SLOTS;
    t_val->BITER = t_val->CITER;
    t_val->DLASTSGA = 0;
    t_val->CSR = DMA_TCD_CSR_DREQ | DMA_TCD_CSR_MAJORELINK | DMA_TCD_CSR_MAJORLINKCH(ldok_ch);

    volatile uint32_t *mux = (volatile uint32_t *)(0x400EC000UL + (uint32_t)val_ch * 4UL);
    *mux = 0;
    *mux = DMAMUX_CHCFG_ENBL | DMAMUX_CHCFG_SOURCE(dmamux_src);
}

void dshot_mixer_init(void)
{
    CCM_CCGR4 |= CCM_CCGR4_PWM2(CCM_CCGR_ON) | CCM_CCGR4_PWM4(CCM_CCGR_ON);
    CCM_CCGR5 |= CCM_CCGR5_DMA(CCM_CCGR_ON);

    uint32_t pad = IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(3) | IOMUXC_PAD_SRE;
    IOMUXC_SW_MUX_CTL_PAD_GPIO_EMC_04 = 1U; /* Pin 2: FLEXPWM4_PWMA02 */
    IOMUXC_SW_MUX_CTL_PAD_GPIO_EMC_06 = 1U; /* Pin 4: FLEXPWM2_PWMA00 */
    IOMUXC_SW_MUX_CTL_PAD_GPIO_EMC_08 = 1U; /* Pin 5: FLEXPWM2_PWMA01 */
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_10 = 2U;  /* Pin 6: FLEXPWM2_PWMA02 */

    IOMUXC_SW_PAD_CTL_PAD_GPIO_EMC_04 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_EMC_06 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_EMC_08 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_10 = pad;

    sys_dcache_clean(g_ldok_masks, sizeof(g_ldok_masks));

    flexpwm_setup_sm(&IMXRT_FLEXPWM4, 2);
    flexpwm_setup_sm(&IMXRT_FLEXPWM2, 0);
    flexpwm_setup_sm(&IMXRT_FLEXPWM2, 1);
    flexpwm_setup_sm(&IMXRT_FLEXPWM2, 2);

    setup_dshot_dma_pair(4, 8, DMAMUX_SOURCE_FLEXPWM4_WRITE2,
                         g_dshot_buf[0], &IMXRT_FLEXPWM4.SM[2].VAL3,
                         &g_ldok_masks[0], &IMXRT_FLEXPWM4.MCTRL);
    setup_dshot_dma_pair(5, 9, DMAMUX_SOURCE_FLEXPWM2_WRITE0,
                         g_dshot_buf[1], &IMXRT_FLEXPWM2.SM[0].VAL3,
                         &g_ldok_masks[1], &IMXRT_FLEXPWM2.MCTRL);
    setup_dshot_dma_pair(6, 10, DMAMUX_SOURCE_FLEXPWM2_WRITE1,
                         g_dshot_buf[2], &IMXRT_FLEXPWM2.SM[1].VAL3,
                         &g_ldok_masks[2], &IMXRT_FLEXPWM2.MCTRL);
    setup_dshot_dma_pair(7, 11, DMAMUX_SOURCE_FLEXPWM2_WRITE2,
                         g_dshot_buf[3], &IMXRT_FLEXPWM2.SM[2].VAL3,
                         &g_ldok_masks[3], &IMXRT_FLEXPWM2.MCTRL);
}

void dshot_mixer_arm_sequence(void)
{
    // Send 0-throttle DShot frames 
    mixer_cmd_t zero = {0};
    for (int i = 0; i < 500; i++)
    {
        dshot_mixer_write(&zero, false);
        sys_delay_ms(1);
    }
}

void dshot_mixer_write(const mixer_cmd_t *cmd, bool armed)
{
    uint16_t raw_cmd[4] = {0, 0, 0, 0};

    if (armed)
    {
        /* Quad-X Motor Mixing Matrix:
           M1 (Front-Right, CCW): T - Roll + Pitch + Yaw
           M2 (Rear-Right,  CW ): T - Roll - Pitch - Yaw
           M3 (Front-Left,  CW ): T + Roll + Pitch - Yaw
           M4 (Rear-Left,   CCW): T + Roll - Pitch + Yaw */
        float m[4];
        m[0] = cmd->throttle - cmd->roll + cmd->pitch + cmd->yaw;
        m[1] = cmd->throttle - cmd->roll - cmd->pitch - cmd->yaw;
        m[2] = cmd->throttle + cmd->roll + cmd->pitch - cmd->yaw;
        m[3] = cmd->throttle + cmd->roll - cmd->pitch + cmd->yaw;

        float min_m = m[0], max_m = m[0];
        for (int i = 1; i < 4; i++)
        {
            if (m[i] < min_m)
                min_m = m[i];
            if (m[i] > max_m)
                max_m = m[i];
        }
        float range = max_m - min_m;
        if (range > 1.0f)
        {
            float inv = 1.0f / range;
            for (int i = 0; i < 4; i++)
                m[i] = (m[i] - min_m) * inv;
        }
        else if (max_m > 1.0f)
        {
            float shift = max_m - 1.0f;
            for (int i = 0; i < 4; i++)
                m[i] -= shift;
        }
        else if (min_m < 0.0f)
        {
            float shift = -min_m;
            for (int i = 0; i < 4; i++)
                m[i] += shift;
        }

        for (int i = 0; i < 4; i++)
        {
            if (m[i] < 0.0f)
                m[i] = 0.0f;
            if (m[i] > 1.0f)
                m[i] = 1.0f;
            raw_cmd[i] = (uint16_t)(DSHOT_MIN_THROTTLE + (uint16_t)(m[i] * (float)(DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE)));
        }
    }

    for (int i = 0; i < 4; i++)
    {
        uint16_t pkt = dshot_encode_packet(raw_cmd[i], false);
        dshot_fill_dma_slots(g_dshot_buf[i], pkt);
    }

    sys_dcache_clean(g_dshot_buf, sizeof(g_dshot_buf));

    // Simultaneously trigger all 4 DShot600 hardware bursts 
    DMA_SERQ = 4;
    DMA_SERQ = 5;
    DMA_SERQ = 6;
    DMA_SERQ = 7;
}