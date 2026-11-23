#include "i2c_dma.h"
#include "fc_config.h"
#include "sys_clock.h"
#include <imxrt.h>
#include <math.h>
#include <stdint.h>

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
#define I2C_RX_DMA_CH 0U

#define MS5611_CMD_RESET 0x1EU
#define MS5611_CMD_PROM_BASE 0xA0U
#define MS5611_CMD_CONV_D1_4096 0x48U
#define MS5611_CMD_CONV_D2_2048 0x56U
#define MS5611_CMD_ADC_READ 0x00U

#define QMC_REG_DATA_X_LSB 0x00U
#define QMC_REG_CTRL1 0x09U
#define QMC_REG_SET_RESET 0x0BU

typedef struct
{
    uint16_t c[8]; 
    uint32_t d1_raw;
    uint32_t d2_raw;
    float p0_ground_pa;
} ms5611_state_t;

typedef enum
{
    I2C_JOB_IDLE = 0,
    I2C_JOB_MS5611_D1 = 1,
    I2C_JOB_MS5611_D2 = 2,
    I2C_JOB_MAG = 3
} i2c_job_t;

static ms5611_state_t g_ms;
static uint8_t __attribute__((aligned(32))) g_i2c_rx_buf[32];

static volatile i2c_job_t g_active_job = I2C_JOB_IDLE;
static volatile uint8_t g_baro_ready = 0;
static volatile uint8_t g_mag_ready = 0;
static baro_sample_t g_baro_latest;
static mag_sample_t g_mag_latest;

static void lpi2c1_clear_flags(void)
{
    LPI2C1_MSR = LPI2C_MSR_EPF | LPI2C_MSR_SDF | LPI2C_MSR_NDF | LPI2C_MSR_ALF | LPI2C_MSR_FEF | LPI2C_MSR_PLTF;
}

static bool lpi2c1_wait_idle(uint32_t timeout_us)
{
    uint32_t t0 = sys_micros();
    while (LPI2C1_MSR & LPI2C_MSR_MBF)
    {
        if ((uint32_t)(sys_micros() - t0) > timeout_us)
            return false;
    }
    return true;
}

static bool lpi2c1_send_byte_sync(uint8_t addr, uint8_t cmd)
{
    if (!lpi2c1_wait_idle(2000U))
        return false;
    lpi2c1_clear_flags();
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1);
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x00) | cmd;
    return lpi2c1_wait_idle(2000U) && ((LPI2C1_MSR & LPI2C_MSR_NDF) == 0U);
}

static bool lpi2c1_write_reg_sync(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (!lpi2c1_wait_idle(2000U))
        return false;
    lpi2c1_clear_flags();
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1);
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x00) | reg;
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x00) | val;
    return lpi2c1_wait_idle(2000U) && ((LPI2C1_MSR & LPI2C_MSR_NDF) == 0U);
}

static bool lpi2c1_read_raw_sync(uint8_t addr, uint8_t *dst, uint8_t len)
{
    if (!lpi2c1_wait_idle(2000U))
        return false;
    lpi2c1_clear_flags();
    LPI2C1_MDER = 0;

    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1) | 1U;
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x01) | (uint32_t)(len - 1U);

    uint32_t t0 = sys_micros();
    for (uint8_t i = 0; i < len; i++)
    {
        uint32_t r;
        do
        {
            if ((uint32_t)(sys_micros() - t0) > 5000U)
                return false;
            r = LPI2C1_MRDR;
        } while (r & LPI2C_MRDR_RXEMPTY);
        dst[i] = (uint8_t)(r & 0xFFU);
    }
    return lpi2c1_wait_idle(2000U) && ((LPI2C1_MSR & LPI2C_MSR_NDF) == 0U);
}

static bool ms5611_check_crc4(uint16_t prom[8])
{
    uint16_t n_rem = 0U;
    uint16_t crc_read = prom[7] & 0x000FU;
    uint16_t saved = prom[7];
    prom[7] &= 0xFF00U;

    for (uint8_t cnt = 0U; cnt < 16U; cnt++)
    {
        if (cnt & 1U)
        {
            n_rem ^= (uint16_t)(prom[cnt >> 1] & 0x00FFU);
        }
        else
        {
            n_rem ^= (uint16_t)(prom[cnt >> 1] >> 8);
        }
        for (uint8_t bit = 8U; bit > 0U; bit--)
        {
            if (n_rem & 0x8000U)
            {
                n_rem = (uint16_t)((n_rem << 1) ^ 0x3000U);
            }
            else
            {
                n_rem = (uint16_t)(n_rem << 1);
            }
        }
    }
    prom[7] = saved;
    return (((n_rem >> 12) & 0x000FU) == crc_read);
}

static void ms5611_compensate(baro_sample_t *out)
{
    int64_t dT = (int64_t)g_ms.d2_raw - ((int64_t)g_ms.c[5] << 8);
    int64_t TEMP = 2000LL + ((dT * (int64_t)g_ms.c[6]) >> 23);

    int64_t OFF = ((int64_t)g_ms.c[2] << 16) + (((int64_t)g_ms.c[4] * dT) >> 7);
    int64_t SENS = ((int64_t)g_ms.c[1] << 15) + (((int64_t)g_ms.c[3] * dT) >> 8);

    // second order temp compensation
    int64_t T2 = 0, OFF2 = 0, SENS2 = 0;
    if (TEMP < 2000LL)
    {
        int64_t dt_low = TEMP - 2000LL;
        int64_t dt_sq = dt_low * dt_low;
        T2 = (dT * dT) >> 31;
        OFF2 = (5LL * dt_sq) >> 1;
        SENS2 = (5LL * dt_sq) >> 2;
        if (TEMP < -1500LL)
        {
            int64_t dt_vlow = TEMP + 1500LL;
            int64_t v_sq = dt_vlow * dt_vlow;
            OFF2 += 7LL * v_sq;
            SENS2 += (11LL * v_sq) >> 1;
        }
    }
    TEMP -= T2;
    OFF -= OFF2;
    SENS -= SENS2;

    int32_t P_pa = (int32_t)(((((int64_t)g_ms.d1_raw * SENS) >> 21) - OFF) >> 15);

    out->pressure_pa = (float)P_pa;
    out->temp_c = (float)TEMP * 0.01f;
    if (g_ms.p0_ground_pa > 1000.0f)
    {
        out->altitude_m = 44330.0f * (1.0f - powf(out->pressure_pa / g_ms.p0_ground_pa, 0.19029495f));
    }
    else
    {
        out->altitude_m = 0.0f;
    }
    out->seq++;
}

static void i2c_dma_rx_isr(void)
{
    DMA_CINT = I2C_RX_DMA_CH;
    LPI2C1_MDER = 0;
    sys_dcache_invalidate(g_i2c_rx_buf, 32U);

    if (g_active_job == I2C_JOB_MS5611_D1)
    {
        uint32_t d1 = ((uint32_t)g_i2c_rx_buf[0] << 16) | ((uint32_t)g_i2c_rx_buf[1] << 8) | (uint32_t)g_i2c_rx_buf[2];
        if (d1 != 0U)
        {
            g_ms.d1_raw = d1;
            ms5611_compensate(&g_baro_latest);
            g_baro_ready = 1;
        }
    }
    else if (g_active_job == I2C_JOB_MS5611_D2)
    {
        uint32_t d2 = ((uint32_t)g_i2c_rx_buf[0] << 16) | ((uint32_t)g_i2c_rx_buf[1] << 8) | (uint32_t)g_i2c_rx_buf[2];
        if (d2 != 0U)
        {
            g_ms.d2_raw = d2;
        }
    }
    else if (g_active_job == I2C_JOB_MAG)
    {
        int16_t mx = (int16_t)((uint16_t)g_i2c_rx_buf[0] | ((uint16_t)g_i2c_rx_buf[1] << 8));
        int16_t my = (int16_t)((uint16_t)g_i2c_rx_buf[2] | ((uint16_t)g_i2c_rx_buf[3] << 8));
        int16_t mz = (int16_t)((uint16_t)g_i2c_rx_buf[4] | ((uint16_t)g_i2c_rx_buf[5] << 8));
        g_mag_latest.mx = (float)mx / 3000.0f;
        g_mag_latest.my = (float)my / 3000.0f;
        g_mag_latest.mz = (float)mz / 3000.0f;
        g_mag_latest.seq++;
        g_mag_ready = 1;
    }

    g_active_job = I2C_JOB_IDLE;
    __asm__ volatile("dsb" ::: "memory");
}

static void lpi2c1_kick_cmd_only(uint8_t addr, uint8_t cmd)
{
    if (g_active_job != I2C_JOB_IDLE)
        return;
    if (LPI2C1_MSR & LPI2C_MSR_MBF)
        return;

    lpi2c1_clear_flags();
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1);
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x00) | cmd;
}

static void lpi2c1_arm_rx_dma(uint8_t len)
{
    volatile edma_tcd_t *tcd = EDMA_TCD(I2C_RX_DMA_CH);
    tcd->SADDR = (uint32_t)&LPI2C1_MRDR;
    tcd->SOFF = 0;
    tcd->ATTR = 0x0000; 
    tcd->NBYTES = 1U;
    tcd->SLAST = 0;
    tcd->DADDR = (uint32_t)g_i2c_rx_buf;
    tcd->DOFF = 1;
    tcd->CITER = len;
    tcd->BITER = len;
    tcd->DLASTSGA = -(int32_t)len;
    tcd->CSR = DMA_TCD_CSR_INTMAJOR | DMA_TCD_CSR_DREQ;

    DMA_SERQ = I2C_RX_DMA_CH;
    LPI2C1_MDER = LPI2C_MDER_RDDE;
}

static void lpi2c1_kick_ms5611_dma_read(i2c_job_t job)
{
    if (g_active_job != I2C_JOB_IDLE)
        return;
    if (LPI2C1_MSR & LPI2C_MSR_MBF)
        return;

    g_active_job = job;
    lpi2c1_clear_flags();
    LPI2C1_MCR |= LPI2C_MCR_RRF | LPI2C_MCR_RTF;
    lpi2c1_arm_rx_dma(3U);

    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)MS5611_I2C_ADDR << 1) | 1U;
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x01) | 2U;
}

static void lpi2c1_kick_reg_dma_read(uint8_t addr, uint8_t reg, uint8_t len, i2c_job_t job)
{
    if (g_active_job != I2C_JOB_IDLE)
        return;
    if (LPI2C1_MSR & LPI2C_MSR_MBF)
        return;

    g_active_job = job;
    lpi2c1_clear_flags();
    LPI2C1_MCR |= LPI2C_MCR_RRF | LPI2C_MCR_RTF;
    lpi2c1_arm_rx_dma(len);

    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1);
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x00) | reg;
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x04) | ((uint32_t)addr << 1) | 1U;
    LPI2C1_MTDR = LPI2C_MTDR_CMD(0x01) | (uint32_t)(len - 1U);
}

bool i2c_dma_init(void)
{
    CCM_CSCDR2 = (CCM_CSCDR2 & ~(CCM_CSCDR2_LPI2C_CLK_PODF(0x3F))) | CCM_CSCDR2_LPI2C_CLK_SEL;
    CCM_CCGR2 |= CCM_CCGR2_LPI2C1(CCM_CCGR_ON);
    CCM_CCGR5 |= CCM_CCGR5_DMA(CCM_CCGR_ON);

    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_00 = 3U | 0x10U; // Pin 19 SCL 
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_01 = 3U | 0x10U; //  Pin 18 SDA 
    IOMUXC_LPI2C1_SCL_SELECT_INPUT = 1U;
    IOMUXC_LPI2C1_SDA_SELECT_INPUT = 1U;

    uint32_t pad = IOMUXC_PAD_ODE | IOMUXC_PAD_PKE | IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3) | IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(2);
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_00 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_01 = pad;

    LPI2C1_MCR = LPI2C_MCR_RST;
    LPI2C1_MCR = 0;

    LPI2C1_MCFGR1 = LPI2C_MCFGR1_AUTOSTOP | LPI2C_MCFGR1_PRESCALE(0);
    LPI2C1_MCFGR2 = LPI2C_MCFGR2_FILTSDA(2) | LPI2C_MCFGR2_FILTSCL(2);
    LPI2C1_MCCR0 = LPI2C_MCCR0_CLKLO(28) | LPI2C_MCCR0_CLKHI(24) | LPI2C_MCCR0_SETHOLD(14) | LPI2C_MCCR0_DATAVD(12);
    LPI2C1_MFCR = LPI2C_MFCR_RXWATER(0) | LPI2C_MFCR_TXWATER(0);
    LPI2C1_MCR = LPI2C_MCR_MEN;

    DMAMUX_CHCFG0 = 0;
    DMAMUX_CHCFG0 = DMAMUX_CHCFG_ENBL | DMAMUX_CHCFG_SOURCE(DMAMUX_SOURCE_LPI2C1);

    attachInterruptVector(IRQ_DMA_CH0, i2c_dma_rx_isr);
    NVIC_SET_PRIORITY(IRQ_DMA_CH0, 64);
    NVIC_ENABLE_IRQ(IRQ_DMA_CH0);

    if (!lpi2c1_send_byte_sync(MS5611_I2C_ADDR, MS5611_CMD_RESET))
    {
        return false;
    }
    sys_delay_ms(4);

    for (uint8_t i = 0; i < 8U; i++)
    {
        uint8_t b[2];
        if (!lpi2c1_send_byte_sync(MS5611_I2C_ADDR, (uint8_t)(MS5611_CMD_PROM_BASE + (i << 1))))
        {
            return false;
        }
        if (!lpi2c1_read_raw_sync(MS5611_I2C_ADDR, b, 2U))
        {
            return false;
        }
        g_ms.c[i] = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    }
    if (!ms5611_check_crc4(g_ms.c))
    {
        return false;
    }

    float p_sum = 0.0f;
    baro_sample_t tmp = {0};
    for (int i = 0; i < 10; i++)
    {
        uint8_t raw[3];
        lpi2c1_send_byte_sync(MS5611_I2C_ADDR, MS5611_CMD_CONV_D2_2048);
        sys_delay_ms(6);
        lpi2c1_send_byte_sync(MS5611_I2C_ADDR, MS5611_CMD_ADC_READ);
        lpi2c1_read_raw_sync(MS5611_I2C_ADDR, raw, 3U);
        g_ms.d2_raw = ((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | raw[2];

        lpi2c1_send_byte_sync(MS5611_I2C_ADDR, MS5611_CMD_CONV_D1_4096);
        sys_delay_ms(10);
        lpi2c1_send_byte_sync(MS5611_I2C_ADDR, MS5611_CMD_ADC_READ);
        lpi2c1_read_raw_sync(MS5611_I2C_ADDR, raw, 3U);
        g_ms.d1_raw = ((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | raw[2];

        ms5611_compensate(&tmp);
        p_sum += tmp.pressure_pa;
    }
    g_ms.p0_ground_pa = p_sum * 0.1f;

    // WIP NOT PRESENT
    //     /* ---------- Init QMC5883L Magnetometer ---------- */
    //     lpi2c1_write_reg_sync(QMC5883L_I2C_ADDR, QMC_REG_SET_RESET, 0x01U);
    //     if (!lpi2c1_write_reg_sync(QMC5883L_I2C_ADDR, QMC_REG_CTRL1, 0x15U)) {
    //         return false;
    //     }

    //     return true;
    // }

    void i2c_dma_service_1khz(uint32_t tick_ms)
    {
        uint32_t slot = tick_ms % I2C_STAGGER_PERIOD_MS;

        switch (slot)
        {
        case 0U: /* Start MS5611 D1 Pressure conversion (OSR=4096, max 9.04 ms) */
            lpi2c1_kick_cmd_only(MS5611_I2C_ADDR, MS5611_CMD_CONV_D1_4096);
            break;
        case 10U: /* Send MS5611 ADC Read (0x00) + STOP (Fig. 14) */
            lpi2c1_kick_cmd_only(MS5611_I2C_ADDR, MS5611_CMD_ADC_READ);
            break;
        case 11U: /* eDMA read 3 bytes of D1 -> compute compensated altitude at 50 Hz */
            lpi2c1_kick_ms5611_dma_read(I2C_JOB_MS5611_D1);
            break;
        case 12U: /* Start MS5611 D2 Temperature conversion (OSR=2048, max 4.54 ms) */
            lpi2c1_kick_cmd_only(MS5611_I2C_ADDR, MS5611_CMD_CONV_D2_2048);
            break;
        case 17U: /* Send MS5611 ADC Read (0x00) + STOP */
            lpi2c1_kick_cmd_only(MS5611_I2C_ADDR, MS5611_CMD_ADC_READ);
            break;
        case 18U: /* eDMA read 3 bytes of D2 -> refresh temperature compensation */
            lpi2c1_kick_ms5611_dma_read(I2C_JOB_MS5611_D2);
            break;
        // case 19U: /* eDMA read 6 bytes of Magnetometer (50 Hz, zero overlap with ADC conversions) */
        //     lpi2c1_kick_reg_dma_read(QMC5883L_I2C_ADDR, QMC_REG_DATA_X_LSB, 6U, I2C_JOB_MAG);
        //     break;
        default:
            break;
        }
    }

    bool i2c_dma_latch_baro(baro_sample_t * out)
    {
        if (!g_baro_ready)
            return false;
        __asm__ volatile("cpsid i" ::: "memory");
        *out = g_baro_latest;
        g_baro_ready = 0;
        __asm__ volatile("cpsie i" ::: "memory");
        return true;
    }

    bool i2c_dma_latch_mag(mag_sample_t * out)
    {
        if (!g_mag_ready)
            return false;
        __asm__ volatile("cpsid i" ::: "memory");
        *out = g_mag_latest;
        g_mag_ready = 0;
        __asm__ volatile("cpsie i" ::: "memory");
        return true;
    }