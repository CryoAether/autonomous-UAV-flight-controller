#include "bmi323_spi.h"
#include "fc_config.h"
#include "sys_clock.h"
#include <imxrt.h>
#include <math.h>

// BMI323 register mappings
#define BMI323_REG_CHIP_ID      0x00U
#define BMI323_REG_ERR_REG      0x01U
#define BMI323_REG_STATUS       0x02U
#define BMI323_REG_ACC_DATA_X   0x03U
#define BMI323_REG_ACC_CONF     0x20U
#define BMI323_REG_GYR_CONF     0x21U
#define BMI323_REG_CMD          0x7EU

#define BMI323_ACC_CONF_VAL     0x70ACU
#define BMI323_GYR_CONF_VAL     0x70CCU

#define IMU_CS_LOW()            (GPIO7_DR_CLEAR = (1UL << 0))
#define IMU_CS_HIGH()           (GPIO7_DR_SET   = (1UL << 0))

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float z1, z2;
} biquad_t;

static biquad_t g_acc_lpf[3];
static biquad_t g_gyr_notch[3];
static biquad_t g_gyr_lpf[3];
static float    g_notch_center_hz = GYRO_NOTCH_INIT_HZ;

static inline void delay_cycles(uint32_t cycles) {
    uint32_t start = ARM_DWT_CYCCNT;
    while ((uint32_t)(ARM_DWT_CYCCNT - start) < cycles) {
        __asm__ volatile ("nop");
    }
}

static void biquad_init_lpf(biquad_t *f, float cutoff_hz, float fs_hz) {
    float omega = 6.28318530718f * cutoff_hz / fs_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float alpha = sn / 1.41421356237f;
    float a0_inv = 1.0f / (1.0f + alpha);

    f->b0 = ((1.0f - cs) * 0.5f) * a0_inv;
    f->b1 = (1.0f - cs) * a0_inv;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cs) * a0_inv;
    f->a2 = (1.0f - alpha) * a0_inv;
    f->z1 = 0.0f;
    f->z2 = 0.0f;
}

static void biquad_set_notch(biquad_t *f, float center_hz, float q, float fs_hz) {
    float omega = 6.28318530718f * center_hz / fs_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float alpha = sn / (2.0f * q);
    float a0_inv = 1.0f / (1.0f + alpha);

    f->b0 = 1.0f * a0_inv;
    f->b1 = (-2.0f * cs) * a0_inv;
    f->b2 = f->b0;
    f->a1 = f->b1;
    f->a2 = (1.0f - alpha) * a0_inv;
}

static inline float biquad_apply(biquad_t *f, float x) {
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

static void lpspi4_init(void) {
    CCM_CBCMR = (CCM_CBCMR & ~(CCM_CBCMR_LPSPI_PODF_MASK | CCM_CBCMR_LPSPI_CLK_SEL_MASK))
                | CCM_CBCMR_LPSPI_CLK_SEL(2)
                | CCM_CBCMR_LPSPI_PODF(3);

    CCM_CCGR1 |= CCM_CCGR1_LPSPI4(CCM_CCGR_ON);

    IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_03 = 3; // Pin 13 SCK
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_01 = 3; // Pin 12 MISO
    IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_02 = 3; // Pin 11 MOSI 
    IOMUXC_LPSPI4_SCK_SELECT_INPUT   = 0;
    IOMUXC_LPSPI4_SDI_SELECT_INPUT   = 0;
    IOMUXC_LPSPI4_SDO_SELECT_INPUT   = 0;

    uint32_t pad_cfg = IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(3) | IOMUXC_PAD_SRE;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_03 = pad_cfg;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_01 = pad_cfg;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_02 = pad_cfg;

    IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_00 = 5;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_00 = pad_cfg;
    GPIO7_GDIR |= (1UL << 0);
    IMU_CS_HIGH();

    LPSPI4_CR = LPSPI_CR_RST | LPSPI_CR_RRF | LPSPI_CR_RTF;
    LPSPI4_CR = 0;
    LPSPI4_CFGR1 = LPSPI_CFGR1_MASTER | LPSPI_CFGR1_NOSTALL;

    LPSPI4_CCR = LPSPI_CCR_SCKDIV(12) | LPSPI_CCR_DBT(2)
               | LPSPI_CCR_PCSSCK(2)  | LPSPI_CCR_SCKPCS(2);
    LPSPI4_FCR = LPSPI_FCR_TXWATER(0) | LPSPI_FCR_RXWATER(0);
    LPSPI4_CR  = LPSPI_CR_MEN;
    LPSPI4_TCR = LPSPI_TCR_FRAMESZ(7);
}

static inline uint8_t lpspi4_xfer8(uint8_t tx) {
    while ((LPSPI4_SR & LPSPI_SR_TDF) == 0U) {}
    LPSPI4_TDR = tx;
    while ((LPSPI4_SR & LPSPI_SR_RDF) == 0U) {}
    return (uint8_t)LPSPI4_RDR;
}

static inline void imu_cs_begin(void) {
    IMU_CS_LOW();
    delay_cycles(60U); 
}

static inline void imu_cs_end(uint32_t post_idle_us) {
    while (LPSPI4_SR & LPSPI_SR_MBF) {}
    delay_cycles(60U);
    IMU_CS_HIGH();
    if (post_idle_us > 0U) {
        sys_delay_us(post_idle_us); 
    }
}

static uint16_t bmi323_read_reg16(uint8_t reg, uint32_t idle_us) {
    imu_cs_begin();
    (void)lpspi4_xfer8(reg | 0x80U);
    (void)lpspi4_xfer8(0x00U); // spi dummy bit
    uint8_t lsb = lpspi4_xfer8(0x00U);
    uint8_t msb = lpspi4_xfer8(0x00U);
    imu_cs_end(idle_us);
    return (uint16_t)(((uint16_t)msb << 8) | lsb);
}

static void bmi323_write_reg16(uint8_t reg, uint16_t val, uint32_t idle_us) {
    imu_cs_begin();
    (void)lpspi4_xfer8(reg & 0x7FU);
    (void)lpspi4_xfer8((uint8_t)(val & 0xFFU));
    (void)lpspi4_xfer8((uint8_t)(val >> 8));
    imu_cs_end(idle_us);
}

bool bmi323_init(void) {
    lpspi4_init();
    sys_delay_ms(5); 

    (void)bmi323_read_reg16(BMI323_REG_CHIP_ID, 500U);

    bmi323_write_reg16(BMI323_REG_CMD, 0xDEAFU, 0U);
    sys_delay_ms(5); 

    (void)bmi323_read_reg16(BMI323_REG_CHIP_ID, 500U);

    uint16_t chip_id = bmi323_read_reg16(BMI323_REG_CHIP_ID, 460U) & 0x00FFU;
    if (chip_id != BMI323_CHIP_ID_EXPECTED) {
        return false;
    }

    uint16_t err = bmi323_read_reg16(BMI323_REG_ERR_REG, 460U);
    if (err & 0x0001U) {
        return false;
    }
    uint16_t status = bmi323_read_reg16(BMI323_REG_STATUS, 460U);
    if ((status & 0x0001U) == 0U) {
        return false;
    }

    bmi323_write_reg16(BMI323_REG_ACC_CONF, BMI323_ACC_CONF_VAL, 460U);
    bmi323_write_reg16(BMI323_REG_GYR_CONF, BMI323_GYR_CONF_VAL, 460U);

    sys_delay_ms(40);

    err = bmi323_read_reg16(BMI323_REG_ERR_REG, 4U);
    uint16_t acc_rb = bmi323_read_reg16(BMI323_REG_ACC_CONF, 4U);
    uint16_t gyr_rb = bmi323_read_reg16(BMI323_REG_GYR_CONF, 4U);
    if ((err & 0x0061U) || (acc_rb != BMI323_ACC_CONF_VAL) || (gyr_rb != BMI323_GYR_CONF_VAL)) {
        return false;
    }

    uint32_t t0 = sys_micros();
    while (1) {
        uint16_t st = bmi323_read_reg16(BMI323_REG_STATUS, 4U);
        if ((st & 0x00C0U) == 0x00C0U) break;
        if ((uint32_t)(sys_micros() - t0) > 50000U) return false;
    }

    // Init software filter cascade 
    for (int i = 0; i < 3; i++) {
        biquad_init_lpf(&g_acc_lpf[i], ACCEL_LPF_HZ, (float)FC_LOOP_HZ);
        biquad_set_notch(&g_gyr_notch[i], GYRO_NOTCH_INIT_HZ, GYRO_NOTCH_Q, (float)FC_LOOP_HZ);
        g_gyr_notch[i].z1 = 0.0f;
        g_gyr_notch[i].z2 = 0.0f;
        biquad_init_lpf(&g_gyr_lpf[i], GYRO_SOFT_LPF_HZ, (float)FC_LOOP_HZ);
    }

    return true;
}

void bmi323_read_and_filter(imu_sample_t *out, float current_throttle) {
    uint8_t raw[12];

    // Burst read 6 words 
    imu_cs_begin();
    (void)lpspi4_xfer8(BMI323_REG_ACC_DATA_X | 0x80U);
    (void)lpspi4_xfer8(0x00U); // spi dummy byte
    for (int i = 0; i < 12; i++) {
        raw[i] = lpspi4_xfer8(0x00U);
    }
    imu_cs_end(0U); 

    int16_t ax_i = (int16_t)((uint16_t)raw[0]  | ((uint16_t)raw[1]  << 8));
    int16_t ay_i = (int16_t)((uint16_t)raw[2]  | ((uint16_t)raw[3]  << 8));
    int16_t az_i = (int16_t)((uint16_t)raw[4]  | ((uint16_t)raw[5]  << 8));
    int16_t gx_i = (int16_t)((uint16_t)raw[6]  | ((uint16_t)raw[7]  << 8));
    int16_t gy_i = (int16_t)((uint16_t)raw[8]  | ((uint16_t)raw[9]  << 8));
    int16_t gz_i = (int16_t)((uint16_t)raw[10] | ((uint16_t)raw[11] << 8));

    float ax_raw = (float)ax_i * BMI323_ACC_SCALE_MPS2;
    float ay_raw = (float)ay_i * BMI323_ACC_SCALE_MPS2;
    float az_raw = (float)az_i * BMI323_ACC_SCALE_MPS2;

    float gx_raw = (float)gx_i * BMI323_GYR_SCALE_RADS;
    float gy_raw = (float)gy_i * BMI323_GYR_SCALE_RADS;
    float gz_raw = (float)gz_i * BMI323_GYR_SCALE_RADS;

    float target_hz = GYRO_NOTCH_MIN_HZ + (GYRO_NOTCH_MAX_HZ - GYRO_NOTCH_MIN_HZ) * current_throttle;
    if (target_hz < GYRO_NOTCH_MIN_HZ) target_hz = GYRO_NOTCH_MIN_HZ;
    if (target_hz > GYRO_NOTCH_MAX_HZ) target_hz = GYRO_NOTCH_MAX_HZ;

    g_notch_center_hz += 0.05f * (target_hz - g_notch_center_hz);
    for (int i = 0; i < 3; i++) {
        biquad_set_notch(&g_gyr_notch[i], g_notch_center_hz, GYRO_NOTCH_Q, (float)FC_LOOP_HZ);
    }

    out->ax = biquad_apply(&g_acc_lpf[0], ax_raw);
    out->ay = biquad_apply(&g_acc_lpf[1], ay_raw);
    out->az = biquad_apply(&g_acc_lpf[2], az_raw);

    out->gx = biquad_apply(&g_gyr_lpf[0], biquad_apply(&g_gyr_notch[0], gx_raw));
    out->gy = biquad_apply(&g_gyr_lpf[1], biquad_apply(&g_gyr_notch[1], gy_raw));
    out->gz = biquad_apply(&g_gyr_lpf[2], biquad_apply(&g_gyr_notch[2], gz_raw));
}