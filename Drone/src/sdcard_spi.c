#include "sdcard_spi.h"
#include "fc_config.h"
#include "sys_clock.h"
#include <imxrt.h>
#include <string.h>

// SD CS on Pin 21 
#define SD_CS_LOW() (GPIO6_DR_CLEAR = (1UL << 27))
#define SD_CS_HIGH() (GPIO6_DR_SET = (1UL << 27))

static bool g_sd_ready = false;
static uint32_t g_next_lba = SD_LOG_START_SECTOR;
static uint8_t g_sector_buf[512];
static uint32_t g_sector_fill = 0;

static void lpspi3_set_div(uint32_t sckdiv)
{
    LPSPI3_CR = 0;
    LPSPI3_CCR = LPSPI_CCR_SCKDIV(sckdiv) | LPSPI_CCR_DBT(2) | LPSPI_CCR_PCSSCK(2) | LPSPI_CCR_SCKPCS(2);
    LPSPI3_CR = LPSPI_CR_MEN;
}

static void lpspi3_init(void)
{
    CCM_CCGR1 |= CCM_CCGR1_LPSPI3(CCM_CCGR_ON);

    // Pin 27 SCK1, Pin 26 MOSI1, Pin 1 MISO1
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_15 = 2U;
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_14 = 2U;
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_02 = 7U;

    IOMUXC_LPSPI3_SCK_SELECT_INPUT = 1U;
    IOMUXC_LPSPI3_SDO_SELECT_INPUT = 1U;
    IOMUXC_LPSPI3_SDI_SELECT_INPUT = 0U;

    uint32_t pad = IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(3) | IOMUXC_PAD_SRE;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_15 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_14 = pad;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_02 = pad | IOMUXC_PAD_PKE | IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3);

    // CS Pin 21 
    IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_11 = 5U;
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_11 = pad;
    GPIO6_GDIR |= (1UL << 27);
    SD_CS_HIGH();

    LPSPI3_CR = LPSPI_CR_RST | LPSPI_CR_RRF | LPSPI_CR_RTF;
    LPSPI3_CR = 0;
    LPSPI3_CFGR1 = LPSPI_CFGR1_MASTER | LPSPI_CFGR1_NOSTALL;
    LPSPI3_FCR = LPSPI_FCR_TXWATER(0) | LPSPI_FCR_RXWATER(0);

    LPSPI3_CCR = LPSPI_CCR_SCKDIV(255) | LPSPI_CCR_DBT(2);
    LPSPI3_CR = LPSPI_CR_MEN;
    LPSPI3_TCR = LPSPI_TCR_PRESCALE(1) | LPSPI_TCR_FRAMESZ(7);
}

static inline uint8_t sd_xfer(uint8_t tx)
{
    while ((LPSPI3_SR & LPSPI_SR_TDF) == 0U)
    {
    }
    LPSPI3_TDR = tx;
    while ((LPSPI3_SR & LPSPI_SR_RDF) == 0U)
    {
    }
    return (uint8_t)LPSPI3_RDR;
}

static bool sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t t0 = sys_micros();
    while (sd_xfer(0xFFU) != 0xFFU)
    {
        if ((uint32_t)(sys_micros() - t0) > (timeout_ms * 1000U))
            return false;
    }
    return true;
}

static uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    SD_CS_LOW();
    (void)sd_xfer(0xFFU);
    (void)sd_xfer(0x40U | cmd);
    (void)sd_xfer((uint8_t)(arg >> 24));
    (void)sd_xfer((uint8_t)(arg >> 16));
    (void)sd_xfer((uint8_t)(arg >> 8));
    (void)sd_xfer((uint8_t)(arg));
    (void)sd_xfer(crc);

    uint8_t r1 = 0xFFU;
    for (int i = 0; i < 16; i++)
    {
        r1 = sd_xfer(0xFFU);
        if ((r1 & 0x80U) == 0U)
            break;
    }
    return r1;
}

bool sdcard_init(void)
{
    lpspi3_init();
    sys_delay_ms(10);

    SD_CS_HIGH();
    for (int i = 0; i < 10; i++)
        (void)sd_xfer(0xFFU);

    uint8_t r1 = sd_send_cmd(0, 0, 0x95U);
    SD_CS_HIGH();
    (void)sd_xfer(0xFFU);
    if (r1 != 0x01U)
        return false;

    r1 = sd_send_cmd(8, 0x000001AAUL, 0x87U);
    uint8_t r7[4];
    for (int i = 0; i < 4; i++)
        r7[i] = sd_xfer(0xFFU);
    SD_CS_HIGH();
    (void)sd_xfer(0xFFU);
    if (r1 != 0x01U || r7[3] != 0xAAU)
        return false;

    uint32_t t0 = sys_micros();
    do
    {
        (void)sd_send_cmd(55, 0, 0x65U);
        SD_CS_HIGH();
        (void)sd_xfer(0xFFU);
        r1 = sd_send_cmd(41, 0x40000000UL, 0x77U);
        SD_CS_HIGH();
        (void)sd_xfer(0xFFU);
        if ((uint32_t)(sys_micros() - t0) > 1000000U)
            return false;
    } while (r1 != 0x00U);

    LPSPI3_TCR = LPSPI_TCR_PRESCALE(0) | LPSPI_TCR_FRAMESZ(7);
    lpspi3_set_div(5U);

    g_sd_ready = true;
    return true;
}

static bool sd_write_sector(uint32_t lba, const uint8_t *buf512)
{
    if (!g_sd_ready)
        return false;

    uint8_t r1 = sd_send_cmd(24, lba, 0xFFU);
    if (r1 != 0x00U)
    {
        SD_CS_HIGH();
        (void)sd_xfer(0xFFU);
        return false;
    }

    (void)sd_xfer(0xFFU);
    (void)sd_xfer(0xFEU);
    for (int i = 0; i < 512; i++)
    {
        (void)sd_xfer(buf512[i]);
    }
    (void)sd_xfer(0xFFU); // dummy 
    (void)sd_xfer(0xFFU);

    uint8_t resp = sd_xfer(0xFFU) & 0x1FU;
    bool ok = (resp == 0x05U) && sd_wait_ready(200U);

    SD_CS_HIGH();
    (void)sd_xfer(0xFFU);
    return ok;
}

void sdcard_service_logger(map_ringbuf_t *rb)
{
    if (!g_sd_ready)
        return;

    map_packet_t pkt;
    while (map_ring_pop(rb, &pkt))
    {
        memcpy(&g_sector_buf[g_sector_fill], &pkt, sizeof(pkt));
        g_sector_fill += sizeof(pkt);

        if (g_sector_fill >= 512U)
        {
            if (sd_write_sector(g_next_lba, g_sector_buf))
            {
                g_next_lba++;
            }
            g_sector_fill = 0U;
            break;
        }
    }
}