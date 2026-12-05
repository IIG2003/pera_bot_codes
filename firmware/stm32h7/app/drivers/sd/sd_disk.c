/*
 * PeraBots STM32H743 microSD (DevEBox on-board slot) — SDMMC1 + FatFs disk I/O.
 *
 *   Pins   : PC8..PC11 = D0..D3, PC12 = CK, PD2 = CMD (AF12)
 *   Clock  : SDMMC kernel = PLL2R = 100 MHz (PLL1Q is 480 MHz, above the 200 MHz SDMMC limit)
 *            card clock = 100 MHz / (2 * 4) = 12.5 MHz, 4-bit (falls back to 1-bit)
 *   Mode   : polling + SDMMC hardware flow control (no FIFO under/overrun, no DMA, so buffers may
 *            live in DTCM, which the SDMMC IDMA cannot reach, and no D-cache maintenance needed)
 *
 * Robustness: every wait is bounded and feeds IWDG1; no card / dead card fails fast with an error
 * code. Nothing here can hang the control loop or cause a watchdog reset loop.
 */
#include "sd_disk.h"

#include "stm32h7xx_hal.h"
#include "diskio.h"

SD_HandleTypeDef hsd1;

static volatile int     s_ready      = 0;
static volatile uint8_t s_bus_width  = 0;
static volatile int     s_last_error = 0;

static void feed_iwdg(void) { IWDG1->KR = 0xAAAAU; }

void HAL_SD_MspInit(SD_HandleTypeDef *hsd) {
    if (hsd->Instance != SDMMC1) return;

    RCC_PeriphCLKInitTypeDef pc = {0};
    pc.PeriphClockSelection = RCC_PERIPHCLK_SDMMC;
    pc.PLL2.PLL2M = 5;      /* 25 MHz HSE / 5 = 5 MHz */
    pc.PLL2.PLL2N = 80;     /* VCO 400 MHz */
    pc.PLL2.PLL2P = 2;
    pc.PLL2.PLL2Q = 2;
    pc.PLL2.PLL2R = 4;      /* 100 MHz -> SDMMC kernel */
    pc.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_2;
    pc.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
    pc.PLL2.PLL2FRACN = 0;
    pc.SdmmcClockSelection = RCC_SDMMCCLKSOURCE_PLL2;
    (void)HAL_RCCEx_PeriphCLKConfig(&pc);

    __HAL_RCC_SDMMC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF12_SDMMC1;
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11; /* D0..D3 */
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_12;                                         /* CK */
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_2;                                          /* CMD */
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &g);
}

void HAL_SD_MspDeInit(SD_HandleTypeDef *hsd) {
    if (hsd->Instance != SDMMC1) return;
    __HAL_RCC_SDMMC1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12);
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_2);
}

static int try_init(uint32_t bus_wide) {
    hsd1.Instance = SDMMC1;
    hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsd1.Init.BusWide = bus_wide;
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    hsd1.Init.ClockDiv = 4;
    feed_iwdg();
    const HAL_StatusTypeDef st = HAL_SD_Init(&hsd1);
    feed_iwdg();
    if (st != HAL_OK) {
        s_last_error = (int)hsd1.ErrorCode;
        (void)HAL_SD_DeInit(&hsd1);
        return 0;
    }
    return 1;
}

int sd_disk_init(void) {
    if (s_ready) {
        (void)HAL_SD_DeInit(&hsd1); /* Re-init after an error / card swap */
        s_ready = 0;
    }
    s_bus_width = 0;
    if (try_init(SDMMC_BUS_WIDE_4B)) s_bus_width = 4;
    else if (try_init(SDMMC_BUS_WIDE_1B)) s_bus_width = 1;
    s_ready = (s_bus_width != 0);
    return s_ready;
}

void sd_disk_deinit(void) {
    if (s_ready) (void)HAL_SD_DeInit(&hsd1);
    s_ready = 0;
}

int     sd_disk_ready(void)      { return s_ready; }
uint8_t sd_disk_bus_width(void)  { return s_bus_width; }
int     sd_disk_last_error(void) { return s_last_error; }

/* One CMD13 (~50 us): is the card still programming the last write? */
int sd_disk_busy(void) {
    return s_ready && HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER;
}

/* Card back in TRANSFER state (programming finished), bounded */
static int wait_ready(uint32_t timeout_ms) {
    const uint32_t t0 = HAL_GetTick();
    while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER) {
        feed_iwdg();
        if ((HAL_GetTick() - t0) > timeout_ms) return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------ FatFs disk I/O */
DSTATUS disk_status(BYTE pdrv) {
    return (pdrv == 0 && s_ready) ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv) {
    if (pdrv != 0) return STA_NOINIT;
    return sd_disk_init() ? 0 : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || !s_ready) return RES_NOTRDY;
    if (!wait_ready(750U)) return RES_ERROR;          /* Previous write still programming */
    feed_iwdg();
    if (HAL_SD_ReadBlocks(&hsd1, buff, sector, count, 500U) != HAL_OK) {
        s_last_error = (int)hsd1.ErrorCode;
        return RES_ERROR;
    }
    return wait_ready(500U) ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || !s_ready) return RES_NOTRDY;
    /* Wait for the PREVIOUS write's programming here, not after this one: the card's busy time
       (usually < 5 ms, flash garbage collection 80-250 ms) then overlaps the robot loop, and
       sdlog only starts a write when sd_disk_busy() says the card is idle. */
    if (!wait_ready(750U)) return RES_ERROR;
    feed_iwdg();
    if (HAL_SD_WriteBlocks(&hsd1, (uint8_t *)buff, sector, count, 500U) != HAL_OK) {
        s_last_error = (int)hsd1.ErrorCode;
        return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    if (pdrv != 0 || !s_ready) return RES_NOTRDY;
    HAL_SD_CardInfoTypeDef info;
    switch (cmd) {
        case CTRL_SYNC:        return wait_ready(750U) ? RES_OK : RES_ERROR;
        case GET_SECTOR_COUNT: HAL_SD_GetCardInfo(&hsd1, &info); *(DWORD *)buff = info.LogBlockNbr; return RES_OK;
        case GET_SECTOR_SIZE:  *(WORD *)buff = 512; return RES_OK;
        case GET_BLOCK_SIZE:   HAL_SD_GetCardInfo(&hsd1, &info); *(DWORD *)buff = info.LogBlockSize / 512U; return RES_OK;
        default:               return RES_PARERR;
    }
}
