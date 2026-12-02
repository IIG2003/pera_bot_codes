/*
 * main.c - PeraBot STM32H743VIT6 firmware, IR line bar bring-up test.
 *
 * Runs from the 64 MHz HSI (no PLL yet), reads the 8 line sensors D1..D8 and
 * lights the board LED PE3 when a centre sensor (D4 or D5) sees black. Watch the global
 * `ir` in a debugger (Live Expressions) to see raw / norm / position.
 *
 * Start-up calibration: for IR_SWEEP_MS after reset the LED blinks slowly.
 * Slide the bar across the line a few times so every sensor sees white paper
 * and the line. If a sensor never crossed the line the LED flickers fast for
 * a second and the sweep starts again.
 */
#include "stm32h7xx_hal.h"
#include "ir_array.h"

ADC_HandleTypeDef hadc1;
volatile IR_Data ir;           /* volatile so the debugger always sees fresh values */
volatile uint32_t ir_errors;
volatile uint32_t ir_cal_tries; /* sweeps run until one was accepted */

#define IR_SWEEP_MS  5000

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_ADC1_Init();

    if (IR_Init(&hadc1) != HAL_OK)
        Error_Handler();

    for (;;) {
        ir_cal_tries++;
        IR_SweepBegin();
        uint32_t t0 = HAL_GetTick();
        while (HAL_GetTick() - t0 < IR_SWEEP_MS) {
            if (IR_SweepStep() != HAL_OK)
                ir_errors++;
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                              ((HAL_GetTick() - t0) / 250) & 1u ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_Delay(2);
        }
        if (IR_SweepEnd() == HAL_OK)
            break;
        for (int i = 0; i < 20; i++) {
            HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_3);
            HAL_Delay(50);
        }
    }

    while (1) {
        IR_Data d = ir;
        if (IR_Update(&d) == HAL_OK)
            ir = d;
        else
            ir_errors++;

        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3,
                          (!d.lifted && (d.black_mask & ((1u << 3) | (1u << 4))))
                              ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_Delay(2);
    }
}

/* HSI 64 MHz as the system clock (reset default). The ADC kernel clock comes
 * from per_ck = HSI 64 MHz, divided by 4 in the ADC. */
static void SystemClock_Config(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    }

    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC | RCC_PERIPHCLK_CKPER;
    pclk.CkperClockSelection = RCC_CLKPSOURCE_HSI;
    pclk.AdcClockSelection = RCC_ADCCLKSOURCE_CLKP;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK)
        Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* board LED */
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);
    g.Pin = GPIO_PIN_3;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &g);

    /* line sensors D1..D8: PC0 PC2 PA0 PA2 PA4 PA6 PC4 PB0 */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_6;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOC, &g);

    /* LQFP100 bonds only the PC2_C pad; join it to PC2 so ADC1_INP12 sees D2 */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE);
}

static void MX_ADC1_Init(void)
{
    ADC_MultiModeTypeDef multi = {0};

    __HAL_RCC_ADC12_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    hadc1.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
        Error_Handler();

    multi.Mode = ADC_MODE_INDEPENDENT;
    if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multi) != HAL_OK)
        Error_Handler();
}

/* Fast LED blink: something failed during start-up. */
void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_3);
        for (volatile uint32_t i = 0; i < 2000000; i++) {
        }
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void HardFault_Handler(void)
{
    Error_Handler();
}
