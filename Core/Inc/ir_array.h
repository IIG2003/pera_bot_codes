/*
 * ir_array.h - 8-channel IR line sensor bar (GND, IR, D1-D8, VCC) on the STM32H7 (ADC1).
 *
 * Wiring: 8-channel bar with pins GND, IR, D1..D8, VCC
 *   D1 (robot's left) PC0  ADC1_INP10      D5  PA4  ADC1_INP18
 *   D2                PC2  ADC1_INP12 *    D6  PA6  ADC1_INP3
 *   D3                PA0  ADC1_INP16      D7  PC4  ADC1_INP4
 *   D4                PA2  ADC1_INP14      D8  PB0  ADC1_INP9   (robot's right)
 *   VCC = 3.3 V, GND common, IR (LED enable) open or tied to 3.3 V.
 *   * PC2 is the PC2_C pad on LQFP100: main.c closes the PC2 analog switch.
 *
 * CubeMX settings for ADC1 (the driver selects the channel itself):
 *   - IN3, IN4, IN9, IN10, IN12, IN14, IN16, IN18: "Single-ended"
 *   - Clock prescaler: Asynchronous clock mode divided by 4
 *   - Resolution: 12 bit, Scan conversion: Disabled,
 *     Continuous conversion: Disabled, Conversion data: Regular, DR
 *   - RCC > ADC clock mux: PLL2P or CLKP (keep the ADC clock <= 36 MHz)
 *   - Do not enable DMA for ADC1.
 */
#ifndef IR_ARRAY_H
#define IR_ARRAY_H

#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define IR_COUNT        8
#define IR_PITCH_MM     9.525f /* sensor spacing: measure your bar and set this */
#define IR_NORM_MAX     1000   /* normalised reflectance: 0 = black, 1000 = white */
#define IR_BLACK_LEVEL  450    /* below this a sensor sees the line (sim LS_BLACK = 0.45) */
#define IR_MIN_SPAN     300    /* white-black raw span (12-bit counts) needed to accept a calibration */

typedef struct {
    uint16_t raw[IR_COUNT];    /* averaged ADC counts, 0..4095 */
    uint16_t norm[IR_COUNT];   /* 0 = black .. 1000 = white, after calibration */
    uint8_t  black_mask;       /* bit k set: sensor D(k+1) sees the black line */
    bool     line_found;       /* at least one sensor is on the line */
    float    position_mm;      /* line offset from the bar centre, + = left, +-3.5 pitches */
} IR_Data;

/* Call once after MX_ADC1_Init(). Runs the ADC offset calibration. */
HAL_StatusTypeDef IR_Init(ADC_HandleTypeDef *hadc);

/* Reads all 8 sensors and updates *out. About 0.2 ms; call at 500 Hz - 1 kHz. */
HAL_StatusTypeDef IR_Update(IR_Data *out);

/* Built-in calibration (rulebook 5.3): put the whole bar over white, call
 * IR_CalibrateWhite(); put it over black, call IR_CalibrateBlack(). Both
 * average 32 readings per sensor. IR_CalibrateBlack() returns HAL_ERROR and
 * keeps the old values when any sensor's white-black span is too small. */
HAL_StatusTypeDef IR_CalibrateWhite(void);
HAL_StatusTypeDef IR_CalibrateBlack(void);

/* Read or restore calibration, e.g. to keep it in flash between runs. */
void IR_GetCalibration(uint16_t white[IR_COUNT], uint16_t black[IR_COUNT]);
void IR_SetCalibration(const uint16_t white[IR_COUNT], const uint16_t black[IR_COUNT]);

#endif /* IR_ARRAY_H */
