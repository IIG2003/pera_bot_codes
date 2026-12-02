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
#define IR_MIN_SPAN     400    /* white-black raw span (12-bit counts) needed to accept a calibration */

/* Line detection works on darkness = IR_NORM_MAX - norm, after subtracting the
 * frame's lightest sensor, so height/tilt changes that move all 8 sensors
 * together do not look like a line. Hysteresis stops edge flicker. */
#define IR_DARK_ON      600    /* a sensor turns black above this relative darkness */
#define IR_DARK_OFF     400    /* ...and back to white below this */
#define IR_MIN_CONTRAST 250    /* darkest - lightest below this: no line in view */
#define IR_AIR_RAW      3950   /* every sensor above this raw value: bar lifted off the floor */

typedef struct {
    uint16_t raw[IR_COUNT];    /* averaged ADC counts, 0..4095 */
    uint16_t norm[IR_COUNT];   /* 0 = black .. 1000 = white, after calibration */
    uint8_t  black_mask;       /* bit k set: sensor D(k+1) sees the black line */
    bool     line_found;       /* at least one sensor is on the line */
    bool     lifted;           /* no floor under the bar: stop the motors */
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

/* Sweep calibration: call IR_SweepBegin(), then IR_SweepStep() every loop
 * while the bar is moved (or the robot spins) across the line so every sensor
 * sees both white and the line, then IR_SweepEnd(). Frames with the bar
 * lifted are ignored. IR_SweepEnd() returns HAL_ERROR and keeps the old
 * calibration when any sensor's span is below IR_MIN_SPAN. */
void IR_SweepBegin(void);
HAL_StatusTypeDef IR_SweepStep(void);
HAL_StatusTypeDef IR_SweepEnd(void);

/* Read or restore calibration, e.g. to keep it in flash between runs. */
void IR_GetCalibration(uint16_t white[IR_COUNT], uint16_t black[IR_COUNT]);
void IR_SetCalibration(const uint16_t white[IR_COUNT], const uint16_t black[IR_COUNT]);

#endif /* IR_ARRAY_H */
