/*
 * ir_array.c - 8-channel IR line sensor bar (GND, IR, D1-D8, VCC) on the STM32H7 (ADC1).
 * See ir_array.h for wiring and CubeMX settings.
 *
 * The ADC is read in polling mode, one channel at a time. That avoids the
 * H7 DMA pitfalls (DTCM not reachable by DMA1, D-cache coherency) and 8
 * conversions only take a few microseconds each.
 */
#include "ir_array.h"

#define IR_OVERSAMPLE   4      /* readings averaged per sensor in IR_Update() */
#define IR_CAL_SAMPLES  32     /* readings averaged per sensor during calibration */
#define IR_TIMEOUT_MS   2

/* D1 (left) .. D8 (right) */
static const uint32_t ir_channel[IR_COUNT] = {
    ADC_CHANNEL_10,  /* D1  PC0 */
    ADC_CHANNEL_12,  /* D2  PC2 (PC2_C) */
    ADC_CHANNEL_16,  /* D3  PA0 */
    ADC_CHANNEL_14,  /* D4  PA2 */
    ADC_CHANNEL_18,  /* D5  PA4 */
    ADC_CHANNEL_3,   /* D6  PA6 */
    ADC_CHANNEL_4,   /* D7  PC4 */
    ADC_CHANNEL_9,   /* D8  PB0 */
};

/* Sensor k sits (3.5 - k) pitches left of the bar centre */
#define IR_Y_MM(k)  ((3.5f - (float)(k)) * IR_PITCH_MM)

static ADC_HandleTypeDef *ir_adc;

/* Defaults until the calibration runs, from logs/ir_20261202_153832.csv:
 * the bar reads about 2500-3300 on white A4 and 3500-3900 on the dark blue
 * line (higher = darker). Normalising works either way round. */
static uint16_t ir_white[IR_COUNT] = { [0 ... IR_COUNT - 1] = 2900 };
static uint16_t ir_black[IR_COUNT] = { [0 ... IR_COUNT - 1] = 3800 };
static uint16_t ir_cal_white[IR_COUNT];
static bool ir_have_white;

/* sweep calibration: lowest / highest raw reading seen per sensor */
static uint16_t ir_sweep_lo[IR_COUNT], ir_sweep_hi[IR_COUNT];

/* hysteresis state, kept here so callers can pass a fresh IR_Data */
static uint8_t ir_mask;

static HAL_StatusTypeDef ir_read_channel(uint32_t channel, uint16_t *value)
{
    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel = channel;
    cfg.Rank = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;  /* module output is high impedance */
    cfg.SingleDiff = ADC_SINGLE_ENDED;
    cfg.OffsetNumber = ADC_OFFSET_NONE;
    cfg.Offset = 0;
    cfg.OffsetSignedSaturation = DISABLE;

    if (HAL_ADC_ConfigChannel(ir_adc, &cfg) != HAL_OK)
        return HAL_ERROR;
    if (HAL_ADC_Start(ir_adc) != HAL_OK)
        return HAL_ERROR;
    if (HAL_ADC_PollForConversion(ir_adc, IR_TIMEOUT_MS) != HAL_OK) {
        HAL_ADC_Stop(ir_adc);
        return HAL_TIMEOUT;
    }
    *value = (uint16_t)HAL_ADC_GetValue(ir_adc);
    return HAL_ADC_Stop(ir_adc);
}

static HAL_StatusTypeDef ir_read_all(uint16_t raw[IR_COUNT], uint32_t samples)
{
    uint32_t sum[IR_COUNT] = {0};

    for (uint32_t n = 0; n < samples; n++) {
        for (int k = 0; k < IR_COUNT; k++) {
            uint16_t v;
            HAL_StatusTypeDef st = ir_read_channel(ir_channel[k], &v);
            if (st != HAL_OK)
                return st;
            sum[k] += v;
        }
    }
    for (int k = 0; k < IR_COUNT; k++)
        raw[k] = (uint16_t)(sum[k] / samples);
    return HAL_OK;
}

HAL_StatusTypeDef IR_Init(ADC_HandleTypeDef *hadc)
{
    ir_adc = hadc;
    ir_have_white = false;
    return HAL_ADCEx_Calibration_Start(ir_adc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
}

HAL_StatusTypeDef IR_Update(IR_Data *out)
{
    HAL_StatusTypeDef st = ir_read_all(out->raw, IR_OVERSAMPLE);
    if (st != HAL_OK)
        return st;

    int32_t dark[IR_COUNT];
    int32_t dmin = IR_NORM_MAX, dmax = 0;
    int kmax = 0;
    bool lifted = true;

    for (int k = 0; k < IR_COUNT; k++) {
        int32_t w = ir_white[k], b = ir_black[k], r = out->raw[k];
        int32_t span = w - b;                          /* negative when black reads higher */
        int32_t norm = span != 0 ? (r - b) * IR_NORM_MAX / span : 0;
        if (norm < 0)
            norm = 0;
        if (norm > IR_NORM_MAX)
            norm = IR_NORM_MAX;
        out->norm[k] = (uint16_t)norm;

        dark[k] = IR_NORM_MAX - norm;
        if (dark[k] < dmin)
            dmin = dark[k];
        if (dark[k] > dmax) {
            dmax = dark[k];
            kmax = k;
        }
        if (r < IR_AIR_RAW)
            lifted = false;
    }

    out->lifted = lifted;
    if (lifted) {
        ir_mask = 0;
        out->black_mask = 0;
        out->line_found = false;
        return HAL_OK;                                 /* keep the last position */
    }

    /* whole bar dark (junction or a wide patch): every sensor is black */
    if (dmin > IR_DARK_ON) {
        ir_mask = (uint8_t)((1u << IR_COUNT) - 1);
        out->black_mask = ir_mask;
        out->line_found = true;
        out->position_mm = 0.0f;
        return HAL_OK;
    }

    /* relative darkness: subtract the lightest sensor to cancel height/tilt */
    for (int k = 0; k < IR_COUNT; k++) {
        int32_t c = dark[k] - dmin;
        bool was = (ir_mask >> k) & 1u;
        if (c > IR_DARK_ON || (was && c > IR_DARK_OFF))
            ir_mask |= (uint8_t)(1u << k);
        else
            ir_mask &= (uint8_t)~(1u << k);
    }
    out->black_mask = ir_mask;
    out->line_found = (dmax - dmin) > IR_MIN_CONTRAST && ir_mask != 0;

    /* sub-sensor position from the darkest sensor and its two neighbours only,
     * so the white background does not pull it towards the centre */
    if (out->line_found) {
        float weight_sum = 0.0f, pos_sum = 0.0f;
        for (int k = kmax - 1; k <= kmax + 1; k++) {
            if (k < 0 || k >= IR_COUNT)
                continue;
            float wgt = (float)(dark[k] - dmin);
            weight_sum += wgt;
            pos_sum += wgt * IR_Y_MM(k);
        }
        if (weight_sum > 0.0f)
            out->position_mm = pos_sum / weight_sum;
    }
    /* line lost: keep the last position so the caller knows which side it left */
    return HAL_OK;
}

HAL_StatusTypeDef IR_CalibrateWhite(void)
{
    HAL_StatusTypeDef st = ir_read_all(ir_cal_white, IR_CAL_SAMPLES);
    ir_have_white = (st == HAL_OK);
    return st;
}

HAL_StatusTypeDef IR_CalibrateBlack(void)
{
    uint16_t black[IR_COUNT];

    if (!ir_have_white)
        return HAL_ERROR;
    HAL_StatusTypeDef st = ir_read_all(black, IR_CAL_SAMPLES);
    if (st != HAL_OK)
        return st;

    for (int k = 0; k < IR_COUNT; k++) {
        int32_t span = (int32_t)ir_cal_white[k] - (int32_t)black[k];
        if (span < 0)
            span = -span;
        if (span < IR_MIN_SPAN)
            return HAL_ERROR;   /* bar not over the line, or a dead sensor */
    }
    IR_SetCalibration(ir_cal_white, black);
    ir_have_white = false;
    return HAL_OK;
}

void IR_SweepBegin(void)
{
    for (int k = 0; k < IR_COUNT; k++) {
        ir_sweep_lo[k] = 4095;
        ir_sweep_hi[k] = 0;
    }
}

HAL_StatusTypeDef IR_SweepStep(void)
{
    uint16_t raw[IR_COUNT];
    HAL_StatusTypeDef st = ir_read_all(raw, IR_OVERSAMPLE);
    if (st != HAL_OK)
        return st;

    bool lifted = true;
    for (int k = 0; k < IR_COUNT; k++)
        if (raw[k] < IR_AIR_RAW)
            lifted = false;
    if (lifted)
        return HAL_OK;                                 /* no floor: not a white or line reading */

    for (int k = 0; k < IR_COUNT; k++) {
        if (raw[k] < ir_sweep_lo[k])
            ir_sweep_lo[k] = raw[k];
        if (raw[k] > ir_sweep_hi[k])
            ir_sweep_hi[k] = raw[k];
    }
    return HAL_OK;
}

HAL_StatusTypeDef IR_SweepEnd(void)
{
    for (int k = 0; k < IR_COUNT; k++)
        if (ir_sweep_hi[k] < ir_sweep_lo[k] || ir_sweep_hi[k] - ir_sweep_lo[k] < IR_MIN_SPAN)
            return HAL_ERROR;   /* this sensor never crossed the line */

    /* the bar reads higher on the dark line, so the low end is white */
    IR_SetCalibration(ir_sweep_lo, ir_sweep_hi);
    return HAL_OK;
}

void IR_GetCalibration(uint16_t white[IR_COUNT], uint16_t black[IR_COUNT])
{
    for (int k = 0; k < IR_COUNT; k++) {
        white[k] = ir_white[k];
        black[k] = ir_black[k];
    }
}

void IR_SetCalibration(const uint16_t white[IR_COUNT], const uint16_t black[IR_COUNT])
{
    for (int k = 0; k < IR_COUNT; k++) {
        ir_white[k] = white[k];
        ir_black[k] = black[k];
    }
}
