#include "dac_sweep.h"
#include "main.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>

#define SWEEP_MIN_PEAK_TO_PEAK 32U
#define SWEEP_MAX_FREQUENCY_HZ 12000.0f

#define CALIBRATION_MIN_POINTS 80U
#define CALIBRATION_MIN_SPAN_HZ 500.0f
#define CALIBRATION_MAX_DAC_GAP 100U

static DAC_HandleTypeDef *sweep_dac;
static UART_HandleTypeDef *sweep_uart;

static uint32_t current_dac;
static uint32_t sweep_point;
static uint32_t settle_start;
static uint32_t last_diagnostic_tick;
static uint32_t last_frame_number;

static float frequency_sum;
static uint32_t frequency_count;

static uint8_t sweep_finished;
static uint8_t sweep_initialized;
/* Automatic VCO calibration data */
static VCO_CalibrationPoint calibration_table[SWEEP_TOTAL_POINTS];

static uint32_t calibration_point_count = 0U;

static VCO_CalibrationStatus calibration_status =
    CALIBRATION_IDLE;

static uint32_t calibration_start_tick = 0U;

static uint32_t Get_Sweep_DAC(uint32_t point)
{
    uint32_t intervals = SWEEP_FINE_POINT_COUNT - 1U;
    if (point < SWEEP_FINE_POINT_COUNT)
    {
        uint32_t span = SWEEP_FINE_END - SWEEP_DAC_START;
        return SWEEP_DAC_START +
            (span * point + intervals / 2U) / intervals;
    }

    point -= SWEEP_FINE_POINT_COUNT;
    intervals = SWEEP_COARSE_POINT_COUNT - 1U;
    uint32_t span = SWEEP_DAC_END - SWEEP_COARSE_START;
    return SWEEP_COARSE_START +
        (span * point + intervals / 2U) / intervals;
}

static void Set_Sweep_DAC(uint32_t value)
{
    if (HAL_DAC_SetValue(
            sweep_dac,
            DAC_CHANNEL_1,
            DAC_ALIGN_12B_R,
            value) != HAL_OK)
    {
        Error_Handler();
    }
}


static void Transmit_Sweep_Text(
    const char *text,
    uint16_t length)
{
    if (sweep_uart == NULL ||
        text == NULL ||
        length == 0U)
    {
        return;
    }

    /* UART diagnostics must not halt calibration */
    (void)HAL_UART_Transmit(
        sweep_uart,
        (uint8_t *)text,
        length,
        20U);
}


static uint8_t Estimate_Zero_Crossing_Frequency(
    const uint16_t *samples,
    uint32_t count,
    float sample_rate_hz,
    float *frequency_hz,
    uint32_t *peak_to_peak_out,
    uint32_t *crossings_out)
{
    if (peak_to_peak_out != NULL) *peak_to_peak_out = 0U;
    if (crossings_out != NULL) *crossings_out = 0U;
    if (samples == NULL || frequency_hz == NULL || count < 4U ||
        peak_to_peak_out == NULL || crossings_out == NULL ||
        !isfinite(sample_rate_hz) || sample_rate_hz <= 0.0f)
    {
        return 0U;
    }

    uint32_t sum = 0U;
    uint16_t minimum = UINT16_MAX;
    uint16_t maximum = 0U;
    for (uint32_t i = 0U; i < count; i++)
    {
        uint16_t sample = samples[i];
        sum += sample;
        if (sample < minimum) minimum = sample;
        if (sample > maximum) maximum = sample;
    }

    uint32_t peak_to_peak = (uint32_t)maximum - minimum;
    *peak_to_peak_out = peak_to_peak;
    if (peak_to_peak < SWEEP_MIN_PEAK_TO_PEAK)
    {
        return 0U;
    }

    float mean = (float)sum / (float)count;
    float hysteresis = (float)peak_to_peak * 0.05f;
    if (hysteresis < 2.0f) hysteresis = 2.0f;
    float rearm_level = mean - hysteresis;

    uint8_t armed = 0U;
    uint32_t crossing_count = 0U;
    float first_crossing = 0.0f;
    float last_crossing = 0.0f;

    for (uint32_t i = 1U; i < count; i++)
    {
        float current = (float)samples[i];
        float previous = (float)samples[i - 1U];

        if (current <= rearm_level)
        {
            armed = 1U;
        }
        else if (armed && previous < mean && current >= mean)
        {
            float fraction = (mean - previous) / (current - previous);
            float crossing = (float)(i - 1U) + fraction;
            if (crossing_count == 0U)
            {
                first_crossing = crossing;
            }
            last_crossing = crossing;
            crossing_count++;
            armed = 0U;
        }
    }

    *crossings_out = crossing_count;
    if (crossing_count < 2U || last_crossing <= first_crossing)
    {
        return 0U;
    }

    float cycles = (float)(crossing_count - 1U);
    float frequency = cycles * sample_rate_hz /
        (last_crossing - first_crossing);
    if (!isfinite(frequency) || frequency <= 0.0f ||
        frequency >= SWEEP_MAX_FREQUENCY_HZ)
    {
        return 0U;
    }

    *frequency_hz = frequency;
    return 1U;
}

void DAC_Sweep_Init(
    DAC_HandleTypeDef *hdac,
    UART_HandleTypeDef *huart)
{
    sweep_dac = hdac;
    sweep_uart = huart;

    sweep_point = 0U;
    current_dac = Get_Sweep_DAC(sweep_point);
    frequency_sum = 0.0f;
    frequency_count = 0U;
    last_frame_number = UINT32_MAX;

    sweep_finished = 0U;
    sweep_initialized = 1U;
    /* Reset automatic calibration state */
    calibration_point_count = 0U;
    calibration_status = CALIBRATION_RUNNING;
    calibration_start_tick = HAL_GetTick();

    Set_Sweep_DAC(current_dac);
    settle_start = HAL_GetTick();
    last_diagnostic_tick = settle_start;

    static const char header[] =
        "SWEEP_BEGIN\r\n"
        "DAC,Frequency_Hz\r\n";
    Transmit_Sweep_Text(header, (uint16_t)(sizeof(header) - 1U));
}

void DAC_Sweep_Process(
    const uint16_t *samples,
    uint32_t sample_count,
    float sample_rate_hz,
    uint32_t frame_number)
{
    if (!sweep_initialized || sweep_finished ||
        frame_number == last_frame_number)
    {
        return;
    }
    last_frame_number = frame_number;


/* Validate the configured sampling rate */
if (!isfinite(sample_rate_hz) ||
    sample_rate_hz <= 0.0f)
{
    return;
}

/* Calculate the duration of one complete ADC frame */
uint32_t frame_duration_ms =
    (uint32_t)ceilf(
        (1000.0f * (float)sample_count) /
        sample_rate_hz);

/* Allow settling plus one complete ADC frame */
if ((uint32_t)(HAL_GetTick() - settle_start) <
    (SWEEP_SETTLE_MS + frame_duration_ms))
{
    return;
}


    float frequency_hz;
    uint32_t peak_to_peak = 0U;
    uint32_t crossing_count = 0U;
    if (!Estimate_Zero_Crossing_Frequency(
            samples, sample_count, sample_rate_hz, &frequency_hz,
            &peak_to_peak, &crossing_count))
    {
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_diagnostic_tick) >= 1000U)
        {
            char message[80];
            int length = snprintf(
                message,
                sizeof(message),
                "SWEEP_WAIT,%lu,P2P=%lu,CROSSINGS=%lu\r\n",
                (unsigned long)current_dac,
                (unsigned long)peak_to_peak,
                (unsigned long)crossing_count);
            if (length <= 0 || length >= (int)sizeof(message))
            {
                Error_Handler();
            }
            Transmit_Sweep_Text(message, (uint16_t)length);
            last_diagnostic_tick = now;
        }
        return;
    }

    frequency_sum += frequency_hz;
    frequency_count++;
    if (frequency_count < SWEEP_AVERAGE_COUNT)
    {
        return;
    }

    float average = frequency_sum / (float)frequency_count;

    /* Store valid, increasing calibration points */
if (calibration_point_count < SWEEP_TOTAL_POINTS)
{
    if (calibration_point_count == 0U ||
        average > calibration_table[
            calibration_point_count - 1U].frequency_hz)
    {
        calibration_table[calibration_point_count].dac_value =
            current_dac;

        calibration_table[calibration_point_count].frequency_hz =
            average;

        calibration_point_count++;
    }
}
    uint32_t hundredths = (uint32_t)(average * 100.0f + 0.5f);
    char message[80];
    int length = snprintf(
        message,
        sizeof(message),
        "%lu,%lu.%02lu\r\n",
        (unsigned long)current_dac,
        (unsigned long)(hundredths / 100U),
        (unsigned long)(hundredths % 100U));

    if (length <= 0 || length >= (int)sizeof(message))
    {
        Error_Handler();
    }
    Transmit_Sweep_Text(message, (uint16_t)length);

    sweep_point++;
    if (sweep_point >=
        SWEEP_FINE_POINT_COUNT + SWEEP_COARSE_POINT_COUNT)
    {
       sweep_finished = 1U;



        /* Validate calibration quality and measured range */
        if (calibration_point_count >= CALIBRATION_MIN_POINTS &&
            (calibration_table[calibration_point_count - 1U].frequency_hz -
            calibration_table[0].frequency_hz) >= CALIBRATION_MIN_SPAN_HZ)
        {  
            calibration_status = CALIBRATION_COMPLETE;
        }
        else
        {
         calibration_status = CALIBRATION_FAILED;
     }




static const char footer[] = "SWEEP_END\r\n";
Transmit_Sweep_Text(
    footer,
    (uint16_t)(sizeof(footer) - 1U));

char summary[100];

int summary_length = snprintf(
    summary,
    sizeof(summary),
    "CALIBRATION_%s,POINTS=%lu\r\n",
    (calibration_status == CALIBRATION_COMPLETE)
        ? "COMPLETE" : "FAILED",
    (unsigned long)calibration_point_count);

if (summary_length > 0 &&
    summary_length < (int)sizeof(summary))
{
    Transmit_Sweep_Text(
        summary,
        (uint16_t)summary_length);
}

return;

    }

    current_dac = Get_Sweep_DAC(sweep_point);
    frequency_sum = 0.0f;
    frequency_count = 0U;
    Set_Sweep_DAC(current_dac);
    settle_start = HAL_GetTick();
    last_diagnostic_tick = settle_start;
}

/* Return the current calibration status */
VCO_CalibrationStatus DAC_Sweep_GetStatus(void)
{
    return calibration_status;
}

/* Return the number of accepted calibration points */
uint32_t DAC_Sweep_GetPointCount(void)
{
    return calibration_point_count;
}


/* Convert target frequency to a calibrated DAC value */
uint8_t DAC_Sweep_FrequencyToDAC(
    float frequency_hz,
    uint32_t *dac_value)
{
    /* Validate calibration and input */
    if (calibration_status != CALIBRATION_COMPLETE ||
        calibration_point_count < 2U ||
        dac_value == NULL ||
        !isfinite(frequency_hz))
    {
        return 0U;
    }

    /* Reject frequencies outside the calibrated range */
    if (frequency_hz < calibration_table[0].frequency_hz ||
        frequency_hz >
        calibration_table[
            calibration_point_count - 1U].frequency_hz)
    {
        return 0U;
    }

    /* Find the two surrounding calibration points */
    for (uint32_t i = 1U;
         i < calibration_point_count;
         i++)
    {
        if (frequency_hz <= calibration_table[i].frequency_hz)
        {
            float f1 = calibration_table[i - 1U].frequency_hz;
            float f2 = calibration_table[i].frequency_hz;

            float d1 = (float)calibration_table[i - 1U].dac_value;
            float d2 = (float)calibration_table[i].dac_value;

            /* Protect against invalid frequency intervals */
            if (f2 <= f1)
            {
                return 0U;
            }
           
            /* Reject excessive measurement gaps */
            if ((d2 - d1) > CALIBRATION_MAX_DAC_GAP)
            {
                return 0U;
            }

            /* Linear interpolation */
            float ratio = (frequency_hz - f1) / (f2 - f1);

            float result = d1 + ratio * (d2 - d1);

            /* Protect the 12-bit DAC range */
            if (result < 0.0f)
                result = 0.0f;

            if (result > 4095.0f)
                result = 4095.0f;

            *dac_value = (uint32_t)(result + 0.5f);

            return 1U;
        }
    }

    return 0U;
}


void DAC_Sweep_CheckTimeout(void)
{
    if (calibration_status != CALIBRATION_RUNNING)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    /* Check total calibration timeout */
    if ((uint32_t)(now - calibration_start_tick) >=
        SWEEP_TOTAL_TIMEOUT_MS)
    {
        calibration_status = CALIBRATION_FAILED;
        sweep_finished = 1U;

        static const char message[] =
            "CALIBRATION_FAILED,TOTAL_TIMEOUT\r\n";

        Transmit_Sweep_Text(
            message,
            (uint16_t)(sizeof(message) - 1U));

        return;
    }

    /* Check individual sweep point timeout */
    if ((uint32_t)(now - settle_start) >=
        SWEEP_POINT_TIMEOUT_MS)
    {
        calibration_status = CALIBRATION_FAILED;
        sweep_finished = 1U;

        static const char message[] =
            "CALIBRATION_FAILED,POINT_TIMEOUT\r\n";

        Transmit_Sweep_Text(
            message,
            (uint16_t)(sizeof(message) - 1U));
    }
}
