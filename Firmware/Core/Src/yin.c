#include "main.h"
#include "yin.h"
#include <stddef.h>
#include <math.h>

#define YIN_THRESHOLD 0.15f
#define YIN_MIN_FREQ  80.0f
#define YIN_MAX_FREQ  1320.0f
#define YIN_MAX_TAU   640
/* Validate low-register candidates only. Never force an E2 frequency. */
#define YIN_LOW_CHECK_MAX_HZ 130.0f
#define YIN_LOW_MIN_CORRELATION 0.80f

// debug tau value for testing
volatile int yin_detected_tau = 0;
volatile int yin_low_candidate_rejected = 0;
volatile float yin_debug_150 = 0.0f;

volatile uint32_t yin_diff_start = 0;
volatile uint32_t yin_diff_end = 0;
volatile uint32_t yin_diff_ms = 0;

static float yin_buffer[YIN_MAX_TAU +1];
static void (*yin_service_callback)(void) = NULL;

void YIN_SetServiceCallback(void (*callback)(void))
{
    yin_service_callback = callback;
}

/* Lightweight check of a low candidate against later samples in the SAME
 * capture. Upper notes keep the original search and immediate-return path.
 */
static float YIN_LowRegisterCorrelation(const float *samples,
                                        int start, int tau, int length)
{
    float sx = 0.0f, sy = 0.0f, sxx = 0.0f, syy = 0.0f, sxy = 0.0f;
    int count = 0;
    for (int i = 0; i < length; i += 4)
    {
        float x = samples[start + i];
        float y = samples[start + i + tau];
        sx += x; sy += y;
        sxx += x * x; syy += y * y; sxy += x * y;
        count++;
    }
    if (count < 2) return 0.0f;
    float vx = sxx - sx * sx / (float)count;
    float vy = syy - sy * sy / (float)count;
    if (vx <= 1e-6f || vy <= 1e-6f) return 0.0f;
    float score = (sxy - sx * sy / (float)count) / sqrtf(vx * vy);
    if (!isfinite(score) || score < 0.0f) return 0.0f;
    return score > 1.0f ? 1.0f : score;
}

float YIN_DetectPitch(const float *samples,
                      int sample_count,
                      float sample_rate)
{
    int min_tau = (int)(sample_rate / YIN_MAX_FREQ);
    int max_tau = (int)(sample_rate / YIN_MIN_FREQ);

    if (max_tau >= YIN_MAX_TAU)
        max_tau = YIN_MAX_TAU;

    if (max_tau > sample_count / 2)
        max_tau = sample_count / 2;


/* Step 1: Difference function */
int analysis_length = sample_count - max_tau;

/* Limit YIN calculation length to reduce processing time */
if (analysis_length > 256)
{
    analysis_length = 256;
}

/* Use the newest reference window; keep the same work per lag. */
int reference_start = sample_count - analysis_length;

/* Start timing the difference function */
yin_diff_start = HAL_GetTick();

for (int tau = 1; tau <= max_tau; tau++)
{
    if ((tau & 15) == 0 && yin_service_callback != NULL)
        yin_service_callback();
    yin_buffer[tau] = 0.0f;

    for (int i = 0; i < analysis_length; i +=4)
    {
        float delta = samples[reference_start + i] -
                      samples[reference_start + i - tau];

        yin_buffer[tau] += delta * delta;
    }
}

/* Stop timing the difference function */
yin_diff_end = HAL_GetTick();
yin_diff_ms = yin_diff_end - yin_diff_start;

    /* Step 2: Cumulative mean normalized difference */
    yin_buffer[0] = 1.0f;

    float running_sum = 0.0f;

    for (int tau = 1; tau <= max_tau; tau++)
    {
        running_sum += yin_buffer[tau];

        if (running_sum > 0.0f)
        {
            yin_buffer[tau] =
                yin_buffer[tau] * tau / running_sum;
        }
        else
        {
            yin_buffer[tau] = 1.0f;
        }
    }
    // debug: expected tau for 320Hz
    yin_debug_150 = yin_buffer[150];


/* Step 3: Find first suitable YIN minimum */
int best_tau = 0;
int low_candidate_failed = 0;

for (int tau = min_tau; tau <= max_tau; tau++)
{
    if (yin_buffer[tau] < YIN_THRESHOLD)
    {
        /*
         * Once we cross the threshold, move forward
         * until we reach the bottom of this minimum.
         */
        while ((tau < max_tau) &&
               (yin_buffer[tau + 1] < yin_buffer[tau]))
        {
            tau++;
        }

        float candidate_hz = sample_rate / (float)tau;
        if (candidate_hz <= YIN_LOW_CHECK_MAX_HZ)
        {
            int start = sample_count - analysis_length - tau;
            int shift = analysis_length / 2;
            if (shift > start) shift = start;
            float latest = YIN_LowRegisterCorrelation(
                samples, start, tau, analysis_length);
            float previous = YIN_LowRegisterCorrelation(
                samples, start - shift, tau, analysis_length);
            if (latest < YIN_LOW_MIN_CORRELATION ||
                previous < YIN_LOW_MIN_CORRELATION)
            {
                low_candidate_failed = 1;
                /* Skip this trough's rising side, then look for another. */
                while (tau < max_tau && yin_buffer[tau + 1] >= yin_buffer[tau])
                    tau++;
                continue;
            }
        }
        best_tau = tau;
        break;
    }
}


if (best_tau > 0)
{
    yin_low_candidate_rejected = 0;
    yin_detected_tau = best_tau;
    return sample_rate / (float)best_tau;
}

yin_detected_tau = 0;
if (low_candidate_failed) yin_low_candidate_rejected = 1;
/* Keep a rejected attack muted until a reliable pitch is found. */

/* No reliable pitch detected */
return 0.0f;
}