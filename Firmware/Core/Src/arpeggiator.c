
#include "arpeggiator.h"
#include <stddef.h>

#define ARPEG_REST INT8_MIN
#define ARPEG_ADC_MAX 4095U
/* At 120 BPM, 250 ms is an eighth note. */
#define ARPEG_SLOWEST_INTERVAL_US 250000U
#define ARPEG_INTERVAL_SPAN_US 187500U

/* Internal arpeggiator state */
static ArpegMode arpeg_mode = ARPEG_OFF;
static uint32_t arpeg_bpm = 60U;
static uint32_t arpeg_step_interval_ms = 1000U;

/* Sequence 1: Major chord */
static const int8_t arpeg_sequence_1[] =
{
    0, 4, 7, 12
};

/* Sequence 3: Keyboard melody */
static const int8_t arpeg_sequence_3[] =
{
    /* Measure 9 */
    7, 7, 3, 0, ARPEG_REST, 0, ARPEG_REST, 5,

    /* Measure 10 */
    ARPEG_REST, 5, ARPEG_REST, 5, 9, 9, 10, 12,

    /* Measure 11 */
    10, 10, 10, 5, ARPEG_REST, 3, ARPEG_REST, 7,

    /* Measure 12 */
    ARPEG_REST, 7, ARPEG_REST, 7, 5, 5, 7, 5
};

static const uint8_t arpeg_duration_3[] =
{
    1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1
};

/* Root rhythm: repeat only the detected root note. */
static const int8_t arpeg_root_sequence[] =
{
    0
};

_Static_assert(sizeof(arpeg_sequence_3) / sizeof(arpeg_sequence_3[0]) ==
               sizeof(arpeg_duration_3) / sizeof(arpeg_duration_3[0]),
               "Sequence 3 note and duration counts must match");

/* Playback state */
static uint8_t arpeg_step_index = 0U;
static uint32_t arpeg_last_step_tick = 0U;
static uint8_t arpeg_restart_pending = 0U;
static uint8_t arpeg_current_duration = 1U;

static uint8_t previous_seq1 = 0U;

void Arpeggiator_Init(void)
{
    arpeg_mode = ARPEG_OFF;
    arpeg_bpm = 60U;
    arpeg_step_interval_ms = 1000U;

    arpeg_step_index = 0U;
    arpeg_last_step_tick = 0U;
    arpeg_restart_pending = 0U;
    arpeg_current_duration = 1U;

    previous_seq1 = 0U;
}

void Arpeggiator_SetTempo(uint16_t adc_value)
{
    if (adc_value > ARPEG_ADC_MAX)
        adc_value = ARPEG_ADC_MAX;

    /* Preserve the original potentiometer mapping */
    uint32_t interval_us =
        ARPEG_SLOWEST_INTERVAL_US - ((uint32_t)adc_value * ARPEG_INTERVAL_SPAN_US)
        / ARPEG_ADC_MAX;

    arpeg_step_interval_ms =
        (interval_us + 500U) / 1000U;

    arpeg_bpm = 120U;
}

void Arpeggiator_UpdateButtons(uint8_t seq1_pressed)
{
    ArpegMode previous_mode = arpeg_mode;

    /* PE2 cycles through sequence 1, root rhythm, sequence 3, and off */
    if (seq1_pressed && !previous_seq1)
    {
        switch (arpeg_mode)
        {
            case ARPEG_OFF:
                arpeg_mode = ARPEG_SEQUENCE_1;
                break;

            case ARPEG_SEQUENCE_1:
                arpeg_mode = ARPEG_ROOT_RHYTHM;
                break;

            case ARPEG_ROOT_RHYTHM:
                arpeg_mode = ARPEG_SEQUENCE_3;
                break;

            case ARPEG_SEQUENCE_3:
                arpeg_mode = ARPEG_OFF;
                break;

            default:
                arpeg_mode = ARPEG_OFF;
                break;
        }
    }

    /* Restart whenever the mode changes */
    if (arpeg_mode != previous_mode)
    {
        arpeg_step_index = 0U;
        arpeg_last_step_tick = 0U;
        arpeg_current_duration = 1U;
        arpeg_restart_pending = 1U;
    }

    previous_seq1 = seq1_pressed;
}

uint32_t Arpeggiator_GetBPM(void)
{
    return arpeg_bpm;
}

uint32_t Arpeggiator_GetStepInterval(void)
{
    /* Actual duration of the currently playing note */
    return arpeg_step_interval_ms * arpeg_current_duration;
}

ArpegMode Arpeggiator_GetMode(void)
{
    return arpeg_mode;
}

uint8_t Arpeggiator_GetNextStep(uint32_t current_tick,
                               int8_t *semitone_offset)
{
    if (semitone_offset == NULL || arpeg_mode == ARPEG_OFF)
        return 0U;

    if (arpeg_restart_pending)
    {
        arpeg_restart_pending = 0U;
        arpeg_step_index = 0U;
    }
    else if ((uint32_t)(current_tick - arpeg_last_step_tick) <
             Arpeggiator_GetStepInterval())
    {
        return 0U;
    }

    const int8_t *sequence;
    const uint8_t *durations = NULL;
    uint8_t sequence_length;

    switch (arpeg_mode)
    {
        case ARPEG_SEQUENCE_1:

            sequence = arpeg_sequence_1;

            sequence_length =
                sizeof(arpeg_sequence_1) /
                sizeof(arpeg_sequence_1[0]);

            break;

        case ARPEG_SEQUENCE_3:

            sequence = arpeg_sequence_3;

            sequence_length =
                sizeof(arpeg_sequence_3) /
                sizeof(arpeg_sequence_3[0]);

            durations = arpeg_duration_3;

            break;

        case ARPEG_ROOT_RHYTHM:

            sequence = arpeg_root_sequence;

            sequence_length =
                sizeof(arpeg_root_sequence) /
                sizeof(arpeg_root_sequence[0]);

            break;

        default:
            return 0U;
    }

    /* Select the next note */
    *semitone_offset = sequence[arpeg_step_index];

    /* Select its duration */
    arpeg_current_duration = durations != NULL
        ? durations[arpeg_step_index] : 1U;

    arpeg_last_step_tick = current_tick;

    /* Advance and wrap around */
    arpeg_step_index =
        (arpeg_step_index + 1U) % sequence_length;

    return 1U;
}

void Arpeggiator_Restart(void)
{
    arpeg_restart_pending = 1U;
}
