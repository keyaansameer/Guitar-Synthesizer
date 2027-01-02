#ifndef ARPEGGIATOR_H
#define ARPEGGIATOR_H

#include <stdint.h>
#define ARPEG_REST INT8_MIN

/* Arpeggiator operating modes */
typedef enum
{
    ARPEG_OFF = 0,
    ARPEG_SEQUENCE_1,
    ARPEG_ROOT_RHYTHM,
    ARPEG_SEQUENCE_3,
} ArpegMode;

/* Public functions */
void Arpeggiator_Init(void);
void Arpeggiator_SetTempo(uint16_t adc_value);
void Arpeggiator_UpdateButtons(uint8_t seq1_pressed);
void Arpeggiator_Restart(void);

uint32_t Arpeggiator_GetBPM(void);
uint32_t Arpeggiator_GetStepInterval(void);
ArpegMode Arpeggiator_GetMode(void);
uint8_t Arpeggiator_GetNextStep(uint32_t current_tick,
                               int8_t *semitone_offset);

#endif