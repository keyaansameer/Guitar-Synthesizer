#ifndef ADC_PROCESSING_H
#define ADC_PROCESSING_H

#include <stdint.h>

#define ADC_PROCESSING_CHANNELS 6U
#define ADC_GUITAR_SAMPLE_COUNT 2048U

void ADC_Processing_ExtractGuitar(
    const uint16_t *adc_buffer,
    uint16_t *guitar_buffer,
    uint32_t sample_count
);

void ADC_Processing_ExtractGuitarHalf(
    const uint16_t *adc_half,
    uint16_t *guitar_buffer,
    uint32_t destination_offset
);

#endif