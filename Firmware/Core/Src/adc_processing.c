#include "adc_processing.h"

void ADC_Processing_ExtractGuitar(
    const uint16_t *adc_buffer,
    uint16_t *guitar_buffer,
    uint32_t sample_count
)
{
    if (adc_buffer == 0 || guitar_buffer == 0)
    {
        return;
    }

    for (uint32_t i = 0; i < sample_count; i++)
    {
        guitar_buffer[i] =
            adc_buffer[i * ADC_PROCESSING_CHANNELS];
    }
}

void ADC_Processing_ExtractGuitarHalf(
    const uint16_t *adc_half,
    uint16_t *guitar_buffer,
    uint32_t destination_offset
)
{
    if (adc_half == 0 || guitar_buffer == 0)
    {
        return;
    }

    ADC_Processing_ExtractGuitar(
        adc_half,
        &guitar_buffer[destination_offset],
        ADC_GUITAR_SAMPLE_COUNT / 2U
    );
}