
#include "filter_control.h"

/* 12-bit ADC maximum */
#define FILTER_ADC_MAX 4095U

/* Internal filter control state */
static uint32_t filter_duty_percent = 0U;

void Filter_Control_Init(void)
{
    filter_duty_percent = 0U;
}

void Filter_Control_Update(uint16_t adc_value)
{
    if (adc_value > FILTER_ADC_MAX)
    {
        adc_value = FILTER_ADC_MAX;
    }

    /* Convert ADC reading to 0-100% PWM duty */
    filter_duty_percent =
        ((uint32_t)adc_value * 100U) / FILTER_ADC_MAX;
}

uint32_t Filter_Control_GetDuty(void)
{
    return filter_duty_percent;
}
