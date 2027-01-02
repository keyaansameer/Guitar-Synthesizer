
#ifndef FILTER_CONTROL_H
#define FILTER_CONTROL_H

#include <stdint.h>

/* Initialize filter cutoff control */
void Filter_Control_Init(void);

/* Convert ADC potentiometer reading to PWM duty cycle */
void Filter_Control_Update(uint16_t adc_value);

/* Return calculated PWM duty percentage */
uint32_t Filter_Control_GetDuty(void);

#endif
