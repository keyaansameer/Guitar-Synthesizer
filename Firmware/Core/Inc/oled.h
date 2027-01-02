#ifndef OLED_H
#define OLED_H

#include "main.h"

HAL_StatusTypeDef OLED_Init(void);
void OLED_Clear(void);
void OLED_DrawText(uint8_t x, uint8_t y, const char *text, uint8_t scale);
void OLED_DrawWaveform(const uint16_t *samples, uint16_t sample_count);
HAL_StatusTypeDef OLED_Update(void);
HAL_StatusTypeDef OLED_UpdateAsync(void);
void OLED_Service(void);
uint8_t OLED_IsBusy(void);
uint32_t OLED_GetErrorCount(void);

#endif
