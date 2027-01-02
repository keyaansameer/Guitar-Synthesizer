
#ifndef DAC_SWEEP_H
#define DAC_SWEEP_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* Existing DAC sweep configuration */
#define SWEEP_DAC_START           1800U
#define SWEEP_DAC_END             4095U

#define SWEEP_FINE_END            2100U
#define SWEEP_FINE_POINT_COUNT      50U
#define SWEEP_COARSE_START        2101U
#define SWEEP_COARSE_POINT_COUNT    50U

#define SWEEP_SETTLE_MS            300U
#define SWEEP_AVERAGE_COUNT          5U

/* Automatic calibration configuration */
#define SWEEP_TOTAL_POINTS \
    (SWEEP_FINE_POINT_COUNT + SWEEP_COARSE_POINT_COUNT)

#define SWEEP_POINT_TIMEOUT_MS    2000U
#define SWEEP_TOTAL_TIMEOUT_MS   90000U

/* Calibration point */
typedef struct
{
    uint32_t dac_value;
    float frequency_hz;
} VCO_CalibrationPoint;

/* Calibration status */
typedef enum
{
    CALIBRATION_IDLE = 0,
    CALIBRATION_RUNNING,
    CALIBRATION_COMPLETE,
    CALIBRATION_FAILED
} VCO_CalibrationStatus;

/* Existing sweep functions */
void DAC_Sweep_Init(
    DAC_HandleTypeDef *hdac,
    UART_HandleTypeDef *huart);

void DAC_Sweep_Process(
    const uint16_t *samples,
    uint32_t sample_count,
    float sample_rate_hz,
    uint32_t frame_number);

/* New automatic calibration functions */
VCO_CalibrationStatus DAC_Sweep_GetStatus(void);

uint32_t DAC_Sweep_GetPointCount(void);

uint8_t DAC_Sweep_FrequencyToDAC(
    float frequency_hz,
    uint32_t *dac_value);

void DAC_Sweep_CheckTimeout(void);

#endif
