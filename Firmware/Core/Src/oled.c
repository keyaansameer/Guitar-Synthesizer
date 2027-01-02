#include "oled.h"
#include "i2c.h"
#include <ctype.h>
#include <stdlib.h>

#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U
#define OLED_ADDRESS (0x3CU << 1)
#define OLED_TIMEOUT_MS 100U

/* Display-only thresholds in ADC peak-to-peak counts; tune on hardware. */
#define OLED_WAVE_HIDE_P2P 32U
#define OLED_WAVE_SHOW_P2P 48U
/* Prevent tiny signals from expanding to the full plot height. */
#define OLED_WAVE_MIN_SPAN 256U

static uint8_t framebuffer[OLED_WIDTH * OLED_HEIGHT / 8U];
static uint8_t transfer_frame[sizeof(framebuffer)];
static uint8_t transfer_packet[OLED_WIDTH + 1U];
static uint8_t transfer_step = 0U;
static uint8_t transfer_in_flight = 0U;
static uint8_t transfer_aborting = 0U;
static uint32_t transfer_started = 0U;
static uint8_t transfer_active = 0U;
static volatile uint8_t transfer_done = 0U;
static volatile uint8_t transfer_failed = 0U;
static uint32_t transfer_errors = 0U;

static const uint8_t font[64][5] =
{
    ['%'-' '] = {0x63, 0x13, 0x08, 0x64, 0x63},
    ['+'-' '] = {0x08, 0x08, 0x3E, 0x08, 0x08},
    ['-'-' '] = {0x08, 0x08, 0x08, 0x08, 0x08},
    ['.'-' '] = {0x00, 0x60, 0x60, 0x00, 0x00},
    [':'-' '] = {0x00, 0x36, 0x36, 0x00, 0x00},
    ['0'-' '] = {0x3E, 0x51, 0x49, 0x45, 0x3E},
    ['1'-' '] = {0x00, 0x42, 0x7F, 0x40, 0x00},
    ['2'-' '] = {0x42, 0x61, 0x51, 0x49, 0x46},
    ['3'-' '] = {0x21, 0x41, 0x45, 0x4B, 0x31},
    ['4'-' '] = {0x18, 0x14, 0x12, 0x7F, 0x10},
    ['5'-' '] = {0x27, 0x45, 0x45, 0x45, 0x39},
    ['6'-' '] = {0x3C, 0x4A, 0x49, 0x49, 0x30},
    ['7'-' '] = {0x01, 0x71, 0x09, 0x05, 0x03},
    ['8'-' '] = {0x36, 0x49, 0x49, 0x49, 0x36},
    ['9'-' '] = {0x06, 0x49, 0x49, 0x29, 0x1E},
    ['A'-' '] = {0x7E, 0x11, 0x11, 0x11, 0x7E},
    ['B'-' '] = {0x7F, 0x49, 0x49, 0x49, 0x36},
    ['C'-' '] = {0x3E, 0x41, 0x41, 0x41, 0x22},
    ['D'-' '] = {0x7F, 0x41, 0x41, 0x22, 0x1C},
    ['E'-' '] = {0x7F, 0x49, 0x49, 0x49, 0x41},
    ['F'-' '] = {0x7F, 0x09, 0x09, 0x09, 0x01},
    ['G'-' '] = {0x3E, 0x41, 0x49, 0x49, 0x7A},
    ['H'-' '] = {0x7F, 0x08, 0x08, 0x08, 0x7F},
    ['I'-' '] = {0x00, 0x41, 0x7F, 0x41, 0x00},
    ['J'-' '] = {0x20, 0x40, 0x41, 0x3F, 0x01},
    ['K'-' '] = {0x7F, 0x08, 0x14, 0x22, 0x41},
    ['L'-' '] = {0x7F, 0x40, 0x40, 0x40, 0x40},
    ['M'-' '] = {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    ['N'-' '] = {0x7F, 0x04, 0x08, 0x10, 0x7F},
    ['O'-' '] = {0x3E, 0x41, 0x41, 0x41, 0x3E},
    ['P'-' '] = {0x7F, 0x09, 0x09, 0x09, 0x06},
    ['Q'-' '] = {0x3E, 0x41, 0x51, 0x21, 0x5E},
    ['R'-' '] = {0x7F, 0x09, 0x19, 0x29, 0x46},
    ['S'-' '] = {0x46, 0x49, 0x49, 0x49, 0x31},
    ['T'-' '] = {0x01, 0x01, 0x7F, 0x01, 0x01},
    ['U'-' '] = {0x3F, 0x40, 0x40, 0x40, 0x3F},
    ['V'-' '] = {0x1F, 0x20, 0x40, 0x20, 0x1F},
    ['W'-' '] = {0x3F, 0x40, 0x38, 0x40, 0x3F},
    ['X'-' '] = {0x63, 0x14, 0x08, 0x14, 0x63},
    ['Y'-' '] = {0x07, 0x08, 0x70, 0x08, 0x07},
    ['Z'-' '] = {0x61, 0x51, 0x49, 0x45, 0x43},
    ['#'-' '] = {0x14, 0x7F, 0x14, 0x7F, 0x14},
    ['_'-' '] = {0x40, 0x40, 0x40, 0x40, 0x40}
};

static HAL_StatusTypeDef OLED_SendCommand(uint8_t command)
{
    uint8_t packet[2] = {0x00U, command};
    return HAL_I2C_Master_Transmit(
        &hi2c4, OLED_ADDRESS, packet, sizeof(packet), OLED_TIMEOUT_MS);
}

HAL_StatusTypeDef OLED_Init(void)
{
    static const uint8_t init_commands[] =
    {
        0xAEU, 0xD5U, 0x80U, 0xA8U, 0x3FU, 0xD3U, 0x00U, 0x40U,
        0x8DU, 0x14U, 0x20U, 0x02U, 0xA1U, 0xC8U, 0xDAU, 0x12U,
        0x81U, 0x7FU, 0xD9U, 0xF1U, 0xDBU, 0x40U, 0xA4U, 0xA6U,
        0xAFU
    };

    for (uint32_t i = 0U; i < sizeof(init_commands); i++)
    {
        HAL_StatusTypeDef status = OLED_SendCommand(init_commands[i]);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    OLED_Clear();
    return OLED_Update();
}

void OLED_Clear(void)
{
    for (uint32_t i = 0U; i < sizeof(framebuffer); i++)
    {
        framebuffer[i] = 0U;
    }
}

void OLED_DrawText(uint8_t x, uint8_t y, const char *text, uint8_t scale)
{
    if (text == NULL || scale == 0U || y >= OLED_HEIGHT)
    {
        return;
    }

    uint16_t cursor_x = x;
    while (*text != '\0' && cursor_x < OLED_WIDTH)
    {
        unsigned char character = (unsigned char)*text++;
        if (character >= 'a' && character <= 'z')
        {
            character = (unsigned char)toupper(character);
        }

        const uint8_t *glyph = NULL;
        if (character >= ' ' && character <= '_')
        {
            glyph = font[character - ' '];
        }

        for (uint8_t column = 0U; column < 5U; column++)
        {
            uint8_t column_bits =
                (glyph != NULL) ? glyph[column] : 0U;
            for (uint8_t row = 0U; row < 7U; row++)
            {
                if ((column_bits & (1U << row)) == 0U)
                {
                    continue;
                }

                for (uint8_t dx = 0U; dx < scale; dx++)
                {
                    for (uint8_t dy = 0U; dy < scale; dy++)
                    {
                        uint16_t pixel_x =
                            cursor_x + (uint16_t)column * scale + dx;
                        uint16_t pixel_y =
                            y + (uint16_t)row * scale + dy;
                        if (pixel_x < OLED_WIDTH &&
                            pixel_y < OLED_HEIGHT)
                        {
                            uint32_t index =
                                (pixel_y / 8U) * OLED_WIDTH + pixel_x;
                            framebuffer[index] |=
                                (uint8_t)(1U << (pixel_y % 8U));
                        }
                    }
                }
            }
        }

        cursor_x += (uint16_t)6U * scale;
    }
}

static void OLED_DrawPixel(uint16_t x, uint16_t y)
{
    if (x < OLED_WIDTH && y < OLED_HEIGHT)
    {
        uint32_t index = (y / 8U) * OLED_WIDTH + x;
        framebuffer[index] |= (uint8_t)(1U << (y % 8U));
    }
}

static void OLED_DrawLine(
    int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    int16_t dx = (int16_t)abs(x1 - x0);
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t dy = (int16_t)-abs(y1 - y0);
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t error = (int16_t)(dx + dy);

    while (1)
    {
        OLED_DrawPixel((uint16_t)x0, (uint16_t)y0);
        if (x0 == x1 && y0 == y1)
        {
            break;
        }

        int16_t doubled_error = (int16_t)(2 * error);
        if (doubled_error >= dy)
        {
            error = (int16_t)(error + dy);
            x0 = (int16_t)(x0 + sx);
        }
        if (doubled_error <= dx)
        {
            error = (int16_t)(error + dx);
            y0 = (int16_t)(y0 + sy);
        }
    }
}

void OLED_DrawWaveform(const uint16_t *samples, uint16_t sample_count)
{
    enum
    {
        plot_left = 2,
        plot_right = 125,
        plot_top = 12,
        plot_bottom = 63
    };

    if (samples == NULL || sample_count < 2U)
    {
        return;
    }

    uint16_t minimum = UINT16_MAX;
    uint16_t maximum = 0U;
    for (uint16_t i = 0U; i < sample_count; i++)
    {
        if (samples[i] < minimum)
        {
            minimum = samples[i];
        }
        if (samples[i] > maximum)
        {
            maximum = samples[i];
        }
    }

    for (uint16_t x = plot_left; x <= plot_right; x += 16U)
    {
        for (uint16_t y = plot_top; y <= plot_bottom; y += 4U)
        {
            OLED_DrawPixel(x, y);
        }
    }
    uint16_t center_y = (plot_top + plot_bottom) / 2U;
    for (uint16_t x = plot_left; x <= plot_right; x += 4U)
    {
        OLED_DrawPixel(x, center_y);
    }

    static uint8_t waveform_visible = 0U;
    uint32_t peak_to_peak = (uint32_t)maximum - minimum;

    if (waveform_visible)
    {
        if (peak_to_peak <= OLED_WAVE_HIDE_P2P)
        {
            waveform_visible = 0U;
        }
    }
    else if (peak_to_peak >= OLED_WAVE_SHOW_P2P)
    {
        waveform_visible = 1U;
    }

    if (!waveform_visible)
    {
        OLED_DrawLine(plot_left, (int16_t)center_y,
                      plot_right, (int16_t)center_y);
        return;
    }

    uint32_t display_span = peak_to_peak;
    if (display_span < OLED_WAVE_MIN_SPAN)
    {
        display_span = OLED_WAVE_MIN_SPAN;
    }
    int32_t display_minimum = (int32_t)minimum -
        (int32_t)((display_span - peak_to_peak) / 2U);

    uint16_t trigger = 0U;
    uint16_t first_crossing = UINT16_MAX;
    uint16_t period = 0U;
    if (maximum > minimum)
    {
        uint16_t threshold = minimum + (maximum - minimum) / 2U;
        for (uint16_t i = 1U; i < sample_count; i++)
        {
            if (samples[i - 1U] < threshold &&
                samples[i] >= threshold)
            {
                if (first_crossing == UINT16_MAX)
                {
                    first_crossing = i;
                    trigger = i;
                }
                else
                {
                    period = (uint16_t)(i - first_crossing);
                    break;
                }
            }
        }
    }

    uint32_t window = sample_count;
    if (period > 1U && ((uint32_t)period * 2U) <= sample_count)
    {
        window = (uint32_t)period * 2U;
    }

    int16_t previous_x = plot_left;
    uint32_t sample_index = trigger;
    uint16_t sample = samples[sample_index];
    int16_t previous_y = (maximum == minimum)
        ? (int16_t)center_y
        : (int16_t)(plot_bottom -
            ((uint32_t)((int32_t)sample - display_minimum) * (plot_bottom - plot_top)) /
            display_span);

    uint16_t plot_width = plot_right - plot_left;
    for (uint16_t x = 1U; x <= plot_width; x++)
    {
        sample_index =
            trigger + ((uint32_t)x * window) / plot_width;
        if (sample_index >= sample_count)
        {
            sample_index -= sample_count;
        }

        sample = samples[sample_index];
        int16_t y = (maximum == minimum)
            ? (int16_t)center_y
            : (int16_t)(plot_bottom -
                ((uint32_t)((int32_t)sample - display_minimum) *
                 (plot_bottom - plot_top)) /
                display_span);

        int16_t current_x = (int16_t)(plot_left + x);
        OLED_DrawLine(previous_x, previous_y, current_x, y);
        previous_x = current_x;
        previous_y = y;
    }
}

HAL_StatusTypeDef OLED_Update(void)
{
    if (transfer_active) return HAL_BUSY;
    uint8_t packet[OLED_WIDTH + 1U];
    packet[0] = 0x40U;

    for (uint8_t page = 0U; page < OLED_HEIGHT / 8U; page++)
    {
        HAL_StatusTypeDef status =
            OLED_SendCommand((uint8_t)(0xB0U | page));
        if (status != HAL_OK)
        {
            return status;
        }

        status = OLED_SendCommand(0x00U);
        if (status != HAL_OK)
        {
            return status;
        }

        status = OLED_SendCommand(0x10U);
        if (status != HAL_OK)
        {
            return status;
        }

        for (uint16_t column = 0U; column < OLED_WIDTH; column++)
        {
            packet[column + 1U] =
                framebuffer[(uint32_t)page * OLED_WIDTH + column];
        }

        status = HAL_I2C_Master_Transmit(
            &hi2c4, OLED_ADDRESS, packet, sizeof(packet), OLED_TIMEOUT_MS);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    return HAL_OK;
}


/* Initialization retains the blocking OLED_Update(). Runtime uses this API. */
uint8_t OLED_IsBusy(void) { return transfer_active; }
uint32_t OLED_GetErrorCount(void) { return transfer_errors; }

HAL_StatusTypeDef OLED_UpdateAsync(void)
{
    if (transfer_active) return HAL_BUSY;
    if (HAL_I2C_GetState(&hi2c4) != HAL_I2C_STATE_READY)
    {
        transfer_errors++;
        return HAL_BUSY;
    }
    for (uint32_t i = 0U; i < sizeof(framebuffer); i++)
        transfer_frame[i] = framebuffer[i];
    transfer_step = 0U;
    transfer_in_flight = 0U;
    transfer_aborting = 0U;
    transfer_done = 0U;
    transfer_failed = 0U;
    transfer_active = 1U;
    return HAL_OK;
}

void OLED_Service(void)
{
    if (!transfer_active) return;
    if (transfer_failed)
    {
        transfer_failed = 0U;
        transfer_active = 0U;
        transfer_in_flight = 0U;
        transfer_errors++;
        return;
    }
    if (transfer_in_flight)
    {
        if (!transfer_done)
        {
            if (!transfer_aborting &&
                (uint32_t)(HAL_GetTick() - transfer_started) >= 200U)
            {
                transfer_aborting = 1U;
                if (HAL_I2C_Master_Abort_IT(&hi2c4, OLED_ADDRESS) != HAL_OK)
                    transfer_failed = 1U;
            }
            return;
        }
        transfer_done = 0U;
        transfer_in_flight = 0U;
        if (++transfer_step >= (OLED_HEIGHT / 8U) * 4U)
        {
            transfer_active = 0U;
            return;
        }
    }
    if (HAL_I2C_GetState(&hi2c4) != HAL_I2C_STATE_READY) return;

    uint8_t page = transfer_step / 4U;
    uint8_t part = transfer_step % 4U;
    uint16_t length = 2U;
    transfer_packet[0] = 0x00U;
    if (part == 0U) transfer_packet[1] = (uint8_t)(0xB0U | page);
    else if (part == 1U) transfer_packet[1] = 0x00U;
    else if (part == 2U) transfer_packet[1] = 0x10U;
    else
    {
        transfer_packet[0] = 0x40U;
        for (uint16_t i = 0U; i < OLED_WIDTH; i++)
            transfer_packet[i + 1U] = transfer_frame[(uint32_t)page * OLED_WIDTH + i];
        length = OLED_WIDTH + 1U;
    }
    transfer_done = 0U;
    transfer_started = HAL_GetTick();
    if (HAL_I2C_Master_Transmit_IT(&hi2c4, OLED_ADDRESS,
                                  transfer_packet, length) == HAL_OK)
        transfer_in_flight = 1U;
    else
    {
        transfer_active = 0U;
        transfer_errors++;
    }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C4) transfer_done = 1U;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C4) transfer_failed = 1U;
}

void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C4) transfer_failed = 1U;
}
