/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc_processing.h"
#include <stdio.h>
#include "yin.h"
#include "note_detection.h"
#include "arpeggiator.h"
#include "filter_control.h"
#include "oled.h"
#include <math.h>
#include "dac_sweep.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VCA_MAX_AMPLITUDE 462U
#define VCA_MIN_DUTY 32U
#define VCA_NOISE_THRESHOLD 15U

#define VCA_GAIN_START_HZ 220.0f
#define VCA_GAIN_FULL_HZ 880.0f
#define VCA_HIGH_NOTE_GAIN 1.5f
#define VCA_ARPEG_HIGH_NOTE_GAIN 1.25f
#define PITCH_GLIDE_TIME_MS 120U
#define PITCH_VIBRATO_RATE_HZ 5.0f
#define PITCH_VIBRATO_DEPTH_CENTS 15.0f
#define PITCH_SIGNAL_OPEN_P2P 32U
#define PITCH_SIGNAL_CLOSE_P2P 24U
#define BACKGROUND_REPORT_MS 1000U
#define BACKGROUND_DISPLAY_MS 200U
#define BACKGROUND_GUARD_MS 4U
#define VCA_GAIN_SMOOTH_MS 40.0f
/* Response/articulation tuning: validate on hardware. */
#define ARPEG_ROOT_CONFIRM_FRAMES 1U
#define VCA_PLUCK_RISE_PERCENT 150U
#define VCA_PLUCK_MIN_RISE 24U
#define VCA_PLUCK_MIN_AMPLITUDE 32U
#define VCA_PLUCK_COOLDOWN_MS 100U
/* Repeated-note onset detection applies only to the same note, ARPEG off. */
#define VCA_REPEAT_RING_SIZE 1280U
#define VCA_REPEAT_BLOCK 128U
#define VCA_REPEAT_GAP_MS 25U
#define VCA_REPEAT_PENDING_MS 90U
#define VCA_REPEAT_POWER_RATIO 1.60f
#define VCA_REPEAT_STEP_RATIO 1.12f
#define VCA_REPEAT_REARM_RATIO 1.15f
#define VCA_REPEAT_MIN_POWER 64.0f
#define VCA_REPEAT_MIN_POWER_RISE 16.0f

#define GUITAR_SAMPLE_RATE_HZ 48012.0f
#define VCA_TEST_MODE 0
#define VCA_TEST_DUTY 100U
/* Set to 1 only when running the DAC calibration sweep. */
#define SWEEP_ONLY_OUTPUT 0U
#define AUTO_VCO_CALIBRATION 1U
#define CALIBRATION_VCF_DUTY 100U
#define VCO_CALIBRATION_BREAKPOINT_HZ 192.925f
#define ARPEG_GATE_PERCENT 80U
#define ARPEG_VCA_DUTY_PERCENT 90U
#define ARPEG_SIGNAL_LOSS_CONFIRM_FRAMES 3U
#define ADSR_ADC_MAX 4095U
#define ADSR_MIN_TIME_MS 1U
#define ADSR_ATTACK_MAX_MS 2000U
#define ADSR_DECAY_MAX_MS 2000U
#define ADSR_RELEASE_MAX_MS 3000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

#define ADC_CHANNEL_COUNT 6
#define ADC_SAMPLES_PER_CHANNEL 2048U
#define ADC_BUFFER_SIZE (ADC_CHANNEL_COUNT * ADC_SAMPLES_PER_CHANNEL)
#define PCB_WAVEFORM_ADC_CHANNEL_INDEX 5U
NoteResult guitar_note;

uint16_t adc_dma_buffer[ADC_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

volatile uint32_t adc_half_count = 0;
volatile uint32_t adc_full_count = 0;

volatile uint32_t adc_buffer_address = 0;

volatile uint32_t dcache_enabled = 0;

#define GUITAR_SAMPLE_COUNT 2048U

uint16_t guitar_samples[GUITAR_SAMPLE_COUNT];
static uint16_t pcb_waveform_samples[GUITAR_SAMPLE_COUNT];

volatile uint32_t guitar_samples_ready = 0;

volatile uint8_t adc_half_pending = 0;
volatile uint8_t adc_full_pending = 0;

volatile uint32_t adc_half_overrun_count = 0;
volatile uint32_t adc_full_overrun_count = 0;

volatile uint32_t adc_half_processed_count = 0;
volatile uint32_t adc_full_processed_count = 0;
// Debugging variables for guitar extraction
volatile uint32_t vco_dac_value = 0U;
/* Frequency requested from the VCO */
volatile float vco_target_frequency_hz = 0.0f;

volatile uint8_t guitar_extraction_test_result = 0;

static float yin_samples[GUITAR_SAMPLE_COUNT];
volatile uint32_t adc_event_sequence = 0;
volatile uint32_t adc_skipped_events = 0;
volatile uint32_t adc_rejected_halves = 0;
volatile uint32_t yin_peak_to_peak = 0;
volatile uint16_t adc_max_count = 0;
volatile uint16_t adc_min_count = 0;
static uint32_t adc_last_event = 0;
static uint32_t guitar_first_event = 0;
static uint8_t guitar_first_valid = 0;
volatile uint32_t guitar_adc_amplitude = 0;
volatile uint32_t guitar_duty_percent = 0;
static uint8_t vca_retrigger_pending = 0U;
volatile uint32_t vca_pluck_count = 0U;
volatile uint32_t vca_repeat_pluck_count = 0U;
typedef struct
{
    int32_t note_key;
    uint32_t window, filled, position, clock, last_onset, pending_at;
    uint32_t last_dispatch, skipped, rejected;
    int32_t sum;
    uint64_t squares;
    float slow_power, previous_power;
    uint8_t power_valid, armed, onset_seen, pending, dispatch_seen;
    int16_t ring[VCA_REPEAT_RING_SIZE];
} RepeatAttackState;
static RepeatAttackState repeat_attack = { .note_key = -1 };
/* Actual VCA duty applied after ARPEG gating */
volatile uint32_t vca_applied_duty_percent = 0U;
/* Automatic calibration state */
static uint8_t calibration_was_active = 0U;

/* OLED calibration display state */
static uint32_t calibration_result_tick = 0U;
static uint8_t calibration_result_visible = 0U;

#define CALIBRATION_RESULT_DISPLAY_MS 2000U


// Debugging variables for YIN pitch detection
volatile float yin_frequency_hz = 0.0f;
volatile uint32_t yin_processing_ms = 0;
volatile uint32_t yin_processed_frames = 0;
/* Frequency currently requested by the arpeggiator */
static float arpeg_output_frequency_hz = 0.0f;
/* Guitar frequency used as the ARPEG root note */
static float arpeg_root_frequency_hz = 0.0f;
static ArpegMode arpeg_previous_mode = ARPEG_OFF;
static uint32_t arpeg_note_start_ms = 0U;
static uint8_t arpeg_gate_open = 0U;
static uint8_t arpeg_input_gate = 0U;
static uint8_t arpeg_release_voice = 0U;
static uint8_t arpeg_invalid_input_frames = 0U;
static uint32_t vibrato_start_tick = 0U;
static uint8_t glide_state_valid = 0U;
static int32_t glide_note_key = -1;
static uint32_t glide_start_tick = 0U;
static float glide_start_frequency_hz = 0.0f;
static float glide_target_frequency_hz = 0.0f;

/* Main-loop timing diagnostics */
volatile uint32_t main_loop_max_ms = 0U;
volatile uint32_t main_loop_last_ms = 0U;
volatile uint32_t main_loop_over_30ms = 0U;


// Potentiometer input values
/* ARPEG potentiometer ADC reading */
static volatile uint16_t arpeg_pot_value = 0U;

/* VCF cutoff potentiometer ADC reading */
static volatile uint16_t filter_pot_value = 0U;
static volatile uint16_t adsr_attack_adc = ADSR_ADC_MAX / 2U;
static volatile uint16_t adsr_decay_adc = ADSR_ADC_MAX / 2U;
static volatile uint16_t adsr_sustain_adc = ADSR_ADC_MAX / 2U;
static volatile uint16_t adsr_release_adc = ADSR_ADC_MAX / 2U;

typedef enum
{
    ADSR_IDLE = 0,
    ADSR_ATTACK,
    ADSR_DECAY,
    ADSR_SUSTAIN,
    ADSR_RELEASE
} ADSRStage;

typedef struct
{
    ADSRStage stage;
    uint32_t stage_start;
    uint32_t attack_ms;
    uint32_t decay_ms;
    uint32_t release_ms;
    float sustain_level;
    float release_level;
} ADSREnvelope;

typedef enum
{
    PITCH_EFFECT_OFF = 0,
    PITCH_EFFECT_GLIDE,
    PITCH_EFFECT_VIBRATO
} PitchEffectMode;

static PitchEffectMode pitch_effect_mode = PITCH_EFFECT_OFF;
static ADSREnvelope adsr_envelope;

volatile uint32_t adc_full_interval_ms = 0U;
static uint32_t adc_last_full_tick = 0U;
static uint8_t adc_full_tick_valid = 0U;

volatile uint32_t uart_report_ms = 0U;
volatile uint32_t uart_report_errors = 0U;
volatile uint32_t oled_update_errors = 0U;
volatile uint8_t pitch_signal_active = 0U;
static char background_report[256];

/* Record first 128 validated frames after the guitar signal appears.
 * No trace text is formatted or sent while this capture is in progress.
 */
#define FRAME_TRACE_COUNT 128U
typedef struct
{
    uint32_t tick;
    uint32_t yin_tenths;
    uint32_t vco_tenths;
    uint32_t p2p;
    uint32_t plucks;
    uint16_t processing_ms;
    uint8_t guitar_duty;
    uint8_t applied_duty;
    uint8_t signal;
    uint8_t low_rejected;
} FrameTrace;
static FrameTrace frame_trace[FRAME_TRACE_COUNT];
static uint32_t frame_trace_used = 0U;
static uint32_t frame_trace_sent = 0U;
static uint32_t frame_trace_start = 0U;
static uint8_t frame_trace_started = 0U;
static uint8_t frame_trace_arm_count = 0U;
static uint8_t frame_trace_header_sent = 0U;
static uint8_t frame_trace_end_sent = 0U;
static uint8_t frame_trace_pending = 0U;
static char frame_trace_message[192];
static uint16_t display_samples[GUITAR_SAMPLE_COUNT];


_Static_assert(
    GUITAR_SAMPLE_COUNT == ADC_GUITAR_SAMPLE_COUNT,
    "Guitar extraction buffer sizes must match"
);

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t Test_Guitar_Extraction(void);
// Process a single frame of guitar samples using the YIN algorithm
static void Process_Yin_Frame(const uint16_t *frame);
static void Update_Arpeggiator(void);
static void Update_Pitch_Effect_Button(uint8_t pressed);
static uint8_t Capture_Guitar_Frame(void);
static void Update_Guitar_PWM(void);
static void Reset_Repeat_Attack(int32_t key, float frequency);
static void Update_Repeat_Attack(const uint16_t *frame, uint8_t legacy_pluck);
static void Update_VCF_PWM(void);
#if !SWEEP_ONLY_OUTPUT
static void Update_VCO_DAC(void);
#endif
static void Update_Fast_Controls(void);
static uint8_t Calibration_IsActive(void);
static void Read_ADSR_Control_Inputs(void);
static float Update_ADSR_Envelope(uint32_t now, uint8_t gate, uint8_t trigger);
static void Service_Background(void);
static uint8_t Background_HasBudget(void);
static void Record_Frame_Trace(void);
static void Service_Frame_Trace(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_I2C4_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_DAC2_Init();
  /* USER CODE BEGIN 2 */


  /* Initialize OLED display */
  if (OLED_Init() != HAL_OK)
  {
      Error_Handler();
  }

  /* DMA priority 0 remains above background peripheral interrupts. */
  HAL_NVIC_SetPriority(USART2_IRQn, 3U, 0U);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_NVIC_SetPriority(I2C4_EV_IRQn, 4U, 0U);
  HAL_NVIC_EnableIRQ(I2C4_EV_IRQn);
  HAL_NVIC_SetPriority(I2C4_ER_IRQn, 4U, 0U);
  HAL_NVIC_EnableIRQ(I2C4_ER_IRQn);
  YIN_SetServiceCallback(Update_Fast_Controls);

  adc_buffer_address = (uint32_t)adc_dma_buffer;
  dcache_enabled = (SCB->CCR & SCB_CCR_DC_Msk) ? 1U : 0U;

  guitar_extraction_test_result = Test_Guitar_Extraction();

  /* Calibrate before starting ADC conversions */
  if (HAL_ADCEx_Calibration_Start(
          &hadc2,
          ADC_CALIB_OFFSET_LINEARITY,
          ADC_SINGLE_ENDED) != HAL_OK)
  {
      Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(
          &hadc1,
          ADC_CALIB_OFFSET_LINEARITY,
          ADC_SINGLE_ENDED) != HAL_OK)
  {
      Error_Handler();
  }

  if (dcache_enabled)
  {
      SCB_CleanInvalidateDCache_by_Addr(
          (uint32_t *)adc_dma_buffer, (int32_t)sizeof(adc_dma_buffer));
  }
  /* Start ADC DMA once */
  if (HAL_ADC_Start_DMA(&hadc1,
                       (uint32_t *)adc_dma_buffer,
                       ADC_BUFFER_SIZE) != HAL_OK)
  {
      Error_Handler();
  }

  /* Start the ADC trigger timer once */
  if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
  {
      Error_Handler();
  }

  /* Start PWM output on TIM2 Channel 4 */
__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0U);

if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK)
{
    Error_Handler();
}

#if SWEEP_ONLY_OUTPUT || AUTO_VCO_CALIBRATION
__HAL_TIM_SET_COMPARE(
    &htim2,
    TIM_CHANNEL_4,
    __HAL_TIM_GET_AUTORELOAD(&htim2) + 1U);
vca_applied_duty_percent = 100U;
#endif

/* Initialize the VCO DAC output low. */
if (HAL_DAC_SetValue(&hdac2,
                     DAC_CHANNEL_1,
                     DAC_ALIGN_12B_R,
                    0U) != HAL_OK)
{
    Error_Handler();
}

/* Start DAC2 Channel 1 */
if (HAL_DAC_Start(&hdac2, DAC_CHANNEL_1) != HAL_OK)
{
    Error_Handler();
}

/* Initialize VCF PWM at 0% duty */
__HAL_TIM_SET_COMPARE(
    &htim2,
    TIM_CHANNEL_3,
    0U
);
// start PWM output on TIM2 Channel 3 for VCA control
if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK)
{
    Error_Handler();
}

/* Initialize arpeggiator controls */
Arpeggiator_Init();

Filter_Control_Init();

/* Set VCF cutoff for automatic calibration */
#if AUTO_VCO_CALIBRATION && !SWEEP_ONLY_OUTPUT
__HAL_TIM_SET_COMPARE(
    &htim2,
    TIM_CHANNEL_3,
    (CALIBRATION_VCF_DUTY *
    (__HAL_TIM_GET_AUTORELOAD(&htim2) + 1U)) / 100U);
#endif

/* Initialize VCO calibration */
#if SWEEP_ONLY_OUTPUT || AUTO_VCO_CALIBRATION
DAC_Sweep_Init(&hdac2, &huart2);
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
 
uint32_t last_led_toggle = HAL_GetTick();

  while (1)
  {

   
   /* Measure time between consecutive main-loop starts */
static uint32_t previous_loop_tick = 0U;

uint32_t current_loop_tick = HAL_GetTick();

if (previous_loop_tick != 0U)
{
    main_loop_last_ms = current_loop_tick - previous_loop_tick;

    if (main_loop_last_ms > main_loop_max_ms)
    {
        main_loop_max_ms = main_loop_last_ms;
    }

    if (main_loop_last_ms > 30U)
    {
        main_loop_over_30ms++;
    }
}

previous_loop_tick = current_loop_tick;

   /* PE2 and PE3 button debounce: 30 milliseconds */
static GPIO_PinState stable_seq1 = GPIO_PIN_SET;
static GPIO_PinState stable_seq2 = GPIO_PIN_SET;

static GPIO_PinState last_raw_seq1 = GPIO_PIN_SET;
static GPIO_PinState last_raw_seq2 = GPIO_PIN_SET;

static uint32_t seq1_change_tick = 0U;
static uint32_t seq2_change_tick = 0U;

uint32_t button_now = HAL_GetTick();

GPIO_PinState raw_seq1 = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2);
GPIO_PinState raw_seq2 = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_3);

/* Track changes in the raw button signals */
if (raw_seq1 != last_raw_seq1)
{
    seq1_change_tick = button_now;
    last_raw_seq1 = raw_seq1;
}

if (raw_seq2 != last_raw_seq2)
{
    seq2_change_tick = button_now;
    last_raw_seq2 = raw_seq2;
}

/* Accept a new state only after 30 ms of stability */
if ((uint32_t)(button_now - seq1_change_tick) >= 30U)
{
    stable_seq1 = raw_seq1;
}

if ((uint32_t)(button_now - seq2_change_tick) >= 30U)
{
    stable_seq2 = raw_seq2;
}

/* PE2 selects arpeggiator sequences; PE3 selects pitch effects. */
GPIO_PinState seq1 = stable_seq1;
GPIO_PinState seq2 = stable_seq2;

Arpeggiator_UpdateButtons((uint8_t)(seq1 == GPIO_PIN_RESET));
Update_Pitch_Effect_Button((uint8_t)(seq2 == GPIO_PIN_RESET));


    /* Toggle LEDs every 500 ms without blocking */
    if ((HAL_GetTick() - last_led_toggle) >= 500U)
    {
        last_led_toggle = HAL_GetTick();

        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_9);
    }

if (Capture_Guitar_Frame())
{
    Read_ADSR_Control_Inputs();
    Arpeggiator_SetTempo(arpeg_pot_value);
    Filter_Control_Update(filter_pot_value);

    for (uint32_t i = 0U; i < GUITAR_SAMPLE_COUNT; i++)
    {
        display_samples[i] = pcb_waveform_samples[i];
    }

    if (Calibration_IsActive())
    {
        DAC_Sweep_Process(
            pcb_waveform_samples,
            GUITAR_SAMPLE_COUNT,
            GUITAR_SAMPLE_RATE_HZ,
            guitar_samples_ready);
    }
    else
    {
        Process_Yin_Frame(guitar_samples);
        frame_trace_pending = 1U;
    }

    /* Fast controls apply pitch after the new frame is published. */
}


/* Check automatic calibration independently of ADC frames */
#if AUTO_VCO_CALIBRATION && !SWEEP_ONLY_OUTPUT
DAC_Sweep_CheckTimeout();
#endif

if (Calibration_IsActive())
{
    calibration_was_active = 1U;

    /* Keep VCA fully open during calibration */
    __HAL_TIM_SET_COMPARE(
        &htim2,
        TIM_CHANNEL_4,
        __HAL_TIM_GET_AUTORELOAD(&htim2) + 1U);

    vca_applied_duty_percent = 100U;

#if SWEEP_ONLY_OUTPUT
    Update_VCF_PWM();
#endif
}
else if (calibration_was_active)
{
    /* Calibration finished or failed */
    calibration_was_active = 0U;

    /* Record OLED result display time */
    calibration_result_tick = HAL_GetTick();
    calibration_result_visible = 1U;

    /* Close VCA */
    __HAL_TIM_SET_COMPARE(
        &htim2,
        TIM_CHANNEL_4,
        0U);

    vca_applied_duty_percent = 0U;

    /* Restore normal VCF control */
    Update_VCF_PWM();
}
else
{
    /* Keeyan's original synthesizer controls */
    Update_Fast_Controls();
}


if (frame_trace_pending)
{
    frame_trace_pending = 0U;
    Record_Frame_Trace();
}
Service_Background();

 
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }  /* End while */
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /*AXI clock gating */
  RCC->CKGAENR = 0xE003FFFF;

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Macro to configure the PLL clock source
  */
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSI);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 4;
  PeriphClkInitStruct.PLL2.PLL2N = 8;
  PeriphClkInitStruct.PLL2.PLL2P = 3;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static void Update_Arpeggiator(void)
{
    /* Tune confirmation count: one frame is faster, two is steadier. */
    static int32_t locked_note = -1;
    static int32_t candidate_note = -1;
    static uint8_t candidate_frames = 0U;
    static uint32_t last_yin_frame = 0U;

    int8_t semitone_offset = 0;
    ArpegMode current_mode = Arpeggiator_GetMode();

    if (current_mode != arpeg_previous_mode)
    {
        arpeg_root_frequency_hz = 0.0f;
        arpeg_output_frequency_hz = 0.0f;
        arpeg_gate_open = 0U;
        arpeg_input_gate = 0U;
        arpeg_release_voice = 0U;
        arpeg_invalid_input_frames = 0U;

        locked_note = -1;
        candidate_note = -1;
        candidate_frames = 0U;

        arpeg_previous_mode = current_mode;
    }

    if (current_mode == ARPEG_OFF)
    {
        arpeg_output_frequency_hz = 0.0f;
        arpeg_root_frequency_hz = 0.0f;
        arpeg_gate_open = 0U;
        arpeg_input_gate = 0U;
        arpeg_release_voice = 0U;
        arpeg_invalid_input_frames = 0U;

        locked_note = -1;
        candidate_note = -1;
        candidate_frames = 0U;
        return;
    }

    /*
     * Check each newly processed guitar frame once.
     * Repeated main-loop calls must not count as new detections.
     */
    if (yin_processed_frames != last_yin_frame)
    {
        last_yin_frame = yin_processed_frames;

        if (pitch_signal_active && !yin_low_candidate_rejected &&
            guitar_note.note_index >= 0 &&
            yin_frequency_hz > 0.0f &&
            isfinite(yin_frequency_hz))
        {
            arpeg_input_gate = 1U;
            arpeg_invalid_input_frames = 0U;
            arpeg_release_voice = 0U;

            /*
             * Convert frequency to a rounded MIDI note number.
             * This distinguishes octaves and ignores small
             * frequency changes within the same note.
             */
            int32_t detected_note = (int32_t)lroundf(
                69.0f +
                12.0f * log2f(yin_frequency_hz / 440.0f)
            );

            if (locked_note < 0)
            {
                /* Accept the first valid root immediately. */
                locked_note = detected_note;
                arpeg_root_frequency_hz = yin_frequency_hz;

                candidate_note = -1;
                candidate_frames = 0U;

                Arpeggiator_Restart();
            }
            else if (detected_note == locked_note)
            {
                /* Still playing the current root. */
                candidate_note = -1;
                candidate_frames = 0U;
            }
            else
            {
                if (detected_note != candidate_note)
                {
                    candidate_note = detected_note;
                    candidate_frames = 1U;
                }
                else
                {
                    candidate_frames++;
                }

                if (candidate_frames >= ARPEG_ROOT_CONFIRM_FRAMES)
                {
                    /* Accept the new root and restart at step zero. */
                    locked_note = detected_note;
                    arpeg_root_frequency_hz = yin_frequency_hz;

                    candidate_note = -1;
                    candidate_frames = 0U;

                    Arpeggiator_Restart();
                }
            }
        }
        else
        {
            /* Invalid frames cannot confirm a new root. */
            candidate_note = -1;
            candidate_frames = 0U;

            if (arpeg_input_gate)
            {
                arpeg_invalid_input_frames++;
                if (arpeg_invalid_input_frames >=
                    ARPEG_SIGNAL_LOSS_CONFIRM_FRAMES)
                {
                    arpeg_input_gate = 0U;
                    arpeg_invalid_input_frames = 0U;
                    arpeg_release_voice = arpeg_gate_open;
                    arpeg_gate_open = 0U;
                    arpeg_root_frequency_hz = 0.0f;
                    locked_note = -1;
                    candidate_note = -1;
                    candidate_frames = 0U;
                    Arpeggiator_Restart();

                    if (!arpeg_release_voice)
                        arpeg_output_frequency_hz = 0.0f;
                }
            }
        }
    }

    if (arpeg_root_frequency_hz <= 0.0f)
    {
        arpeg_gate_open = 0U;
        if (!arpeg_release_voice)
            arpeg_output_frequency_hz = 0.0f;
        return;
    }

    uint32_t now = HAL_GetTick();

if (Arpeggiator_GetNextStep(now, &semitone_offset))
{
    arpeg_note_start_ms = now;

    if (semitone_offset == ARPEG_REST)
    {
        /* Silence the VCA during a musical rest */
        arpeg_gate_open = 0U;
    }
    else
    {
        arpeg_output_frequency_hz =
            arpeg_root_frequency_hz *
            powf(2.0f, (float)semitone_offset / 12.0f);

        arpeg_gate_open = 1U;
    }
}

    uint32_t step_ms = Arpeggiator_GetStepInterval();

    if (step_ms > 0U && arpeg_gate_open)
    {
        uint32_t gate_duration_ms =
            (step_ms * ARPEG_GATE_PERCENT) / 100U;

        if ((uint32_t)(now - arpeg_note_start_ms) >=
            gate_duration_ms)
        {
            arpeg_gate_open = 0U;
        }
    }
}

static void Update_Pitch_Effect_Button(uint8_t pressed)
{
    static uint8_t previous_pressed = 0U;

    if (pressed && !previous_pressed)
    {
        switch (pitch_effect_mode)
        {
            case PITCH_EFFECT_OFF:
                pitch_effect_mode = PITCH_EFFECT_GLIDE;
                break;

            case PITCH_EFFECT_GLIDE:
                pitch_effect_mode = PITCH_EFFECT_VIBRATO;
                vibrato_start_tick = HAL_GetTick();
                break;

            default:
                pitch_effect_mode = PITCH_EFFECT_OFF;
                break;
        }

        glide_state_valid = 0U;
        glide_note_key = -1;
    }

    previous_pressed = pressed;
}


/* Normal DMA IRQs must remain enabled during main-loop processing.
 * Odd events complete the first half; even events complete the second.
 * DMA position and event checks reject copies overlapping a DMA boundary.
 */
static uint8_t Capture_Guitar_Frame(void)
{
    static uint16_t first_attack_adc = ADSR_ADC_MAX / 2U;
    static uint16_t first_release_adc = ADSR_ADC_MAX / 2U;

    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t event = adc_event_sequence;
    adc_half_pending = 0;
    adc_full_pending = 0;
    __set_PRIMASK(irq);

    if (event == adc_last_event) return 0U;
    uint32_t advance = event - adc_last_event;
    adc_last_event = event;
    if (advance != 1U)
    {
        adc_skipped_events += advance - 1U;
        guitar_first_valid = 0U;
    }

    uint32_t first = event & 1U;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    uint32_t half = ADC_BUFFER_SIZE / 2U;
    uint32_t start = HAL_GetTick();
    if ((first && (remaining == 0U || remaining > half)) ||
        (!first && (remaining <= half || remaining > ADC_BUFFER_SIZE)))
    {
        guitar_first_valid = 0U;
        adc_rejected_halves++;
        return 0U;
    }
    if (!first && (!guitar_first_valid || event != guitar_first_event + 1U))
    {
        guitar_first_valid = 0U;
        adc_rejected_halves++;
        return 0U;
    }

    uint16_t *source = &adc_dma_buffer[first ? 0U : half];
    if (dcache_enabled)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)source,
            (int32_t)(half * sizeof(adc_dma_buffer[0])));
    }

    /* Capture ARPEG potentiometer from ADC1 Rank 5 */
    uint16_t arpeg_pot_sample = source[4U];

   /* Capture PC4 cutoff potentiometer from ADC1 Rank 4 */
    uint16_t filter_pot_sample = source[3U];

    ADC_Processing_ExtractGuitarHalf(source, guitar_samples,
        first ? 0U : GUITAR_SAMPLE_COUNT / 2U);


        /* Capture PB1 final waveform from ADC1 Rank 6 */
uint32_t destination_offset =
    first ? 0U : GUITAR_SAMPLE_COUNT / 2U;

uint32_t attack_sum = 0U;
uint32_t release_sum = 0U;
for (uint32_t i = 0U; i < GUITAR_SAMPLE_COUNT / 2U; i++)
{
    uint32_t sample_offset = i * ADC_CHANNEL_COUNT;
    pcb_waveform_samples[destination_offset + i] =
        source[sample_offset + PCB_WAVEFORM_ADC_CHANNEL_INDEX];
    attack_sum += source[sample_offset + 1U];
    release_sum += source[sample_offset + 2U];
}
uint16_t attack_adc = (uint16_t)(
    (attack_sum + GUITAR_SAMPLE_COUNT / 4U) /
    (GUITAR_SAMPLE_COUNT / 2U));
uint16_t release_adc = (uint16_t)(
    (release_sum + GUITAR_SAMPLE_COUNT / 4U) /
    (GUITAR_SAMPLE_COUNT / 2U));


    __DMB();
    remaining = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    /* Conservative 20 ms copy limit for the current 21.3 ms half period. */
    if (adc_event_sequence != event || (HAL_GetTick() - start) >= 20U ||
        (first && (remaining == 0U || remaining > half)) ||
        (!first && (remaining <= half || remaining > ADC_BUFFER_SIZE)))
    {
        guitar_first_valid = 0U;
        adc_rejected_halves++;
        return 0U;
    }
    if (first)
    {
        guitar_first_event = event;
        guitar_first_valid = 1U;
        first_attack_adc = attack_adc;
        first_release_adc = release_adc;
        adc_half_processed_count++;
        return 0U;
    }
    guitar_first_valid = 0U;
    adc_full_processed_count++;
    guitar_samples_ready++;

    /* Store validated ARPEG potentiometer reading */
    arpeg_pot_value = arpeg_pot_sample;

    /* Store validated VCF cutoff potentiometer reading */
    filter_pot_value = filter_pot_sample;
    adsr_attack_adc = (uint16_t)(
        ((uint32_t)first_attack_adc + attack_adc + 1U) / 2U);
    adsr_release_adc = (uint16_t)(
        ((uint32_t)first_release_adc + release_adc + 1U) / 2U);

    return 1U;
}

static void Process_Yin_Frame(const uint16_t *frame)
{
    uint32_t start_ms = HAL_GetTick();

    /* Find the frame's actual DC level */
    uint32_t sum = 0;
    uint16_t minimum = UINT16_MAX;
    uint16_t maximum = 0;

    for (uint32_t i = 0; i < GUITAR_SAMPLE_COUNT; i++)
    {
        sum += frame[i];
        if (frame[i] < minimum) minimum = frame[i];
        if (frame[i] > maximum) maximum = frame[i];
    }

    yin_peak_to_peak = (uint32_t)maximum - minimum;
    /* A pluck is a sharp level rise, including at unchanged pitch.
     * Use peak-to-peak amplitude to avoid a DC offset triggering it.
     * This frame-level detector can miss weak or closely spaced plucks.
     */
    static uint32_t previous_amplitude = 0U;
    static uint32_t last_pluck_tick = 0U;
    static uint8_t pluck_tick_valid = 0U;
    uint32_t amplitude_now = yin_peak_to_peak / 2U;
    uint32_t pluck_now = HAL_GetTick();
    uint8_t legacy_pluck_this_frame = 0U;
    uint8_t sharp_rise =
        amplitude_now >= VCA_PLUCK_MIN_AMPLITUDE &&
        amplitude_now >= previous_amplitude + VCA_PLUCK_MIN_RISE &&
        (uint64_t)amplitude_now * 100U >=
            (uint64_t)previous_amplitude * VCA_PLUCK_RISE_PERCENT;

    if (sharp_rise &&
        (!pluck_tick_valid ||
         (uint32_t)(pluck_now - last_pluck_tick) >= VCA_PLUCK_COOLDOWN_MS))
    {
        vca_retrigger_pending = 1U;
        vca_pluck_count++;
        legacy_pluck_this_frame = 1U;
        last_pluck_tick = pluck_now;
        pluck_tick_valid = 1U;
    }
    previous_amplitude = amplitude_now;

    uint32_t high_distance =
    maximum > 2048U ? maximum - 2048U : 0U;

uint32_t low_distance =
    minimum < 2048U ? 2048U - minimum : 0U;

guitar_adc_amplitude =
    high_distance > low_distance
        ? high_distance : low_distance;




 #if VCA_TEST_MODE

    /* Temporarily enable VCA for synthesizer testing */
    guitar_duty_percent = VCA_TEST_DUTY;

#else

    if (guitar_adc_amplitude <= VCA_NOISE_THRESHOLD)
    {
        /* No guitar signal: silence */
        guitar_duty_percent = 0U;
    }
    else
    {
        /* Scale guitar amplitude into the audible VCA range */
        uint32_t amplitude = guitar_adc_amplitude - VCA_NOISE_THRESHOLD;
        uint32_t range = VCA_MAX_AMPLITUDE - VCA_NOISE_THRESHOLD;

        if (amplitude >= range)
        {
            guitar_duty_percent = 100U;
        }
        else
        {
            guitar_duty_percent =
                VCA_MIN_DUTY +
                (amplitude * (100U - VCA_MIN_DUTY)) / range;
        }
    }
    #endif

    adc_max_count = maximum;
    adc_min_count = minimum;

    float mean = (float)sum / (float)GUITAR_SAMPLE_COUNT;

    /* Convert to floating point and remove DC */
    for (uint32_t i = 0; i < GUITAR_SAMPLE_COUNT; i++)
    {
        yin_samples[i] = (float)frame[i] - mean;
    }

if (pitch_signal_active)
{
    if (yin_peak_to_peak <= PITCH_SIGNAL_CLOSE_P2P)
        pitch_signal_active = 0U;
}
else if (yin_peak_to_peak >= PITCH_SIGNAL_OPEN_P2P)
{
    pitch_signal_active = 1U;
}

yin_frequency_hz = pitch_signal_active
    ? YIN_DetectPitch(yin_samples, (int)GUITAR_SAMPLE_COUNT,
                      GUITAR_SAMPLE_RATE_HZ)
    : 0.0f;

guitar_note = Note_Detect(yin_frequency_hz);
Update_Repeat_Attack(frame, legacy_pluck_this_frame);

/* Publish pitch first. Fast controls write the DAC before opening the VCA. */

/* Update VCF cutoff PWM */
Update_VCF_PWM();


    yin_processing_ms = HAL_GetTick() - start_ms;
    yin_processed_frames++;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_half_count++;
        adc_event_sequence++;

        if (adc_half_pending)
        {
            adc_half_overrun_count++;
        }

        adc_half_pending = 1;
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_full_count++;
        adc_event_sequence++;

        uint32_t now = HAL_GetTick();

if (adc_full_tick_valid)
{
    adc_full_interval_ms = now - adc_last_full_tick;
}

adc_last_full_tick = now;
adc_full_tick_valid = 1U;

        if (adc_full_pending)
        {
            adc_full_overrun_count++;
        }

        adc_full_pending = 1;
    }
}





static uint8_t Test_Guitar_Extraction(void)
{
    uint16_t test_adc[12] =
    {
        1000, 10, 20, 30, 40, 50,
        2000, 11, 21, 31, 41, 51
    };

    uint16_t test_guitar[2] = {0};

    ADC_Processing_ExtractGuitar(
        test_adc,
        test_guitar,
        2U
    );

    return (test_guitar[0] == 1000U &&
            test_guitar[1] == 2000U) ? 1U : 0U;
}

static uint32_t ADSR_MapTime(uint16_t adc_value, uint32_t maximum_ms)
{
    if (adc_value > ADSR_ADC_MAX) adc_value = ADSR_ADC_MAX;
    return ADSR_MIN_TIME_MS +
        ((uint32_t)adc_value * (maximum_ms - ADSR_MIN_TIME_MS)) /
        ADSR_ADC_MAX;
}

static void ADSR_StartAttack(uint32_t now)
{
    adsr_envelope.attack_ms =
        ADSR_MapTime(adsr_attack_adc, ADSR_ATTACK_MAX_MS);
    adsr_envelope.decay_ms =
        ADSR_MapTime(adsr_decay_adc, ADSR_DECAY_MAX_MS);
    adsr_envelope.release_ms =
        ADSR_MapTime(adsr_release_adc, ADSR_RELEASE_MAX_MS);
    adsr_envelope.sustain_level =
        (float)adsr_sustain_adc / (float)ADSR_ADC_MAX;
    adsr_envelope.stage = ADSR_ATTACK;
    adsr_envelope.stage_start = now;
    adsr_envelope.release_level = 0.0f;
}

static float ADSR_GetLevel(uint32_t now)
{
    if (adsr_envelope.stage == ADSR_ATTACK)
    {
        uint32_t elapsed = now - adsr_envelope.stage_start;
        if (elapsed < adsr_envelope.attack_ms)
        {
            return (float)elapsed / (float)adsr_envelope.attack_ms;
        }

        adsr_envelope.stage = ADSR_DECAY;
        adsr_envelope.stage_start += adsr_envelope.attack_ms;
    }

    if (adsr_envelope.stage == ADSR_DECAY)
    {
        uint32_t elapsed = now - adsr_envelope.stage_start;
        if (elapsed < adsr_envelope.decay_ms)
        {
            return 1.0f - (1.0f - adsr_envelope.sustain_level) *
                ((float)elapsed / (float)adsr_envelope.decay_ms);
        }

        adsr_envelope.stage = ADSR_SUSTAIN;
    }

    if (adsr_envelope.stage == ADSR_SUSTAIN)
    {
        return adsr_envelope.sustain_level;
    }

    if (adsr_envelope.stage == ADSR_RELEASE)
    {
        uint32_t elapsed = now - adsr_envelope.stage_start;
        if (elapsed >= adsr_envelope.release_ms)
        {
            adsr_envelope.stage = ADSR_IDLE;
            return 0.0f;
        }
        return adsr_envelope.release_level *
            (1.0f - (float)elapsed / (float)adsr_envelope.release_ms);
    }

    return 0.0f;
}

static float Update_ADSR_Envelope(uint32_t now, uint8_t gate, uint8_t trigger)
{
    if (trigger || (gate &&
        (adsr_envelope.stage == ADSR_IDLE ||
         adsr_envelope.stage == ADSR_RELEASE)))
    {
        ADSR_StartAttack(now);
    }
    else if (!gate && adsr_envelope.stage != ADSR_IDLE &&
             adsr_envelope.stage != ADSR_RELEASE)
    {
        adsr_envelope.release_level = ADSR_GetLevel(now);
        adsr_envelope.release_ms =
            ADSR_MapTime(adsr_release_adc, ADSR_RELEASE_MAX_MS);
        adsr_envelope.stage = ADSR_RELEASE;
        adsr_envelope.stage_start = now;
    }

    return ADSR_GetLevel(now);
}

// Tim2 Channel4 is used for guitar PWM output
static void Update_Guitar_PWM(void)
{
    if (SWEEP_ONLY_OUTPUT)
    {
        uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim2);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, period + 1U);
        vca_applied_duty_percent = 100U;
        return;
    }

    static float smoothed_gain = 1.0f;
    static float target_gain = 1.0f;
    static uint32_t previous_tick = 0U;
    static uint8_t tick_valid = 0U;

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = tick_valid ? (now - previous_tick) : 0U;
    previous_tick = now;
    tick_valid = 1U;

    /* Follow the sounding ARPEG step or detected guitar pitch. */
    float frequency = (Arpeggiator_GetMode() != ARPEG_OFF)
        ? arpeg_output_frequency_hz : yin_frequency_hz;

    if (isfinite(frequency) && frequency > 0.0f)
    {
        float position = (frequency - VCA_GAIN_START_HZ) /
            (VCA_GAIN_FULL_HZ - VCA_GAIN_START_HZ);
        if (position < 0.0f) position = 0.0f;
        if (position > 1.0f) position = 1.0f;
        float maximum_gain = (Arpeggiator_GetMode() != ARPEG_OFF)
            ? VCA_ARPEG_HIGH_NOTE_GAIN : VCA_HIGH_NOTE_GAIN;
        target_gain = 1.0f + position * (maximum_gain - 1.0f);
    }
    /* Hold the last target through brief pitch dropouts. */
    if (elapsed > 0U)
    {
        float alpha = (float)elapsed /
            (VCA_GAIN_SMOOTH_MS + (float)elapsed);
        smoothed_gain += alpha * (target_gain - smoothed_gain);
    }

    ArpegMode arpeg_mode = Arpeggiator_GetMode();
    uint8_t arpeg_active = arpeg_mode != ARPEG_OFF;
    uint32_t effective_duty;
    if (arpeg_active)
    {
        effective_duty = ARPEG_VCA_DUTY_PERCENT;
    }
    else
#if VCA_TEST_MODE
    {
        effective_duty = guitar_duty_percent;
    }
#else
    {
        float boosted_duty = (float)guitar_duty_percent * smoothed_gain;
        if (boosted_duty > 100.0f) boosted_duty = 100.0f;
        effective_duty = (uint32_t)(boosted_duty + 0.5f);
    }
#endif
    if (effective_duty > 100U) effective_duty = 100U;

    uint8_t envelope_gate = arpeg_active
        ? arpeg_input_gate
        : pitch_signal_active && !yin_low_candidate_rejected;
    uint8_t envelope_trigger = vca_retrigger_pending != 0U;
    vca_retrigger_pending = 0U;
    float envelope_level = Update_ADSR_Envelope(
        now, envelope_gate, envelope_trigger);

    static uint32_t held_base_duty = 0U;
    if (!arpeg_active && envelope_gate)
    {
        held_base_duty = effective_duty;
    }
    else if (!arpeg_active && adsr_envelope.stage == ADSR_RELEASE)
    {
        effective_duty = held_base_duty;
    }
    else if (!arpeg_active)
    {
        effective_duty = 0U;
    }
    effective_duty = (uint32_t)(
        (float)effective_duty * envelope_level + 0.5f);

#if !VCA_TEST_MODE
    if (Arpeggiator_GetMode() == ARPEG_OFF &&
        (!pitch_signal_active || !isfinite(yin_frequency_hz) ||
         yin_frequency_hz <= 0.0f || guitar_note.note_index < 0 ||
         yin_low_candidate_rejected))
    {
        effective_duty = 0U;
    }
#endif

    if (arpeg_active && arpeg_release_voice &&
        adsr_envelope.stage == ADSR_IDLE)
    {
        arpeg_release_voice = 0U;
        arpeg_output_frequency_hz = 0.0f;
    }

    /* Step rests/gaps and input release silence the arpeggiator output. */
    if (arpeg_active && !arpeg_gate_open && !arpeg_release_voice)
    {
        effective_duty = 0U;
    }
    vca_applied_duty_percent = effective_duty;

    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim2);
    uint32_t compare = (effective_duty * (period + 1U)) / 100U;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, compare);
}
#if !SWEEP_ONLY_OUTPUT
static float Glide_Value_At(uint32_t now)
{
    uint32_t elapsed = now - glide_start_tick;
    if (elapsed >= PITCH_GLIDE_TIME_MS)
    {
        return glide_target_frequency_hz;
    }

    float amount = (float)elapsed / (float)PITCH_GLIDE_TIME_MS;
    float start_pitch = log2f(glide_start_frequency_hz);
    float target_pitch = log2f(glide_target_frequency_hz);
    return exp2f(start_pitch + amount * (target_pitch - start_pitch));
}

static float Apply_Glide(float target_frequency_hz, uint32_t now)
{
    int32_t target_note = (int32_t)lroundf(
        69.0f + 12.0f * log2f(target_frequency_hz / 440.0f));

    if (!glide_state_valid)
    {
        glide_note_key = target_note;
        glide_start_tick = now;
        glide_start_frequency_hz = target_frequency_hz;
        glide_target_frequency_hz = target_frequency_hz;
        glide_state_valid = 1U;
        return target_frequency_hz;
    }

    float current_frequency_hz = Glide_Value_At(now);
    if (target_note != glide_note_key)
    {
        glide_note_key = target_note;
        glide_start_tick = now;
        glide_start_frequency_hz = current_frequency_hz;
        glide_target_frequency_hz = target_frequency_hz;
        return current_frequency_hz;
    }

    glide_target_frequency_hz = target_frequency_hz;
    return Glide_Value_At(now);
}

/* Convert YIN frequency into VCO DAC control value */
static void Update_VCO_DAC(void)
{
    uint32_t dac_value = 0U;


/* Direct guitar pitch when ARPEG is OFF */
float output_frequency_hz = yin_frequency_hz;

/* Use the current ARPEG note when enabled */
if (Arpeggiator_GetMode() != ARPEG_OFF)
{
    output_frequency_hz = arpeg_output_frequency_hz;
}
/* An invalid estimate is not a new oscillator frequency.
 * Leave the last DAC code intact; direct-mode PWM is closed separately.
 * Every valid new pitch still applies immediately, with no pitch hold timer.
 */
if (!isfinite(output_frequency_hz) || output_frequency_hz <= 0.0f ||
    (Arpeggiator_GetMode() == ARPEG_OFF && guitar_note.note_index < 0))
{
    if (pitch_effect_mode == PITCH_EFFECT_GLIDE)
    {
        glide_state_valid = 0U;
        glide_note_key = -1;
    }
    return;
}
/* This field now remains the frequency represented by the applied DAC code. */
vco_target_frequency_hz = output_frequency_hz;

uint32_t now = HAL_GetTick();
float dac_frequency_hz = output_frequency_hz;
if (pitch_effect_mode == PITCH_EFFECT_GLIDE)
{
    dac_frequency_hz = Apply_Glide(output_frequency_hz, now);
}
else if (pitch_effect_mode == PITCH_EFFECT_VIBRATO)
{
    float elapsed_seconds =
        (float)((now - vibrato_start_tick) % 1000U) / 1000.0f;
    float phase = 6.28318530718f * PITCH_VIBRATO_RATE_HZ * elapsed_seconds;
    float cents = PITCH_VIBRATO_DEPTH_CENTS * sinf(phase);
    dac_frequency_hz *= exp2f(cents / 1200.0f);
}

if (dac_frequency_hz > 0.0f &&
    (Arpeggiator_GetMode() != ARPEG_OFF ||
     guitar_note.note_index >= 0))
     {

        
/* Piecewise quadratic fit to the averaged, monotonic DAC sweep readings. */
float calculated_dac;

if (dac_frequency_hz <= VCO_CALIBRATION_BREAKPOINT_HZ)
{
    calculated_dac = 1606.3951f +
        3.2294738f * dac_frequency_hz -
        0.00307293f * dac_frequency_hz * dac_frequency_hz;
}
else
{
    calculated_dac = 1717.8142f +
        2.1709777f * dac_frequency_hz -
        0.0000900055f * dac_frequency_hz * dac_frequency_hz;
}


        /* Keep the DAC value within its 12-bit range */
        if (calculated_dac > 4095.0f)
        {
            calculated_dac = 4095.0f;
        }
        else if (calculated_dac < 0.0f)
        {
            calculated_dac = 0.0f;
        }

        dac_value = (uint32_t)(calculated_dac + 0.5f);

         /* Prefer automatic calibration when available */
#if AUTO_VCO_CALIBRATION
    uint32_t calibrated_dac;

    if (DAC_Sweep_FrequencyToDAC(
            dac_frequency_hz,
            &calibrated_dac))
    {
        dac_value = calibrated_dac;
    }
#endif
       
    }

     vco_dac_value = dac_value;
     
    static uint32_t last_applied_dac = UINT32_MAX;
    if (dac_value != last_applied_dac)
    {
        if (HAL_DAC_SetValue(&hdac2, DAC_CHANNEL_1,
                            DAC_ALIGN_12B_R, dac_value) != HAL_OK)
            Error_Handler();
        last_applied_dac = dac_value;
    }
}
#endif


/* Update VCF cutoff PWM using PC4 potentiometer */
static void Update_VCF_PWM(void)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim2);

    uint32_t duty = Filter_Control_GetDuty();

    uint32_t compare =
        (duty * (period + 1U)) / 100U;

    __HAL_TIM_SET_COMPARE(
        &htim2,
        TIM_CHANNEL_3,
        compare
    );
}

/* Determine whether calibration owns the synth output */
static uint8_t Calibration_IsActive(void)
{
    if (SWEEP_ONLY_OUTPUT)
    {
        return 1U;
    }

    return AUTO_VCO_CALIBRATION &&
        DAC_Sweep_GetStatus() == CALIBRATION_RUNNING;
}


/* Called in the main loop and between short YIN calculation sections.
 * Never captures samples, formats text, or starts a peripheral transfer.
 */

static void Update_Fast_Controls(void)
{
    Update_Arpeggiator();

#if !SWEEP_ONLY_OUTPUT
    Update_VCO_DAC();
#endif

    Update_Guitar_PWM();
}


static void Read_ADSR_Control_Inputs(void)
{
    uint16_t samples[2];

    if (HAL_ADC_Start(&hadc2) != HAL_OK)
    {
        Error_Handler();
    }

    for (uint32_t i = 0U; i < 2U; i++)
    {
        if (HAL_ADC_PollForConversion(&hadc2, 10U) != HAL_OK)
        {
            Error_Handler();
        }
        samples[i] = (uint16_t)HAL_ADC_GetValue(&hadc2);
    }

    if (HAL_ADC_Stop(&hadc2) != HAL_OK)
    {
        Error_Handler();
    }

    adsr_decay_adc = samples[0];
    adsr_sustain_adc = samples[1];
}

/* Leave time for the next DMA boundary; do not format/draw with an event pending. */
static uint8_t Background_HasBudget(void)
{
    if (adc_event_sequence != adc_last_event) return 0U;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    uint32_t half = ADC_BUFFER_SIZE / 2U;
    if (remaining == 0U || remaining > ADC_BUFFER_SIZE) return 0U;
    uint32_t to_boundary = (remaining > half) ? remaining - half : remaining;
    uint32_t minimum_transfers = (uint32_t)(
        (uint64_t)ADC_CHANNEL_COUNT * (uint32_t)GUITAR_SAMPLE_RATE_HZ *
        BACKGROUND_GUARD_MS / 1000U);
    return to_boundary > minimum_transfers;
}

static void Service_Background(void)
{
    static uint32_t last_report = 0U;
    static uint32_t last_display = 0U;
    static uint32_t previous_full_count = 0U;
    static uint8_t report_started = 0U;
    uint32_t now = HAL_GetTick();

    OLED_Service();
    oled_update_errors = OLED_GetErrorCount();
    Service_Frame_Trace();

    /* The report buffer remains immutable until the UART ISR has sent it. */
    if (!SWEEP_ONLY_OUTPUT &&
         !Calibration_IsActive() &&
        (uint32_t)(now - last_report) >= BACKGROUND_REPORT_MS &&
        huart2.gState == HAL_UART_STATE_READY && Background_HasBudget())
    {
        uint32_t start = HAL_GetTick();
        uint32_t full_count = adc_full_count;
        uint32_t rate = report_started ? (uint32_t)(
            (uint64_t)(full_count - previous_full_count) *
            ADC_SAMPLES_PER_CHANNEL * 1000U / (now - last_report)) : 0U;
        previous_full_count = full_count;
        last_report = now;
        report_started = 1U;
        int length = snprintf(background_report, sizeof(background_report),
            "YIN=%lu VCO=%lu DAC=%lu DMA=%lu DT=%lu DUTY=%lu/%lu "
            "SKIP=%lu REJ=%lu PLUCK=%lu YMS=%lu LOOP=%lu "
            "SIG=%u LOWREJ=%u RPT=%lu P2P=%lu TXERR=%lu OLEDERR=%lu\r\n",
            (unsigned long)(yin_frequency_hz + 0.5f),
            (unsigned long)(vco_target_frequency_hz + 0.5f),
            (unsigned long)vco_dac_value,
            (unsigned long)rate, (unsigned long)adc_full_interval_ms,
            (unsigned long)guitar_duty_percent,
            (unsigned long)vca_applied_duty_percent,
            (unsigned long)adc_skipped_events,
            (unsigned long)adc_rejected_halves,
            (unsigned long)vca_pluck_count,
            (unsigned long)yin_processing_ms,
            (unsigned long)main_loop_max_ms,
            (unsigned int)pitch_signal_active,
            (unsigned int)yin_low_candidate_rejected,
            (unsigned long)vca_repeat_pluck_count,
            (unsigned long)yin_peak_to_peak,
            (unsigned long)uart_report_errors,
            (unsigned long)oled_update_errors);
        if (length > 0 && length < (int)sizeof(background_report))
        {
            if (HAL_UART_Transmit_IT(&huart2,
                    (uint8_t *)background_report, (uint16_t)length) != HAL_OK)
                uart_report_errors++;
        }
        else uart_report_errors++;
        uart_report_ms = HAL_GetTick() - start;
    }


/* Expire calibration result message after two seconds */
if (calibration_result_visible &&
    (uint32_t)(now - calibration_result_tick) >=
    CALIBRATION_RESULT_DISPLAY_MS)
{
    calibration_result_visible = 0U;
}

/* OLED display refresh */
if ((uint32_t)(now - last_display) >= BACKGROUND_DISPLAY_MS &&
    !OLED_IsBusy() && Background_HasBudget())
{
    last_display = now;
    OLED_Clear();

    VCO_CalibrationStatus status = DAC_Sweep_GetStatus();

    if (status == CALIBRATION_RUNNING)
    {
        OLED_DrawText(28U, 5U, "TUNING", 2U);
        OLED_DrawText(31U, 27U, "IN PROGRESS", 1U);
        OLED_DrawText(31U, 47U, "PLEASE WAIT", 1U);
    }
    else if (calibration_result_visible &&
             status == CALIBRATION_COMPLETE)
    {
        OLED_DrawText(28U, 5U, "TUNING", 2U);
        OLED_DrawText(16U, 25U, "COMPLETE", 2U);
        OLED_DrawText(25U, 49U, "READY TO PLAY", 1U);
    }
    else if (calibration_result_visible &&
             status == CALIBRATION_FAILED)
    {
        OLED_DrawText(28U, 5U, "TUNING", 2U);
        OLED_DrawText(28U, 25U, "FAILED", 2U);
        OLED_DrawText(19U, 49U, "FALLBACK ACTIVE", 1U);
    }
    else
    {
        OLED_DrawText(0U, 0U, "SYNTH OUTPUT", 1U);
        OLED_DrawWaveform(display_samples, GUITAR_SAMPLE_COUNT);
    }

    (void)OLED_UpdateAsync();
}

OLED_Service();

}


static void Record_Frame_Trace(void)
{
    if (frame_trace_used >= FRAME_TRACE_COUNT) return;
    if (!frame_trace_started)
    {
        if (!pitch_signal_active || yin_frequency_hz <= 0.0f ||
            !isfinite(yin_frequency_hz))
        {
            frame_trace_arm_count = 0U;
            return;
        }
        if (++frame_trace_arm_count < 2U) return;
        frame_trace_started = 1U;
        frame_trace_start = HAL_GetTick();
    }
    FrameTrace *row = &frame_trace[frame_trace_used];
    row->tick = HAL_GetTick() - frame_trace_start;
    row->yin_tenths = (uint32_t)(yin_frequency_hz * 10.0f + 0.5f);
    row->vco_tenths = (uint32_t)(vco_target_frequency_hz * 10.0f + 0.5f);
    row->p2p = yin_peak_to_peak;
    row->plucks = vca_pluck_count;
    row->processing_ms = (uint16_t)yin_processing_ms;
    row->guitar_duty = (uint8_t)guitar_duty_percent;
    row->applied_duty = (uint8_t)vca_applied_duty_percent;
    row->signal = pitch_signal_active;
    row->low_rejected = (uint8_t)yin_low_candidate_rejected;
    frame_trace_used++;
}

static void Service_Frame_Trace(void)
{
    if (SWEEP_ONLY_OUTPUT || Calibration_IsActive() ||
        frame_trace_used < FRAME_TRACE_COUNT || frame_trace_end_sent ||
        huart2.gState != HAL_UART_STATE_READY || !Background_HasBudget())
        return;

    int length;
    if (!frame_trace_header_sent)
    {
        length = snprintf(frame_trace_message, sizeof(frame_trace_message),
            "TRACE BEGIN: index,ms,YIN_Hz,VCO_Hz,P2P,PLUCK,DUTY,APPLIED,SIG,LOWREJ,YMS\r\n");
    }
    else if (frame_trace_sent < frame_trace_used)
    {
        const FrameTrace *row = &frame_trace[frame_trace_sent];
        length = snprintf(frame_trace_message, sizeof(frame_trace_message),
            "TRACE,%lu,%lu,%lu.%lu,%lu.%lu,%lu,%lu,%u,%u,%u,%u,%u\r\n",
            (unsigned long)frame_trace_sent,
            (unsigned long)row->tick,
            (unsigned long)(row->yin_tenths / 10U),
            (unsigned long)(row->yin_tenths % 10U),
            (unsigned long)(row->vco_tenths / 10U),
            (unsigned long)(row->vco_tenths % 10U),
            (unsigned long)row->p2p,
            (unsigned long)row->plucks,
            (unsigned int)row->guitar_duty,
            (unsigned int)row->applied_duty,
            (unsigned int)row->signal,
            (unsigned int)row->low_rejected,
            (unsigned int)row->processing_ms);
    }
    else
    {
        length = snprintf(frame_trace_message, sizeof(frame_trace_message),
                          "TRACE END\r\n");
    }
    if (length <= 0 || length >= (int)sizeof(frame_trace_message))
    {
        uart_report_errors++;
        frame_trace_end_sent = 1U;
        return;
    }
    if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)frame_trace_message,
                             (uint16_t)length) != HAL_OK)
    {
        uart_report_errors++;
        return;
    }
    if (!frame_trace_header_sent) frame_trace_header_sent = 1U;
    else if (frame_trace_sent < frame_trace_used) frame_trace_sent++;
    else frame_trace_end_sent = 1U;
}


static void Reset_Repeat_Attack(int32_t key, float frequency)
{
    RepeatAttackState *s = &repeat_attack;
    s->note_key = key;
    s->window = frequency > 0.0f
        ? (uint32_t)(2.0f * GUITAR_SAMPLE_RATE_HZ / frequency + 0.5f) : 512U;
    if (s->window < 256U) s->window = 256U;
    if (s->window > VCA_REPEAT_RING_SIZE) s->window = VCA_REPEAT_RING_SIZE;
    s->filled = s->position = s->clock = s->last_onset = s->pending_at = 0U;
    s->last_dispatch = 0U;
    s->sum = 0;
    s->squares = 0U;
    s->slow_power = s->previous_power = 0.0f;
    s->power_valid = s->armed = s->onset_seen = s->pending = s->dispatch_seen = 0U;
    s->skipped = adc_skipped_events;
    s->rejected = adc_rejected_halves;
}

/* Scan captured samples, not a timer-generated tremolo. Extra events are
 * emitted only after the current note matches the previous detected note.
 * No pitch, DAC, YIN, guitar-amplitude or ARPEG state is changed here.
 */
static void Update_Repeat_Attack(const uint16_t *frame, uint8_t legacy_pluck)
{
    RepeatAttackState *s = &repeat_attack;
    if (Arpeggiator_GetMode() != ARPEG_OFF)
    {
        s->note_key = -1;
        s->pending = 0U;
        return;
    }
    uint8_t valid = yin_frequency_hz > 0.0f && isfinite(yin_frequency_hz) &&
        guitar_note.note_index >= 0;
    int32_t key = valid ? guitar_note.octave * 12 + guitar_note.note_index : -1;
    uint8_t new_note = valid && key != s->note_key;
    if (new_note || (valid &&
        (s->skipped != adc_skipped_events || s->rejected != adc_rejected_halves)))
    {
        Reset_Repeat_Attack(key, yin_frequency_hz);
        new_note = 1U;
    }
    if (s->note_key < 0) return;

    uint32_t gap = (uint32_t)(GUITAR_SAMPLE_RATE_HZ * VCA_REPEAT_GAP_MS / 1000.0f);
    uint32_t expiry = (uint32_t)(GUITAR_SAMPLE_RATE_HZ * VCA_REPEAT_PENDING_MS / 1000.0f);
    float alpha = (float)VCA_REPEAT_BLOCK /
        (0.080f * GUITAR_SAMPLE_RATE_HZ + (float)VCA_REPEAT_BLOCK);
    for (uint32_t i = 0U; i < GUITAR_SAMPLE_COUNT; i++)
    {
        int32_t value = (int32_t)frame[i] - 2048;
        if (s->filled == s->window)
        {
            int32_t old = s->ring[s->position];
            s->sum -= old;
            s->squares -= (uint32_t)(old * old);
        }
        else s->filled++;
        s->ring[s->position] = (int16_t)value;
        if (++s->position >= s->window) s->position = 0U;
        s->sum += value;
        s->squares += (uint32_t)(value * value);
        s->clock++;
        if ((s->clock % VCA_REPEAT_BLOCK) != 0U || s->filled < s->window)
            continue;
        float mean = (float)s->sum / (float)s->window;
        float power = (float)s->squares / (float)s->window - mean * mean;
        if (power < 0.0f) power = 0.0f;
        if (!s->power_valid)
        {
            s->previous_power = s->slow_power = power;
            s->power_valid = s->armed = 1U;
            continue;
        }
        if (power <= s->slow_power * VCA_REPEAT_REARM_RATIO)
            s->armed = 1U;
        if (s->armed && power >= VCA_REPEAT_MIN_POWER &&
            power > s->slow_power * VCA_REPEAT_POWER_RATIO &&
            power > s->previous_power * VCA_REPEAT_STEP_RATIO &&
            power - s->previous_power >= VCA_REPEAT_MIN_POWER_RISE &&
            (!s->onset_seen || (uint32_t)(s->clock - s->last_onset) >= gap))
        {
            s->pending = 1U;
            s->pending_at = s->last_onset = s->clock;
            s->onset_seen = 1U;
            s->armed = 0U;
        }
        s->slow_power += alpha * (power - s->slow_power);
        s->previous_power = power;
    }
    if (s->pending && (uint32_t)(s->clock - s->pending_at) > expiry)
        s->pending = 0U;
    if (legacy_pluck)
    {
        /* The old detector already articulated this pick. Do not double it. */
        s->last_dispatch = s->pending ? s->pending_at : s->clock;
        s->dispatch_seen = 1U;
        s->pending = 0U;
        return;
    }
    if (new_note)
    {
        s->pending = 0U;
        return;
    }
    if (valid && s->pending &&
        (!s->dispatch_seen || (uint32_t)(s->pending_at - s->last_dispatch) >= gap))
    {
        vca_retrigger_pending = 2U;
        vca_pluck_count++;
        vca_repeat_pluck_count++;
        s->last_dispatch = s->pending_at;
        s->dispatch_seen = 1U;
        s->pending = 0U;
    }
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
