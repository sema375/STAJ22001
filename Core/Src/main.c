/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 3 Faz RMS Ölçümü, Parçalı Lineer İnterpolasyon, Histerezisli Gecikmeli DG/YG Röle,
  *                   Faz Yokluğu ve Yetersiz Besleme Öncelikli Alarm Mantığı (STM32G030F6)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint16_t adc;
  float val;
} CalibrationPoint;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLE_COUNT 100
#define ADC_CHANNEL_COUNT 8
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
uint16_t adc_buffer[SAMPLE_COUNT][ADC_CHANNEL_COUNT];

volatile uint8_t timer_1ms_flag = 0;
volatile uint16_t sample_index = 0;
volatile uint8_t rms_ready_flag = 0;

/* Faz Değişkenleri */
float l1_rms_raw = 0.0f;
float l1_minus_ref_rms_raw = 0.0f;
float actual_voltage_rms = 0.0f;

float l2_rms_raw = 0.0f;
float l2_minus_ref_rms_raw = 0.0f;
float actual_voltage_l2_rms = 0.0f;

float l3_rms_raw = 0.0f;
float l3_minus_ref_rms_raw = 0.0f;
float actual_voltage_l3_rms = 0.0f;

/* 3 Fazın Ortalama Gerilimi */
float average_voltage_3phase = 0.0f;

float ref_rms_raw = 0.0f;

/* Ham ADC Okumaları */
uint16_t live_adc_l1   = 0;
uint16_t live_adc_l2   = 0;
uint16_t live_adc_l3   = 0;
uint16_t live_adc_ref  = 0;
uint16_t live_adc_high = 0;
uint16_t live_adc_rst  = 0;
uint16_t live_adc_dly  = 0;
uint16_t live_adc_low  = 0;

/* Potansiyometre Değerleri */
float dg_val  = 0.0f;
float yg_val  = 0.0f;
float dt_val  = 0.0f;
float rt_val  = 0.0f;

/* Filtreleme Değişkenleri (Zıplamayı önlemek için) */
float filtered_dg_val = 0.0f;
float filtered_yg_val = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
void Calculate_RMS_Raw(void);
float Calculate_Actual_Voltage_L1(float x_raw_rms);
float Calculate_Actual_Voltage_L2(float x_raw_rms);
float Calculate_Actual_Voltage_L3(float x_raw_rms);

static float Interpolate(uint16_t raw_adc, const CalibrationPoint table[], uint8_t size);
float Calculate_Pot_Dt(uint16_t adc_raw);
float Calculate_Pot_Rt(uint16_t adc_raw);
float Calculate_Pot_DG(uint16_t adc_raw);
float Calculate_Pot_YG(uint16_t adc_raw);

void Process_Flasher_Logic(uint8_t flash_dg, uint8_t flash_yg, uint8_t flash_on);
void Process_Protection_Logic(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    timer_1ms_flag = 1;
  }
}

float Calculate_Actual_Voltage_L1(float x_raw_rms)
{
  const float k_l1 = 0.1832f;
  float voltage = x_raw_rms * k_l1;
  if (voltage < 3.0f) voltage = 0.0f;
  return voltage;
}

float Calculate_Actual_Voltage_L2(float x_raw_rms)
{
  const float k_l2 = 0.1856f;
  float voltage = x_raw_rms * k_l2;
  if (voltage < 3.0f) voltage = 0.0f;
  return voltage;
}

float Calculate_Actual_Voltage_L3(float x_raw_rms)
{
  const float k_l3 = 0.1849f;
  float voltage = x_raw_rms * k_l3;
  if (voltage < 3.0f) voltage = 0.0f;
  return voltage;
}

static float Interpolate(uint16_t raw_adc, const CalibrationPoint table[], uint8_t size)
{
  if (raw_adc <= table[0].adc) return table[0].val;
  if (raw_adc >= table[size - 1].adc) return table[size - 1].val;

  for (uint8_t i = 0; i < size - 1; i++)
  {
    if (raw_adc >= table[i].adc && raw_adc <= table[i+1].adc)
    {
      double dy = (double)table[i+1].val - (double)table[i].val;
      double dx = (double)table[i+1].adc - (double)table[i].adc;
      double slope = dy / dx;
      double diff_x = (double)raw_adc - (double)table[i].adc;

      return (float)((double)table[i].val + (slope * diff_x));
    }
  }
  return table[size - 1].val;
}

float Calculate_Pot_YG(uint16_t adc_raw)
{
  static const CalibrationPoint yg_table[] = {
      {0,      0.0f},
      {190,    240.0f},
      {1013,   250.0f},
      {1968,   260.0f},
      {2653,   270.0f},
      {3327,   280.0f},
      {3924,   290.0f},
      {4055,   300.0f}
  };
  return Interpolate(adc_raw, yg_table, sizeof(yg_table)/sizeof(yg_table[0]));
}

float Calculate_Pot_DG(uint16_t adc_raw)
{
  static const CalibrationPoint dg_table[] = {
      {0,      0.0f},
      {230,    150.0f},
      {937,    160.0f},
      {1324,   170.0f},
      {1917,   180.0f},
      {2617,   190.0f},
      {3525,   200.0f},
      {4085,   210.0f}
  };
  return Interpolate(adc_raw, dg_table, sizeof(dg_table)/sizeof(dg_table[0]));
}

float Calculate_Pot_Dt(uint16_t adc_raw)
{
  static const CalibrationPoint dt_table[] = {
    {0,    0.1f},
    {1000, 5.0f},
    {2000, 10.0f},
    {3000, 15.0f},
    {4095, 20.0f}
  };
  return Interpolate(adc_raw, dt_table, sizeof(dt_table)/sizeof(dt_table[0]));
}

float Calculate_Pot_Rt(uint16_t adc_raw)
{
  static const CalibrationPoint rt_table[] = {
    {0,    0.1f},
    {1000, 5.0f},
    {2000, 10.0f},
    {3000, 15.0f},
    {4095, 20.0f}
  };
  return Interpolate(adc_raw, rt_table, sizeof(rt_table)/sizeof(rt_table[0]));
}

void Calculate_RMS_Raw(void)
{
  if (!rms_ready_flag) return;

  double sum_l1 = 0.0, sum_l2 = 0.0, sum_l3 = 0.0, sum_ref = 0.0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
  {
    sum_l1  += (double)adc_buffer[i][0];
    sum_l2  += (double)adc_buffer[i][1];
    sum_l3  += (double)adc_buffer[i][2];
    sum_ref += (double)adc_buffer[i][3];
  }

  double avg_l1  = sum_l1 / SAMPLE_COUNT;
  double avg_l2  = sum_l2 / SAMPLE_COUNT;
  double avg_l3  = sum_l3 / SAMPLE_COUNT;
  double avg_ref = sum_ref / SAMPLE_COUNT;

  double sum_diff_l1_sq = 0.0, sum_diff_l2_sq = 0.0, sum_diff_l3_sq = 0.0;
  double sum_l1_sq = 0.0, sum_l2_sq = 0.0, sum_l3_sq = 0.0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
  {
    double raw_l1 = (double)adc_buffer[i][0];
    double raw_l2 = (double)adc_buffer[i][1];
    double raw_l3 = (double)adc_buffer[i][2];

    double ac_l1 = raw_l1 - avg_l1;
    double ac_l2 = raw_l2 - avg_l2;
    double ac_l3 = raw_l3 - avg_l3;

    sum_diff_l1_sq += ac_l1 * ac_l1;
    sum_diff_l2_sq += ac_l2 * ac_l2;
    sum_diff_l3_sq += ac_l3 * ac_l3;

    sum_l1_sq += raw_l1 * raw_l1;
    sum_l2_sq += raw_l2 * raw_l2;
    sum_l3_sq += raw_l3 * raw_l3;
  }

  l1_rms_raw           = sqrtf((float)(sum_l1_sq / SAMPLE_COUNT));
  l1_minus_ref_rms_raw = sqrtf((float)(sum_diff_l1_sq / SAMPLE_COUNT));

  l2_rms_raw           = sqrtf((float)(sum_l2_sq / SAMPLE_COUNT));
  l2_minus_ref_rms_raw = sqrtf((float)(sum_diff_l2_sq / SAMPLE_COUNT));

  l3_rms_raw           = sqrtf((float)(sum_l3_sq / SAMPLE_COUNT));
  l3_minus_ref_rms_raw = sqrtf((float)(sum_diff_l3_sq / SAMPLE_COUNT));

  ref_rms_raw          = (float)avg_ref;

  actual_voltage_rms    = Calculate_Actual_Voltage_L1(l1_minus_ref_rms_raw);
  actual_voltage_l2_rms = Calculate_Actual_Voltage_L2(l2_minus_ref_rms_raw);
  actual_voltage_l3_rms = Calculate_Actual_Voltage_L3(l3_minus_ref_rms_raw);

  /* 3 Fazın Ortalama Gerilimini Hesapla */
  average_voltage_3phase = (actual_voltage_rms + actual_voltage_l2_rms + actual_voltage_l3_rms) / 3.0f;

  live_adc_l1   = adc_buffer[SAMPLE_COUNT - 1][0];
  live_adc_l2   = adc_buffer[SAMPLE_COUNT - 1][1];
  live_adc_l3   = adc_buffer[SAMPLE_COUNT - 1][2];
  live_adc_ref  = adc_buffer[SAMPLE_COUNT - 1][3];
  live_adc_high = adc_buffer[SAMPLE_COUNT - 1][5];
  live_adc_rst  = adc_buffer[SAMPLE_COUNT - 1][6];
  live_adc_dly  = adc_buffer[SAMPLE_COUNT - 1][7];
  live_adc_low  = adc_buffer[SAMPLE_COUNT - 1][4];

  float raw_dg = Calculate_Pot_DG(live_adc_low);
  float raw_yg = Calculate_Pot_YG(live_adc_high);

  /* ADC Gürültüsünü Önlemek İçin Alçak Geçiren Filtre */
  filtered_dg_val = (filtered_dg_val * 0.9f) + (raw_dg * 0.1f);
  filtered_yg_val = (filtered_yg_val * 0.9f) + (raw_yg * 0.1f);

  dg_val  = filtered_dg_val;
  yg_val  = filtered_yg_val;

  dt_val  = Calculate_Pot_Dt(live_adc_rst);
  rt_val  = Calculate_Pot_Rt(live_adc_dly);

  rms_ready_flag = 0;
}

/**
  * @brief Hata ve Flaşör Mantığı Yönetimi (250ms periyot)
  */
void Process_Flasher_Logic(uint8_t flash_dg, uint8_t flash_yg, uint8_t flash_on)
{
  static uint32_t last_flash_tick = 0;
  static uint8_t flash_state = 0;
  uint32_t current_tick = HAL_GetTick();

  if ((current_tick - last_flash_tick) >= 250)
  {
    last_flash_tick = current_tick;
    flash_state = !flash_state;
  }

  /* DG LED Kontrolü (PB3 / GPIOB) */
  if (flash_dg)
  {
    HAL_GPIO_WritePin(GPIOB, DG_Pin, flash_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOB, DG_Pin, GPIO_PIN_RESET);
  }

  /* YG LED Kontrolü (PA12 / GPIOA) */
  if (flash_yg)
  {
    HAL_GPIO_WritePin(GPIOA, YG_Pin, flash_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, YG_Pin, GPIO_PIN_RESET);
  }

  /* ON LED Kontrolü (PA11 / GPIOA) */
  if (flash_on)
  {
    HAL_GPIO_WritePin(GPIOA, ON_Pin, flash_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, ON_Pin, GPIO_PIN_SET);
  }
}

/**
  * @brief Öncelikli Koruma, Histerezis ve Gecikmeli Röle/LED Yönetimi
  */
void Process_Protection_Logic(void)
{
  static uint32_t fault_start_tick = 0;
  static uint32_t recovery_start_tick = 0;
  static uint8_t timing_fault_active = 0;
  static uint8_t timing_recovery_active = 0;

  // Histerezis kalıcılık hafızaları (Sınırda titreşimi önlemek için)
  static uint8_t dg_fault_latch = 0;
  static uint8_t yg_fault_latch = 0;

  uint32_t current_tick = HAL_GetTick();
  uint8_t is_fault_condition = 0;
  uint8_t is_dg_flash = 0;
  uint8_t is_yg_flash = 0;
  uint8_t is_on_flash = 0;
  uint8_t dg_steady = 0;
  uint8_t yg_steady = 0;

  /* ÖNCELİK 1: Faz Yokluğu Tespiti (Herhangi bir faz < 115V / Un/2) */
  uint8_t l1_loss = (actual_voltage_rms > 3.0f && actual_voltage_rms < 115.0f);
  uint8_t l2_loss = (actual_voltage_l2_rms > 3.0f && actual_voltage_l2_rms < 115.0f);
  uint8_t l3_loss = (actual_voltage_l3_rms > 3.0f && actual_voltage_l3_rms < 115.0f);

  if (l1_loss || l2_loss || l3_loss)
  {
    is_fault_condition = 1;
    is_on_flash = 1;   // Yalnızca ON ledi flaşör yapar
  }
  else
  {
    /* ÖNCELİK 2: Yetersiz Besleme Tespiti (3 faz ortalaması < 115V / Un/2) -> ON, DG, YG flaşör yapar */
    if (average_voltage_3phase < 115.0f && average_voltage_3phase > 3.0f)
    {
      is_fault_condition = 1;
      is_dg_flash = 1;
      is_yg_flash = 1;
      is_on_flash = 1;
    }
    else
    {
      /* Normal Düşük Gerilim (DG) Hatası - Kararlı Histerezis (±3V ölü bölge) */
      if (dg_val > 0.0f)
      {
        if (!dg_fault_latch && actual_voltage_rms < dg_val) {
          dg_fault_latch = 1;
        } else if (dg_fault_latch && actual_voltage_rms >= (dg_val + 3.0f)) {
          dg_fault_latch = 0;
        }
      }
      else {
        dg_fault_latch = 0;
      }

      if (dg_fault_latch)
      {
        dg_steady = 1;
        is_fault_condition = 1;
      }

      /* Normal Yüksek Gerilim (YG) Hatası - Kararlı Histerezis (±3V ölü bölge) */
      if (yg_val > 0.0f)
      {
        if (!yg_fault_latch && actual_voltage_rms > yg_val) {
          yg_fault_latch = 1;
        } else if (yg_fault_latch && actual_voltage_rms <= (yg_val - 3.0f)) {
          yg_fault_latch = 0;
        }
      }
      else {
        yg_fault_latch = 0;
      }

      if (yg_fault_latch)
      {
        yg_steady = 1;
        is_fault_condition = 1;
      }
    }
  }

  /* Röle Çekme (RT) ve Bırakma (DT) Gecikme Mantığı (PB7) ve Zaman Sayıyor LED Durumu */
  if (is_fault_condition)
  {
    timing_recovery_active = 0;

    if (!timing_fault_active)
    {
      fault_start_tick = current_tick;
      timing_fault_active = 1;
    }

    uint32_t dt_ms = (uint32_t)(dt_val * 1000.0f);
    if ((current_tick - fault_start_tick) < dt_ms)
    {
      // Zaman Sayıyor Sürecindeyiz: Röle hala çekili (RLY yanıyor), İlgili hata flaşör yapar
      HAL_GPIO_WritePin(GPIOB, relay_Pin, GPIO_PIN_SET);
      if (dg_steady) is_dg_flash = 1; // DG zaman sayarken flaşör yapar
      if (yg_steady) is_yg_flash = 1; // YG zaman sayarken flaşör yapar
      dg_steady = 0;
      yg_steady = 0;
    }
    else
    {
      // Zaman doldu, röle bırakır
      HAL_GPIO_WritePin(GPIOB, relay_Pin, GPIO_PIN_RESET);
    }
  }
  else
  {
    timing_fault_active = 0;

    if (HAL_GPIO_ReadPin(GPIOB, relay_Pin) == GPIO_PIN_RESET)
    {
      if (!timing_recovery_active)
      {
        recovery_start_tick = current_tick;
        timing_recovery_active = 1;
      }
      else
      {
        uint32_t rt_ms = (uint32_t)(rt_val * 1000.0f);
        if ((current_tick - recovery_start_tick) >= rt_ms)
        {
          HAL_GPIO_WritePin(GPIOB, relay_Pin, GPIO_PIN_SET);
        }
      }
    }
    else
    {
      timing_recovery_active = 0;
    }
  }

  /* LED Sürüş Yönetimi (Flaşör Fonksiyonu Çağrısı) */
  Process_Flasher_Logic(is_dg_flash, is_yg_flash, is_on_flash);

  /* DG LED Sabit Yanma Durumu */
  if (!is_dg_flash)
  {
    if (dg_steady)
    {
      HAL_GPIO_WritePin(GPIOB, DG_Pin, GPIO_PIN_SET);
    }
    else if (!is_fault_condition && average_voltage_3phase >= 115.0f && !l1_loss && !l2_loss && !l3_loss)
    {
      // Normal çalışma durumunda DG sönük
      HAL_GPIO_WritePin(GPIOB, DG_Pin, GPIO_PIN_RESET);
    }
  }

  /* YG LED Sabit Yanma Durumu */
  if (!is_yg_flash)
  {
    if (yg_steady)
    {
      HAL_GPIO_WritePin(GPIOA, YG_Pin, GPIO_PIN_SET);
    }
    else if (!is_fault_condition && average_voltage_3phase >= 115.0f && !l1_loss && !l2_loss && !l3_loss)
    {
      // Normal çalışma durumunda YG sönük
      HAL_GPIO_WritePin(GPIOA, YG_Pin, GPIO_PIN_RESET);
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (timer_1ms_flag && !rms_ready_flag)
    {
      timer_1ms_flag = 0;

      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_buffer[sample_index][0], ADC_CHANNEL_COUNT);

      sample_index++;

      if (sample_index >= SAMPLE_COUNT)
      {
        sample_index = 0;
        rms_ready_flag = 1;
      }
    }

    if (rms_ready_flag)
    {
      Calculate_RMS_Raw();
    }

    Process_Protection_Logic();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 8;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_79CYCLES_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_8;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, relay_Pin|DG_Pin, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(GPIOA, ON_Pin|YG_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = relay_Pin|DG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = ON_Pin|YG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
