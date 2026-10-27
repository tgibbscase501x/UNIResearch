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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "arm_math.h"
#include "ads131m02.h"
#include "pqcalcs.h"
#include "filtercoeff.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define EVENT_LOG_SIZE 20u

typedef struct {
	uint32_t header;
	float32_t voltage_rms;
	float32_t current_rms;
	float32_t frequency;
	float32_t active_power;
	float32_t reactive_power;
	float32_t apparent_power;
	float32_t pf;
	//uint16_t cnt;
	//float32_t data_ch0[256u];
	//float32_t data_ch1[256u];
} Packet_t;

typedef enum {
	EVENT_NONE = 0x0u,
	EVENT_OV = 0x01u,
	EVENT_UV = 0x04u,
	EVENT_OF = 0x08u,
	EVENT_UF = 0x10u,
	EVENT_THD = 0x20u
} EventType_t;

typedef struct {
	EventType_t type;
	uint32_t time_ms;
	float32_t value;
} TransientEvent_t;

typedef struct {
	uint8_t index;
	TransientEvent_t events[EVENT_LOG_SIZE];
} EventLog_t;

typedef enum {
	ERROR_NONE = 0u,
	ERROR_SPI =	0b00000001,
	ERROR_BUFFER_OVERRUN = 0b00000010,
	ERROR_UART = 0b00000100,
	ERROR_SPI_BUSY = 0b00001000
} Errors_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_COUNTS_24BIT 		8388608.0f
#define ADC_VREF					1.2f
#define ADC_PACKET_SIZE			12u
#define ADC_SCALE 				(ADC_VREF / ADC_COUNTS_24BIT)
#define CURRENT_SCALE 			77.04f
#define VOLTAGE_SCALE			401.399f
#define PACKET_HEADER 			0x10101010u

#define FIR_BLOCK_SIZE 			2048u

#define OV_SETPOINT 				253.0f
#define UV_SETPOINT 				200.0f
#define OF_SETPOINT 				51.0f
#define UF_SETPOINT 				49.0f
#define THD_SETPOINT 			0.01f

#define FILTER_STAGES 2u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim17;

/* USER CODE BEGIN PV */
volatile uint8_t spi_busy = 0u, sync_sample_ready = 0u, errors = ERROR_NONE;
uint8_t adc_stream_enabled = 0u, zero_armed = 0u, fault = 0u, data_ready = 0u;
uint8_t spi_rx_buff[ADC_PACKET_SIZE] = {0u}, spi_tx_buff[ADC_PACKET_SIZE] = {0u};

float32_t prev_voltage_samp[256u] = {0.0f}, prev_voltage = 0.0f, power = 0.0f, harmonic_volt = 0.0f;
uint8_t prev_voltage_buffindex = 0u, ninety_period = 158u;

arm_biquad_cascade_df2T_instance_f32 filter;
//static float32_t iir_state[4u];
static float32_t iir_state[2 * FILTER_STAGES];

/*static const float32_t coeffs[10u] = {
	    // Stage 1: b0, b1, b2, a1, a2
	     0.001137305517f,
	     0.002274611033f,
	     0.001137305517f,
	     1.953126192f,
	    -0.9564402699f,

	    // Stage 2: b0, b1, b2, a1, a2
	     0.000585535055f,
	     0.001171070110f,
	     0.000585535055f,
	     1.894764781f,
	    -0.8979798555f
};*/

static const float32_t coeffs[5 * FILTER_STAGES] = {
    // Stage 1
    3.248442590e-05f,   // b0
    6.496885180e-05f,   // b1
    3.248442590e-05f,   // b2
    1.991164804f,      // -a1
   -0.9912947416f,     // -a2

    // Stage 2
    3.228569039e-05f,   // b0
    6.457138078e-05f,   // b1
    3.228569039e-05f,   // b2
    1.978983045f,      // -a1
   -0.9791121483f      // -a2
};

Packet_t data_pack = {
	.header = PACKET_HEADER,
	//.data_ch0 = {0.0f},
	//.data_ch1 = {0.0f}
};

EventLog_t eventlog = {0u};

CycleBuffer_t cycle_buffer;
CycleResults_t cycle_results;

arm_fir_decimate_instance_f32 decimator;
float32_t fir_state[FIR_TAPS + BLOCK_SIZE - 1u];
float32_t fir_output[BLOCK_SIZE / DECIM_FACTOR];
float32_t fir_input[BLOCK_SIZE];
uint16_t fir_samp_cnt = 0u;

Goertzel_t freq;

uint8_t cyc_cnt = 0u;

CapResults_t test;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM17_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void record_event(EventLog_t *log, EventType_t event_type, float32_t value) {
	if((log == NULL) || (event_type == EVENT_NONE)) return;

    uint8_t index = log->index;
    if(index >= EVENT_LOG_SIZE) index = 0u;
    log->events[index].type = event_type;
    log->events[index].time_ms = HAL_GetTick();
    log->events[index].value = value;
    log->index = index + 1u;
    return;
}

static int32_t adc_Convert24BitSigned(const uint8_t *data, uint8_t offset) {
	if(data == NULL) return 0;
	uint32_t raw = ((uint32_t)data[offset] << 16u) | ((uint32_t)data[(offset + 1u)] << 8u)  |
		   ((uint32_t)data[(offset + 2u)]);
	if((raw & 0x00800000u) != 0u) {
	  raw |= 0xff000000u;
	}
	return (int32_t)raw;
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
  MX_SPI2_Init();
  MX_TIM17_Init();
  MX_USB_Device_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  //setup_DMA();
  if(HAL_TIM_Base_Start(&htim1) != HAL_OK) Error_Handler();
  arm_biquad_cascade_df2T_init_f32(&filter, FILTER_STAGES, coeffs, iir_state);
  arm_status status = arm_fir_decimate_init_f32(&decimator, FIR_TAPS,
      DECIM_FACTOR, fir_coeffs, fir_state, BLOCK_SIZE);
  if(adc_Init(0x8134A6u, 0x800000) != ADC_OK) Error_Handler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1) {
	  /*if(EXTI_Triggered == 1u) {
		  uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
		  EXTI_Triggered = 0u;
		  if(adc_stream_enabled == 1u) {
			  //if(spi_busy == 1u) errors |= ERROR_BUFFER_OVERRUN;
			  if(spi_busy == 1u) errors |= ERROR_SPI_BUSY;
			  else {
				  spi_busy = 1u;
				  dma_start_time = (uint16_t)TIM1->CNT;
				  adc_ReadValues_DMA(spi_tx_buff, spi_rx_buff);
				  elapsed = (uint16_t)(__HAL_TIM_GET_COUNTER(&htim1) - start);
			  }
		  }
	  }*/

	  if(sync_sample_ready) {
		  LL_GPIO_SetOutputPin(LED_GPIO_Port, LED_Pin);
		  sync_sample_ready = 0u;

		  int32_t ch0 = adc_Convert24BitSigned(spi_rx_buff, 3u);
		  int32_t ch1 = adc_Convert24BitSigned(spi_rx_buff, 6u);
		  float32_t voltage = (float32_t)ch0 * ADC_SCALE * VOLTAGE_SCALE;
		  float32_t current = (float32_t)ch1 * (-ADC_SCALE) * CURRENT_SCALE;

		  float32_t voltage_filtered = 0.0f;
		  arm_biquad_cascade_df2T_f32(&filter, &voltage, &voltage_filtered, 1u);

		  //update_goertzel(&freq, voltage);

		  prev_voltage_samp[prev_voltage_buffindex] = voltage;
		  prev_voltage_buffindex++;

		  // Zero crossing detector for frequency calculation
		  if(voltage_filtered < -0.01f) {
		    zero_armed = 1u;
		  }

		  if((zero_armed != 0u) && (prev_voltage < 0.0f) && (voltage_filtered >= 0.0f)) {
			  cyc_cnt++;
			  end_cycle(&cycle_buffer, &cycle_results, voltage_filtered, prev_voltage);
			  /*data_pack.voltage_rms = cycle_results.voltage_rms;
			  data_pack.current_rms = cycle_results.current_rms;
			  data_pack.frequency = cycle_results.freq;
			  data_pack.active_power = cycle_results.active_power;
			  data_pack.reactive_power = cycle_results.reactive_power;
			  data_pack.apparent_power = cycle_results.apparent_power;
			  data_pack.pf = cycle_results.pf;*/
			  zero_armed = 0u;
			  //data_ready = 1u;
			  ninety_period = (uint8_t)cycle_results.ninety_period;

			  if(cyc_cnt >= 10) {
				  ten_cycle_calc(&cycle_buffer, &test);
				  data_pack.voltage_rms = cycle_results.voltage_rms;
				  data_pack.current_rms = cycle_results.current_rms;
				  data_pack.frequency = cycle_results.freq;
				  data_pack.active_power = test.active_power;
				  data_pack.reactive_power = test.reactive_power;
				  data_pack.apparent_power = test.apparent_power;
				  data_pack.pf = test.pf;
				  data_ready = 1u;
			  }

				  // Transient event detection and recording (per cycle)
				  /*if(voltage_rms >= OV_SETPOINT) {
					  if((fault & EVENT_OV) == 0u) {
						  record_event(&eventlog, EVENT_OV, voltage_rms);
						  fault |= EVENT_OV;
					  }
				  } else if(voltage_rms <= UV_SETPOINT) {
					  if((fault & EVENT_UV) == 0u) {
						  record_event(&eventlog, EVENT_UV, voltage_rms);
						  fault |= EVENT_UV;
					  }
				  } else fault &= ~(EVENT_OV | EVENT_UV);

				  if(freq >= OF_SETPOINT) {
					  if((fault & EVENT_OF) == 0u) {
						  record_event(&eventlog, EVENT_OF, freq);
						  fault |= EVENT_OF;
					  }
				  } else if(freq <= UF_SETPOINT) {
					  if((fault & EVENT_UF) == 0u) {
						  record_event(&eventlog, EVENT_UF, freq);
						  fault |= EVENT_UF;
					  }
				  } else fault &= ~(EVENT_OF | EVENT_UF);*/
			  //}
		  }
		  uint8_t read_index = (uint8_t)(prev_voltage_buffindex - ninety_period);
	  	  update_cycle(&cycle_buffer, prev_voltage_samp[read_index], voltage, current);
		  prev_voltage = voltage_filtered;

		  if(data_ready == 1u) {
			  data_ready = 0u;
			  CDC_Transmit_FS((uint8_t*)&data_pack, sizeof(data_pack)); // Transmit data over USB
		  }
		  LL_GPIO_ResetOutputPin(LED_GPIO_Port, LED_Pin);
	  }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 28;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  LL_SPI_InitTypeDef SPI_InitStruct = {0};

  LL_GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Peripheral clock enable */
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_SPI2);

  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);
  /**SPI2 GPIO Configuration
  PB13   ------> SPI2_SCK
  PB14   ------> SPI2_MISO
  PB15   ------> SPI2_MOSI
  */
  GPIO_InitStruct.Pin = LL_GPIO_PIN_13;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_ALTERNATE;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  GPIO_InitStruct.Alternate = LL_GPIO_AF_5;
  LL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LL_GPIO_PIN_14;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_ALTERNATE;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  GPIO_InitStruct.Alternate = LL_GPIO_AF_5;
  LL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LL_GPIO_PIN_15;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_ALTERNATE;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  GPIO_InitStruct.Alternate = LL_GPIO_AF_5;
  LL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* SPI2 DMA Init */

  /* SPI2_RX Init */
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_CHANNEL_2, LL_DMAMUX_REQ_SPI2_RX);

  LL_DMA_SetDataTransferDirection(DMA1, LL_DMA_CHANNEL_2, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);

  LL_DMA_SetChannelPriorityLevel(DMA1, LL_DMA_CHANNEL_2, LL_DMA_PRIORITY_MEDIUM);

  LL_DMA_SetMode(DMA1, LL_DMA_CHANNEL_2, LL_DMA_MODE_NORMAL);

  LL_DMA_SetPeriphIncMode(DMA1, LL_DMA_CHANNEL_2, LL_DMA_PERIPH_NOINCREMENT);

  LL_DMA_SetMemoryIncMode(DMA1, LL_DMA_CHANNEL_2, LL_DMA_MEMORY_INCREMENT);

  LL_DMA_SetPeriphSize(DMA1, LL_DMA_CHANNEL_2, LL_DMA_PDATAALIGN_BYTE);

  LL_DMA_SetMemorySize(DMA1, LL_DMA_CHANNEL_2, LL_DMA_MDATAALIGN_BYTE);

  /* SPI2_TX Init */
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_CHANNEL_3, LL_DMAMUX_REQ_SPI2_TX);

  LL_DMA_SetDataTransferDirection(DMA1, LL_DMA_CHANNEL_3, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);

  LL_DMA_SetChannelPriorityLevel(DMA1, LL_DMA_CHANNEL_3, LL_DMA_PRIORITY_MEDIUM);

  LL_DMA_SetMode(DMA1, LL_DMA_CHANNEL_3, LL_DMA_MODE_NORMAL);

  LL_DMA_SetPeriphIncMode(DMA1, LL_DMA_CHANNEL_3, LL_DMA_PERIPH_NOINCREMENT);

  LL_DMA_SetMemoryIncMode(DMA1, LL_DMA_CHANNEL_3, LL_DMA_MEMORY_INCREMENT);

  LL_DMA_SetPeriphSize(DMA1, LL_DMA_CHANNEL_3, LL_DMA_PDATAALIGN_BYTE);

  LL_DMA_SetMemorySize(DMA1, LL_DMA_CHANNEL_3, LL_DMA_MDATAALIGN_BYTE);

  /* SPI2 interrupt Init */
  NVIC_SetPriority(SPI2_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),0, 0));
  NVIC_EnableIRQ(SPI2_IRQn);

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  SPI_InitStruct.TransferDirection = LL_SPI_FULL_DUPLEX;
  SPI_InitStruct.Mode = LL_SPI_MODE_MASTER;
  SPI_InitStruct.DataWidth = LL_SPI_DATAWIDTH_8BIT;
  SPI_InitStruct.ClockPolarity = LL_SPI_POLARITY_LOW;
  SPI_InitStruct.ClockPhase = LL_SPI_PHASE_2EDGE;
  SPI_InitStruct.NSS = LL_SPI_NSS_SOFT;
  SPI_InitStruct.BaudRate = LL_SPI_BAUDRATEPRESCALER_DIV16;
  SPI_InitStruct.BitOrder = LL_SPI_MSB_FIRST;
  SPI_InitStruct.CRCCalculation = LL_SPI_CRCCALCULATION_DISABLE;
  SPI_InitStruct.CRCPoly = 7;
  LL_SPI_Init(SPI2, &SPI_InitStruct);
  LL_SPI_SetStandard(SPI2, LL_SPI_PROTOCOL_MOTOROLA);
  LL_SPI_DisableNSSPulseMgt(SPI2);
  /* USER CODE BEGIN SPI2_Init 2 */
  //LL_SPI_SetRxFIFOThreshold(SPI2, LL_SPI_RX_FIFO_TH_QUARTER);
  LL_SPI_Enable(SPI2);
  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 169;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 0;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 20;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 10;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim17, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim17, TIM_CHANNEL_1);
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim17, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */

  /* USER CODE END TIM17_Init 2 */
  HAL_TIM_MspPostInit(&htim17);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* Init with LL driver */
  /* DMA controller clock enable */
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMAMUX1);
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);

  /* DMA interrupt init */
  /* DMA1_Channel2_IRQn interrupt configuration */
  NVIC_SetPriority(DMA1_Channel2_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),0, 0));
  NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  NVIC_SetPriority(DMA1_Channel3_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),0, 0));
  NVIC_EnableIRQ(DMA1_Channel3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  LL_EXTI_InitTypeDef EXTI_InitStruct = {0};
  LL_GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC);
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOF);
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);

  /**/
  LL_GPIO_ResetOutputPin(LED_GPIO_Port, LED_Pin);

  /**/
  LL_GPIO_ResetOutputPin(ADC_RESET_GPIO_Port, ADC_RESET_Pin);

  /**/
  LL_GPIO_SetOutputPin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin);

  /**/
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_OUTPUT;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  LL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /**/
  GPIO_InitStruct.Pin = ADC_RESET_Pin;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_OUTPUT;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  LL_GPIO_Init(ADC_RESET_GPIO_Port, &GPIO_InitStruct);

  /**/
  GPIO_InitStruct.Pin = SPI2_NSS_Pin;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_OUTPUT;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  LL_GPIO_Init(SPI2_NSS_GPIO_Port, &GPIO_InitStruct);

  /**/
  LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE6);

  /**/
  EXTI_InitStruct.Line_0_31 = LL_EXTI_LINE_6;
  EXTI_InitStruct.LineCommand = ENABLE;
  EXTI_InitStruct.Mode = LL_EXTI_MODE_IT;
  EXTI_InitStruct.Trigger = LL_EXTI_TRIGGER_FALLING;
  LL_EXTI_Init(&EXTI_InitStruct);

  /**/
  LL_GPIO_SetPinPull(ADC_DRDY_GPIO_Port, ADC_DRDY_Pin, LL_GPIO_PULL_NO);

  /**/
  LL_GPIO_SetPinMode(ADC_DRDY_GPIO_Port, ADC_DRDY_Pin, LL_GPIO_MODE_INPUT);

  /* EXTI interrupt init*/
  NVIC_SetPriority(EXTI9_5_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),1, 0));
  NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
