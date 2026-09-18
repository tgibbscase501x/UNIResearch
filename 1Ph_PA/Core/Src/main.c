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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define EVENT_LOG_SIZE 20u

typedef struct {
	uint32_t header;
	//float32_t data_ch0[FREQ_FIR_BLOCK_SIZE];
	//float32_t data_ch1[FREQ_FIR_BLOCK_SIZE];
	float32_t voltage_rms;
	float32_t current_rms;
	float32_t frequency;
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
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi2_tx;

TIM_HandleTypeDef htim17;

/* USER CODE BEGIN PV */
volatile uint8_t adc_stream_enabled = 0u, buff_ready = 0u, spi_busy = 0u, sync_sample_ready = 0u;
volatile uint16_t samp_cnt = 0u;

uint8_t errors = ERROR_NONE, zero_armed = 0u, fault = 0u;

uint8_t spi_rx_buff[ADC_PACKET_SIZE] = {0u}, spi_tx_buff[ADC_PACKET_SIZE] = {0u};

uint8_t rms_ready = 0u;

//int64_t total_offset0 = 0, total_offset1 = 0;
uint32_t start_sample = 0u, sample_count = 0u, period = 0u;

float32_t voltage_rms_buff = 0.0f, current_rms_buff = 0.0f, voltage_rms = 0.0f, current_rms = 0.0f;
float32_t active_power = 0.0f, reactive_power = 0.0f, apparent_power = 0.0f, inst_power = 0.0f;

float32_t freq = 0.0f, prev_voltage = 0.0f, prev_a = 0.0f, a = 0.0f, phase_samples = 0.0f;

float32_t prev_voltage_samp[100u] = {0.0f};
uint8_t prev_voltage_samp_cnt = 0u;

//float32_t voltage_fftin[FIR_BLOCK_SIZE*2] = {0.0f}, voltage_fftout[FIR_BLOCK_SIZE] = {0.0f};
//arm_rfft_fast_instance_f32 voltagefft;

Packet_t data_pack = {
	.header = PACKET_HEADER,
	//.data_ch0 = {0.0f},
	//.data_ch1 = {0.0f}
};

EventLog_t eventlog = {0u};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM17_Init(void);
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
  /* USER CODE BEGIN 2 */
  //if(arm_rfft_fast_init_f32(&voltagefft, FIR_BLOCK_SIZE) != ARM_MATH_SUCCESS) Error_Handler();
  if(adc_Init(-2400, 1895, 0x879DB5, 0x800000) != ADC_OK) Error_Handler(); // -2410, 1900
  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1) {
	  if(sync_sample_ready) {
		  (void)BSP_LED_On(LED2);
		  sync_sample_ready = 0u;

		  int32_t ch0 = adc_Convert24BitSigned(spi_rx_buff, 3u);
		  int32_t ch1 = adc_Convert24BitSigned(spi_rx_buff, 6u);
		  float32_t voltage = (float32_t)ch0 * ADC_SCALE;// * VOLTAGE_SCALE;
		  float32_t current = (float32_t)ch1 * ADC_SCALE;// * CURRENT_SCALE;
		  inst_power = voltage * current * 0.001f;

		  prev_voltage_samp[prev_voltage_samp_cnt] = voltage;
		  prev_voltage_samp_cnt++;
		  if(prev_voltage_samp_cnt >= 100u) prev_voltage_samp_cnt = 0u;

		  // Zero crossing detector for frequency calculation
		  if(voltage < -0.01f) {
		    zero_armed = 1u;
		  }

		  if((zero_armed != 0u) && (prev_voltage < 0.0f) && (voltage >= 0.0f)) {
			  a = -prev_voltage / (voltage - prev_voltage);
			  if(start_sample != 0u) {
				  period = sample_count - start_sample;
				  freq = 15811.0f / ((float32_t)period + a - prev_a);
				  phase_samples = 0.25f * (15811.0f / freq); // Not doing anything at the moment
				  voltage_rms_buff = voltage_rms_buff / (float32_t)period;
				  current_rms_buff = current_rms_buff / (float32_t)period;
				  active_power = active_power / (float32_t)period;
				  (void)arm_sqrt_f32(voltage_rms_buff, &voltage_rms);
				  (void)arm_sqrt_f32(current_rms_buff, &current_rms);
				  rms_ready = 1u;

				  // Transient event detection and recording (per cycle)
				  if(voltage_rms >= OV_SETPOINT) {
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
				  } else fault &= ~(EVENT_OF | EVENT_UF);
			  }
			  voltage_rms_buff = 0.0f;
			  current_rms_buff = 0.0f;
			  active_power = 0.0f;
			  prev_a = a;
			  start_sample = sample_count;
			  zero_armed = 0u;
		  }
		  voltage_rms_buff += voltage * voltage;
		  current_rms_buff += current * current;
		  active_power += inst_power;
		  sample_count++;
		  prev_voltage = voltage;

		  /*voltage_fftin[samp_cnt] = voltage;
		  samp_cnt++;
		  if(samp_cnt == FIR_BLOCK_SIZE) {
			  buff_ready = 1u;
		  } else if(samp_cnt >= (FIR_BLOCK_SIZE * 2u)) {
			  samp_cnt = 0u;
			  buff_ready = 2u;
		  }*/

		  if(rms_ready == 1u) {
			  rms_ready = 0u;
			  data_pack.voltage_rms = voltage_rms;
			  data_pack.current_rms = current_rms;
			  data_pack.frequency = freq;
			  CDC_Transmit_FS((uint8_t*)&data_pack, sizeof(data_pack)); // Transmit data over USB
		  }
		  (void)BSP_LED_Off(LED2);
	  }
	  /*if(buff_ready == 1u) {
		  arm_rfft_fast_f32(&voltagefft, voltage_fftin, voltage_fftout, 0u);
		  buff_ready = 0u;
	  } else if(buff_ready == 2u) {
		  arm_rfft_fast_f32(&voltagefft, &voltage_fftin[FIR_BLOCK_SIZE], voltage_fftout, 0u);
		  buff_ready = 0u;
	  }*/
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
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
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

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ADC_RESET_GPIO_Port, ADC_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : ADC_DRDY_Pin */
  GPIO_InitStruct.Pin = ADC_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ADC_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ADC_RESET_Pin */
  GPIO_InitStruct.Pin = ADC_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADC_RESET_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI2_NSS_Pin */
  GPIO_InitStruct.Pin = SPI2_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI2_NSS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if(GPIO_Pin == ADC_DRDY_Pin) {
		if(adc_stream_enabled == 1u) {
			if(spi_busy == 1u) errors |= ERROR_BUFFER_OVERRUN;
			else {
				spi_busy = 1u;
				adc_ReadValues_DMA(spi_tx_buff, spi_rx_buff);
			}
		}
	}
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
	if(hspi->Instance == SPI2) {
		HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_SET);
		if(sync_sample_ready == 0u) sync_sample_ready = 1u;
		else {
			errors |= ERROR_BUFFER_OVERRUN;
			Error_Handler();
		}
		spi_busy = 0u;
	}
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
	if(hspi->Instance == SPI2) {
		spi_busy = 0u;
		HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_SET);
		errors |= ERROR_SPI;
	}
}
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
