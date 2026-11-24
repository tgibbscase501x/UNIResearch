/*
 * ads131m02.c
 *
 * This file contains a driver for the Texas Instruments ADS131M02 ADC utilising SPI on the STM32G4.
 *
 *  Created on: Jun 12, 2026
 *      Author: tgibb
 */


#include "ads131m02.h"

#include "main.h"
#include "stm32g4xx_hal.h"
#include <string.h>
#include "arm_math.h"

//extern SPI_HandleTypeDef hspi2; Removed when no longer using HAL
extern TIM_HandleTypeDef htim17;
extern TIM_HandleTypeDef htim1;
extern volatile uint8_t adc_stream_enabled;
extern uint8_t spi_tx_buff[12u], spi_rx_buff[12u];

#define ADC_PACKET_SIZE 12u

/* This function waits for the ADC DRDY pin to be pulled low indicating that the ADC has a sample
 * ready to transmit. If the timeout (specified in uS) is exceeded the function returns a error.
 * Otherwise the function returns ADC_OK.
 */
static ADC_Status_t adc_WaitForDRDY(uint16_t timeout_us) {
	uint16_t start_time = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
	while(LL_GPIO_IsInputPinSet(ADC_DRDY_GPIO_Port, ADC_DRDY_Pin) != GPIO_PIN_RESET) {
		uint16_t current_time = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
		uint16_t time_elapsed = current_time - start_time;
		if(time_elapsed >= timeout_us) return ADC_ERROR_TIMEOUT;
	}
	return ADC_OK;
}

/*
 * This function allows the transmission and reception of data from/to the ADC and
 * is a lower level function for use in other functions within this driver.
 */
static ADC_Status_t adc_Transfer(uint8_t *tx_buffer, uint8_t *rx_buffer, uint16_t size) {
    if((tx_buffer == NULL) || (rx_buffer == NULL)) return ADC_ERROR_NULL_POINTER;

    LL_GPIO_ResetOutputPin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin);
    for(uint16_t i = 0u; i < size; i++) {
        while(!LL_SPI_IsActiveFlag_TXE(SPI2)); // Wait until TX register is available
        LL_SPI_TransmitData8(SPI2, tx_buffer[i]);
        while(!LL_SPI_IsActiveFlag_RXNE(SPI2)); // Wait for received byte
        rx_buffer[i] = LL_SPI_ReceiveData8(SPI2);
    }
    while(LL_SPI_IsActiveFlag_BSY(SPI2)); // Wait for SPI transaction to finish
    LL_GPIO_SetOutputPin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin);
    return ADC_OK;
}

/*
 * This function allows the writing of ADC config registers and is a lower level
 * function designed for use by other functions within this driver.
 */
static ADC_Status_t adc_WriteReg(uint8_t address, uint16_t data) {

	if(address > 0x12u) return ADC_ERROR_INVALIDADDR;

	uint8_t rx_buffer[6u] = {0u}, tx_buffer[6u] = {0u};

	uint16_t cmd = ((uint16_t)ADS131M02_WREG << 13u) | ((uint16_t)address << 7u) | 0u;
	tx_buffer[0u] = cmd >> 8u;
	tx_buffer[1u] = cmd & 0xFFu; // Mask away upper bits
	tx_buffer[3u] = (uint8_t)(data >> 8u);
	tx_buffer[4u] = (uint8_t)(data & 0xFFu);

	(void)adc_Transfer(tx_buffer, rx_buffer, 6u);
	//if(spi_status != HAL_OK) return ADC_ERROR_SPI;
	return ADC_OK;
}

// This function resets the ADC via its reset pin.
static void adc_Reset(void) {
	LL_GPIO_ResetOutputPin(ADC_RESET_GPIO_Port, ADC_RESET_Pin);
	HAL_Delay(1u);	// Hold in reset for > 2048 * tclkin to reset
	LL_GPIO_SetOutputPin(ADC_RESET_GPIO_Port, ADC_RESET_Pin);
	HAL_Delay(1u); // Delay for adc startup
	return;
}

// This function flushes the ADC output registers
static ADC_Status_t adc_Flush(void) {
	uint8_t tx_buffer[12u] = {0u}, rx_buffer[12u] = {0u};

	ADC_Status_t adc_status = adc_WaitForDRDY(600u);
	//if(adc_status != ADC_OK) return adc_status;
	for(uint8_t i = 0u; i < 2u; i++) {
		(void)adc_Transfer(tx_buffer, rx_buffer, 12u);
		//if(spi_status != HAL_OK) return ADC_ERROR_SPI;
	}
	return ADC_OK;
}

// This function configers the MCU registers for SPI TX/RX DMA.
void setup_DMA(void) {
	LL_DMA_ConfigAddresses(DMA1, LL_DMA_CHANNEL_2, LL_SPI_DMA_GetRegAddr(SPI2),
			(uint32_t)spi_rx_buff, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);

	// TX: memory -> SPI2
	LL_DMA_ConfigAddresses(DMA1, LL_DMA_CHANNEL_3, (uint32_t)spi_tx_buff,
		LL_SPI_DMA_GetRegAddr(SPI2), LL_DMA_DIRECTION_MEMORY_TO_PERIPH);

	LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_2);
	LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_2);
	LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_3);
	return;
}

// This function initalises the ADC with the required settings
ADC_Status_t adc_Init(uint32_t gain0, uint32_t gain1) {
	if(HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1) != HAL_OK) return ADC_ERROR_TIMER; // Start timer that supplys ADC clock @ around 8 MHz
	adc_Reset(); // Reset and start clock

	ADC_Status_t adc_status = adc_WriteReg(ADS131M02_REGADR_CLOCK, 0x000eu); // Disable all channels and keep all other settings default
	if(adc_status != ADC_OK) return adc_status;

	adc_status = adc_WriteReg(ADS131M02_REGADR_CH0_CFG, 0x0000u);
	if(adc_status != ADC_OK) return adc_status;

	adc_status = adc_WriteReg(ADS131M02_REGADR_CH1_CFG, 0x0000u);
	if(adc_status != ADC_OK) return adc_status;

	// Set pulse of drdy
	adc_status = adc_WriteReg(ADS131M02_REGADR_MODE, 0x0111u);
	if(adc_status != ADC_OK) return adc_status;

	// Config DC block filter
	adc_status = adc_WriteReg(ADS131M02_REGADR_THRSHLDLSB, 0x000Bu);
	if(adc_status != ADC_OK) return adc_status;

	// Gain cal ch 0
	uint32_t gain = gain0 & 0xffffffu;
	uint16_t msb = (uint16_t)((gain >> 8u) & 0xffffu);
	uint16_t lsb = (uint16_t)((gain & 0xffu) << 8u);
	adc_status = adc_WriteReg(ADS131M02_REGADR_CH0_GCALMSB, msb);
	if(adc_status != ADC_OK) return adc_status;
	adc_status = adc_WriteReg(ADS131M02_REGADR_CH0_GCALLSB, lsb);
	if(adc_status != ADC_OK) return adc_status;

	// Gain cal ch 1
	gain = gain1 & 0xffffffu;
	msb = (uint16_t)((gain >> 8u) & 0xffffu);
	lsb = (uint16_t)((gain & 0xffu) << 8u);
	adc_status = adc_WriteReg(ADS131M02_REGADR_CH1_GCALMSB, msb);
	if(adc_status != ADC_OK) return adc_status;
	adc_status = adc_WriteReg(ADS131M02_REGADR_CH1_GCALLSB, lsb);
	if(adc_status != ADC_OK) return adc_status;

	adc_status = adc_WriteReg(ADS131M02_REGADR_CLOCK, 0x0302u); // Enable all channels and keep all other settings default 8ksps = 0x030au, 16ksps = 0x0306, 32ksps = 0x0302
	if(adc_status != ADC_OK) return adc_status;

	adc_status = adc_Flush();
	if(adc_status != ADC_OK) return adc_status;
	memset(spi_tx_buff, 0u, sizeof(spi_tx_buff));
	memset(spi_rx_buff, 0u, sizeof(spi_rx_buff));
	adc_stream_enabled = 1u;
	setup_DMA();
	return ADC_OK;
}

/* These where the original functions used for testing of the ADC before DMA and LL drivers where implemented
ADC_Status_t adc_ReadValues(ADC_Results_t *results) {

	if(results == NULL) return ADC_ERROR_NULL_POINTER;

	uint8_t rx_buffer[12u] = {0u}, tx_buffer[12u] = {0u};
	ADC_Status_t adc_status = adc_WaitForDRDY(1u);
	if(adc_status != ADC_OK) return adc_status;
	HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_RESET);
	HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(&hspi2, tx_buffer, rx_buffer, sizeof(tx_buffer), 1u);
	HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_SET);
	if(spi_status != HAL_OK) return ADC_ERROR_SPI;

	uint16_t calc_crc = HAL_CRC_Calculate(&hcrc, (uint32_t *)rx_buffer, 9u);
	uint16_t crc = ((uint16_t)rx_buffer[9u] << 8u) | ((uint16_t)rx_buffer[10u]);
	if(calc_crc != crc) return ADC_ERROR_CRC;
	uint32_t ch1_u24 = ((uint32_t)rx_buffer[6u] << 16u) | ((uint32_t)rx_buffer[7u] << 8u) | ((uint32_t)rx_buffer[8u]);
	if((ch1_u24 & 0x00800000u) != 0u) ch1_u24 |= 0xFF000000u;
	uint32_t ch0_u24 = ((uint32_t)rx_buffer[3u] << 16u) | ((uint32_t)rx_buffer[4u] << 8u) | ((uint32_t)rx_buffer[5u]);
	if((ch0_u24 & 0x00800000u) != 0u) ch0_u24 |= 0xFF000000u;

	results->status[0u] = rx_buffer[0u];
	results->status[1u] = rx_buffer[1u];
	results->status[2u] = rx_buffer[2u];
	results->ch0 = (int32_t)ch0_u24;
	results->ch1 = (int32_t)ch1_u24;
	results->crc = crc;
	return ADC_OK;
}

ADC_Status_t adc_ReadValues_DMA(uint8_t *tx_buffer, uint8_t *rx_buffer) {

	if((tx_buffer == NULL) || (rx_buffer == NULL)) return ADC_ERROR_NULL_POINTER;
	LL_GPIO_ResetOutputPin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin);
	//HAL_GPIO_WritePin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin, GPIO_PIN_RESET);
	//HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive_DMA(&hspi2, tx_buffer, rx_buffer, ADC_PACKET_SIZE);
	//if(spi_status != HAL_OK) return ADC_ERROR_SPI;
	return ADC_OK;
}*/

// New LL/DMA read ADC function
void adc_ReadValues_DMA(void) {
    // Only will be called when previous transaction is complete
    //LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_2);
    //LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_3);

    LL_DMA_ClearFlag_GI2(DMA1);
    LL_DMA_ClearFlag_GI3(DMA1);

    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_2, ADC_PACKET_SIZE);
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_3, ADC_PACKET_SIZE);

    LL_GPIO_ResetOutputPin(SPI2_NSS_GPIO_Port, SPI2_NSS_Pin);

    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_2);
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_3);

    LL_SPI_EnableDMAReq_RX(SPI2);
    LL_SPI_EnableDMAReq_TX(SPI2);
    return;
}




