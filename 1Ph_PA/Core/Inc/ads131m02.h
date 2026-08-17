/*
 * ads131m02.h
 *
 *  Created on: Jun 12, 2026
 *      Author: tgibb
 */

#ifndef INC_ADS131M02_H_
#define INC_ADS131M02_H_

#include <stdint.h>

#define ADC_DIVIDER_SCALE				401.399f
#define ADC_COUNTS_24BIT 				8388608.0f
#define ADC_VREF							1.2f
#define ADC_PACKET_SIZE					12u

#define ADS131M02_NULL_CMD				0x0011u
#define ADS131M02_RESET_CMD				0x0011u
#define ADS131M02_STANDBY_CMD			0x0022u
#define ADS131M02_WAKEUP_CMD				0x0033u
#define ADS131M02_LOCK					0x0555u
#define ADS131M02_UNLOCK					0x0655u
#define ADS131M02_RREG					0x5u
#define ADS131M02_WREG					0x3u

#define ADS131M02_REGADR_STATUS 			0x01u
#define ADS131M02_REGADR_MODE 			0x02u
#define ADS131M02_REGADR_CLOCK 			0x03u
#define ADS131M02_REGADR_GAIN 			0x04u
#define ADS131M02_REGADR_CFG 			0x06u
#define ADS131M02_REGADR_THRSHLDMSB 		0x07u
#define ADS131M02_REGADR_THRSHLDLSB 		0x08u

// Channel config addresses
// Ch 0
#define ADS131M02_REGADR_CH0_CFG 		0x09u
#define ADS131M02_REGADR_CH0_OCALMSB 	0x0Au
#define ADS131M02_REGADR_CH0_OCALLSB 	0x0Bu
#define ADS131M02_REGADR_CH0_GCALMSB 	0x0Cu
#define ADS131M02_REGADR_CH0_GCALLSB 	0x0Du

#define ADS131M02_REGADR_CH1_CFG 		0x0Eu
#define ADS131M02_REGADR_CH1_OCALMSB 	0x0Fu
#define ADS131M02_REGADR_CH1_OCALLSB 	0x10u
#define ADS131M02_REGADR_CH1_GCALMSB 	0x11u
#define ADS131M02_REGADR_CH1_GCALLSB 	0x12u

#define ADS131M02_CHIN_NORM			 	0x00u
#define ADS131M02_CHIN_SHORT				0x01u
#define ADS131M02_CHIN_POSTEST			0x10u
#define ADS131M02_CHIN_NEGTEST			0x11u

typedef enum {
    ADC_OK = 0u,
    ADC_ERROR_SPI,
	ADC_ERROR_TIMEOUT,
	ADC_ERROR_INVALIDADDR,
	ADC_ERROR_TIMER,
    //ADC_ERROR_INVALID_MODE,
    ADC_ERROR_INVALID_CHANNELS,
    ADC_ERROR_NULL_POINTER,
	ADC_ERROR_CRC
} ADC_Status_t;

typedef struct {
	uint8_t status[3u];
	int32_t ch0;
	int32_t ch1;
	uint16_t crc;
} ADC_Results_t;

ADC_Status_t adc_Init(int32_t offset0, int32_t offset1, uint32_t gain0, uint32_t gain1);
//ADC_Status_t adc_ReadValues(ADC_Results_t *results);
ADC_Status_t adc_ReadValues_DMA(uint8_t *tx_buffer, uint8_t *rx_buffer);
#endif /* INC_ADS131M02_H_ */
