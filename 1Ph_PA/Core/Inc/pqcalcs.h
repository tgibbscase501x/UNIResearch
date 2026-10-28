/*
 * pqcalcs.h
 *
 *  Created on: Oct 13, 2026
 *      Author: tgibb
 */
#ifndef INC_PQCALCS_H_
#define INC_PQCALCS_H_
 
#include "arm_math.h"

//#define SAMP_FREQ 15811.0f
#define SAMP_FREQ 31250.0f

#define TRANS_UV_SP 210.0f
#define TRANS_OV_SP 253.0f

typedef enum {
	NONE,
	SWELL,
	SAG
} VOLTAGE_TRANSIENT_t;
 
 typedef struct {
	float s1;
	float s2;
	float coeff;
	//uint8_t harmonics;
} Goertzel_t;

typedef struct {
	//uint8_t ready;
	uint32_t sample_count;
	float32_t a;
	float32_t prev_a;
	float32_t voltage_rms_buff;
	float32_t current_rms_buff;
	float32_t active_power_buff;
	float32_t reactive_power_buff;
	uint32_t sample_cnt_power;
} CycleBuffer_t;

typedef struct {
	float32_t ninety_period;
	float32_t freq;
	float32_t voltage_rms;
	float32_t current_rms;
	float32_t active_power;
	float32_t reactive_power;
	float32_t apparent_power;
	float32_t pf;
} CycleResults_t;

typedef struct {
	float32_t active_power;
	float32_t reactive_power;
	float32_t apparent_power;
	float32_t pf;
} CapResults_t;

typedef struct {
	VOLTAGE_TRANSIENT_t state;
	VOLTAGE_TRANSIENT_t prev_state;
	uint32_t count;
} Transient_t;

void update_goertzel(Goertzel_t *g, float input);
float goertzel_power(Goertzel_t *g);
void analyse_voltage(Transient_t *stats, float32_t rms_voltage);
void update_cycle(CycleBuffer_t *cycle_buff, float32_t prev_voltage, float32_t voltage, float32_t current);
void end_cycle(CycleBuffer_t *cycle_buff, CycleResults_t *cycle_results, float32_t voltage, float32_t prev_voltage);
void ten_cycle_calc(CycleBuffer_t *cycle_buff, CapResults_t *cycle_results);

#endif /* INC_ADS131M02_H_ */
