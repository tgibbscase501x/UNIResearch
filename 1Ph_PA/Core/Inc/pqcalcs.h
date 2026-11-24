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

// Enum for defintion of short term voltage transients.
typedef enum {
	NONE,
	SWELL,
	SAG
} VOLTAGE_TRANSIENT_t;
 
// Stuct for storage of Goertzel calulations
 typedef struct {
	float s1;
	float s2;
	float coeff;
	//uint8_t harmonics;
} Goertzel_t;

typedef struct {
	uint8_t RMS_started;
	float32_t rms_buff;
	float32_t prev_rms_buff;
	uint32_t rms_buff_cnt;
	uint32_t prev_rms_buff_cnt;
} RMSBUFF_t;

typedef struct {
	float32_t active;
	float32_t reactive;
	uint32_t sample_cnt;
} POWERBUFF_t;

// Stuct to contain buffers for freq calcs
typedef struct {
	//uint8_t ready;
	uint32_t sample_count;
	float32_t a;
	float32_t prev_a;
} FREQBuffer_t;

// Stuct for returning of PQ stats
typedef struct {
	float32_t ninety_period;
	float32_t freq;
	float32_t active_power;
	float32_t reactive_power;
	float32_t apparent_power;
	float32_t pf;
} CycleResults_t;

// Stuct for returning of Power estimations
typedef struct {
	float32_t active_power;
	float32_t reactive_power;
	float32_t apparent_power;
	float32_t pf;
} CapResults_t;

// Struct for holding of past and present transient states
typedef struct {
	VOLTAGE_TRANSIENT_t state;
	VOLTAGE_TRANSIENT_t prev_state;
	uint32_t count;
} Transient_t;

// Function prototypes
void update_goertzel(Goertzel_t *g, float input);
float goertzel_power(Goertzel_t *g);
void update_rms(RMSBUFF_t *buff, float32_t new_sample);
float32_t calc_rms(RMSBUFF_t *buff);
void analyse_voltage(Transient_t *stats, float32_t rms_voltage);
void update_power(POWERBUFF_t *power_buff, float32_t prev_voltage, float32_t voltage, float32_t current);
void calc_power(POWERBUFF_t *power_buff, CapResults_t *cycle_results);
void calc_freq(FREQBuffer_t *cycle_buff, CycleResults_t *cycle_results, float32_t voltage, float32_t prev_voltage);


#endif /* INC_ADS131M02_H_ */
