/*
 * pqcalcs.c
 *
 * This file contains functions for calculation of power quality statistics and is
 * written for STM32G4.
 *
 *  Created on: 13 Oct 2026
 *  Author: Thomas Gibbs-Case
 */

#include "pqcalcs.h"

void setup_bins(BINS_t *bins) {
	if(bins == NULL) return;
	for(uint8_t i = 0u; i < NUM_HARM; i++) {
		float32_t harmonic = (float32_t)(i + 1u);
		//p = 0;
		bins->bins[i].coeff = 2.0f * cosf((2.0f * PI * harmonic / 625.0f));
	}
	return;
}

/* This function calulates the */
void update_goertzel(Goertzel_t *g, float input) {
	if(g == NULL) return;
	float s0 = input + g->coeff * g->s1 - g->s2;
	g->s2 = g->s1;
	g->s1 = s0;
	return;
}

float32_t goertzel_power(Goertzel_t *g) {
	if(g == NULL) return 0.0f;
	float power = g->s1 * g->s1 + g->s2 * g->s2 - g->coeff * g->s1 * g->s2;
	g->s1 = 0.0f;
	g->s2 = 0.0f;
    return (sqrtf(2.0f * power) / 6250.0f);
}

void update_rms(RMSBUFF_t *buff, float32_t new_sample) {
	if(buff == NULL) return;

	buff->rms_buff += new_sample * new_sample;
	buff->rms_buff_cnt = buff->rms_buff_cnt + 1u;
	return;
}

float32_t calc_rms(RMSBUFF_t *buff) {
	if(buff == NULL) return -1.0f;

	float32_t rms_value = 0.0f;

	if((buff->RMS_started == 1u) && (buff->rms_buff_cnt != 0u)) {
		if(buff->prev_rms_buff_cnt != 0u) {
			float32_t rms_buffer = buff->rms_buff + buff->prev_rms_buff;
			uint32_t samp_cnt = buff->rms_buff_cnt + buff->prev_rms_buff_cnt;

			(void)arm_sqrt_f32((rms_buffer / (float32_t)samp_cnt), &rms_value);

		}
		buff->prev_rms_buff = buff->rms_buff;
		buff->prev_rms_buff_cnt = buff->rms_buff_cnt;
	}
	buff->rms_buff = 0.0f;
	buff->rms_buff_cnt = 0u;
	buff->RMS_started = 1u;
	return rms_value;
}

/* This function takes the RMS voltage and determines if a transient even has occured using setpoints.
 * These setpoints are defined in pqcalcs.h
 */
void analyse_voltage(Transient_t *stats, float32_t rms_voltage) {
	if(stats == NULL) return;

	if(rms_voltage >= TRANS_OV_SP) stats->state = SWELL;
	else if(rms_voltage <= TRANS_UV_SP) stats->state = SAG;
	else stats->state = NONE;
	if(stats->state != stats->prev_state) stats->count = 1u;
	else stats->count++;
	stats->prev_state = stats->state;
	return;
}

/* This function updates the RMS and other calculation buffers as each sample comes in.
 * This function was implemented to break up the processing for these calculations.
 */
void update_power(POWERBUFF_t *power_buff, float32_t prev_voltage, float32_t voltage, float32_t current) {
	if(power_buff == NULL) return;

	power_buff->active += voltage * current;
	power_buff->reactive += prev_voltage * current;
	power_buff->sample_cnt++;
	return;
}

/*
 * This function is intended to be called periodicly to calculate power results.
 */
void calc_power(POWERBUFF_t *power_buff, CapResults_t *cycle_results) {
	if((power_buff == NULL) || (cycle_results == NULL)) return;
	float32_t inv_samp_cnt = 1.0f / (float32_t)power_buff->sample_cnt;

	float32_t act_pwr = power_buff->active * inv_samp_cnt;
	float32_t react_pwr = power_buff->reactive * inv_samp_cnt;
	cycle_results->active_power = act_pwr;
	cycle_results->reactive_power = react_pwr;
	cycle_results->apparent_power = sqrtf(act_pwr * act_pwr + react_pwr * react_pwr);
	cycle_results->pf = cycle_results->active_power / cycle_results->apparent_power;
	power_buff->sample_cnt = 0u;
	power_buff->active = 0.0f;
	power_buff->reactive = 0.0f;
	return;
}

/*
 * This function completes the frequency and RMS calculations and should be called once at the end of each cycle.
 * The frequency calculation includes zero crossing sample linear interpolation.
 * The output is stored in the cycle results buffer as the prev a value is required
 */
void calc_freq(uint32_t sample_cnt, float32_t voltage, float32_t prev_voltage, CycleResults_t *cycle_results) {
	if((cycle_results == NULL) || (sample_cnt == 0u)) return;

	static float32_t prev_a = 0.0f;

	float32_t a = -prev_voltage / (voltage - prev_voltage);
	float32_t period = (float32_t)sample_cnt + a - prev_a;
	cycle_results->ninety_period = roundf(0.25f * period);

	cycle_results->freq = SAMP_FREQ / period;
	prev_a = a;
	return;
}
