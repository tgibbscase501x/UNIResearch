/*
 * pqcalcs.c
 *
 *  Created on: 13 Oct 2026
 *      Author: Tom
 */

#include "pqcalcs.h"

void update_goertzel(Goertzel_t *g, float input) {
	g->coeff = 2.0f * cosf(2.0f * PI * 50.0f / (SAMP_FREQ / 4));
	float s0 = input + g->coeff * g->s1 - g->s2;
	g->s2 = g->s1;
	g->s1 = s0;
	return;
}

float32_t goertzel_power(Goertzel_t *g) {
	float power = g->s1 * g->s1 + g->s2 * g->s2 - g->coeff * g->s1 * g->s2;
	g->s1 = 0.0f;
	g->s2 = 0.0f;
    return (sqrtf(2.0f * power) / 693.0f);
}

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

void update_cycle(CycleBuffer_t *cycle_buff, float32_t prev_voltage, float32_t voltage, float32_t current) {
	if(cycle_buff == NULL) return;
	if(cycle_buff->sample_count == 0u) {
		//cycle_buff->ready = 0u;
		cycle_buff->voltage_rms_buff = 0.0f;
		cycle_buff->current_rms_buff = 0.0f;
		//cycle_buff->active_power_buff = 0.0f;
		//cycle_buff->reactive_power_buff = 0.0f;
	}

	static float32_t max_volt;
	if(voltage > max_volt) max_volt = voltage;
	cycle_buff->voltage_rms_buff += voltage * voltage;
	cycle_buff->current_rms_buff += current * current;

	cycle_buff->active_power_buff += voltage * current;
	cycle_buff->reactive_power_buff += prev_voltage * current;
	cycle_buff->sample_cnt_power++;
	cycle_buff->sample_count++;
	return;
}

void half_cycle(CycleBuffer_t *cycle_buff, CycleResults_t *cycle_results, float32_t voltage, float32_t prev_voltage) {
	if((cycle_buff == NULL) || (cycle_buff->sample_count == 0u) || (cycle_results == NULL)) return;

	float32_t inv_samp_cnt = 1.0f / (float32_t)cycle_buff->sample_count;

	float32_t rms_value = 0.0f;
	(void)arm_sqrt_f32((cycle_buff->voltage_rms_buff * inv_samp_cnt), &rms_value);
	cycle_results->voltage_rms = rms_value;

	(void)arm_sqrt_f32((cycle_buff->current_rms_buff * inv_samp_cnt), &rms_value);
	cycle_results->current_rms = rms_value;

	/*cycle_results->active_power = cycle_buff->active_power_buff * inv_samp_cnt;
	cycle_results->reactive_power = cycle_buff->reactive_power_buff * inv_samp_cnt;
	cycle_results->apparent_power = cycle_results->voltage_rms * cycle_results->current_rms;
	cycle_results->pf = cycle_results->active_power / cycle_results->apparent_power;*/

	cycle_buff->sample_count = 0u;
	return;
}

void end_cycle(CycleBuffer_t *cycle_buff, CycleResults_t *cycle_results, float32_t voltage, float32_t prev_voltage) {
	if((cycle_buff == NULL) || (cycle_buff->sample_count == 0u) || (cycle_results == NULL)) return;

	float32_t a = -prev_voltage / (voltage - prev_voltage);

	float32_t period = (float32_t)cycle_buff->sample_count + a - cycle_buff->prev_a;
	float32_t inv_samp_cnt = 1.0f / (float32_t)cycle_buff->sample_count;

	cycle_results->ninety_period = roundf(0.25 * period);

	cycle_results->freq = SAMP_FREQ / period;

	float32_t rms_value = 0.0f;
	(void)arm_sqrt_f32((cycle_buff->voltage_rms_buff * inv_samp_cnt), &rms_value);
	cycle_results->voltage_rms = rms_value;

	(void)arm_sqrt_f32((cycle_buff->current_rms_buff * inv_samp_cnt), &rms_value);
	cycle_results->current_rms = rms_value;

	/*cycle_results->active_power = cycle_buff->active_power_buff * inv_samp_cnt;
	cycle_results->reactive_power = cycle_buff->reactive_power_buff * inv_samp_cnt;
	cycle_results->apparent_power = cycle_results->voltage_rms * cycle_results->current_rms;
	cycle_results->pf = cycle_results->active_power / cycle_results->apparent_power;*/

	cycle_buff->prev_a = a;
	cycle_buff->sample_count = 0u;
	return;
}

void ten_cycle_calc(CycleBuffer_t *cycle_buff, CapResults_t *cycle_results) {
	if(cycle_buff == NULL) return;
	float32_t inv_samp_cnt = 1.0f / (float32_t)cycle_buff->sample_cnt_power;

	cycle_results->active_power = cycle_buff->active_power_buff * inv_samp_cnt;
	cycle_results->reactive_power = cycle_buff->reactive_power_buff * inv_samp_cnt;
	//cycle_results->apparent_power = cycle_results->voltage_rms * cycle_results->current_rms;
	cycle_results->pf = cycle_results->active_power / cycle_results->apparent_power;
	cycle_buff->sample_cnt_power = 0u;
	return;
}
