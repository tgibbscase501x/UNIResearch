/*
 * decimation_coeff.h
 *
 *  Created on: Jun 25, 2026
 *      Author: tgibb
 */

#ifndef INC_DECIMATION_COEFF_H_
#define INC_DECIMATION_COEFF_H_

#include "arm_math.h"

#define FREQ_DECIM_FACTOR      16u
#define FREQ_FIR_NUM_TAPS      218u
#define FREQ_FIR_BLOCK_SIZE    512u
#define FREQ_FIR_OUT_SIZE      (FREQ_FIR_BLOCK_SIZE / FREQ_DECIM_FACTOR)


#endif /* INC_DECIMATION_COEFF_H_ */
