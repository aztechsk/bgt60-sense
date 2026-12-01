/**
 * bgt60_sense_dsp.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_DSP_H
#define BGT60_SENSE_DSP_H

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1

#include <stdint.h>
#include "arm_math.h"

/**
 * DSP contract 1: mean removal, Hamming, FFT/N, truncated mean power.
 */
#define BGT60_SENSE_DSP_CONTRACT 1U
#define BGT60_SENSE_ADC_SCALE_SHIFT 18U
#define BGT60_SENSE_POWER_SCALE_SHIFT (2U * BGT60_SENSE_ADC_SCALE_SHIFT)

struct bgt60_sense_moments;

struct radar_q31 {
	arm_rfft_instance_q31 rfft;
	q31_t *fft_in; /**< Time-domain input, FFT_SAMPLES. */
	q31_t *fft_out; /**< Complex interleaved FFT output, 2 * FFT_SAMPLES. */
	uint64_t *integrated; /**< Mean power, ADC LSB^2 * 2^36, FFT_SAMPLES / 2. */
	struct bgt60_sense_moments *moments; /**< Optional N/2-bin array; NULL when disabled. */
	q31_t *window; /**< Hamming coefficients, FFT_SAMPLES. */
	float min_range_m;
	float max_range_m;
	float bin_len; /**< Nominal range-bin spacing in meters. */
	uint16_t skip; /**< First ROI bin, inclusive. */
	uint16_t max_bin; /**< Last ROI bin, inclusive. */
};

/**
 * bgt60_sense_init_radar_q31
 */
void bgt60_sense_init_radar_q31(struct radar_q31 *ctx);

/**
 * bgt60_sense_process_frame
 */
void bgt60_sense_process_frame(struct radar_q31 *ctx, const uint16_t *frame_data);

#endif

#endif
