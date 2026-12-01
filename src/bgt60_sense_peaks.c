/*
 * bgt60_sense_peaks.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && defined(BGT60_SENSE_DISTANCE) && BGT60_SENSE_ALGO == BGT60_SENSE_DISTANCE

#include <math.h>
#include <stddef.h>
#include "bgt60_sense_peaks.h"

/**
 * log_drop
 */
static float log_drop(uint64_t side, uint64_t center)
{
	uint64_t drop = center - side;

	/* Preserve small relative differences before converting to float. */
	if (drop <= center / 2U) {
		return (-log1pf(-(float) drop / (float) center));
	}
	return (-logf((float) side / (float) center));
}

/**
 * interpolate
 */
static float interpolate(uint64_t left, uint64_t center, uint64_t right, uint8_t *method)
{
	float dl, dr;

	if (left && right) {
		dl = log_drop(left, center);
		dr = log_drop(right, center);
		*method = BGT60_SENSE_PEAK_LOG_POWER;
	} else {
		dl = (float) (center - left);
		dr = (float) (center - right);
		*method = BGT60_SENSE_PEAK_LINEAR_POWER;
	}
	return (0.5F * (dl - dr) / (dl + dr));
}

/**
 * bgt60_sense_find_peaks
 */
unsigned int bgt60_sense_find_peaks(const uint64_t *power, uint16_t bins, uint16_t first_roi_bin,
	uint16_t last_roi_bin, struct bgt60_sense_peak *out,
	unsigned int capacity, float bin_len_m)
{
	unsigned int total = 0, count = 0;
	unsigned int lo = first_roi_bin, hi = last_roi_bin;

	if (power == NULL || (out == NULL && capacity != 0U) || bins < 4U || lo > hi || hi >= bins ||
	    !(bin_len_m > 0.0F) || !isfinite((bins - 1U) * bin_len_m)) {
		return (0U);
	}
	if (lo < 2U) {
		lo = 2U;
	}
	if (hi > bins - 2U) {
		hi = bins - 2U;
	}
	for (unsigned int k = lo; k <= hi; k++) {
		unsigned int j;
		if (power[k] <= power[k - 1U] || power[k] <= power[k + 1U]) {
			continue;
		}
		total++;
		/* Scan centers in ascending order; retain earlier bins on equal power. */
		for (j = 0; j < count && out[j].power >= power[k]; j++) {
		}
		if (j >= capacity) {
			continue;
		}
		if (count < capacity) {
			count++;
		}
		for (unsigned int i = count - 1U; i > j; i--) {
			out[i] = out[i - 1U];
		}
		out[j] = (struct bgt60_sense_peak) {.power = power[k], .bin = k};
	}
	for (unsigned int i = 0; i < count; i++) {
		unsigned int k = out[i].bin;
		uint64_t side = power[k - 1U] > power[k + 1U] ? power[k - 1U] : power[k + 1U];
		out[i].bin_offset = interpolate(power[k - 1U], power[k], power[k + 1U], &out[i].method);
		out[i].range_m = (k + out[i].bin_offset) * bin_len_m;
		out[i].contrast = (float) (power[k] - side) / (float) power[k];
	}
	return (total);
}

#endif
