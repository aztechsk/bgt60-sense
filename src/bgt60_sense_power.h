/**
 * bgt60_sense_power.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_POWER_H
#define BGT60_SENSE_POWER_H

#include <stdint.h>
#include "bgt60_sense_algo.h"

#define BGT60_SENSE_POWER_SHIFT 26U

struct bgt60_sense_ref_bin {
	int64_t re;
	int64_t im;
};

struct bgt60_sense_power_values {
	uint64_t raw;
	uint64_t variance;
	uint64_t change;
	uint64_t residual;
};

/**
 * bgt60_sense_power_ref_add
 *
 * Caller supplies valid frame geometry, a full moments array and writable
 * reference storage for the inclusive ROI. Clear that reference array before
 * the first of at most 16 frames with identical geometry.
 */
void bgt60_sense_power_ref_add(struct bgt60_sense_ref_bin *ref, const struct bgt60_sense_frame *frame);

/**
 * bgt60_sense_power_change_bin
 *
 * For Q in ENERGY output units, shift = 13 + log2(M) + log2(L),
 * mask = 2^shift - 1, L > 0. Return the whole part and the exact
 * remainder with denominator 2^(2*shift). Both are nonnegative.
 * C-B = (L*S-Bsum)/(M*L). Each numerator magnitude is < 2^40.
 * Quotients < 2^19, remainders < 2^21, cross < 2^63. No int128.
 */
static inline uint64_t bgt60_sense_power_change_bin(const struct bgt60_sense_moments *mom,
	const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames, unsigned int shift, uint64_t mask,
	uint64_t *fraction)
{
	int64_t re = mom->sum_re * ref_frames - ref->re;
	int64_t im = mom->sum_im * ref_frames - ref->im;
	uint64_t ar = (uint64_t) (re < 0 ? -re : re);
	uint64_t ai = (uint64_t) (im < 0 ? -im : im);
	uint64_t qr = ar >> shift, qi = ai >> shift;
	uint64_t rr = ar & mask, ri = ai & mask;
	uint64_t cross = ((qr * rr + qi * ri) << (shift + 1U)) + rr * rr + ri * ri;

	*fraction = cross & ((UINT64_C(1) << (2U * shift)) - 1U);
	return (qr * qr + qi * qi + (cross >> (2U * shift)));
}

/**
 * bgt60_sense_power_reduce
 *
 * Same geometry for frame and reference. ref_frames=0 ignores ref; otherwise
 * 1, 2, 4, 8 or 16 frames, each with the profile's power-of-two M <= 16.
 * All outputs use ADC LSB^2 * 1024, floor after ROI reduction. Residual is
 * the sum of the separately quantized variance and change. Invalid Q/R are zero.
 */
void bgt60_sense_power_reduce(struct bgt60_sense_power_values *out, const struct bgt60_sense_frame *frame,
	const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames);

#endif
