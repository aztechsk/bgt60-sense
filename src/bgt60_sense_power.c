/*
 * bgt60_sense_power.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && \
	(BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY || BGT60_SENSE_ALGO == BGT60_SENSE_SPACE)

#include "bgt60_sense_power.h"

/**
 * bgt60_sense_power_ref_add
 */
void bgt60_sense_power_ref_add(struct bgt60_sense_ref_bin *ref, const struct bgt60_sense_frame *frame)
{
	const struct bgt60_sense_geometry *g = frame->geometry;

	for (unsigned int k = g->first_roi_bin; k <= g->last_roi_bin; k++, ref++) {
		ref->re += frame->moments[k].sum_re;
		ref->im += frame->moments[k].sum_im;
	}
}

/**
 * bgt60_sense_power_reduce
 */
void bgt60_sense_power_reduce(struct bgt60_sense_power_values *out, const struct bgt60_sense_frame *frame,
	const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames)
{
	const struct bgt60_sense_geometry *g = frame->geometry;
	const uint64_t pmask = (UINT64_C(1) << BGT60_SENSE_POWER_SHIFT) - 1U;
	uint64_t p = 0, d = 0, q = 0, pfrac = 0, dfrac = 0, qfrac = 0;
	unsigned int shift = BGT60_SENSE_POWER_SHIFT / 2U + BGT60_RF_CHIRP_SHIFT;
	uint64_t mask;

	for (unsigned int n = ref_frames; n > 1U; n >>= 1) {
		shift++;
	}
	mask = (UINT64_C(1) << shift) - 1U;
	for (unsigned int k = g->first_roi_bin; k <= g->last_roi_bin; k++) {
		const struct bgt60_sense_moments *mom = &frame->moments[k];
		p += frame->power[k] >> BGT60_SENSE_POWER_SHIFT;
		pfrac += frame->power[k] & pmask;
		d += mom->variance >> BGT60_SENSE_POWER_SHIFT;
		dfrac += mom->variance & pmask;
		if (ref_frames) {
			uint64_t fraction;
			q += bgt60_sense_power_change_bin(mom, ref, ref_frames, shift, mask, &fraction);
			qfrac += fraction;
			ref++;
		}
	}
	/* At most 255 bins: fractional accumulators < 2^34 (P,D) and
	 * 2^50 (Q). Whole ROI P,D < 2^45, Q < 2^47 and R < 2^48. */
	out->raw = p + (pfrac >> BGT60_SENSE_POWER_SHIFT);
	out->variance = d + (dfrac >> BGT60_SENSE_POWER_SHIFT);
	out->change = q + (qfrac >> (2U * shift));
	out->residual = ref_frames ? out->variance + out->change : 0U;
}

#endif
