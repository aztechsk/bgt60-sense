/**
 * bgt60_sense_space_math.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_SPACE_MATH_H
#define BGT60_SENSE_SPACE_MATH_H

#include <stdbool.h>
#include "bgt60_sense_space.h"
#include "bgt60_sense_power.h"

/**
 * Whole and fractional output units, denominator 2^42.
 * Accumulators need not carry until reduction; no per-bin rounding of Q.
 */
struct bgt60_sense_space_weight {
	uint64_t whole;
	uint64_t fraction;
};

struct bgt60_sense_space_accum {
	struct bgt60_sense_space_weight p, d, q;
};

struct bgt60_sense_space_shape_accum {
	float sum, weighted, squares;
	float sum_c, weighted_c, squares_c;
};

struct bgt60_sense_space_work {
	struct bgt60_sense_space_accum total, zone;
	struct bgt60_sense_space_shape_accum raw, residual;
	struct bgt60_sense_space_weight weights[]; /**< ROI-sized residual spectrum. */
};

/**
 * bgt60_sense_space_layout
 *
 * Set immutable zone geometry. Caller supplies valid geometry, writable
 * result storage for the requested zones and count readable cuts if non-NULL.
 * NULL cuts and count=0 select equal bin counts, with extra bins in the first
 * zones. Otherwise require zones-1 strictly increasing finite cuts, above the
 * first ROI bin center and at or below the last. A bin center equal to a cut
 * belongs to the upper zone. Return false for invalid zone count, cut count,
 * cut values or empty zones; discard any partially written layout on failure.
 */
bool bgt60_sense_space_layout(struct bgt60_sense_space_result *out, const struct bgt60_sense_geometry *g,
	unsigned int zones, const float *cuts, unsigned int count);

/**
 * bgt60_sense_space_reduce
 *
 * Same valid geometry for layout, frame, work storage and reference.
 * Require valid power and moments arrays. ref_frames=0 ignores ref; otherwise
 * 1, 2, 4, 8 or 16 frames and a valid ROI-sized reference. Caller owns all
 * storage and frame metadata. Recompute powers and shapes; preserve zone
 * boundaries and bin spacing.
 */
void bgt60_sense_space_reduce(struct bgt60_sense_space_result *out, struct bgt60_sense_space_work *work,
	const struct bgt60_sense_frame *frame, const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames);

#endif
