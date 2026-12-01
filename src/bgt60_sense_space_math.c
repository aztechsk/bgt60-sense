/*
 * bgt60_sense_space_math.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE

#include <string.h>
#include <math.h>
#include <float.h>
#include "bgt60_sense_space_math.h"

#if defined(__FAST_MATH__) || defined(__ASSOCIATIVE_MATH__)
#error "SPACE requires floating-point arithmetic without reassociation"
#endif

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
	"SPACE requires IEEE binary32 float");

#define FRAC_SHIFT 42U
#define POWER_MASK ((UINT64_C(1) << BGT60_SENSE_POWER_SHIFT) - 1U)
#define FRAC_SCALE (1.0F / 4398046511104.0F)

/**
 * bgt60_sense_space_layout
 */
bool bgt60_sense_space_layout(struct bgt60_sense_space_result *out, const struct bgt60_sense_geometry *g,
	unsigned int zones, const float *cuts, unsigned int count)
{
	unsigned int first = g->first_roi_bin, last = g->last_roi_bin;
	unsigned int bins = last - first + 1U;

	if (!zones || zones > BGT60_SENSE_SPACE_MAX_ZONES || zones > bins ||
	    (cuts ? count != zones - 1U : count != 0U)) {
		return (false);
	}
	for (unsigned int z = 0; z < zones; z++) {
		unsigned int end = last + 1U;
		if (cuts && z < count) {
			float cut = cuts[z];
			if (!isfinite(cut) || cut <= g->first_roi_bin * g->bin_len_m ||
			    cut > g->last_roi_bin * g->bin_len_m || (z && cut <= cuts[z - 1U])) {
				return (false);
			}
			end = first;
			while (end <= last && end * g->bin_len_m < cut) {
				end++;
			}
		} else if (!cuts) {
			end = first + bins / zones + (z < bins % zones ? 1U : 0U);
		}
		if (end <= first || end > last + 1U) {
			return (false);
		}
		out->zones[z].first_bin = first;
		out->zones[z].last_bin = end - 1U;
		first = end;
	}
	out->num_zones = zones;
	out->bin_len_m = g->bin_len_m;
	return (first == last + 1U);
}

/**
 * weight_power
 */
static inline struct bgt60_sense_space_weight weight_power(uint64_t p)
{
	struct bgt60_sense_space_weight w = {p >> BGT60_SENSE_POWER_SHIFT,
		(p & POWER_MASK) << (FRAC_SHIFT - BGT60_SENSE_POWER_SHIFT)};

	return (w);
}

/**
 * weight_add
 */
static inline void weight_add(struct bgt60_sense_space_weight *dst, const struct bgt60_sense_space_weight *src)
{
	dst->whole += src->whole;
	dst->fraction += src->fraction;
}

/**
 * weight_floor
 */
static inline uint64_t weight_floor(const struct bgt60_sense_space_weight *w)
{
	return (w->whole + (w->fraction >> FRAC_SHIFT));
}

/**
 * power_result
 */
static void power_result(struct bgt60_sense_space_power *out, const struct bgt60_sense_space_accum *acc,
			 unsigned int frames)
{
	out->raw = weight_floor(&acc->p);
	out->variance = weight_floor(&acc->d);
	out->change = weight_floor(&acc->q);
	out->residual = frames ? out->variance + out->change : 0U;
}

/**
 * compensated_add
 */
static inline void compensated_add(float *sum, float *correction, float value)
{
	/* Compensate rounding of each binary32 sum; do not reassociate these operations. */
	float y = value - *correction;
	float t = *sum + y;

	*correction = (t - *sum) - y;
	*sum = t;
}

/**
 * shape_add
 */
static inline void shape_add(struct bgt60_sense_space_shape_accum *s,
			     const struct bgt60_sense_space_weight *w, unsigned int bin)
{
	/* Smallest nonzero weight >= 2^-42, sum < 2^48. Squaring either
	 * end is within the normal float32 range; no scale search needed. */
	/* Convert 32-bit limbs to avoid software uint64-to-float helpers on M4F. */
	float x = (float) (uint32_t) (w->whole >> 32) * 4294967296.0F + (float) (uint32_t) w->whole +
		(float) (uint32_t) (w->fraction >> 32) * (1.0F / 1024.0F) +
		(float) (uint32_t) w->fraction * FRAC_SCALE;

	compensated_add(&s->sum, &s->sum_c, x);
	compensated_add(&s->weighted, &s->weighted_c, bin * x);
	compensated_add(&s->squares, &s->squares_c, x * x);
}

/**
 * reaches
 */
static inline bool reaches(const struct bgt60_sense_space_weight *cum,
			   const struct bgt60_sense_space_weight *total, unsigned int n)
{
	/* Exact comparison 10 * cumulative >= n * total, without int128.
	 * Whole sums < 2^48 and fractions < 2^51 before multiplication. */
	uint64_t a = cum->fraction * 10U, b = total->fraction * n;
	uint64_t aw = cum->whole * 10U + (a >> FRAC_SHIFT);
	uint64_t bw = total->whole * n + (b >> FRAC_SHIFT);
	const uint64_t mask = (UINT64_C(1) << FRAC_SHIFT) - 1U;

	return (aw > bw || (aw == bw && (a & mask) >= (b & mask)));
}

/**
 * shape_result
 */
static bool shape_result(struct bgt60_sense_space_shape *out, const struct bgt60_sense_space_shape_accum *s,
			 const struct bgt60_sense_space_weight *total, const struct bgt60_sense_space_weight *weights,
			 const struct bgt60_sense_frame *frame)
{
	const struct bgt60_sense_geometry *g = frame->geometry;
	unsigned int first = g->first_roi_bin, last = g->last_roi_bin;
	struct bgt60_sense_space_weight cumulative = {0, 0};

	memset(out, 0, sizeof(*out));
	if (!total->whole && !total->fraction) {
		return (false);
	}
	out->centroid_bin = s->weighted / s->sum;
	out->effective_bins = s->sum * s->sum / s->squares;
	/* Bound the few possible floating point roundoff excursions. */
	if (out->centroid_bin < first) {
		out->centroid_bin = first;
	} else if (out->centroid_bin > last) {
		out->centroid_bin = last;
	}
	if (out->effective_bins < 1.0F) {
		out->effective_bins = 1.0F;
	} else if (out->effective_bins > last - first + 1U) {
		out->effective_bins = last - first + 1U;
	}
	for (unsigned int k = first; k <= last; k++) {
		struct bgt60_sense_space_weight w = weights ? weights[k - first] : weight_power(frame->power[k]);
		weight_add(&cumulative, &w);
		if (!out->bin10 && reaches(&cumulative, total, 1U)) {
			out->bin10 = k;
		}
		if (reaches(&cumulative, total, 9U)) {
			out->bin90 = k;
			break;
		}
	}
	return (true);
}

/* Bound register pressure in the per-bin kernel on Cortex-M4. */
/**
 * accumulate_bin
 */
static __attribute__((noinline)) void accumulate_bin(struct bgt60_sense_space_work *work,
	const struct bgt60_sense_frame *frame, const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames,
	unsigned int shift, uint64_t mask, unsigned int k, unsigned int first)
{
	struct bgt60_sense_space_weight p = weight_power(frame->power[k]);
	struct bgt60_sense_space_weight d = weight_power(frame->moments[k].variance);

	weight_add(&work->zone.p, &p);
	weight_add(&work->zone.d, &d);
	shape_add(&work->raw, &p, k);
	if (ref_frames) {
		struct bgt60_sense_space_weight q;
		struct bgt60_sense_space_weight *r = &work->weights[k - first];
		q.whole = bgt60_sense_power_change_bin(&frame->moments[k], &ref[k - first],
			ref_frames, shift, mask, &q.fraction);
		q.fraction <<= FRAC_SHIFT - 2U * shift;
		weight_add(&work->zone.q, &q);
		*r = d;
		weight_add(r, &q);
		shape_add(&work->residual, r, k);
	}
}

/**
 * reduce_zones
 */
static void reduce_zones(struct bgt60_sense_space_result *out, struct bgt60_sense_space_work *work,
	const struct bgt60_sense_frame *frame, const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames)
{
	unsigned int shift = BGT60_SENSE_POWER_SHIFT / 2U + BGT60_RF_CHIRP_SHIFT;
	unsigned int first = frame->geometry->first_roi_bin;
	uint64_t mask;

	for (unsigned int n = ref_frames; n > 1U; n >>= 1) {
		shift++;
	}
	mask = (UINT64_C(1) << shift) - 1U;
	memset(&work->total, 0, sizeof(work->total));
	memset(&work->raw, 0, sizeof(work->raw));
	memset(&work->residual, 0, sizeof(work->residual));
	for (unsigned int z = 0; z < out->num_zones; z++) {
		struct bgt60_sense_space_zone *zone = &out->zones[z];
		memset(&work->zone, 0, sizeof(work->zone));
		for (unsigned int k = zone->first_bin; k <= zone->last_bin; k++) {
			accumulate_bin(work, frame, ref, ref_frames, shift, mask, k, first);
		}
		power_result(&zone->power, &work->zone, ref_frames);
		weight_add(&work->total.p, &work->zone.p);
		weight_add(&work->total.d, &work->zone.d);
		weight_add(&work->total.q, &work->zone.q);
	}
	power_result(&out->power, &work->total, ref_frames);
}

/**
 * bgt60_sense_space_reduce
 */
void bgt60_sense_space_reduce(struct bgt60_sense_space_result *out, struct bgt60_sense_space_work *work,
	const struct bgt60_sense_frame *frame, const struct bgt60_sense_ref_bin *ref, unsigned int ref_frames)
{
	/* Complete total weights before selecting percentiles. */
	reduce_zones(out, work, frame, ref, ref_frames);
	out->flags = 0;
	if (shape_result(&out->raw_shape, &work->raw, &work->total.p, NULL, frame)) {
		out->flags |= BGT60_SENSE_SPACE_RAW_SHAPE_VALID;
	}
	if (ref_frames) {
		struct bgt60_sense_space_weight total = work->total.d;
		weight_add(&total, &work->total.q);
		if (shape_result(&out->residual_shape, &work->residual, &total, work->weights, frame)) {
			out->flags |= BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID;
		}
	} else {
		memset(&out->residual_shape, 0, sizeof(out->residual_shape));
	}
}

#endif
