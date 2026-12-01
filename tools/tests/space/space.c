/*
 * space.c - native regression driver for the SPACE numerical kernel
 */

#include <assert.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bgt60_sense_space_math.h"

#define MAX_BINS (TEST_N / 2U)

static uint64_t power[MAX_BINS];
static struct bgt60_sense_moments moments[MAX_BINS];
static struct bgt60_sense_ref_bin reference[MAX_BINS];

/**
 * layout_tests
 */
static void layout_tests(struct bgt60_sense_space_result *r)
{
	struct bgt60_sense_geometry g = {.first_roi_bin = 10, .last_roi_bin = 54, .bin_len_m = 0.03114727F};
	const float cuts[] = {0.60F, 1.00F};
	const float same[] = {0.60F, 0.60F}, reversed[] = {1.00F, 0.60F};
	const float empty[] = {0.60F, 0.61F}, nan_cut[] = {NAN, 1.00F};
	const float inf_cut[] = {0.60F, INFINITY}, outside[] = {0.10F, 1.00F};

	assert(bgt60_sense_space_layout(r, &g, 3, cuts, 2));
	assert(r->zones[0].first_bin == 10 && r->zones[0].last_bin == 19);
	assert(r->zones[1].first_bin == 20 && r->zones[1].last_bin == 32);
	assert(r->zones[2].first_bin == 33 && r->zones[2].last_bin == 54);
	assert(!bgt60_sense_space_layout(r, &g, 0, NULL, 0));
	assert(!bgt60_sense_space_layout(r, &g, 9, NULL, 0));
	assert(!bgt60_sense_space_layout(r, &g, 3, cuts, 1));
	assert(!bgt60_sense_space_layout(r, &g, 3, cuts, 3));
	assert(!bgt60_sense_space_layout(r, &g, 3, NULL, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, same, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, reversed, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, empty, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, nan_cut, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, inf_cut, 2));
	assert(!bgt60_sense_space_layout(r, &g, 3, outside, 2));
	g.first_roi_bin = 1;
	g.last_roi_bin = 3;
	assert(!bgt60_sense_space_layout(r, &g, 4, NULL, 0));
	assert(bgt60_sense_space_layout(r, &g, 3, NULL, 0));
	assert(r->zones[0].last_bin == 1 && r->zones[1].last_bin == 2 && r->zones[2].last_bin == 3);
}

/**
 * dump_power
 */
static void dump_power(const struct bgt60_sense_space_power *v)
{
	printf(" %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", v->raw, v->variance, v->change, v->residual);
}

/**
 * dump_shape
 */
static void dump_shape(unsigned int valid, const struct bgt60_sense_space_shape *s)
{
	printf("S %u %.9g %.9g %u %u\n", valid, (double) s->centroid_bin, (double) s->effective_bins,
	       (unsigned int) s->bin10, (unsigned int) s->bin90);
}

/**
 * main
 */
int main(int argc, char **argv)
{
	struct bgt60_sense_geometry g = {.samples_per_chirp = TEST_N, .chirps_per_frame = TEST_M,
		.power_bins = MAX_BINS, .bin_len_m = 0.03125F};
	struct bgt60_sense_frame frame = {.geometry = &g, .power = power, .moments = moments};
	struct bgt60_sense_space_result *r = malloc(sizeof(*r) + BGT60_SENSE_SPACE_MAX_ZONES * sizeof(r->zones[0]));
	struct bgt60_sense_space_work *w = malloc(sizeof(*w) + MAX_BINS * sizeof(w->weights[0]));
	unsigned int id, first, last, frames, zones, count;
	FILE *f;
	int ret;

	if (!r || !w || argc != 2 || !(f = fopen(argv[1], "r"))) {
		return (EXIT_FAILURE);
	}
	layout_tests(r);
	while ((ret = fscanf(f, "%u %u %u %u %u %u", &id, &first, &last, &frames, &zones, &count)) == 6) {
		struct bgt60_sense_power_values energy;
		float cuts[BGT60_SENSE_SPACE_MAX_ZONES - 1U];
		if (first == 0U || last >= MAX_BINS || last < first || last - first < 2U ||
		    frames > 16U || (frames && (frames & (frames - 1U))) || count > BGT60_SENSE_SPACE_MAX_ZONES - 1U) {
			return (EXIT_FAILURE);
		}
		g.first_roi_bin = first;
		g.last_roi_bin = last;
		for (unsigned int i = 0; i < count; i++) {
			if (fscanf(f, "%f", &cuts[i]) != 1) {
				return (EXIT_FAILURE);
			}
		}
		assert(bgt60_sense_space_layout(r, &g, zones, count ? cuts : NULL, count));
		for (unsigned int k = first; k <= last; k++) {
			if (fscanf(f, "%" SCNx64 " %" SCNx64 " %" SCNd64 " %" SCNd64 " %" SCNd64 " %" SCNd64,
				   &power[k], &moments[k].variance, &moments[k].sum_re, &moments[k].sum_im,
				   &reference[k - first].re, &reference[k - first].im) != 6) {
				return (EXIT_FAILURE);
			}
		}
		/* Poison prior outputs and scratch; invalid paths must clear all fields. */
		memset(w, 0xA5, sizeof(*w) + MAX_BINS * sizeof(w->weights[0]));
		memset(&r->raw_shape, 0xA5, sizeof(r->raw_shape));
		memset(&r->residual_shape, 0xA5, sizeof(r->residual_shape));
		r->flags = 0xFFFFU;
		bgt60_sense_space_reduce(r, w, &frame, frames ? reference : NULL, frames);
		bgt60_sense_power_reduce(&energy, &frame, frames ? reference : NULL, frames);
		assert(r->power.raw == energy.raw && r->power.variance == energy.variance &&
		       r->power.change == energy.change && r->power.residual == energy.residual);
		printf("E %u", id);
		dump_power(&r->power);
		dump_shape(!!(r->flags & BGT60_SENSE_SPACE_RAW_SHAPE_VALID), &r->raw_shape);
		dump_shape(!!(r->flags & BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID), &r->residual_shape);
		assert(!(r->flags & ~3U));
		for (unsigned int z = 0; z < zones; z++) {
			printf("Z %u %u %u", z, (unsigned int) r->zones[z].first_bin,
			       (unsigned int) r->zones[z].last_bin);
			dump_power(&r->zones[z].power);
		}
	}
	free(r);
	free(w);
	if (ret != EOF || ferror(f) || fclose(f) || fflush(stdout)) {
		return (EXIT_FAILURE);
	}
	return (EXIT_SUCCESS);
}
