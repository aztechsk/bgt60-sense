/*
 * energy.c - native regression driver for the ENERGY numerical kernel
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bgt60_sense_power.h"

#define MAX_BINS (TEST_N / 2U)

static uint64_t power[MAX_BINS];
static struct bgt60_sense_moments moments[MAX_BINS];
static struct bgt60_sense_ref_bin reference[MAX_BINS];

/**
 * main
 */
int main(int argc, char **argv)
{
	struct bgt60_sense_geometry g = {.samples_per_chirp = TEST_N, .chirps_per_frame = TEST_M,
		.power_bins = MAX_BINS};
	struct bgt60_sense_frame frame = {.geometry = &g, .power = power, .moments = moments};
	unsigned int id, first, last, frames;
	FILE *f;
	int ret;

	if (argc != 2 || !(f = fopen(argv[1], "r"))) {
		return (EXIT_FAILURE);
	}
	while ((ret = fscanf(f, "%u %u %u %u", &id, &first, &last, &frames)) == 4) {
		struct bgt60_sense_power_values v;
		if (first == 0U || last >= MAX_BINS || last < first || last - first < 2U ||
		    frames > 16U || (frames && (frames & (frames - 1U)))) {
			return (EXIT_FAILURE);
		}
		g.first_roi_bin = first;
		g.last_roi_bin = last;
		memset(reference, 0, sizeof(reference));
		for (unsigned int j = 0; j < frames; j++) {
			for (unsigned int k = 0; k < MAX_BINS; k++) {
				if (fscanf(f, "%" SCNd64 " %" SCNd64, &moments[k].sum_re, &moments[k].sum_im) != 2) {
					return (EXIT_FAILURE);
				}
			}
			bgt60_sense_power_ref_add(reference, &frame);
		}
		for (unsigned int k = 0; k < MAX_BINS; k++) {
			if (fscanf(f, "%" SCNx64 " %" SCNx64 " %" SCNd64 " %" SCNd64,
				   &power[k], &moments[k].variance, &moments[k].sum_re, &moments[k].sum_im) != 4) {
				return (EXIT_FAILURE);
			}
		}
		bgt60_sense_power_reduce(&v, &frame, frames ? reference : NULL, frames);
		printf("E %u %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", id,
		       v.raw, v.variance, v.change, v.residual);
		for (unsigned int k = first; frames && k <= last; k++) {
			printf("B %" PRId64 " %" PRId64 "\n", reference[k - first].re, reference[k - first].im);
		}
		if (frames) {
			unsigned int shift = BGT60_SENSE_POWER_SHIFT / 2U + TEST_SHIFT;
			uint64_t mask;
			for (unsigned int n = frames; n > 1U; n >>= 1) {
				shift++;
			}
			mask = (UINT64_C(1) << shift) - 1U;
			for (unsigned int k = first; k <= last; k++) {
				uint64_t fraction, whole;
				whole = bgt60_sense_power_change_bin(&moments[k], &reference[k - first],
					frames, shift, mask, &fraction);
				printf("Q %" PRIu64 " %" PRIu64 "\n", whole, fraction);
			}
		}
	}
	if (ret != EOF || ferror(f) || fclose(f) || fflush(stdout)) {
		return (EXIT_FAILURE);
	}
	return (EXIT_SUCCESS);
}
