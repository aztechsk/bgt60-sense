/*
 * peaks.c - native regression driver for peak extraction
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bgt60_sense_peaks.h"

#define MAX_BINS 256U

static uint64_t power[MAX_BINS];
static struct bgt60_sense_peak peaks[MAX_BINS];

/**
 * check_guard
 */
static void check_guard(unsigned int used)
{
	const unsigned char *p = (const unsigned char *) peaks;

	for (size_t i = used * sizeof(*peaks); i < sizeof(peaks); i++) {
		if (p[i] != 0xA5U) {
			fprintf(stderr, "PEAKS wrote beyond stored candidates\n");
			exit(EXIT_FAILURE);
		}
	}
}

/**
 * check_invalid
 */
static void check_invalid(void)
{
	power[2] = 9U;
	power[5] = 7U;
	memset(peaks, 0xA5, sizeof(peaks));
	if (bgt60_sense_find_peaks(NULL, 8, 2, 6, peaks, 8, 1.0F) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, NULL, 1, 1.0F) ||
	    bgt60_sense_find_peaks(power, 3, 1, 2, peaks, 8, 1.0F) ||
	    bgt60_sense_find_peaks(power, 8, 5, 4, peaks, 8, 1.0F) ||
	    bgt60_sense_find_peaks(power, 8, 2, 8, peaks, 8, 1.0F) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, peaks, 8, 0.0F) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, peaks, 8, -1.0F) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, peaks, 8, NAN) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, peaks, 8, INFINITY) ||
	    bgt60_sense_find_peaks(power, 8, 2, 6, peaks, 8, 3.0e38F)) {
		fprintf(stderr, "PEAKS invalid argument accepted\n");
		exit(EXIT_FAILURE);
	}
	check_guard(0);
}

/**
 * main
 */
int main(int argc, char **argv)
{
	unsigned int id, bins, first, last, capacity;
	float spacing;
	FILE *f;
	int ret;

	if (argc != 2 || !(f = fopen(argv[1], "r"))) {
		return (EXIT_FAILURE);
	}
	check_invalid();
	while ((ret = fscanf(f, "%u %u %u %u %u %f", &id, &bins, &first, &last, &capacity, &spacing)) == 6) {
		unsigned int total, stored;
		if (bins > MAX_BINS || capacity > MAX_BINS || first >= bins || last >= bins || first > last) {
			return (EXIT_FAILURE);
		}
		for (unsigned int i = 0; i < bins; i++) {
			if (fscanf(f, "%" SCNx64, &power[i]) != 1) {
				return (EXIT_FAILURE);
			}
		}
		memset(peaks, 0xA5, sizeof(peaks));
		total = bgt60_sense_find_peaks(power, (uint16_t) bins, (uint16_t) first, (uint16_t) last,
			capacity ? peaks : NULL, capacity, spacing);
		stored = total < capacity ? total : capacity;
		check_guard(stored);
		printf("CASE %u %u %u\n", id, total, stored);
		for (unsigned int i = 0; i < stored; i++) {
			const struct bgt60_sense_peak *p = &peaks[i];
			printf("P %u %u %016" PRIx64 " %.9g %.9g %.9g\n", (unsigned int) p->bin,
			       (unsigned int) p->method, p->power, p->bin_offset, p->range_m, p->contrast);
		}
	}
	if (ret != EOF || ferror(f) || fclose(f) != 0) {
		return (EXIT_FAILURE);
	}
	return (fflush(stdout) == 0 ? EXIT_SUCCESS : EXIT_FAILURE);
}
