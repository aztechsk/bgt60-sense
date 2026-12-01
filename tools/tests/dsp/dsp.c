/*
 * dsp.c - native regression driver for the production Q31 DSP
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bgt60_sense_dsp.h"
#include "bgt60_sense_algo.h"
#include "criterr.h"
#include "msgconf.h"

#define ADC_CASES 16U
#define Q31_CASES 8U
#define TEST_PI 3.14159265358979323846

static uint16_t adc[NUM_SAMPLES_PER_FRAME];
static q31_t spectra[NUM_CHIRPS][FFT_SAMPLES];
static unsigned int test_case, chirp;
static uint32_t rng;
static unsigned int allocations;
static void *blocks[5];

/**
 * next_random
 */
static uint32_t next_random(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return (rng);
}

/**
 * random_q31
 */
static q31_t random_q31(void)
{
	return ((q31_t) ((int64_t) next_random() - INT64_C(2147483648)));
}

/**
 * pvPortMalloc
 */
void *pvPortMalloc(size_t n)
{
	void *p;

	if (allocations >= sizeof(blocks) / sizeof(*blocks)) {
		abort();
	}
	p = malloc(n);
	blocks[allocations++] = p;
	return (p);
}

/**
 * crit_err_exit
 */
_Noreturn void crit_err_exit(enum crit_err err)
{
	fprintf(stderr, "DSP critical error %d\n", (int) err);
	exit(EXIT_FAILURE);
}

/**
 * msg
 */
void msg(int level, const char *fmt, ...)
{
	(void) level;
	(void) fmt;
}

/**
 * generate_adc
 */
static void generate_adc(void)
{
	for (unsigned int j = 0; j < NUM_CHIRPS; j++) {
		for (unsigned int i = 0; i < FFT_SAMPLES; i++) {
			double x = 2.0 * TEST_PI * i / FFT_SAMPLES;
			double v;
			switch (test_case) {
			case 0 :
				v = 0;
				break;
			case 1 :
				v = 4095;
				break;
			case 2 :
				v = 2048 + j;
				break;
			case 3 :
				v = i & 1U ? 4095 : 0;
				break;
			case 4 :
				v = i == FFT_SAMPLES / 2U ? 4095 : 0;
				break;
			case 5 :
				v = 2048 + 1200 * cos(13 * x);
				break;
			case 6 :
				v = 2048 + 1200 * cos(13.45 * x + 0.7);
				break;
			case 7 :
				v = 2048 + 1200 * cos(17.25 * x + j * 0.67);
				break;
			case 8 :
				v = 2048 + 1200 * cos(19 * x + j * TEST_PI);
				break;
			case 9 :
				v = 2048 + 900 * cos(11.25 * x) + 600 * sin(31.7 * x);
				break;
			case 10 :
				v = 2048 + 2 * cos(19.25 * x);
				break;
			case 11 :
				v = 2048 + 1700 * cos((FFT_SAMPLES / 2U - 1.3) * x);
				break;
			case 12 :
				v = 2048 + (500 + 50 * j) * sin(6.7 * x);
				break;
			case 13 :
				v = next_random() & 1U ? 4095 : 0;
				break;
			case 14 :
				v = next_random() & 4095U;
				break;
			default :
				v = 2048 + 800 * cos(21.3 * x + j * 0.04) + (int) (next_random() % 33U) - 16;
				break;
			}
			adc[j * FFT_SAMPLES + i] = (uint16_t) lround(v);
		}
	}
}

/**
 * injected_value
 */
static q31_t injected_value(unsigned int index)
{
	switch (test_case - ADC_CASES) {
	case 0 :
		return (0);
	case 1 :
		return (INT32_MIN);
	case 2 :
		return (INT32_MAX);
	case 3 :
		return (chirp & 1U ? INT32_MIN : INT32_MAX);
	case 4 :
		return (INT32_MAX - (q31_t) (chirp + index % 17U));
	case 5 :
		return ((q31_t) ((int) (next_random() % 33U) - 16));
	case 6 :
		return (index & 1U ? INT32_MIN + (q31_t) chirp : (q31_t) chirp);
	default :
		return (random_q31());
	}
}

/**
 * test_rfft_q31
 */
void test_rfft_q31(const arm_rfft_instance_q31 *s, q31_t *in, q31_t *out)
{
	/* The production DSP translation unit alone redirects its FFT call here.
	 * Capture actual CMSIS FFT outputs, or inject exact Q31 boundary values. */
	if (chirp >= NUM_CHIRPS) {
		abort();
	}
	if (test_case < ADC_CASES) {
		arm_rfft_q31(s, in, out);
	} else {
		for (unsigned int i = 0; i < FFT_SAMPLES; i++) {
			out[i] = injected_value(i);
		}
	}
	memcpy(spectra[chirp++], out, sizeof(*spectra));
}

/**
 * main
 */
int main(void)
{
	struct radar_q31 ctx;

	bgt60_sense_init_radar_q31(&ctx);
	if (allocations != 4U + BGT60_SENSE_DSP_MOMENTS ||
	    (ctx.moments != NULL) != BGT60_SENSE_DSP_MOMENTS) {
		return (EXIT_FAILURE);
	}
	printf("GEOMETRY %u %u %u %u %u\n", FFT_SAMPLES, NUM_CHIRPS, BGT60_SENSE_DSP_MOMENTS,
	       ADC_CASES, Q31_CASES);
	for (test_case = 0; test_case < ADC_CASES + Q31_CASES; test_case++) {
		rng = UINT32_C(0x5EED1234) + test_case;
		chirp = 0;
		generate_adc();
		bgt60_sense_process_frame(&ctx, adc);
		if (chirp != NUM_CHIRPS || allocations != 4U + BGT60_SENSE_DSP_MOMENTS) {
			return (EXIT_FAILURE);
		}
		printf("FRAME %u\n", test_case);
#if BGT60_SENSE_DSP_MOMENTS == 1
		if (test_case < ADC_CASES) {
			printf("ADC");
			for (unsigned int i = 0; i < NUM_SAMPLES_PER_FRAME; i++) {
				printf(" %u", (unsigned int) adc[i]);
			}
			putchar('\n');
		}
#endif
		for (unsigned int k = 0; k < FFT_SAMPLES / 2U; k++) {
			printf("P %016" PRIx64, ctx.integrated[k]);
#if BGT60_SENSE_DSP_MOMENTS == 1
			const struct bgt60_sense_moments *m = &ctx.moments[k];
			printf(" %" PRId64 " %" PRId64 " %016" PRIx64 " %016" PRIx64,
			       m->sum_re, m->sum_im, m->coherent_power, m->variance);
			for (unsigned int j = 0; j < NUM_CHIRPS; j++) {
				printf(" %" PRId32 " %" PRId32, spectra[j][2U * k], spectra[j][2U * k + 1U]);
			}
#endif
			putchar('\n');
		}
	}
	for (unsigned int i = 0; i < allocations; i++) {
		free(blocks[i]);
	}
	return (fflush(stdout) == 0 ? EXIT_SUCCESS : EXIT_FAILURE);
}
