/*
 * bgt60_sense_dsp.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <gentyp.h>
#include "bgt60_sense_dsp.h"
#include "bgt60_sense_algo.h"

#if BGT60_SENSE_COMMON == 1

#include <math.h>
#include <string.h>
#include "msgconf.h"
#include "criterr.h"
#include "fmalloc.h"

#define RADAR_ADC_SCALE (INT32_C(1) << BGT60_SENSE_ADC_SCALE_SHIFT)

_Static_assert(NUM_CHIRPS == (1U << BGT60_RF_CHIRP_SHIFT), "BGT60 SENSE chirp count mismatch");
_Static_assert(RADAR_ADC_SCALE % FFT_SAMPLES == 0, "BGT60 SENSE ADC scale must be divisible by FFT length");
_Static_assert((-1 >> 1) == -1, "BGT60 SENSE requires arithmetic signed right shift");
_Static_assert(BGT60_RF_SAMPLE_RATE_HZ == BGT60_RF_SYS_CLK_HZ / BGT60_RF_ADC_DIV,
	"BGT60 SENSE sample rate mismatch");
_Static_assert(BGT60_RF_BIN_M_NUM > 0 && BGT60_RF_BIN_M_DEN > 0, "BGT60 SENSE invalid range scale");

#if BGT60_SENSE_DSP_MOMENTS == 1
_Static_assert(BGT60_RF_CHIRP_SHIFT <= 4U, "BGT60 SENSE moments require M <= 16");
_Static_assert(sizeof(struct bgt60_sense_moments) == 32U, "BGT60 SENSE moments layout mismatch");

/**
 * finalize_moments
 */
static void finalize_moments(struct bgt60_sense_moments *mom, uint64_t power)
{
	const unsigned int s = BGT60_RF_CHIRP_SHIFT;
	const uint64_t m = NUM_CHIRPS;
	const uint64_t mask = m - 1U;
	uint64_t re = (uint64_t) (mom->sum_re < 0 ? -mom->sum_re : mom->sum_re);
	uint64_t im = (uint64_t) (mom->sum_im < 0 ? -mom->sum_im : mom->sum_im);
	uint64_t qr = re >> s, qi = im >> s;
	uint64_t rr = re & mask, ri = im & mask;
	uint64_t cross, kw, kf, pw, pf;

	/* |sum| <= M*2^31. Split into quotient and remainder before squaring;
	 * cross < 2^41 and the whole coherent power is at most 2^63. */
	cross = ((qr * rr + qi * ri) << (s + 1U)) + rr * rr + ri * ri;
	kw = qr * qr + qi * qi + (cross >> (2U * s));
	kf = cross & (m * m - 1U);
	/* During accumulation coherent_power contains the discarded power bits.
	 * Express both fractions with denominator M^2, then subtract exactly. */
	pw = power + (mom->coherent_power >> s);
	pf = (mom->coherent_power & mask) << s;
	if (pw < kw || (pw == kw && pf < kf)) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
	mom->coherent_power = kw;
	mom->variance = pw - kw - (pf < kf);
}
#endif

/**
 * gen_hamming_q31
 */
static void gen_hamming_q31(q31_t *win, uint16_t n)
{
	for (uint16_t i = 0; i < n; i++) {
		float w = 0.54F - 0.46F * cosf(2.0F * 3.14159265F * i / (n - 1));
		/* INT32_MAX rounds to 2^31 in float32. */
		win[i] = w >= 1.0F ? INT32_MAX : (q31_t) (w * 2147483648.0F);
	}
}

/**
 * init_range
 */
static void init_range(struct radar_q31 *ctx)
{
	const uint16_t half = FFT_SAMPLES / 2U;

	ctx->min_range_m = BGT60_SENSE_MIN_RANGE_M;
	ctx->max_range_m = BGT60_SENSE_MAX_RANGE_M;
	/* Exact nominal c / (2 * sampled bandwidth), decoded from the register list. */
	ctx->bin_len = (float) ((double) BGT60_RF_BIN_M_NUM / (double) BGT60_RF_BIN_M_DEN);
	if (!(ctx->min_range_m >= 0.0F && ctx->max_range_m > ctx->min_range_m &&
	    ctx->max_range_m <= half * ctx->bin_len)) {
		crit_err_exit(BAD_PARAMETER);
	}
	/* Both range bounds are inclusive; DC and Nyquist are not ROI bins. */
	for (uint16_t i = 1; i < half; i++) {
		float range = i * ctx->bin_len;
		if (range >= ctx->min_range_m && range <= ctx->max_range_m) {
			if (ctx->skip == 0) {
				ctx->skip = i;
			}
			ctx->max_bin = i;
		}
	}
	if (ctx->skip == 0 || ctx->max_bin - ctx->skip < 2) {
		crit_err_exit(BAD_PARAMETER);
	}
}

/**
 * bgt60_sense_init_radar_q31
 */
void bgt60_sense_init_radar_q31(struct radar_q31 *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	init_range(ctx);
	ctx->fft_in = pvPortMalloc(FFT_SAMPLES * sizeof(*ctx->fft_in));
	if (!ctx->fft_in) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->fft_out = pvPortMalloc(FFT_SAMPLES * 2U * sizeof(*ctx->fft_out));
	if (!ctx->fft_out) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->integrated = pvPortMalloc((FFT_SAMPLES / 2U) * sizeof(*ctx->integrated));
	if (!ctx->integrated) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->window = pvPortMalloc(FFT_SAMPLES * sizeof(*ctx->window));
	if (!ctx->window) {
		crit_err_exit(MALLOC_ERROR);
	}
#if BGT60_SENSE_DSP_MOMENTS == 1
	ctx->moments = pvPortMalloc((FFT_SAMPLES / 2U) * sizeof(*ctx->moments));
	if (!ctx->moments) {
		crit_err_exit(MALLOC_ERROR);
	}
#endif
	memset(ctx->fft_in, 0, FFT_SAMPLES * sizeof(*ctx->fft_in));
	memset(ctx->fft_out, 0, FFT_SAMPLES * 2U * sizeof(*ctx->fft_out));
	memset(ctx->integrated, 0, (FFT_SAMPLES / 2U) * sizeof(*ctx->integrated));
#if FFT_SAMPLES == 512U
	if (arm_rfft_init_512_q31(&ctx->rfft, 0, 1) != ARM_MATH_SUCCESS) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
#else
	if (arm_rfft_init_256_q31(&ctx->rfft, 0, 1) != ARM_MATH_SUCCESS) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
#endif
	gen_hamming_q31(ctx->window, FFT_SAMPLES);
	msg(INF, "BGT60UTR: Q31 FFT%u, %u chirps, bin_cm: %.4f, ROI_cm: %.1f-%.1f\n",
	    FFT_SAMPLES, NUM_CHIRPS, ctx->bin_len * 100.0F, ctx->skip * ctx->bin_len * 100.0F,
	    ctx->max_bin * ctx->bin_len * 100.0F);
}

/**
 * bgt60_sense_process_frame
 */
void bgt60_sense_process_frame(struct radar_q31 *ctx, const uint16_t *frame_data)
{
	uint64_t *acc = ctx->integrated;

	memset(acc, 0, (FFT_SAMPLES / 2U) * sizeof(*acc));
#if BGT60_SENSE_DSP_MOMENTS == 1
	memset(ctx->moments, 0, (FFT_SAMPLES / 2U) * sizeof(*ctx->moments));
#endif
	for (unsigned int j = 0; j < NUM_CHIRPS; j++) {
		const uint16_t *src = frame_data + j * FFT_SAMPLES;
		int32_t sum = 0;
		int32_t mean;
		for (unsigned int i = 0; i < FFT_SAMPLES; i++) {
			sum += src[i];
		}
		/* The FIFO port guarantees 12-bit samples; the scale leaves one bit of headroom. */
		mean = sum * (RADAR_ADC_SCALE / (int32_t) FFT_SAMPLES);
		for (unsigned int i = 0; i < FFT_SAMPLES; i++) {
			int32_t v = (int32_t) src[i] * RADAR_ADC_SCALE - mean;
			int64_t p = (int64_t) v * ctx->window[i];
			ctx->fft_in[i] = (q31_t) ((p + (INT64_C(1) << 30)) >> 31);
		}
		arm_rfft_q31(&ctx->rfft, ctx->fft_in, ctx->fft_out);
		for (unsigned int i = 0; i < FFT_SAMPLES / 2U; i++) {
			q31_t re = ctx->fft_out[2U * i];
			q31_t im = ctx->fft_out[2U * i + 1U];
			uint64_t p = (uint64_t) ((int64_t) re * re) + (uint64_t) ((int64_t) im * im);
			/* Divide before accumulation so even the maximum power cannot overflow. */
			acc[i] += p >> BGT60_RF_CHIRP_SHIFT;
#if BGT60_SENSE_DSP_MOMENTS == 1
			struct bgt60_sense_moments *mom = &ctx->moments[i];
			mom->sum_re += re;
			mom->sum_im += im;
			mom->coherent_power += p & (NUM_CHIRPS - 1U);
#endif
		}
	}
#if BGT60_SENSE_DSP_MOMENTS == 1
	for (unsigned int i = 0; i < FFT_SAMPLES / 2U; i++) {
		finalize_moments(&ctx->moments[i], acc[i]);
	}
#endif
}

#endif
