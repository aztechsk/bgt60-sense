/*
 * bgt60_sense_space.c
 *
 * Autor: Jan Rusnak.
 * (c) 2025 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <queue.h>
#include <string.h>
#include <gentyp.h>
#include <math.h>
#include "sysconf.h"
#include "board.h"
#include "msgconf.h"
#include "criterr.h"
#include "spi_hal.h"
#include "gpio_hal.h"
#include "pinmux_hal.h"
#include "cmdln.h"
#include "tools.h"
#include "fmalloc.h"
#include "arm_math.h"
#include "hwerr.h"
#include "xensiv_bgt60trxx_platform.h"
#include "xensiv_bgt60trxx.h"
#include "bgt60_sense_space.h"

 /*
 * One-time initialization: init_radar_q15()
 * -----------------------------------------
 * init_radar_q15():
 *   1) Clears the radar_q15 structure.
 *   2) Allocates all required buffers using pvPortMalloc():
 *        - fft_in      [FFT_SAMPLES]
 *        - fft_out     [2 * FFT_SAMPLES]
 *        - fft_mag     [FFT_SAMPLES / 2]
 *        - integrated  [FFT_SAMPLES / 2]
 *        - window      [FFT_SAMPLES]
 *      On allocation failure, the system enters a fatal error handler.
 *
 *   3) Initializes the CMSIS-DSP real FFT instance:
 *        arm_rfft_init_q15(&ctx->rfft, FFT_SAMPLES, 0, 1);
 *
 *   4) Generates a Hamming window in Q15 over FFT_SAMPLES samples:
 *        w[i] = 0.54 - 0.46 * cos(2*pi*i / (N - 1))
 *
 *   5) Computes the FMCW range resolution:
 *        bandwidth = END_FREQ_HZ - START_FREQ_HZ
 *        bin_len   = c / (2 * bandwidth)
 *
 *   6) Converts the MIN_RANGE_M / MAX_RANGE_M configuration from meters
 *      to FFT bin indices and clamps them into the valid range:
 *        skip    = floor(MIN_RANGE_M / bin_len) + 1
 *        max_bin = floor(MAX_RANGE_M / bin_len)
 *
 *   7) Prints a short configuration summary (FFT length, number of chirps,
 *      bin length in cm and ROI in cm) to the log output.
 *
 *
 * Per-frame processing pipeline: process_frame()
 * ----------------------------------------------
 * process_frame() takes one full frame of raw 12-bit ADC samples and produces
 * a magnitude range profile averaged across all chirps. The high-level steps
 * are:
 *
 *   Definitions:
 *     N      = FFT_SAMPLES
 *     Nhalf  = N / 2
 *     M      = NUM_CHIRPS
 *     acc[k] = ctx->integrated[k], k in [0, Nhalf)
 *
 *   1) Clear accumulation buffer
 *      - For all k in [0, Nhalf):
 *          acc[k] = 0
 *
 *   2) Process each chirp independently
 *      For each chirp index j in [0, M):
 *
 *        a) Load the j-th chirp:
 *             src[i] = frame_data[j * N + i], i in [0, N)
 *
 *        b) Compute DC mean over the N samples:
 *             avg = (1/N) * sum_i src[i]
 *
 *        c) Remove DC and scale into Q15 range:
 *             d = src[i] - avg
 *             v = d * 8
 *             v is saturated into [-32768, 32767]
 *
 *        d) Apply the Hamming window in Q15:
 *             w = (q31_t)v * window[i]
 *             fft_in[i] = (q15_t)((w + 2^14) >> 15)
 *
 *        e) Perform real FFT and compute magnitude spectrum:
 *             arm_rfft_q15(&ctx->rfft, fft_in, fft_out)
 *             arm_cmplx_mag_q15(fft_out, fft_mag, Nhalf)
 *
 *        f) Accumulate magnitudes across chirps:
 *             for k in [0, Nhalf):
 *               acc[k] += (q31_t)fft_mag[k]
 *
 *   3) Average across chirps
 *      - After all M chirps have been processed:
 *          acc[k] /= M
 *
 * The result is a stable, non-coherently integrated magnitude range profile
 * stored in ctx->integrated[k], k in [0, N/2). This is the primary output of
 * the base pipeline and the main input for all higher-level algorithms.
 *
 * --------------------------
 * Console output: per-frame "space" metrics in the form:
 *
 *   BGT60UTR: space R=... F=... peak=... mean=... strong=... roi=...
 *
 * All metrics are derived from the averaged magnitude range profile acc[k]
 * over the range-of-interest (ROI) bins [skip..max_bin].
 *
 * ROI
 * ---
 *   roi
 *     Number of bins in the range-of-interest:
 *
 *       roi = max_bin - skip + 1
 *
 *     All other quantities below are computed only over these roi bins.
 *
 *
 * Peak and mean magnitudes
 * ------------------------
 *   peak
 *     Peak magnitude in the ROI:
 *
 *       peak = max_k acc[k],  k in [skip..max_bin]
 *
 *     It represents the strongest target (largest reflection) in the ROI for
 *     the current frame. Units are Q31 from the FFT pipeline (relative, not
 *     calibrated to dBm).
 *
 *   mean
 *     Mean magnitude in the ROI:
 *
 *       mean = (1 / roi) * sum_{k=skip..max_bin} acc[k]
 *
 *     This is the "typical" background level in the ROI for the current
 *     frame.
 *
 *     In an empty scene, peak and mean tend to be of similar order (all bins
 *     are weak). With an object in front of the radar, peak increases a lot
 *     while mean grows only moderately.
 *
 *
 * Strong bins
 * -----------
 *   strong
 *     Number of "strong" bins in the ROI. A bin k is considered strong if:
 *
 *       acc[k] >= mean * (BGT60_SENSE_SPACE_STRONG_NUM /
 *                         BGT60_SENSE_SPACE_STRONG_DEN)
 *
 *     With the current configuration this is approximately:
 *
 *       acc[k] >= 3 * mean
 *
 *     Intuition:
 *       - A single narrow strong peak (small object) gives strong ~= 1..2.
 *       - A larger object that spans a wider range interval yields many
 *         strong bins (strong increases).
 *
 *
 * Dimensionless metrics R and F
 * -----------------------------
 *   R  (peak ratio)
 *     R = peak / (mean + eps)
 *
 *     It measures how much the strongest bin stands out above the average
 *     background in the ROI. It is dimensionless and does not depend on the
 *     absolute signal level.
 *
 *     Typical interpretation:
 *       - R ~ 1..2  : scene is fairly uniform and weak (likely empty).
 *       - R ~ 3..6  : there is a noticeable target, but not extremely strong
 *                     (person, smaller object, or off-axis reflection).
 *       - R > 6..8  : very strong target in the ROI (e.g. car close to the
 *                     radar, large metal surface).
 *
 *   F  (width fraction)
 *     F = strong / roi
 *
 *     Fraction of ROI bins that are above the "strong" threshold. F is in
 *     the range [0, 1].
 *
 *     Typical interpretation:
 *       - F close to 0    : only a few bins are strong (narrow target).
 *       - F ~ 0.1..0.3    : larger target covering a wider range span.
 *       - F close to 1    : almost the entire ROI is strong (e.g. radar
 *                           pointed very close to a wall).
 *
 *
 * Summary
 * -------
 *   - peak / mean describe how much the strongest reflection stands out from
 *     the background.
 *   - strong / roi describe how much of the ROI is significantly above the
 *     background.
 *   - R and F combine these into two dimensionless metrics that are useful
 *     for later classification, for example:
 *
 *       EMPTY    : R small, F small
 *       PRESENCE : R medium, F small/medium
 *       FULL     : R large, F medium/large
 */

#include "bgt60_sense_common.h"

#if BGT60_SENSE_ACTIVE && defined(BGT60_SENSE_SPACE) && \
	BGT60_SENSE_ALGO == BGT60_SENSE_SPACE

#define SPI_HAL_SHORT_TRANS SPI_HAL_POLL
#define SPI_HAL_LONG_TRANS SPI_HAL_DMA

#if 1
/*
{
    "device_config": {
        "fmcw_single_shape": {
            "rx_antennas": [1],
            "tx_antennas": [1],
            "tx_power_level": 31,
            "if_gain_dB": 55,
            "lower_frequency_Hz": 57400001000,
            "upper_frequency_Hz": 62999998000,
            "num_chirps_per_frame": 8,
            "num_samples_per_chirp": 512,
            "chirp_repetition_time_s": 0.00419988,
            "frame_repetition_time_s": 0.0799223,
            "sample_rate_Hz": 1000000
        }
    }
}
*/
#define XENSIV_BGT60TRXX_CONF_DEVICE (XENSIV_DEVICE_BGT60UTR11AIP)
#define XENSIV_BGT60TRXX_CONF_START_FREQ_HZ (57400001000U)
#define XENSIV_BGT60TRXX_CONF_END_FREQ_HZ (62999998000U)
#define XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP (512U)
#define XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME (8U)
#define XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_SAMPLE_RATE (1000000U)
#define XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (0.00419988F)
#define XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.0799223F)
#define XENSIV_BGT60TRXX_CONF_NUM_REGS (40)

static const uint32_t register_list[] = {
    0x11c0e20UL,
    0x3140210UL,
    0x9e967fdUL,
    0xb4805b4UL,
    0xd1087ffUL,
    0x11000000UL,
    0x13000000UL,
    0x15000000UL,
    0x17d0d9e0UL,
    0x19000000UL,
    0x1b000000UL,
    0x1d000000UL,
    0x1f000960UL,
    0x21003c51UL,
    0x2314001fUL,
    0x2500002aUL,
    0x2d000490UL,
    0x3b000480UL,
    0x49000480UL,
    0x57000480UL,
    0x5911be0eUL,
    0x5b5f7c0aUL,
    0x5d007000UL,
    0x5fbf3e1eUL,
    0x619a7d58UL,
    0x630000dfUL,
    0x65001432UL,
    0x67000200UL,
    0x69000000UL,
    0x6b000000UL,
    0x6d000000UL,
    0x6f3e6d10UL,
    0x7f000100UL,
    0x8f000100UL,
    0x9f000100UL,
    0xa10a0000UL,
    0xad000000UL,
    0xb7000000UL,
    0xbf000400UL,
    0xc1000827UL,
};
#endif

#if 0
/*
{
  "device_config": {
    "fmcw_single_shape": {
      "rx_antennas": [1],
      "tx_antennas": [1],
      "tx_power_level": 31,
      "if_gain_dB": 55,
      "lower_frequency_Hz": 57400001000,
      "upper_frequency_Hz": 62999998000,
      "num_chirps_per_frame": 4,
      "num_samples_per_chirp": 256,
      "chirp_repetition_time_s": 0.00419988,
      "frame_repetition_time_s": 0.0799223,
      "sample_rate_Hz": 1000000
    }
  }
}
*/
#define XENSIV_BGT60TRXX_CONF_DEVICE (XENSIV_DEVICE_BGT60UTR11AIP)
#define XENSIV_BGT60TRXX_CONF_START_FREQ_HZ (57400001000U)
#define XENSIV_BGT60TRXX_CONF_END_FREQ_HZ (62999998000U)
#define XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP (256U)
#define XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME (4U)
#define XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_SAMPLE_RATE (1000000U)
#define XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (0.00419988F)
#define XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.0798652F)
#define XENSIV_BGT60TRXX_CONF_NUM_REGS (40)

static const uint32_t register_list[] = {
    0x11c0e20UL,
    0x3140210UL,
    0x9e967fdUL,
    0xb4805b4UL,
    0xd1087ffUL,
    0x11000000UL,
    0x13000000UL,
    0x15000000UL,
    0x17d0d9e0UL,
    0x19000000UL,
    0x1b000000UL,
    0x1d000000UL,
    0x1f000960UL,
    0x21003c51UL,
    0x2314001fUL,
    0x2500002aUL,
    0x2d000490UL,
    0x3b000480UL,
    0x49000480UL,
    0x57000480UL,
    0x5911be0eUL,
    0x5b650c0aUL,
    0x5d003000UL,
    0x5fbf3e1eUL,
    0x6199fc70UL,
    0x630001bbUL,
    0x65000a32UL,
    0x67000100UL,
    0x69000000UL,
    0x6b000000UL,
    0x6d000000UL,
    0x6f3f0d10UL,
    0x7f000100UL,
    0x8f000100UL,
    0x9f000100UL,
    0xa10a0000UL,
    0xad000000UL,
    0xb7000000UL,
    0xbf000400UL,
    0xc1000827UL,
};
#endif

#define NUM_SAMPLES_PER_FRAME (XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS *\
                               XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME *\
                               XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP)
#define RESET_STM_TMO_MS 5000
#define WAIT_ISR_SIG_TMO_MS 200
#define SPI_SHORT_TRANS_MAX_BYTES 4
#define SPI_BUF_SIZE (((NUM_SAMPLES_PER_FRAME + 1) / 2) * 3)

#define FFT_SAMPLES XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP
#define NUM_CHIRPS XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME

/* Threshold for "strong" bins: acc[k] >= mean_mag * NUM / DEN. */
#define BGT60_SENSE_SPACE_STRONG_NUM 3
#define BGT60_SENSE_SPACE_STRONG_DEN 1

struct radar_q15 {
	arm_rfft_instance_q15 rfft;
	q15_t *fft_in;                   /* Time domain input buffer for one chirp, Q15, length FFT_SAMPLES. */
	q15_t *fft_out;                  /* Complex FFT output, interleaved Re/Im, Q15, length 2 * FFT_SAMPLES. */
	q15_t *fft_mag;                  /* Magnitude spectrum, Q15, length FFT_SAMPLES / 2. */
	q31_t *integrated;               /* Non coherent integrated magnitude across chirps, Q31, length FFT_SAMPLES / 2. */
	q15_t *window;                   /* Hamming window coefficients in Q15, length FFT_SAMPLES. */
	float min_range_m;		 /* Minimum range of interest (meters) from the radar. */
	float max_range_m;		 /* Maximum range of interest (meters) from the radar. */
	float bin_len;                   /* Range bin length in meters (delta_R). */
	uint16_t skip;                   /* First bin inside ROI (search and scoring range). */
	uint16_t max_bin;                /* Last bin inside ROI (search and scoring range). */
};

struct bgt60utr_iface {
	struct spi_hal_dev spi;
        unsigned int rst_pin;
	void *rst_cont;
        unsigned int irq_pin;
	void *irq_cont;
	SemaphoreHandle_t pin_isr_sig;
};

struct bgt60utr_dev {
	xensiv_bgt60trxx_t dev;
	struct bgt60utr_iface iface;
	struct radar_q15 radar;
};

static const struct txt_item bgt60utr_err[] = {
	{XENSIV_BGT60TRXX_STATUS_OK, "STATUS_OK"},
        {XENSIV_BGT60TRXX_STATUS_COM_ERROR, "COM_ERROR"},
        {XENSIV_BGT60TRXX_STATUS_DEV_ERROR, "DEV_ERROR"},
        {XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR, "TIMEOUT_ERROR"},
        {XENSIV_BGT60TRXX_STATUS_GSR0_ERROR, "GSR0_ERROR"},
	{0, NULL}
};

static TaskHandle_t tsk_hndl;
static p_stf_t stmf;
static struct bgt60utr_dev bgt60utr_dev;
static uint8_t spi_buf[SPI_BUF_SIZE];
static uint16_t samples[NUM_SAMPLES_PER_FRAME];
static TickType_t dbg_last_tick __attribute__((unused));

static struct {
	unsigned int stm_rst_cnt;
	unsigned int fifo_read_cnt;
} stats;

static struct {
	uint16_t peak_bin;      /* Index of strongest bin in ROI. */
	q31_t   peak_mag;       /* Magnitude of strongest bin (Q31). */
	q31_t   mean_mag;       /* Mean magnitude over ROI (Q31). */
	uint16_t strong_bins;   /* Number of "strong" bins in ROI. */
	uint16_t roi_bins;      /* Number of bins in ROI. */
} space_state;

static gfp_t state_hw_reset(void);
static gfp_t state_init(void);
static gfp_t state_config(void);
static gfp_t state_config_intr(void);
static gfp_t state_start_frame(void);
static gfp_t state_wait_intr(void);
static gfp_t state_error(void);
static void tsk(void *p);
static BaseType_t pin_isr_clbk(uint32_t status);
static void gen_hamming_q15(q15_t *win, uint16_t n);
static void init_radar_q15(struct radar_q15 *ctx);
static void process_frame(struct radar_q15 *ctx, const uint16_t *frame_data);
static void get_space_metrics(float *R, float *F, uint16_t *peak_bin, q31_t *peak_mag,
			      q31_t *mean_mag, uint16_t *strong_bins, uint16_t *roi_bins);
static const char *err_str(int err);
static void cmd_bgts(void);

/**
 * init_bgt60_sense_space
 */
void init_bgt60_sense_space(void)
{
	bgt60utr_dev.iface.spi.cfg.spi_bus_id = 0;
	bgt60utr_dev.iface.spi.cfg.mode = SPI_HAL_MODE0;
	bgt60utr_dev.iface.spi.cfg.bits_trans = SPI_HAL_8_BIT_TRANS;
	bgt60utr_dev.iface.spi.cfg.dly_bct_ns = 0;
	bgt60utr_dev.iface.spi.cfg.dly_bcs_ns = 15;
	bgt60utr_dev.iface.spi.cfg.cs_rise = FALSE;
	bgt60utr_dev.iface.spi.cfg.sck_hz = 16000000;
	bgt60utr_dev.iface.spi.cfg.csel_num = SPI_HAL_CSEL0;
	bgt60utr_dev.iface.spi.cfg.csel_cont = gpio_hal_get_ctrl(BGT60UTR_CS_CONT_ID);
	bgt60utr_dev.iface.spi.cfg.csel_pin = BGT60UTR_CS_PIN_ID;
	spi_hal_dev_init(&bgt60utr_dev.iface.spi);
	bgt60utr_dev.iface.rst_pin = BGT60UTR_RST_PIN_ID;
	bgt60utr_dev.iface.rst_cont = gpio_hal_get_ctrl(BGT60UTR_RST_CONT_ID);
	bgt60utr_dev.iface.irq_pin = BGT60UTR_IRQ_PIN_ID;
	bgt60utr_dev.iface.irq_cont = gpio_hal_get_ctrl(BGT60UTR_IRQ_CONT_ID);
	if (NULL == (bgt60utr_dev.iface.pin_isr_sig = xSemaphoreCreateBinary())) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgts", cmd_bgts);
	init_radar_q15(&bgt60utr_dev.radar);
        if (pdPASS != xTaskCreate(tsk, "BGT60SENSE", BGT60_SENSE_TASK_STACK_SIZE, NULL,
                                  BGT60_SENSE_TASK_PRIO, &tsk_hndl)) {
                crit_err_exit(MALLOC_ERROR);
        }
}

/**
 * state_hw_reset
 */
static gfp_t state_hw_reset(void)
{
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, true);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, false);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, true);
	xensiv_bgt60trxx_platform_delay(2);
	return ((gfp_t) state_init);
}

/**
 * state_init
 */
static gfp_t state_init(void)
{
	int32_t ret;

	ret = xensiv_bgt60trxx_init(&bgt60utr_dev.dev, &bgt60utr_dev.iface, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: init() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	return ((gfp_t) state_config);
}

/**
 * state_config
 */
static gfp_t state_config(void)
{
	int32_t ret;

	ret = xensiv_bgt60trxx_config(&bgt60utr_dev.dev, register_list, XENSIV_BGT60TRXX_CONF_NUM_REGS);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: config() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_set_fifo_limit(&bgt60utr_dev.dev, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: set_fifo_limit() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	msg(INF, "BGT60UTR: Config done (SENSE_SPACE_MODE)\n");
	return ((gfp_t) state_config_intr);
}

/**
 * state_config_intr
 */
static gfp_t state_config_intr(void)
{
	pinmux_hal_set_func(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin, PINMUX_HAL_FUNC_GPIO_IN);
	gpio_hal_set_pull(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin, GPIO_HAL_PULL_NONE);
	gpio_hal_set_filter(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin, GPIO_HAL_FILTER_NONE);
	gpio_hal_set_schmitt(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin, TRUE);
	gpio_hal_intr_config(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin, GPIO_HAL_INTR_RISING);
	if (!gpio_hal_isr_registered(bgt60utr_dev.iface.irq_cont, pin_isr_clbk)) {
			gpio_hal_isr_register(bgt60utr_dev.iface.irq_cont, pin_isr_clbk);
	}
	vTaskDelay(ms_to_os_ticks(100));
	return ((gfp_t) state_start_frame);
}

/**
 * state_start_frame
 */
static gfp_t state_start_frame(void)
{
	int32_t ret;

	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	ret = xensiv_bgt60trxx_start_frame(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: start_frame(true) error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	return ((gfp_t) state_wait_intr);
}

/**
 * state_wait_intr
 */
static gfp_t state_wait_intr(void)
{
	int32_t ret;

	if (pdFALSE == xSemaphoreTake(bgt60utr_dev.iface.pin_isr_sig, ms_to_os_ticks(WAIT_ISR_SIG_TMO_MS))) {
		msg(INF, "BGT60UTR: state_wait_intr() timeout error\n");
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_get_fifo_data(&bgt60utr_dev.dev, samples, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: get_fifo_data() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	stats.fifo_read_cnt++;
	process_frame(&bgt60utr_dev.radar, samples);
#if BGT60_SENSE_REP_VAL == 1
	{
		TickType_t now = xTaskGetTickCount();
		if ((now - dbg_last_tick) >= ms_to_os_ticks(BGT60_SENSE_REPORT_EVERY_MS)) {
			float R;
			float F;
			uint16_t peak_bin;
			q31_t peak_mag;
			q31_t mean_mag;
			uint16_t strong_bins;
			uint16_t roi_bins;
			get_space_metrics(&R, &F, &peak_bin, &peak_mag, &mean_mag, &strong_bins, &roi_bins);
			msg(INF, "BGT60UTR: space R=%.3f F=%.3f peak=%ld mean=%ld strong=%u roi=%u\n",
			    (double) R, (double) F, (long) peak_mag, (long) mean_mag,
			    (unsigned int) strong_bins, (unsigned int) roi_bins);
			dbg_last_tick = now;
		}
	}
#endif
	return ((gfp_t) state_wait_intr);
}

/**
 * state_error
 */
static gfp_t state_error(void)
{
	msg(INF, "BGT60UTR: resetting state machine after error\n");
	vTaskDelay(ms_to_os_ticks(RESET_STM_TMO_MS));
	stats.stm_rst_cnt++;
	return ((gfp_t) state_hw_reset);
}

/**
 * tsk
 */
static void tsk(void *p)
{
	stmf = state_hw_reset;
	while (TRUE) {
		stmf = (p_stf_t) (*stmf)();
	}
}

/**
 * pin_isr_clbk
 */
static BaseType_t pin_isr_clbk(uint32_t status)
{
	BaseType_t tsk_wkn = pdFALSE;

	if (status & bgt60utr_dev.iface.irq_pin && gpio_hal_is_intr_enabled(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) &&
	    gpio_hal_get_input(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) == GPIO_HAL_HIGH) {
		gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
		xSemaphoreGiveFromISR(bgt60utr_dev.iface.pin_isr_sig, &tsk_wkn);
	}
	return (tsk_wkn);
}

// ======= Sense =====================================================================================================================

/**
 * gen_hamming_q15
 */
static void gen_hamming_q15(q15_t *win, uint16_t n)
{
	for (uint16_t i = 0; i < n; i++) {
		float w = 0.54F - 0.46F * cosf(2.0F * 3.14159265F * i / (n - 1));
		win[i] = (q15_t) (w * 32767.0F);
	}
}

/**
 * init_radar_q15
 */
static void init_radar_q15(struct radar_q15 *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->min_range_m = BGT60_SENSE_MIN_RANGE_M;
	ctx->max_range_m = BGT60_SENSE_MAX_RANGE_M;
	ctx->fft_in = pvPortMalloc(FFT_SAMPLES * sizeof(q15_t));
	if (!ctx->fft_in) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->fft_out = pvPortMalloc(FFT_SAMPLES * 2 * sizeof(q15_t));
	if (!ctx->fft_out) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->fft_mag = pvPortMalloc((FFT_SAMPLES / 2) * sizeof(q15_t));
	if (!ctx->fft_mag) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->integrated = pvPortMalloc((FFT_SAMPLES / 2) * sizeof(q31_t));
	if (!ctx->integrated) {
		crit_err_exit(MALLOC_ERROR);
	}
	ctx->window = pvPortMalloc(FFT_SAMPLES * sizeof(q15_t));
	if (!ctx->window) {
		crit_err_exit(MALLOC_ERROR);
	}
	memset(ctx->fft_in, 0, FFT_SAMPLES * sizeof(q15_t));
	memset(ctx->fft_out, 0, FFT_SAMPLES * 2 * sizeof(q15_t));
	memset(ctx->fft_mag, 0, (FFT_SAMPLES / 2) * sizeof(q15_t));
	memset(ctx->integrated, 0, (FFT_SAMPLES / 2) * sizeof(q31_t));
	memset(ctx->window, 0, FFT_SAMPLES * sizeof(q15_t));
	if (arm_rfft_init_q15(&ctx->rfft, FFT_SAMPLES, 0, 1) != ARM_MATH_SUCCESS) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
	gen_hamming_q15(ctx->window, FFT_SAMPLES);
	float bandwidth = XENSIV_BGT60TRXX_CONF_END_FREQ_HZ - XENSIV_BGT60TRXX_CONF_START_FREQ_HZ;
	ctx->bin_len = (3.0e8F / 2.0F) / bandwidth;
	ctx->skip = (uint16_t) (ctx->min_range_m  / ctx->bin_len) + 1;
	ctx->max_bin = ctx->max_range_m / ctx->bin_len;
	const uint16_t max_valid_bin = (FFT_SAMPLES / 2) - 1;
	if (ctx->skip == 0) {
		ctx->skip = 1;
	}
	if (ctx->skip > max_valid_bin) {
		ctx->skip = (max_valid_bin > 1) ? (max_valid_bin - 1) : 1;
	}
	if (ctx->max_bin > max_valid_bin) {
		ctx->max_bin = max_valid_bin;
	}
	if (ctx->max_bin <= ctx->skip + 2) {
		ctx->max_bin = ctx->skip + 2;
		if (ctx->max_bin > max_valid_bin) {
			ctx->max_bin = max_valid_bin;
		}
	}
	msg(INF, "BGT60UTR: FFT%u, %u chirps, bin_cm: %.2f, ROI_cm: %.1f-%.1f\n",
	    FFT_SAMPLES, NUM_CHIRPS, ctx->bin_len * 100.0F, ctx->skip * ctx->bin_len * 100.0F,
	    ctx->max_bin * ctx->bin_len * 100.0F);
}

/**
 * process_frame
 */
static void process_frame(struct radar_q15 *ctx, const uint16_t *frame_data)
{
	int i;
	int j;
	const int half = FFT_SAMPLES / 2;
	int lo = ctx->skip;
	int hi = ctx->max_bin;
	q31_t *acc = ctx->integrated;

	if (lo < 1) {
		lo = 1;
	}
	if (hi >= half) {
		hi = half - 1;
	}
	/*
	 * Step 1: clear accumulation buffer for this frame.
	 */
	for (i = 0; i < half; i++) {
		acc[i] = 0;
	}
	/*
	 * Step 2: process each chirp:
	 */
	for (j = 0; j < (int) NUM_CHIRPS; j++) {
		const uint16_t *src = frame_data + (j * FFT_SAMPLES);
		int32_t sum = 0;
		int32_t avg;
		for (i = 0; i < (int) FFT_SAMPLES; i++) {
			sum += src[i];
		}
		avg = sum / FFT_SAMPLES;
		for (i = 0; i < (int) FFT_SAMPLES; i++) {
			int32_t d = src[i] - avg;
			int32_t v = d * 8;
			q31_t w;
			if (v > 32767) {
				v = 32767;
			}
			if (v < -32768) {
				v = -32768;
			}
			w = ((q31_t) v * (q31_t) ctx->window[i] + (1 << 14)) >> 15;
			ctx->fft_in[i] = (q15_t) w;
		}
		arm_rfft_q15(&ctx->rfft, ctx->fft_in, ctx->fft_out);
		arm_cmplx_mag_q15(ctx->fft_out, ctx->fft_mag, FFT_SAMPLES / 2);
		for (i = 0; i < half; i++) {
			acc[i] += (q31_t) ctx->fft_mag[i];
		}
	}
	/*
	 * Step 3: average the accumulated magnitudes across chirps.
	 */
	for (i = 0; i < half; i++) {
		acc[i] /= (q31_t) NUM_CHIRPS;
	}
	/*
	 * Step 4: compute per-frame space metrics in ROI and store them.
	 */
	{
		q31_t peak_mag = 0;
		int peak_idx = lo;
		q31_t mean_mag = 0;
		uint16_t strong_bins = 0;
		uint16_t roi_bins = 0;
		if (lo <= hi) {
			q63_t sum = 0;
			for (i = lo; i <= hi; i++) {
				q31_t v = acc[i];
				sum += (q63_t) v;
				if (v > peak_mag) {
					peak_mag = v;
					peak_idx = i;
				}
			}
			roi_bins = (uint16_t) (hi - lo + 1);
			if (roi_bins > 0) {
				q63_t tmp = sum / (q63_t) roi_bins;
				if (tmp < 0) {
					tmp = 0;
				}
				if (tmp > (q63_t) INT32_MAX) {
					tmp = (q63_t) INT32_MAX;
				}
				mean_mag = (q31_t) tmp;
			}
			if ((roi_bins > 0) && (mean_mag > 0)) {
				q63_t thr_q63 = (q63_t) mean_mag * (q63_t) BGT60_SENSE_SPACE_STRONG_NUM;
				q31_t thr = (q31_t) (thr_q63 / (q63_t) BGT60_SENSE_SPACE_STRONG_DEN);
				for (i = lo; i <= hi; i++) {
					q31_t v = acc[i];
					if (v >= thr) {
						strong_bins++;
					}
				}
			}
		}
		taskENTER_CRITICAL();
		space_state.peak_bin = (uint16_t) peak_idx;
		space_state.peak_mag = peak_mag;
		space_state.mean_mag = mean_mag;
		space_state.strong_bins = strong_bins;
		space_state.roi_bins = roi_bins;
		taskEXIT_CRITICAL();
	}
}

/**
 * get_space_metrics
 */
static void get_space_metrics(float *R, float *F, uint16_t *peak_bin, q31_t *peak_mag,
			      q31_t *mean_mag, uint16_t *strong_bins, uint16_t *roi_bins)
{
	uint16_t pb;
	q31_t pm;
	q31_t mm;
	uint16_t sb;
	uint16_t nb;
	float r = 0.0F;
	float f = 0.0F;

	taskENTER_CRITICAL();
	pb = space_state.peak_bin;
	pm = space_state.peak_mag;
	mm = space_state.mean_mag;
	sb = space_state.strong_bins;
	nb = space_state.roi_bins;
	taskEXIT_CRITICAL();
	if ((mm > 0) && (nb > 0)) {
		r = (float) pm / (float) mm;
		f = (float) sb / (float) nb;
	}
	if (R) {
		*R = r;
	}
	if (F) {
		*F = f;
	}
	if (peak_bin) {
		*peak_bin = pb;
	}
	if (peak_mag) {
		*peak_mag = pm;
	}
	if (mean_mag) {
		*mean_mag = mm;
	}
	if (strong_bins) {
		*strong_bins = sb;
	}
	if (roi_bins) {
		*roi_bins = nb;
	}
}

// ======= Platform ==================================================================================================================

/**
 * xensiv_bgt60trxx_platform_rst_set
 */
void xensiv_bgt60trxx_platform_rst_set(const void *iface, bool val)
{
	if (val) {
		gpio_hal_set_level(((const struct bgt60utr_iface *) iface)->rst_cont,
				   ((const struct bgt60utr_iface *) iface)->rst_pin,
				   GPIO_HAL_HIGH);
	} else {
		gpio_hal_set_level(((const struct bgt60utr_iface *) iface)->rst_cont,
				   ((const struct bgt60utr_iface *) iface)->rst_pin,
				   GPIO_HAL_LOW);
	}
}

/**
 * xensiv_bgt60trxx_platform_spi_transfer
 */
int32_t xensiv_bgt60trxx_platform_spi_transfer(void *iface, uint8_t *tx_data, uint8_t *rx_data, uint32_t len)
{
	if (tx_data == NULL && rx_data == NULL) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (len > sizeof(spi_buf)) {
		len = sizeof(spi_buf);
		crit_err_exit(BAD_PARAMETER);
	}
	if (tx_data) {
		memcpy(spi_buf, tx_data, len);
	} else {
		memset(spi_buf, 0xFF, len);
	}
	enum spi_hal_xfer_type xfer_type = (len <= SPI_SHORT_TRANS_MAX_BYTES) ? SPI_HAL_SHORT_TRANS : SPI_HAL_LONG_TRANS;
	if (spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi, xfer_type, spi_buf, len, NULL, 0) != 0) {
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if (rx_data) {
		memcpy(rx_data, spi_buf, len);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_spi_fifo_read
 */
int32_t xensiv_bgt60trxx_platform_spi_fifo_read(void *iface, uint32_t *fifo_cmd, uint16_t *rx_data, uint32_t len)
{
	int b_len = len + len / 2;
	if (b_len > (int) sizeof(spi_buf)) {
		crit_err_exit(BAD_PARAMETER);
	}
	memset(spi_buf, 0xFF, b_len);
	if (spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi, SPI_HAL_LONG_TRANS, fifo_cmd, 4, spi_buf, b_len) != 0) {
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	for (size_t i = 0, j = 0, r = 0; i < len / 2; i++) {
		rx_data[r] = spi_buf[j] << 4;
		rx_data[r] |= spi_buf[j + 1] >> 4;
		rx_data[r] &= 0x0FFF;
		r++;
		rx_data[r] = spi_buf[j + 2];
		rx_data[r] |= (spi_buf[j + 1] & 0xF) << 8;
		rx_data[r] &= 0x0FFF;
		r++;
		j += 3;
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_delay
 */
void xensiv_bgt60trxx_platform_delay(uint32_t ms)
{
	vTaskDelay(ms_to_os_ticks(ms));
}

/**
 * xensiv_bgt60trxx_platform_word_reverse
 */
uint32_t xensiv_bgt60trxx_platform_word_reverse(uint32_t x)
{
	return (((x & 0x000000ffU) << 24) | ((x & 0x0000ff00U) <<  8) | ((x & 0x00ff0000U) >>  8) | ((x & 0xff000000U) >> 24));
}

/**
 * xensiv_bgt60trxx_platform_assert
 */
void xensiv_bgt60trxx_platform_assert(bool expr)
{
	if (!expr) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
}

// ===================================================================================================================================

/**
 * err_str
 */
static const char *err_str(int err)
{
	return (find_txt_item(err, bgt60utr_err, "ERROR_NDEF"));
}

/**
 * cmd_bgts
 */
static void cmd_bgts(void)
{
	UBaseType_t pr;
	float R;
	float F;
	uint16_t peak_bin;
	q31_t peak_mag;
	q31_t mean_mag;
	uint16_t strong_bins;
	uint16_t roi_bins;

	pr = uxTaskPriorityGet(NULL);
	vTaskPrioritySet(NULL, TASK_PRIO_HIGH);
	msg(INF, cmd_accp);
	get_space_metrics(&R, &F, &peak_bin, &peak_mag, &mean_mag, &strong_bins, &roi_bins);
	msg(INF, "BGT60UTR space: R=%.3f F=%.3f peak=%ld mean=%ld strong=%u roi=%u fifo_read=%u\n",
	    (double) R, (double) F,(long) peak_mag, (long) mean_mag,
	    (unsigned int) strong_bins, (unsigned int) roi_bins);
	msg(INF, "BGT60UTR fifo_read=%u\n", stats.fifo_read_cnt);
	msg(INF, "BGT60UTR cnt: stm_rst=%u\n", stats.stm_rst_cnt);
	vTaskPrioritySet(NULL, pr);
}
#endif
