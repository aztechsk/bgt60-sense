/*
 * bgt60_sense_parking.c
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
#include "bgt60_sense_parking.h"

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
 * Parking ROI, metrics and state machine
 * --------------------------------------
 * The parking algorithm operates on a configurable range-of-interest (ROI)
 * and derives simple per-frame metrics from the averaged magnitude profile.
 * These metrics are then used to classify the scene into three logical states:
 *   - EMPTY    : no significant reflector in ROI
 *   - PRESENCE : something is present (e.g. people), but not a large object
 *   - FULL     : large object in ROI (e.g. parked car)
 *
 * ROI configuration
 * -----------------
 * The FMCW configuration (start/end frequency and FFT length) defines the
 * range resolution:
 *
 *   bin_len = c / (2 * bandwidth)
 *
 * init_radar_q15() converts the application configuration:
 *
 *   min_range_m = BGT60_SENSE_MIN_RANGE_M
 *   max_range_m = BGT60_SENSE_MAX_RANGE_M
 *
 * into FFT bin indices:
 *
 *   skip    = floor(min_range_m / bin_len) + 1
 *   max_bin = floor(max_range_m / bin_len)
 *
 * and clamps them into a valid interval [1, (N/2)-1]. The resulting ROI is
 * [skip .. max_bin] and is reported at startup:
 *
 *   BGT60UTR: FFT<N>, <M> chirps [bin=<cm> ROI=<cm>-<cm> len=<cm> cm] (bins=<skip>-<max_bin>)
 *
 * Use this log to verify that:
 *   - bin length (bin=<cm>) matches the desired range resolution,
 *   - ROI in centimeters (ROI=.. cm) covers the parking area,
 *   - ROI does not include very near clutter (ceiling, wall close to radar)
 *     or very strong static reflectors that cannot be avoided by installation.
 *
 *
 * Per-frame parking metrics
 * -------------------------
 * For each frame, process_frame() computes the following quantities over the
 * ROI bins [skip .. max_bin]:
 *
 *   acc[k]       Averaged magnitude in bin k (Q31).
 *   peak_mag     M = max(acc[k]) in ROI, strongest reflector.
 *   mean_mag     mu = (1 / roi_bins) * sum(acc[k]) in ROI, background level.
 *   strong_bins  B = number of bins where acc[k] >= mean_mag * (NUM / DEN),
 *                    currently NUM=3, DEN=1 (approx. >= 3 * mean).
 *   roi_bins     N_roi = max_bin - skip + 1.
 *
 * From these integer quantities, two dimensionless metrics are derived in
 * get_space_metrics():
 *
 *   R = peak_mag / mean_mag          (peak ratio)
 *   F = strong_bins / roi_bins       (width fraction of strong bins)
 *
 * Interpretation:
 *   - peak_mag / mean_mag (R):
 *       - R small (close to 1): scene is fairly uniform and weak,
 *         no bin clearly stands out from the noise.
 *       - R medium: noticeable reflector present (person, smaller object).
 *       - R large: very strong reflector dominating the ROI (e.g. car).
 *
 *   - strong_bins / roi_bins (F):
 *       - F near 0: only a few bins are above the "strong" threshold,
 *         narrow target in range (small object or localized clutter).
 *       - F medium: target spans a wider range interval (larger object).
 *       - F high: large fraction of ROI is strong (scene almost full).
 *
 *
 * Startup diagnostic of static strong bins
 * ----------------------------------------
 * On the first valid frame, the code performs a one-time diagnostic over
 * the ROI using the same "strong" threshold:
 *
 *   acc[k] >= mean_mag * (NUM / DEN)
 *
 * and prints:
 *
 *   - either "no strong bins in ROI (empty candidate)" if strong_bins == 0,
 *   - or the list of bin indices that are above the threshold:
 *       BGT60UTR: PARK diag: strong bins (thr=...):
 *       BGT60UTR: PARK diag: bin=...
 *
 * This diagnostic is intended to verify installation:
 *   - In an ideal empty parking scene, no bin should be permanently above
 *     the threshold (strong_bins == 0).
 *   - Any persistent strong bins indicate static reflectors inside ROI
 *     (walls, poles, etc.) and suggest either:
 *       - adjusting MIN/MAX range to move ROI, or
 *       - re-positioning / re-aiming the radar.
 *
 *
 * Frame classification and thresholds
 * -----------------------------------
 * Each frame is first classified into a "raw" class based on mean_mag,
 * strong_bins, and ratios R and F:
 *
 *   - If roi_bins == 0 or mean_mag == 0:
 *       frame_class = PARK_FRAME_EMPTY (no valid signal).
 *
 *   - Else if strong_bins == 0:
 *       frame_class = PARK_FRAME_EMPTY
 *       (no bin exceeds the strong threshold; scene is weak and uniform).
 *
 *   - Else:
 *       The frame is a candidate for PRESENCE or FULL. Two conditions must
 *       be met for FULL:
 *
 *         peak ratio:
 *           peak_mag / mean_mag >= R_full_min
 *           where R_full_min = BGT60_PARK_R_FULL_MIN_NUM /
 *                             BGT60_PARK_R_FULL_MIN_DEN (default 6.0)
 *
 *         width fraction:
 *           strong_bins / roi_bins >= F_full_min
 *           where F_full_min = BGT60_PARK_F_FULL_MIN_NUM /
 *                              BGT60_PARK_F_FULL_MIN_DEN (default 0.2)
 *
 *       If both conditions are true:
 *         frame_class = PARK_FRAME_FULL
 *       Else:
 *         frame_class = PARK_FRAME_PRESENCE
 *
 * Summary:
 *   - strong_bins == 0      -> EMPTY frame
 *   - strong_bins > 0 and   -> FULL frame if R and F exceed thresholds
 *     R >= R_full_min and
 *     F >= F_full_min
 *   - otherwise             -> PRESENCE frame
 *
 *
 * Parking state machine and hysteresis
 * ------------------------------------
 * A simple 3-state FSM with counters provides temporal hysteresis over the
 * per-frame classification:
 *
 *   PARK_STATE_EMPTY    : no significant target in ROI
 *   PARK_STATE_PRESENCE : some target present (people, smaller objects)
 *   PARK_STATE_FULL     : large object present (car)
 *
 * The FSM parameters:
 *
 *   BGT60_PARK_EMPTY_ON_FRAMES
 *   BGT60_PARK_PRESENCE_ON_FRAMES
 *   BGT60_PARK_FULL_ON_FRAMES
 *   BGT60_PARK_EMPTY_FROM_FULL_FRAMES
 *
 * define how many consecutive frames of a given class are required before a
 * state transition is accepted. This filters out short-lived noise and makes
 * the output stable:
 *
 *   - Multiple FULL frames are required before entering PARK_STATE_FULL.
 *   - Multiple PRESENCE frames are required before entering PARK_STATE_PRESENCE.
 *   - Multiple EMPTY frames are required to return to PARK_STATE_EMPTY.
 *
 * The current state is exposed to the application and to debug logs as:
 *   state = EMPTY / PRESENCE / FULL
 *
 * In combination with the ROI configuration and diagnostic logs, these
 * parameters allow tuning the sensor for a specific garage geometry and
 * desired sensitivity to cars vs. people.
 */

#include "bgt60_sense_common.h"

#if BGT60_SENSE_ACTIVE && defined(BGT60_SENSE_PARKING) && \
	BGT60_SENSE_ALGO == BGT60_SENSE_PARKING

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
/* Parking classification thresholds.  */
/* Full (car) requires both a strong peak and sufficient width. */
#define BGT60_PARK_R_FULL_MIN_NUM 6
#define BGT60_PARK_R_FULL_MIN_DEN 1
#define BGT60_PARK_F_FULL_MIN_NUM 1
#define BGT60_PARK_F_FULL_MIN_DEN 5
/* Hysteresis (number of consecutive frames) for state transitions. */
#define BGT60_PARK_EMPTY_ON_FRAMES 5
#define BGT60_PARK_PRESENCE_ON_FRAMES 5
#define BGT60_PARK_FULL_ON_FRAMES 10
#define BGT60_PARK_EMPTY_FROM_FULL_FRAMES 5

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
static uint8_t parking_diag_done;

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

enum park_frame_class {
	PARK_FRAME_EMPTY = 0,
	PARK_FRAME_PRESENCE = 1,
	PARK_FRAME_FULL = 2
};

enum park_state {
	PARK_STATE_EMPTY = 1,
	PARK_STATE_PRESENCE = 2,
	PARK_STATE_FULL = 3
};

static struct {
	uint8_t state;
	uint8_t empty_cnt;
	uint8_t pres_cnt;
	uint8_t full_cnt;
} park_fsm;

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
static void update_park_fsm(enum park_frame_class fc);
static uint8_t get_park_state(void);
static const char *err_str(int err);
static void cmd_bgts(void);

/**
 * init_bgt60_sense_parking
 */
void init_bgt60_sense_parking(void)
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
	parking_diag_done = 0;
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
	park_fsm.state = PARK_STATE_EMPTY;
	park_fsm.empty_cnt = 0;
	park_fsm.pres_cnt = 0;
	park_fsm.full_cnt = 0;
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
	msg(INF, "BGT60UTR: Config done (SENSE_PARKING_MODE)\n");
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
			uint8_t park_state;
			const char *st_str;
			get_space_metrics(&R, &F, &peak_bin, &peak_mag, &mean_mag, &strong_bins, &roi_bins);
			park_state = get_park_state();
			switch (park_state) {
			case PARK_STATE_EMPTY: st_str = "EMPTY";
				break;
			case PARK_STATE_PRESENCE: st_str = "PRESENCE";
				break;
			case PARK_STATE_FULL: st_str = "FULL";
				break;
			default: st_str = "UNKNOWN";
				break;
			}
			msg(INF, "BGT60UTR: park state=%s R=%.3f F=%.3f peak=%ld mean=%ld strong=%u roi=%u\n",
			    st_str, (double) R, (double) F,
			    (long) peak_mag, (long) mean_mag,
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
	msg(INF, "BGT60UTR: FFT%u, %u chirps [bin=%.2f ROI=%.1f-%.1f len=%.1f cm] (bins=%u-%u)\n",
	    FFT_SAMPLES, NUM_CHIRPS,
	    ctx->bin_len * 100.0F,
	    ctx->skip * ctx->bin_len * 100.0F,
	    ctx->max_bin * ctx->bin_len * 100.0F,
	    (ctx->max_bin - ctx->skip) * ctx->bin_len * 100.0F,
	    ctx->skip, ctx->max_bin);
}

/**
 * update_park_fsm
 */
static void update_park_fsm(enum park_frame_class fc)
{
	uint8_t old_state = park_fsm.state;
	const char *old_str = "UNKNOWN";
	const char *new_str = "UNKNOWN";

	switch (park_fsm.state) {
	case PARK_STATE_EMPTY :
		if (fc == PARK_FRAME_FULL) {
			if (park_fsm.full_cnt < 255) {
				park_fsm.full_cnt++;
			}
			park_fsm.pres_cnt = 0;
			if (park_fsm.full_cnt >= BGT60_PARK_FULL_ON_FRAMES) {
				park_fsm.state = PARK_STATE_FULL;
				park_fsm.empty_cnt = 0;
				park_fsm.pres_cnt = 0;
				park_fsm.full_cnt = 0;
			}
		} else if (fc == PARK_FRAME_PRESENCE) {
			if (park_fsm.pres_cnt < 255) {
				park_fsm.pres_cnt++;
			}
			park_fsm.full_cnt = 0;
			if (park_fsm.pres_cnt >= BGT60_PARK_PRESENCE_ON_FRAMES) {
				park_fsm.state = PARK_STATE_PRESENCE;
				park_fsm.empty_cnt = 0;
				park_fsm.pres_cnt = 0;
				park_fsm.full_cnt = 0;
			}
		} else {
			park_fsm.empty_cnt = 0;
			park_fsm.pres_cnt = 0;
			park_fsm.full_cnt = 0;
		}
		break;
	case PARK_STATE_PRESENCE :
		if (fc == PARK_FRAME_FULL) {
			if (park_fsm.full_cnt < 255) {
				park_fsm.full_cnt++;
			}
			park_fsm.empty_cnt = 0;
			if (park_fsm.full_cnt >= BGT60_PARK_FULL_ON_FRAMES) {
				park_fsm.state = PARK_STATE_FULL;
				park_fsm.empty_cnt = 0;
				park_fsm.pres_cnt = 0;
				park_fsm.full_cnt = 0;
			}
		} else if (fc == PARK_FRAME_EMPTY) {
			if (park_fsm.empty_cnt < 255) {
				park_fsm.empty_cnt++;
			}
			park_fsm.full_cnt = 0;
			if (park_fsm.empty_cnt >= BGT60_PARK_EMPTY_ON_FRAMES) {
				park_fsm.state = PARK_STATE_EMPTY;
				park_fsm.empty_cnt = 0;
				park_fsm.pres_cnt = 0;
				park_fsm.full_cnt = 0;
			}
		} else {
			park_fsm.empty_cnt = 0;
			park_fsm.full_cnt = 0;
		}
		break;
	case PARK_STATE_FULL :
	default :
		if (fc == PARK_FRAME_EMPTY) {
			if (park_fsm.empty_cnt < 255) {
				park_fsm.empty_cnt++;
			}
			if (park_fsm.empty_cnt >= BGT60_PARK_EMPTY_FROM_FULL_FRAMES) {
				park_fsm.state = PARK_STATE_EMPTY;
				park_fsm.empty_cnt = 0;
				park_fsm.pres_cnt = 0;
				park_fsm.full_cnt = 0;
			}
		} else {
			park_fsm.empty_cnt = 0;
		}
		break;
	}
	if (park_fsm.state != old_state) {
		switch (old_state) {
		case PARK_STATE_EMPTY:
			old_str = "EMPTY";
			break;
		case PARK_STATE_PRESENCE:
			old_str = "PRESENCE";
			break;
		case PARK_STATE_FULL:
			old_str = "FULL";
			break;
		default:
			old_str = "UNKNOWN";
			break;
		}
		switch (park_fsm.state) {
		case PARK_STATE_EMPTY:
			new_str = "EMPTY";
			break;
		case PARK_STATE_PRESENCE:
			new_str = "PRESENCE";
			break;
		case PARK_STATE_FULL:
			new_str = "FULL";
			break;
		default:
			new_str = "UNKNOWN";
			break;
		}
		msg(INF, "BGT60UTR: park state change: %s -> %s\n", old_str, new_str);
	}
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
	 *         Also classify the frame for parking FSM and run a one-time
	 *         startup diagnostic of bins above the "strong" threshold.
	 */
	{
		q31_t peak_mag = 0;
		int peak_idx = lo;
		q31_t mean_mag = 0;
		uint16_t strong_bins = 0;
		uint16_t roi_bins = 0;
		q31_t thr = 0;
		enum park_frame_class frame_class = PARK_FRAME_EMPTY;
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
				thr = (q31_t) (thr_q63 / (q63_t) BGT60_SENSE_SPACE_STRONG_DEN);
				for (i = lo; i <= hi; i++) {
					q31_t v = acc[i];
					if (v >= thr) {
						strong_bins++;
					}
				}
			}
		}
		/*
		 * One-time startup diagnostic: log bins above the strong threshold.
		 */
		if (!parking_diag_done && (roi_bins > 0) && (mean_mag > 0)) {
			if (strong_bins == 0) {
				msg(INF, "BGT60UTR: PARK diag: no strong bins in ROI (empty candidate)\n");
			} else {
				msg(INF, "BGT60UTR: PARK diag: strong bins (thr=%ld):\n", (long) thr);
				for (i = lo; i <= hi; i++) {
					q31_t v = acc[i];
					if (v >= thr) {
						msg(INF, "BGT60UTR: PARK diag: bin=%u\n", (unsigned int) i);
					}
				}
			}
			parking_diag_done = 1;
		}
		/*
		 * Per-frame classification for parking FSM.
		 */
		if ((roi_bins > 0) && (mean_mag > 0)) {
			if (strong_bins == 0) {
				frame_class = PARK_FRAME_EMPTY;
			} else {
				int full_peak = 0;
				int full_width = 0;
				q63_t lhs_peak = (q63_t) peak_mag * (q63_t) BGT60_PARK_R_FULL_MIN_DEN;
				q63_t rhs_peak = (q63_t) mean_mag * (q63_t) BGT60_PARK_R_FULL_MIN_NUM;
				q63_t lhs_width = (q63_t) strong_bins * (q63_t) BGT60_PARK_F_FULL_MIN_DEN;
				q63_t rhs_width = (q63_t) roi_bins * (q63_t) BGT60_PARK_F_FULL_MIN_NUM;
				if (lhs_peak >= rhs_peak) {
					full_peak = 1;
				}
				if (lhs_width >= rhs_width) {
					full_width = 1;
				}
				if (full_peak && full_width) {
					frame_class = PARK_FRAME_FULL;
				} else {
					frame_class = PARK_FRAME_PRESENCE;
				}
			}
		} else {
			frame_class = PARK_FRAME_EMPTY;
		}
		taskENTER_CRITICAL();
		update_park_fsm(frame_class);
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

/**
 * get_park_state
 */
static uint8_t get_park_state(void)
{
	uint8_t st;

	taskENTER_CRITICAL();
	st = park_fsm.state;
	taskEXIT_CRITICAL();
	return st;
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
	uint8_t park_state;
	const char *st_str;

	pr = uxTaskPriorityGet(NULL);
	vTaskPrioritySet(NULL, TASK_PRIO_HIGH);
	msg(INF, cmd_accp);
	get_space_metrics(&R, &F, &peak_bin, &peak_mag, &mean_mag, &strong_bins, &roi_bins);
	park_state = get_park_state();
	switch (park_state) {
	case PARK_STATE_EMPTY :
		st_str = "EMPTY";
		break;
	case PARK_STATE_PRESENCE :
		st_str = "PRESENCE";
		break;
	case PARK_STATE_FULL :
		st_str = "FULL";
		break;
	default :
		st_str = "UNKNOWN";
		break;
	}
	msg(INF, "BGT60UTR park: state=%s R=%.3f F=%.3f peak=%ld mean=%ld strong=%u roi=%u fifo_read=%u\n",
	    st_str, (double) R, (double) F,
	    (long) peak_mag, (long) mean_mag,
	    (unsigned int) strong_bins, (unsigned int) roi_bins, stats.fifo_read_cnt);
	msg(INF, "BGT60UTR fifo_read=%u\n", stats.fifo_read_cnt);
	msg(INF, "BGT60UTR cnt: stm_rst=%u\n", stats.stm_rst_cnt);
	vTaskPrioritySet(NULL, pr);
}
#endif
