/*
 * bgt60_sense_common.h
 *
 * Author: Jan Rusnak.
 * (c) 2025 AZTech.
 */

#ifndef BGT60_SENSE_COMMON_H
#define BGT60_SENSE_COMMON_H

#include "sysconf.h"

/* A selected sensing algorithm must not own the sensor in either test mode. */
#if defined(BGT60_SENSE_ALGO) && \
	!(defined(BGT60UTR_SENSOR_MODE) && defined(BGT60UTR_XENSIV_TEST_MODE) && \
	BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE) && \
	!(defined(BGT60UTR_SENSOR_MODE) && defined(BGT60UTR_BASE_TEST_MODE) && \
	BGT60UTR_SENSOR_MODE == BGT60UTR_BASE_TEST_MODE)
#define BGT60_SENSE_ACTIVE 1
#else
#define BGT60_SENSE_ACTIVE 0
#endif

/* Only the base algorithm has been migrated to the common implementation. */
#if BGT60_SENSE_ACTIVE == 1 && defined(BGT60_SENSE_SENSE) && BGT60_SENSE_ALGO == BGT60_SENSE_SENSE
#define BGT60_SENSE_COMMON 1
#else
#define BGT60_SENSE_COMMON 0
#endif

#if BGT60_SENSE_COMMON == 1

#include <stdint.h>
#include "spi_hal.h"
#include "gpio_hal.h"
#include "arm_math.h"
#include "xensiv_bgt60trxx.h"

/* Select the matching generated register list in bgt60_sense_common.c. */
#ifndef BGT60_SENSE_PROFILE_512
#define BGT60_SENSE_PROFILE_512 1
#endif

#if BGT60_SENSE_PROFILE_512 == 1
#define XENSIV_BGT60TRXX_CONF_DEVICE (XENSIV_DEVICE_BGT60UTR11)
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

#elif BGT60_SENSE_PROFILE_512 == 0
#define XENSIV_BGT60TRXX_CONF_DEVICE (XENSIV_DEVICE_BGT60UTR11)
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

#else
#error "BGT60_SENSE_PROFILE_512 must be 0 or 1"
#endif

#define NUM_SAMPLES_PER_FRAME (XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS * \
	XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME * XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP)
#define FFT_SAMPLES XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP
#define NUM_CHIRPS XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME

#if XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS != 1
#error "BGT60 SENSE requires one RX antenna (ADC1)"
#elif NUM_CHIRPS <= 0 || FFT_SAMPLES <= 0
#error "BGT60 SENSE chirps per frame and samples per chirp must be positive"
#elif NUM_CHIRPS > (2048U * XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) / FFT_SAMPLES
#error "BGT60 SENSE samples per frame exceed UTR11 FIFO capacity"
#elif NUM_SAMPLES_PER_FRAME % XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD != 0
#error "BGT60 SENSE samples per frame must be even"
#endif

#if FFT_SAMPLES != 256U && FFT_SAMPLES != 512U
#error "BGT60 SENSE FFT length must match a supported radar profile"
#endif

/* Keep the measurement timeout independent of the faster LFSR test. */
#ifndef BGT60_SENSE_FIFO_INTR_TMO_MS
#define BGT60_SENSE_FIFO_INTR_TMO_MS 200U
#endif
#if BGT60_SENSE_FIFO_INTR_TMO_MS <= 0
#error "BGT60_SENSE_FIFO_INTR_TMO_MS must be positive"
#endif

#ifndef BGT60_SENSE_RESET_STM_TMO_MS
#error "BGT60_SENSE_RESET_STM_TMO_MS must be defined in sysconf.h"
#elif BGT60_SENSE_RESET_STM_TMO_MS <= 0
#error "BGT60_SENSE_RESET_STM_TMO_MS must be positive"
#endif

extern const uint32_t bgt60_sense_register_list[];

struct bgt60utr_iface {
	struct spi_hal_dev spi;
	unsigned int rst_pin;
	void *rst_cont;
	unsigned int irq_pin;
	void *irq_cont;
};

struct radar_q15 {
	arm_rfft_instance_q15 rfft;
	q15_t *fft_in;          /* Time-domain input, FFT_SAMPLES. */
	q15_t *fft_out;         /* Complex interleaved FFT output, 2 * FFT_SAMPLES. */
	q15_t *fft_mag;         /* Magnitudes, FFT_SAMPLES / 2. */
	q31_t *integrated;      /* Averaged magnitudes, FFT_SAMPLES / 2. */
	q15_t *window;          /* Hamming coefficients, FFT_SAMPLES. */
	float min_range_m;
	float max_range_m;
	float bin_len;          /* Nominal range-bin spacing in meters. */
	uint16_t skip;          /* First ROI bin, inclusive. */
	uint16_t max_bin;       /* Last ROI bin, inclusive. */
};

struct bgt60_sense_stats {
	unsigned int stm_rst_cnt;
	unsigned int fifo_read_cnt;
	unsigned int init_err_cnt;
	unsigned int cfg_err_cnt;
	unsigned int fifo_limit_err_cnt;
	unsigned int test_mode_err_cnt;
	unsigned int start_err_cnt;
	unsigned int fifo_err_cnt;
	unsigned int wait_int_tmo_cnt;
	unsigned int spi_err_cnt;
	int spi_ret;
	unsigned int gsr0_err_cnt;
	unsigned int clk_err_cnt;
	unsigned int burst_err_cnt;
	unsigned int fou_err_cnt;
	unsigned int chip_id_err_cnt;
	unsigned int miso_mode_err_cnt;
	unsigned int readback_err_cnt;
	unsigned int soft_rst_tmo_cnt;
	uint8_t last_gsr0;
};

/* One acquisition task writes these counters; the logger takes a snapshot. */
extern struct bgt60_sense_stats bgt60_sense_stats;

/**
 * bgt60_sense_iface_init
 */
void bgt60_sense_iface_init(struct bgt60utr_iface *iface);

/**
 * bgt60_sense_hw_reset
 */
void bgt60_sense_hw_reset(const struct bgt60utr_iface *iface);

/**
 * bgt60_sense_irq_config
 */
void bgt60_sense_irq_config(const struct bgt60utr_iface *iface, gpio_hal_isr_clbk_t cb);

/**
 * bgt60_sense_init_radar_q15
 */
void bgt60_sense_init_radar_q15(struct radar_q15 *ctx);

/**
 * bgt60_sense_process_frame
 */
void bgt60_sense_process_frame(struct radar_q15 *ctx, const uint16_t *frame_data);

/**
 * bgt60_sense_err_str
 */
const char *bgt60_sense_err_str(int err);

/**
 * bgt60_sense_log_stats
 */
void bgt60_sense_log_stats(void);

#endif
#endif
