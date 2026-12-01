/**
 * bgt60_sense_common.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_COMMON_H
#define BGT60_SENSE_COMMON_H

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1

#include <stdint.h>
#include "spi_hal.h"
#include "gpio_hal.h"
#include "xensiv_bgt60trxx.h"

#if NUM_CHIRPS > (2048U * XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) / FFT_SAMPLES
#error "BGT60 SENSE samples per frame exceed UTR11 FIFO capacity"
#elif NUM_SAMPLES_PER_FRAME % XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD != 0
#error "BGT60 SENSE samples per frame must be even"
#endif
_Static_assert(BGT60_RF_FIFO_WORDS * XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD == NUM_SAMPLES_PER_FRAME,
	"BGT60 SENSE FIFO word count mismatch");

extern const uint32_t bgt60_sense_register_list[];

struct bgt60utr_iface {
	struct spi_hal_dev spi;
	unsigned int rst_pin;
	void *rst_cont;
	unsigned int irq_pin;
	void *irq_cont;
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

/** Written by the acquisition task; bgts reads a protected snapshot. */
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
 * bgt60_sense_err_str
 */
const char *bgt60_sense_err_str(int err);

/**
 * bgt60_sense_log_stats
 */
void bgt60_sense_log_stats(void);

#endif

#endif
