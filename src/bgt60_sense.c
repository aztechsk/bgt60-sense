/*
 * bgt60_sense.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <gentyp.h>
#include <stdbool.h>
#include <stdint.h>
#include <limits.h>
#include "sysconf.h"
#include "bgt60_sense.h"
#include "bgt60_sense_common.h"

#if BGT60_SENSE_COMMON == 1

#include "bgt60_sense_dsp.h"
#include "bgt60_sense_algo.h"
#include "bgt60_sense_report.h"
#include "msgconf.h"
#include "criterr.h"
#include "cmdln.h"
#include "tools.h"
#include "xensiv_bgt60trxx_platform.h"

/* Match the parent ms_to_os_ticks() minimum-delay conversion without truncation. */
#define DELAY_TICKS(ms) \
	(((uint64_t) (ms) * configTICK_RATE_HZ + 999U) / 1000U + 1U)
#define CHECK_DELAY_MS(ms) \
	_Static_assert((ms) > 0 && (uint64_t) (ms) <= UINT_MAX && \
		(uint64_t) (ms) <= UINT32_MAX, #ms " exceeds ms range"); \
	_Static_assert(DELAY_TICKS(ms) <= UINT_MAX && \
		DELAY_TICKS(ms) < portMAX_DELAY, #ms " exceeds finite RTOS tick range")
_Static_assert(configTICK_RATE_HZ > 0 && (uint64_t) configTICK_RATE_HZ <= UINT32_MAX,
	"BGT60 SENSE requires a positive 32-bit RTOS tick rate");
CHECK_DELAY_MS(BGT60_SENSE_FIFO_INTR_TMO_MS);
CHECK_DELAY_MS(BGT60_SENSE_RESET_STM_TMO_MS);
#if BGT60_SENSE_DIAG == 1
CHECK_DELAY_MS(BGT60_SENSE_DIAG_ROW_DELAY_MS);
#endif
#undef CHECK_DELAY_MS
#undef DELAY_TICKS

_Static_assert(BGT60_SENSE_TASK_PRIO >= tskIDLE_PRIORITY &&
	BGT60_SENSE_TASK_PRIO < configMAX_PRIORITIES, "BGT60 SENSE invalid acquisition task priority");
_Static_assert(BGT60_SENSE_TASK_STACK_SIZE > 0 &&
	(configSTACK_DEPTH_TYPE) BGT60_SENSE_TASK_STACK_SIZE == BGT60_SENSE_TASK_STACK_SIZE,
	"BGT60 SENSE acquisition stack depth exceeds valid range");

#if BGT60_SENSE_DIAG == 1
#define DIAG_ADC_ROW_SAMPLES 16U
#define DIAG_POWER_ROW_BINS 4U
#define DIAG_REGISTER_ROW_WORDS 8U
#if BGT60_SENSE_DSP_MOMENTS == 1
#define DIAG_PROTOCOL_VERSION 3U
#else
#define DIAG_PROTOCOL_VERSION 2U
#endif
#if NUM_SAMPLES_PER_FRAME % DIAG_ADC_ROW_SAMPLES != 0 || (FFT_SAMPLES / 2U) % DIAG_POWER_ROW_BINS != 0
#error "BGT60 SENSE diagnostic rows must divide the profile buffers"
#endif
#if BGT60_RF_NUM_REGS != 40U || BGT60_RF_NUM_REGS % DIAG_REGISTER_ROW_WORDS != 0
#error "BGTD requires the 40-word register list"
#endif
_Static_assert(sizeof(BGT60_RF_REGISTER_SHA256) == 65U, "BGTD register SHA length mismatch");
_Static_assert(sizeof(TickType_t) <= sizeof(uint32_t), "BGTT requires at most 32-bit RTOS ticks");
#endif

struct bgt60utr_dev {
	xensiv_bgt60trxx_t dev;
	struct bgt60utr_iface iface;
	struct radar_q31 radar;
};

static struct bgt60utr_dev bgt60utr_dev;
static uint16_t samples[NUM_SAMPLES_PER_FRAME];
_Static_assert(sizeof(samples) == BGT60_RF_ADC_BUFFER_BYTES, "BGT60 SENSE ADC buffer mismatch");
static SemaphoreHandle_t isr_sig;
static struct bgt60_sense_geometry geometry;
static volatile TickType_t irq_tick;
static uint32_t gap_id;

#if BGT60_SENSE_DIAG == 1
enum snapshot_state {
	SNAP_IDLE,
	SNAP_PENDING,
	SNAP_DUMPING
};

struct diag_timing {
	uint64_t total_ticks;
	uint32_t min_ticks;
	uint32_t max_ticks;
	uint32_t last_ticks;
};

struct sense_diag {
	struct diag_timing irq_latency;
	struct diag_timing fifo;
	struct diag_timing dsp;
	struct diag_timing service;
	uint32_t count;
	unsigned int resumed;
	unsigned int aborted;
	enum snapshot_state snapshot;
};

static struct sense_diag diag;
static uint32_t snapshot_dsp_ticks;
static char diag_hex[16U * DIAG_POWER_ROW_BINS + 1U];
_Static_assert(sizeof(diag_hex) >= 8U * DIAG_REGISTER_ROW_WORDS + 1U, "BGTD register row too large");
#endif

static gfp_t state_hw_reset(void);
static gfp_t state_init(void);
static gfp_t state_config(void);
static gfp_t state_config_intr(void);
#if BGT60_SENSE_RF_READBACK == 1
static int32_t check_rf_readback(void);
#endif
static gfp_t state_start_frame(void);
static gfp_t state_wait_intr(void);
static gfp_t state_error(void);
static void tsk(void *p);
static BaseType_t int_isr_clbk(uint32_t status);
static void cmd_bgts(void);
#if BGT60_SENSE_DIAG == 1
static gfp_t state_snapshot(void);
static void record_service_time(TickType_t irq_latency, TickType_t fifo, TickType_t dsp, TickType_t service);
static void cmd_bgtd(void);
static void cmd_bgtt(void);
#endif

/**
 * init_bgt60_sense
 */
void init_bgt60_sense(void)
{
	bgt60_sense_iface_init(&bgt60utr_dev.iface);
	if ((isr_sig = xSemaphoreCreateBinary()) == NULL) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgts", cmd_bgts);
#if BGT60_SENSE_DIAG == 1
	add_command_noargs("bgtd", cmd_bgtd);
	add_command_noargs("bgtt", cmd_bgtt);
#endif
	bgt60_sense_init_radar_q31(&bgt60utr_dev.radar);
	geometry = (struct bgt60_sense_geometry) {
		.samples_per_chirp = FFT_SAMPLES,
		.chirps_per_frame = NUM_CHIRPS,
		.power_bins = BGT60_RF_POWER_BINS,
		.first_roi_bin = bgt60utr_dev.radar.skip,
		.last_roi_bin = bgt60utr_dev.radar.max_bin,
		.sample_rate_hz = BGT60_RF_SAMPLE_RATE_HZ,
		.radar_clk_hz = BGT60_RF_SYS_CLK_HZ,
		.chirp_ticks = BGT60_RF_CHIRP_TICKS,
		.frame_ticks = BGT60_RF_FRAME_TICKS,
		.bin_len_m = bgt60utr_dev.radar.bin_len
	};
	bgt60_sense_algo_init(&geometry);
#if BGT60_SENSE_LOG == 1
	bgt60_sense_report_log_init();
#endif
	if (xTaskCreate(tsk, "BGT60SENSE", BGT60_SENSE_TASK_STACK_SIZE, NULL,
			BGT60_SENSE_TASK_PRIO, NULL) != pdPASS) {
		crit_err_exit(MALLOC_ERROR);
	}
}

/**
 * state_hw_reset
 */
static gfp_t state_hw_reset(void)
{
	bgt60_sense_hw_reset(&bgt60utr_dev.iface);
	return ((gfp_t) state_init);
}

/**
 * state_init
 */
static gfp_t state_init(void)
{
	int32_t ret;

	ret = xensiv_bgt60trxx_init_utr11_from_reset(&bgt60utr_dev.dev, &bgt60utr_dev.iface, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.init_err_cnt++;
		msg(INF, "BGT60UTR: init_utr11_from_reset() error (%s)\n", bgt60_sense_err_str(ret));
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

	ret = xensiv_bgt60trxx_config(&bgt60utr_dev.dev, bgt60_sense_register_list, BGT60_RF_NUM_REGS);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.cfg_err_cnt++;
		msg(INF, "BGT60UTR: config() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_set_fifo_limit(&bgt60utr_dev.dev, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.fifo_limit_err_cnt++;
		msg(INF, "BGT60UTR: set_fifo_limit() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
#if BGT60_SENSE_RF_READBACK == 1
	ret = check_rf_readback();
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.cfg_err_cnt++;
		return ((gfp_t) state_error);
	}
#endif
#if BGT60_SENSE_ALGO == BGT60_SENSE_SENSE
	msg(INF, "BGT60UTR: Config done (SENSE_MODE)\n");
#elif BGT60_SENSE_ALGO == BGT60_SENSE_DISTANCE
	msg(INF, "BGT60UTR: Config done (DISTANCE_MODE)\n");
#elif BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY
	msg(INF, "BGT60UTR: Config done (ENERGY_MODE)\n");
#elif BGT60_SENSE_ALGO == BGT60_SENSE_SPACE
	msg(INF, "BGT60UTR: Config done (SPACE_MODE)\n");
#endif
	return ((gfp_t) state_config_intr);
}

#if BGT60_SENSE_RF_READBACK == 1
/**
 * check_rf_readback
 */
static int32_t check_rf_readback(void)
{
	/* Documented configuration fields, before FRAME_START.
	 * Exclude command, reserved, opaque and FSM-controlled power bits.
	 */
	static const struct {
		uint32_t addr;
		uint32_t mask;
	} checks[] = {
		{XENSIV_BGT60TRXX_REG_MAIN, 0xF90BF0UL}, /* LL documented RW mask. */
		{XENSIV_BGT60TRXX_REG_ADC0, 0xFFCFFFUL}, /* Exclude trigger and reserved. */
		{XENSIV_BGT60TRXX_REG_PACR1, 0x01E000UL}, /* LOCKSEL and LOCKFORC only. */
		{XENSIV_BGT60TRXX_REG_PACR2, 0xE1FFDFUL}, /* Clock/fast-down/divider timing. */
		{XENSIV_BGT60TRXX_REG_SFCTL, 0x0FDFFFUL}, /* LL documented RW mask. */
		{XENSIV_BGT60TRXX_REG_CSU1_0, 0x103C73UL},
		{XENSIV_BGT60TRXX_REG_CSU1_1, 0x1FC41FUL},
		{XENSIV_BGT60TRXX_REG_CSU1_2, 0x00003FUL},
		{XENSIV_BGT60TRXX_REG_CSC1, 0x00001FUL}, /* Repetition and enable. */
		{XENSIV_BGT60TRXX_REG_CSC2, 0x00001FUL},
		{XENSIV_BGT60TRXX_REG_CSC3, 0x00001FUL},
		{XENSIV_BGT60TRXX_REG_CSC4, 0x00001FUL},
		{XENSIV_BGT60TRXX_REG_CCR0, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_CCR1, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_CCR2, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_CCR3, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_0, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_1, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_2, 0xFF3FFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_3, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_4, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_5, 0xFFFFFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_6, 0xFF3FFFUL},
		{XENSIV_BGT60TRXX_REG_PLL1_7, 0xFFFF1FUL},
		{XENSIV_BGT60TRXX_REG_PLL2_7, 0xFFFF1FUL},
		{XENSIV_BGT60TRXX_REG_PLL3_7, 0xFFFF1FUL},
		{XENSIV_BGT60TRXX_REG_PLL4_7, 0xFFFF1FUL},
		{XENSIV_BGT60TRXX_REG_ADC1_UTR11, 0xFF0000UL},
		{XENSIV_BGT60TRXX_REG_CLK_IN_UTR11, 0x000FFFUL},
		{XENSIV_BGT60TRXX_REG_WU_UTR11, 0x000FFFUL}
	};

	for (unsigned int i = 0; i < sizeof(checks) / sizeof(checks[0]); i++) {
		uint32_t addr = checks[i].addr;
		uint32_t mask = checks[i].mask;
		uint32_t expected, actual;
		uint8_t gsr0;
		unsigned int j;
		for (j = 0; j < BGT60_RF_NUM_REGS; j++) {
			if ((bgt60_sense_register_list[j] >> 25) == addr) {
				break;
			}
		}
		if (j == BGT60_RF_NUM_REGS) {
			crit_err_exit(UNEXP_PROG_STATE);
		}
		expected = bgt60_sense_register_list[j] & 0xFFFFFFUL;
		if (addr == XENSIV_BGT60TRXX_REG_SFCTL) {
			/* The LL changes CREF and standard-MISO mode during configuration. */
			expected &= ~(XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_MSK |
				XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK);
			expected |= BGT60_RF_FIFO_CREF;
		}
		int32_t ret = xensiv_bgt60trxx_get_reg_ex(&bgt60utr_dev.dev, addr, &actual, &gsr0);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			msg(INF, "BGT60UTR: RF readback transport error at %02X\n", (unsigned int) addr);
			return (ret);
		}
		if (gsr0 & (XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK | XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK |
			    XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK)) {
			xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_GSR0, gsr0);
			msg(INF, "BGT60UTR: RF readback GSR0 error at %02X (%02X)\n",
			    (unsigned int) addr, (unsigned int) gsr0);
			return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
		}
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) {
			xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, gsr0);
			msg(INF, "BGT60UTR: RF readback MISO mode error at %02X\n", (unsigned int) addr);
			return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
		}
		if ((actual ^ expected) & mask) {
			xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_READBACK, 0U);
			msg(INF, "BGT60UTR: RF readback %02X exp=%06X got=%06X mask=%06X\n", (unsigned int) addr,
			    (unsigned int) expected, (unsigned int) actual, (unsigned int) mask);
			return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
		}
	}
	msg(INF, "BGT60UTR: RF readback PASS (%u registers, %s)\n",
	    (unsigned int) (sizeof(checks) / sizeof(checks[0])), BGT60_RF_PROFILE_NAME);
	return (XENSIV_BGT60TRXX_STATUS_OK);
}
#endif

/**
 * state_config_intr
 */
static gfp_t state_config_intr(void)
{
	bgt60_sense_irq_config(&bgt60utr_dev.iface, int_isr_clbk);
	return ((gfp_t) state_start_frame);
}

/**
 * check_frame_start
 */
static int32_t check_frame_start(void)
{
	uint32_t sfctl;
	uint8_t gsr0;
	int32_t ret;

	/* GSR0 reports errors from the preceding transaction, not FSM state. */
	ret = xensiv_bgt60trxx_get_reg_ex(&bgt60utr_dev.dev, XENSIV_BGT60TRXX_REG_SFCTL, &sfctl, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if (gsr0 & (XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK | XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK |
		    XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK)) {
		xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_GSR0, gsr0);
		return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
	}
	if ((gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) ||
	    (sfctl & XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK)) {
		xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, gsr0);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if ((sfctl & XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_MSK) != BGT60_RF_FIFO_CREF) {
		xensiv_bgt60trxx_platform_diag(&bgt60utr_dev.iface, XENSIV_BGT60TRXX_DIAG_READBACK, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * state_start_frame
 */
static gfp_t state_start_frame(void)
{
	int32_t ret;

	(void) xSemaphoreTake(isr_sig, 0);
	vTaskDelay(ms_to_os_ticks(100));
	ret = xensiv_bgt60trxx_enable_data_test_mode(&bgt60utr_dev.dev, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.test_mode_err_cnt++;
		msg(INF, "BGT60UTR: enable_data_test_mode() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_start_frame(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.start_err_cnt++;
		msg(INF, "BGT60UTR: start_frame() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = check_frame_start();
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.start_err_cnt++;
		msg(INF, "BGT60UTR: FRAME_START check error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
#if BGT60_SENSE_DIAG == 1
	taskENTER_CRITICAL();
	bool resumed = diag.snapshot == SNAP_DUMPING;
	if (resumed) {
		diag.snapshot = SNAP_IDLE;
		diag.resumed++;
	}
	taskEXIT_CRITICAL();
	if (resumed) {
		msg(INF, "BGTD RESUME %u\n", bgt60_sense_stats.fifo_read_cnt);
	}
#endif
	return ((gfp_t) state_wait_intr);
}

/**
 * state_wait_intr
 */
static gfp_t state_wait_intr(void)
{
	int32_t ret;

	if (xSemaphoreTake(isr_sig, ms_to_os_ticks(BGT60_SENSE_FIFO_INTR_TMO_MS)) != pdTRUE) {
		bgt60_sense_stats.wait_int_tmo_cnt++;
		msg(INF, "BGT60UTR: FIFO interrupt timeout\n");
		return ((gfp_t) state_error);
	}
#if BGT60_SENSE_DIAG == 1
	TickType_t fifo_start = xTaskGetTickCount();
#endif
	/* IRQ is masked until rearm; retain the timestamp before the next ISR can replace it. */
	TickType_t irq_start = irq_tick;
	ret = xensiv_bgt60trxx_get_fifo_data(&bgt60utr_dev.dev, samples, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.fifo_err_cnt++;
		msg(INF, "BGT60UTR: get_fifo_data() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	bgt60_sense_stats.fifo_read_cnt++;
#if BGT60_SENSE_DIAG == 1
	TickType_t dsp_start = xTaskGetTickCount();
#endif
	bgt60_sense_process_frame(&bgt60utr_dev.radar, samples);
#if BGT60_SENSE_DIAG == 1
	TickType_t dsp_end = xTaskGetTickCount();
#endif
	const struct bgt60_sense_frame frame = {
		.frame_id = bgt60_sense_stats.fifo_read_cnt,
		.irq_tick = irq_start,
		.gap_id = gap_id,
		.geometry = &geometry,
		.adc = samples,
		.power = bgt60utr_dev.radar.integrated,
		.moments = bgt60utr_dev.radar.moments
	};
	bgt60_sense_algo_process(&frame);
#if BGT60_SENSE_DIAG == 1
	taskENTER_CRITICAL();
	bool capture = diag.snapshot == SNAP_PENDING;
	if (capture) {
		diag.snapshot = SNAP_DUMPING;
	}
	taskEXIT_CRITICAL();
	if (capture) {
		snapshot_dsp_ticks = (uint32_t) (TickType_t) (dsp_end - dsp_start);
		return ((gfp_t) state_snapshot);
	}
	TickType_t service_end = xTaskGetTickCount();
#endif
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
#if BGT60_SENSE_DIAG == 1
	/* Update statistics after rearm using local timestamps, not the live ISR timestamp. */
	record_service_time((TickType_t) (fifo_start - irq_start), (TickType_t) (dsp_start - fifo_start),
		(TickType_t) (dsp_end - dsp_start), (TickType_t) (service_end - irq_start));
#endif
	return ((gfp_t) state_wait_intr);
}

/**
 * state_error
 */
static gfp_t state_error(void)
{
	gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	(void) xSemaphoreTake(isr_sig, 0);
	bgt60_sense_hw_reset(&bgt60utr_dev.iface);
	gap_id++;
#if BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1
	bgt60_sense_report_gap();
#endif
	bgt60_sense_algo_gap(BGT60_SENSE_GAP_ERROR);
#if BGT60_SENSE_DIAG == 1
	taskENTER_CRITICAL();
	bool aborted = diag.snapshot != SNAP_IDLE;
	if (aborted) {
		diag.snapshot = SNAP_IDLE;
		diag.aborted++;
	}
	taskEXIT_CRITICAL();
	if (aborted) {
		msg(INF, "BGTD ABORT\n");
	}
#endif
	msg(INF, "BGT60UTR: resetting state machine after error\n");
	vTaskDelay(ms_to_os_ticks(BGT60_SENSE_RESET_STM_TMO_MS));
	bgt60_sense_stats.stm_rst_cnt++;
	return ((gfp_t) state_init);
}

/**
 * tsk
 */
static void tsk(void *p)
{
	p_stf_t stmf = state_hw_reset;

	while (TRUE) {
		stmf = (p_stf_t) (*stmf)();
	}
}

/**
 * int_isr_clbk
 */
static BaseType_t int_isr_clbk(uint32_t status)
{
	BaseType_t tsk_wkn = pdFALSE;

	if ((status & bgt60utr_dev.iface.irq_pin) &&
	    gpio_hal_is_intr_enabled(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) &&
	    gpio_hal_get_input(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) == GPIO_HAL_HIGH) {
		irq_tick = xTaskGetTickCountFromISR();
		gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
		xSemaphoreGiveFromISR(isr_sig, &tsk_wkn);
	}
	return (tsk_wkn);
}

/**
 * cmd_bgts
 */
static void cmd_bgts(void)
{
	msg(INF, "%s", cmd_accp);
	bgt60_sense_log_stats();
#if BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1
	bgt60_sense_report_log_stats();
#endif
}

#if BGT60_SENSE_DIAG == 1
/**
 * record_time
 */
static void record_time(struct diag_timing *timing, TickType_t elapsed)
{
	uint32_t ticks = (uint32_t) elapsed;

	timing->last_ticks = ticks;
	if (diag.count < UINT32_MAX) {
		if (diag.count == 0U || ticks < timing->min_ticks) {
			timing->min_ticks = ticks;
		}
		if (ticks > timing->max_ticks) {
			timing->max_ticks = ticks;
		}
		timing->total_ticks += ticks;
	}
}

/**
 * record_service_time
 */
static void record_service_time(TickType_t irq_latency, TickType_t fifo, TickType_t dsp, TickType_t service)
{
	taskENTER_CRITICAL();
	record_time(&diag.irq_latency, irq_latency);
	record_time(&diag.fifo, fifo);
	record_time(&diag.dsp, dsp);
	record_time(&diag.service, service);
	/* Bound the count so each sum of 32-bit elapsed values fits in uint64_t. */
	if (diag.count < UINT32_MAX) {
		diag.count++;
	}
	taskEXIT_CRITICAL();
}

/**
 * hex_word
 */
static void hex_word(char *dst, uint64_t value, unsigned int digits)
{
	static const char hex[] = "0123456789ABCDEF";

	while (digits > 0U) {
		dst[--digits] = hex[value & 0xFU];
		value >>= 4;
	}
}

/**
 * hash_word
 */
static uint32_t hash_word(uint32_t hash, uint64_t value, unsigned int bytes)
{
	/* FNV-1a over the canonical little-endian representation. */
	for (unsigned int i = 0; i < bytes; i++) {
		hash = (hash ^ (uint32_t) (value & 0xFFU)) * UINT32_C(16777619);
		value >>= 8;
	}
	return (hash);
}

/**
 * dump_snapshot_metadata
 */
static uint32_t dump_snapshot_metadata(const struct radar_q31 *radar, TickType_t delay)
{
	const char *id = BGT60_RF_REGISTER_SHA256;
	uint32_t hash = UINT32_C(2166136261);

	msg(INF, "BGTD BEGIN %u %u %u %u %u %u %u %u\n", DIAG_PROTOCOL_VERSION, bgt60_sense_stats.fifo_read_cnt,
	    (unsigned int) FFT_SAMPLES, (unsigned int) NUM_CHIRPS, (unsigned int) radar->skip,
	    (unsigned int) radar->max_bin, (unsigned int) configTICK_RATE_HZ, (unsigned int) snapshot_dsp_ticks);
	hash = hash_word(hash, DIAG_PROTOCOL_VERSION, 4U);
	hash = hash_word(hash, bgt60_sense_stats.fifo_read_cnt, 4U);
	hash = hash_word(hash, FFT_SAMPLES, 4U);
	hash = hash_word(hash, NUM_CHIRPS, 4U);
	hash = hash_word(hash, radar->skip, 4U);
	hash = hash_word(hash, radar->max_bin, 4U);
	hash = hash_word(hash, configTICK_RATE_HZ, 4U);
	hash = hash_word(hash, snapshot_dsp_ticks, 4U);
	vTaskDelay(delay);
	msg(INF, "BGTD ID %s\n", id);
	for (unsigned int i = 0; i < 64U; i++) {
		hash = hash_word(hash, (uint8_t) id[i], 1U);
	}
	vTaskDelay(delay);
	/* Fixed-width hex avoids relying on 64-bit printf support in the terminal. */
	hex_word(diag_hex, BGT60_RF_BIN_M_NUM, 16U);
	hex_word(diag_hex + 16U, BGT60_RF_BIN_M_DEN, 16U);
	diag_hex[32U] = '\0';
	msg(INF, "BGTD RF %u %s\n", (unsigned int) BGT60_RF_SYS_CLK_HZ, diag_hex);
	hash = hash_word(hash, BGT60_RF_SYS_CLK_HZ, 4U);
	hash = hash_word(hash, BGT60_RF_BIN_M_NUM, 8U);
	hash = hash_word(hash, BGT60_RF_BIN_M_DEN, 8U);
	vTaskDelay(delay);
	msg(INF, "BGTD DSP %u %u %u %u\n", BGT60_SENSE_DSP_CONTRACT, BGT60_SENSE_ADC_SCALE_SHIFT,
	    BGT60_SENSE_POWER_SCALE_SHIFT, (unsigned int) BGT60_RF_CHIRP_SHIFT);
	hash = hash_word(hash, BGT60_SENSE_DSP_CONTRACT, 4U);
	hash = hash_word(hash, BGT60_SENSE_ADC_SCALE_SHIFT, 4U);
	hash = hash_word(hash, BGT60_SENSE_POWER_SCALE_SHIFT, 4U);
	hash = hash_word(hash, BGT60_RF_CHIRP_SHIFT, 4U);
	vTaskDelay(delay);
	/* Report the programmed configuration image, not live RF register readback. */
	for (unsigned int i = 0; i < BGT60_RF_NUM_REGS; i += DIAG_REGISTER_ROW_WORDS) {
		for (unsigned int j = 0; j < DIAG_REGISTER_ROW_WORDS; j++) {
			uint32_t v = bgt60_sense_register_list[i + j];
			hex_word(diag_hex + 8U * j, v, 8U);
			hash = hash_word(hash, v, 4U);
		}
		diag_hex[8U * DIAG_REGISTER_ROW_WORDS] = '\0';
		msg(INF, "BGTD R %u %s\n", i, diag_hex);
		vTaskDelay(delay);
	}
	return (hash);
}

/**
 * dump_snapshot
 */
static void dump_snapshot(void)
{
	const struct radar_q31 *radar = &bgt60utr_dev.radar;
	const TickType_t delay = ms_to_os_ticks(BGT60_SENSE_DIAG_ROW_DELAY_MS);
	uint32_t adc_hash = UINT32_C(2166136261);
	uint32_t power_hash = UINT32_C(2166136261);
	uint32_t metadata_hash;

	metadata_hash = dump_snapshot_metadata(radar, delay);
	for (unsigned int j = 0; j < NUM_CHIRPS; j++) {
		unsigned int min = 4095U, max = 0U, sum = 0U, zero = 0U, full = 0U;
		const uint16_t *src = samples + j * FFT_SAMPLES;
		for (unsigned int i = 0; i < FFT_SAMPLES; i++) {
			unsigned int v = src[i];
			if (v < min) {
				min = v;
			}
			if (v > max) {
				max = v;
			}
			sum += v;
			if (v == 0U) {
				zero++;
			} else if (v == 4095U) {
				full++;
			}
		}
		msg(INF, "BGTD C %u %u %u %u %u %u\n", j, min, max, sum, zero, full);
		vTaskDelay(delay);
	}
	for (unsigned int i = 0; i < NUM_SAMPLES_PER_FRAME; i += DIAG_ADC_ROW_SAMPLES) {
		for (unsigned int j = 0; j < DIAG_ADC_ROW_SAMPLES; j++) {
			uint16_t v = samples[i + j];
			hex_word(diag_hex + 3U * j, v, 3U);
			adc_hash = hash_word(adc_hash, v, 2U);
		}
		diag_hex[3U * DIAG_ADC_ROW_SAMPLES] = '\0';
		msg(INF, "BGTD A %u %s\n", i, diag_hex);
		vTaskDelay(delay);
	}
	for (unsigned int i = 0; i < FFT_SAMPLES / 2U; i += DIAG_POWER_ROW_BINS) {
		for (unsigned int j = 0; j < DIAG_POWER_ROW_BINS; j++) {
			uint64_t v = radar->integrated[i + j];
			hex_word(diag_hex + 16U * j, v, 16U);
			power_hash = hash_word(power_hash, v, 8U);
		}
		diag_hex[16U * DIAG_POWER_ROW_BINS] = '\0';
		msg(INF, "BGTD P %u %s\n", i, diag_hex);
		vTaskDelay(delay);
	}
#if BGT60_SENSE_DSP_MOMENTS == 1
	uint32_t moments_hash = UINT32_C(2166136261);
	for (unsigned int i = 0; i < FFT_SAMPLES / 2U; i++) {
		const struct bgt60_sense_moments *mom = &radar->moments[i];
		uint64_t re = (uint64_t) mom->sum_re, im = (uint64_t) mom->sum_im;
		hex_word(diag_hex, re, 16U);
		hex_word(diag_hex + 16U, im, 16U);
		hex_word(diag_hex + 32U, mom->coherent_power, 16U);
		hex_word(diag_hex + 48U, mom->variance, 16U);
		diag_hex[64U] = '\0';
		moments_hash = hash_word(moments_hash, re, 8U);
		moments_hash = hash_word(moments_hash, im, 8U);
		moments_hash = hash_word(moments_hash, mom->coherent_power, 8U);
		moments_hash = hash_word(moments_hash, mom->variance, 8U);
		msg(INF, "BGTD M %u %s\n", i, diag_hex);
		vTaskDelay(delay);
	}
	msg(INF, "BGTD END %u %08X %08X %08X %08X\n", bgt60_sense_stats.fifo_read_cnt,
	    (unsigned int) adc_hash, (unsigned int) power_hash, (unsigned int) metadata_hash,
	    (unsigned int) moments_hash);
#else
	msg(INF, "BGTD END %u %08X %08X %08X\n", bgt60_sense_stats.fifo_read_cnt,
	    (unsigned int) adc_hash, (unsigned int) power_hash, (unsigned int) metadata_hash);
#endif
	vTaskDelay(delay);
}

/**
 * state_snapshot
 */
static gfp_t state_snapshot(void)
{
	int32_t ret;

	/* IRQ is still masked; stop generation before the paced dump reuses the live buffers. */
	ret = xensiv_bgt60trxx_start_frame(&bgt60utr_dev.dev, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGTD ERROR stop (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	/* FSM reset does not clear FIFO. Discard any partial next frame before restart. */
	ret = xensiv_bgt60trxx_soft_reset(&bgt60utr_dev.dev, XENSIV_BGT60TRXX_RESET_FIFO);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGTD ERROR fifo_reset (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	gap_id++;
#if BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1
	bgt60_sense_report_gap();
#endif
	bgt60_sense_algo_gap(BGT60_SENSE_GAP_DIAG);
	dump_snapshot();
	return ((gfp_t) state_start_frame);
}

/**
 * cmd_bgtd
 */
static void cmd_bgtd(void)
{
	bool accepted;

	taskENTER_CRITICAL();
	accepted = diag.snapshot == SNAP_IDLE;
	if (accepted) {
		diag.snapshot = SNAP_PENDING;
	}
	taskEXIT_CRITICAL();
	msg(INF, "%s", cmd_accp);
	msg(INF, "%s", accepted ? "BGTD ARMED\n" : "BGTD BUSY\n");
}

/**
 * log_timing
 */
static void log_timing(const char *name, const struct diag_timing *timing, uint32_t count)
{
	unsigned int mean = 0U, frac = 0U;

	if (count != 0U) {
		mean = (unsigned int) (timing->total_ticks / count);
		frac = (unsigned int) ((timing->total_ticks % count) * 1000U / count);
	}
	msg(INF, "BGTT %s last=%u min=%u max=%u mean=%u.%03u ticks\n", name, (unsigned int) timing->last_ticks,
	    (unsigned int) timing->min_ticks, (unsigned int) timing->max_ticks, mean, frac);
}

/**
 * cmd_bgtt
 */
static void cmd_bgtt(void)
{
	struct sense_diag snapshot;

	taskENTER_CRITICAL();
	snapshot = diag;
	taskEXIT_CRITICAL();
	msg(INF, "%s", cmd_accp);
	msg(INF, "BGTT count=%u hz=%u resumed=%u aborted=%u state=%u\n", (unsigned int) snapshot.count,
	    (unsigned int) configTICK_RATE_HZ, snapshot.resumed, snapshot.aborted, (unsigned int) snapshot.snapshot);
	log_timing("irq_latency", &snapshot.irq_latency, snapshot.count);
	log_timing("fifo", &snapshot.fifo, snapshot.count);
	log_timing("dsp", &snapshot.dsp, snapshot.count);
	log_timing("service", &snapshot.service, snapshot.count);
}
#endif

#endif
