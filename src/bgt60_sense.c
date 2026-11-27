/*
 * bgt60_sense.c
 *
 * Author: Jan Rusnak.
 * (c) 2025 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <gentyp.h>
#include "sysconf.h"
#include "bgt60_sense.h"
#include "bgt60_sense_common.h"

#if BGT60_SENSE_COMMON == 1

#include "msgconf.h"
#include "criterr.h"
#include "cmdln.h"
#include "tools.h"

struct bgt60utr_dev {
	xensiv_bgt60trxx_t dev;
	struct bgt60utr_iface iface;
	struct radar_q15 radar;
};

static struct bgt60utr_dev bgt60utr_dev;
static uint16_t samples[NUM_SAMPLES_PER_FRAME];
static SemaphoreHandle_t isr_sig;

static gfp_t state_hw_reset(void);
static gfp_t state_init(void);
static gfp_t state_config(void);
static gfp_t state_config_intr(void);
static gfp_t state_start_frame(void);
static gfp_t state_wait_intr(void);
static gfp_t state_error(void);
static void tsk(void *p);
static BaseType_t int_isr_clbk(uint32_t status);
static void cmd_bgts(void);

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
	bgt60_sense_init_radar_q15(&bgt60utr_dev.radar);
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

	ret = xensiv_bgt60trxx_config(&bgt60utr_dev.dev, bgt60_sense_register_list, XENSIV_BGT60TRXX_CONF_NUM_REGS);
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
	msg(INF, "BGT60UTR: Config done (SENSE_MODE)\n");
	return ((gfp_t) state_config_intr);
}

/**
 * state_config_intr
 */
static gfp_t state_config_intr(void)
{
	bgt60_sense_irq_config(&bgt60utr_dev.iface, int_isr_clbk);
	return ((gfp_t) state_start_frame);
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
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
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
	ret = xensiv_bgt60trxx_get_fifo_data(&bgt60utr_dev.dev, samples, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		bgt60_sense_stats.fifo_err_cnt++;
		msg(INF, "BGT60UTR: get_fifo_data() error (%s)\n", bgt60_sense_err_str(ret));
		return ((gfp_t) state_error);
	}
	bgt60_sense_stats.fifo_read_cnt++;
	bgt60_sense_process_frame(&bgt60utr_dev.radar, samples);
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	return ((gfp_t) state_wait_intr);
}

/**
 * state_error
 */
static gfp_t state_error(void)
{
	gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	(void) xSemaphoreTake(isr_sig, 0);
	msg(INF, "BGT60UTR: resetting state machine after error\n");
	vTaskDelay(ms_to_os_ticks(BGT60_SENSE_RESET_STM_TMO_MS));
	bgt60_sense_stats.stm_rst_cnt++;
	return ((gfp_t) state_hw_reset);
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
	UBaseType_t pr;

	pr = uxTaskPriorityGet(NULL);
	vTaskPrioritySet(NULL, TASK_PRIO_HIGH);
	msg(INF, cmd_accp);
	bgt60_sense_log_stats();
	vTaskPrioritySet(NULL, pr);
}
#endif
