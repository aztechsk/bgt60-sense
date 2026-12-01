/*
 * bgt60_sense_report.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && (BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1)

#include <task.h>
#include <limits.h>
#include "bgt60_sense.h"
#include "bgt60_sense_report.h"
#include "msgconf.h"
#if BGT60_SENSE_LOG == 1
#include <string.h>
#include "criterr.h"
#if configUSE_TASK_NOTIFICATIONS != 1
#error "BGT60 SENSE logger requires FreeRTOS task notifications"
#endif
_Static_assert(BGT60_SENSE_LOG_TASK_PRIO >= tskIDLE_PRIORITY &&
	BGT60_SENSE_LOG_TASK_PRIO < BGT60_SENSE_TASK_PRIO &&
	BGT60_SENSE_LOG_TASK_PRIO < configMAX_PRIORITIES, "BGT60 SENSE logger priority must be below acquisition");
_Static_assert(BGT60_SENSE_LOG_TASK_STACK_SIZE > 0 &&
	(configSTACK_DEPTH_TYPE) BGT60_SENSE_LOG_TASK_STACK_SIZE == BGT60_SENSE_LOG_TASK_STACK_SIZE,
	"BGT60 SENSE logger stack depth exceeds valid range");
#endif

/* Match the project's minimum-delay tick conversion, but zero means every frame.
 * Restrict positive intervals to half the tick range to leave wraparound headroom. */
#define REPORT_TICKS(ms) ((ms) == 0U ? 0U : (((uint64_t) (ms) * configTICK_RATE_HZ + 999U) / 1000U + 1U))
#define CHECK_REPORT_MS(ms) \
	_Static_assert((ms) >= 0 && (uint64_t) (ms) <= UINT32_MAX && \
		REPORT_TICKS(ms) <= portMAX_DELAY / 2U, "BGT60 SENSE report interval exceeds finite tick range")
_Static_assert(configTICK_RATE_HZ > 0 && (uint64_t) configTICK_RATE_HZ <= UINT32_MAX,
	"BGT60 SENSE reporting requires a positive 32-bit tick rate");

struct report_gate {
	TickType_t last_tick;
	bool attempted;
	uint32_t count;
	uint32_t errors;
};

#if BGT60_SENSE_REPORT_TEXT_FN == 1
CHECK_REPORT_MS(BGT60_SENSE_REPORT_TEXT_EVERY_MS);
static struct report_gate text_gate;
static boolean_t (*text_fn)(const char *);
#endif
#if BGT60_SENSE_LOG == 1
static TaskHandle_t log_task;
static char log_text[BGT60_SENSE_REPORT_TEXT_SIZE];
static bool log_busy;
#endif
#if BGT60_SENSE_REPORT_BIN_FN == 1
CHECK_REPORT_MS(BGT60_SENSE_REPORT_BIN_EVERY_MS);
static struct report_gate bin_gate;
#endif

/**
 * report_due
 */
static bool report_due(const struct report_gate *gate, TickType_t interval)
{
	return (!gate->attempted || (TickType_t) (xTaskGetTickCount() - gate->last_tick) >= interval);
}

/**
 * report_start
 */
static void report_start(struct report_gate *gate)
{
	gate->last_tick = xTaskGetTickCount();
	gate->attempted = true;
}

/**
 * report_done
 */
static void report_done(struct report_gate *gate, boolean_t accepted)
{
	taskENTER_CRITICAL();
	gate->count++;
	if (accepted == FALSE) {
		gate->errors++;
	}
	taskEXIT_CRITICAL();
}

#if BGT60_SENSE_LOG == 1
/**
 * log_report
 */
static boolean_t log_report(const char *text)
{
	/* Text callback: single producer, one owned slot, never wait for the consumer. */
	size_t len = 0;

	while (len < sizeof(log_text) && text[len] != '\0') {
		len++;
	}
	if (len == sizeof(log_text)) {
		return (FALSE);
	}
	taskENTER_CRITICAL();
	if (log_busy) {
		taskEXIT_CRITICAL();
		return (FALSE);
	}
	log_busy = true;
	taskEXIT_CRITICAL();
	memcpy(log_text, text, len + 1U);
	xTaskNotifyGive(log_task);
	return (TRUE);
}

/**
 * log_tsk
 */
static void log_tsk(void *p)
{
	(void) p;
	for (;;) {
		if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0U) {
			/* The producer cannot reuse this buffer until msg() returns. */
			msg(INF, "%s", log_text);
			taskENTER_CRITICAL();
			log_busy = false;
			taskEXIT_CRITICAL();
		}
	}
}

/**
 * bgt60_sense_report_log_init
 */
void bgt60_sense_report_log_init(void)
{
	/* A single public text client: do not silently replace an external one. */
	if (text_fn != NULL) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (xTaskCreate(log_tsk, "BGT60LOG", BGT60_SENSE_LOG_TASK_STACK_SIZE, NULL,
			BGT60_SENSE_LOG_TASK_PRIO, &log_task) != pdPASS) {
		crit_err_exit(MALLOC_ERROR);
	}
	bgt60_sense_set_report_text_fn(log_report);
}
#endif

#if BGT60_SENSE_REPORT_TEXT_FN == 1
/**
 * bgt60_sense_set_report_text_fn
 */
void bgt60_sense_set_report_text_fn(boolean_t (*report_fn)(const char *))
{
	text_fn = report_fn;
}

/**
 * bgt60_sense_report_text_due
 */
bool bgt60_sense_report_text_due(void)
{
	return (text_fn != NULL && report_due(&text_gate, (TickType_t) REPORT_TICKS(BGT60_SENSE_REPORT_TEXT_EVERY_MS)));
}

/**
 * bgt60_sense_report_text
 */
void bgt60_sense_report_text(const char *text)
{
	report_start(&text_gate);
	report_done(&text_gate, text_fn(text));
}
#endif

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_report_bin_due
 */
bool bgt60_sense_report_bin_due(void)
{
	if (report_due(&bin_gate, (TickType_t) REPORT_TICKS(BGT60_SENSE_REPORT_BIN_EVERY_MS))) {
		report_start(&bin_gate);
		return (true);
	}
	return (false);
}

/**
 * bgt60_sense_report_bin_done
 */
void bgt60_sense_report_bin_done(boolean_t accepted)
{
	report_done(&bin_gate, accepted);
}
#endif

/**
 * bgt60_sense_report_gap
 */
void bgt60_sense_report_gap(void)
{
#if BGT60_SENSE_REPORT_TEXT_FN == 1
	text_gate.attempted = false;
#endif
#if BGT60_SENSE_REPORT_BIN_FN == 1
	bin_gate.attempted = false;
#endif
}

/**
 * bgt60_sense_report_log_stats
 */
void bgt60_sense_report_log_stats(void)
{
	uint32_t text_count = 0U, text_errors = 0U, bin_count = 0U, bin_errors = 0U;

	taskENTER_CRITICAL();
#if BGT60_SENSE_REPORT_TEXT_FN == 1
	text_count = text_gate.count;
	text_errors = text_gate.errors;
#endif
#if BGT60_SENSE_REPORT_BIN_FN == 1
	bin_count = bin_gate.count;
	bin_errors = bin_gate.errors;
#endif
	taskEXIT_CRITICAL();
	msg(INF, "BGT60UTR report: text=%u text_err=%u bin=%u bin_err=%u\n",
	    (unsigned int) text_count, (unsigned int) text_errors, (unsigned int) bin_count, (unsigned int) bin_errors);
}

#endif
