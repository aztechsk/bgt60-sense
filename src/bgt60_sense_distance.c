/*
 * bgt60_sense_distance.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && defined(BGT60_SENSE_DISTANCE) && BGT60_SENSE_ALGO == BGT60_SENSE_DISTANCE

#include <task.h>
#include <string.h>
#include "bgt60_sense_distance.h"
#include "bgt60_sense_algo.h"
#include "bgt60_sense_report.h"
#include "criterr.h"
#include "fmalloc.h"
#if BGT60_SENSE_DIAG == 1
#include "cmdln.h"
#include "msgconf.h"
#include "tools.h"
#endif

static struct bgt60_sense_distance_result *result;
static unsigned int peak_capacity;
#if BGT60_SENSE_REPORT_BIN_FN == 1
static boolean_t (*bin_fn)(const struct bgt60_sense_distance_result *);
#endif
#if BGT60_SENSE_REPORT_TEXT_FN == 1
static char text[BGT60_SENSE_REPORT_TEXT_SIZE];
#endif
#if BGT60_SENSE_DIAG == 1
static struct bgt60_sense_distance_result *snapshot;
static struct bgt60_sense_distance_result *command_copy;
static bool snapshot_valid;
static void cmd_bgtp(void);
#endif

/**
 * init_bgt60_sense_distance
 */
void init_bgt60_sense_distance(void)
{
	init_bgt60_sense();
}

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_distance_set_report_bin_fn
 */
void bgt60_sense_distance_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_distance_result *))
{
	bin_fn = report_fn;
}
#endif

#if BGT60_SENSE_REPORT_TEXT_FN == 1
/**
 * append_uint
 */
static char *append_uint(char *dst, uint32_t v, unsigned int min_digits)
{
	char digits[10];
	unsigned int n = 0;

	do {
		digits[n++] = '0' + v % 10U;
		v /= 10U;
	} while (v != 0U || n < min_digits);
	while (n != 0U) {
		*dst++ = digits[--n];
	}
	return (dst);
}

/**
 * append_str
 */
static char *append_str(char *dst, const char *src)
{
	while (*src) {
		*dst++ = *src++;
	}
	return (dst);
}

/**
 * report_text
 */
static void report_text(void)
{
	/* At most 3 candidates, 10 frame digits and 3 count digits. Each pair
	 * occupies at most 18 chars including its separator; total < 100 bytes.
	 * Avoid floating-point printf, runtime allocation and large format stacks. */
	char *dst = append_str(text, "BGT60 DIST f=");

	dst = append_uint(dst, result->frame_id, 1U);
	dst = append_str(dst, " n=");
	dst = append_uint(dst, result->num_peaks, 1U);
	if (result->num_peaks) {
		dst = append_str(dst, " cm/q=");
	}
	for (unsigned int i = 0; i < result->num_peaks && i < 3U; i++) {
		const struct bgt60_sense_peak *peak = &result->peaks[i];
		float cm100 = peak->range_m * 10000.0F + 0.5F;
		uint32_t q1000 = (uint32_t) (peak->contrast * 1000.0F + 0.5F);
		if (i) {
			*dst++ = ',';
		}
		if (cm100 < 4294967296.0F) {
			uint32_t v = (uint32_t) cm100;
			dst = append_uint(dst, v / 100U, 1U);
			*dst++ = '.';
			dst = append_uint(dst, v % 100U, 2U);
		} else {
			/* Outside the text display range; native binary result is unchanged. */
			dst = append_str(dst, "ovf");
		}
		*dst++ = '/';
		dst = append_uint(dst, q1000 / 1000U, 1U);
		*dst++ = '.';
		dst = append_uint(dst, q1000 % 1000U, 3U);
	}
	*dst++ = '\n';
	*dst = '\0';
	bgt60_sense_report_text(text);
}
#endif

/**
 * bgt60_sense_algo_init
 */
void bgt60_sense_algo_init(const struct bgt60_sense_geometry *geometry)
{
	size_t bytes;

	/* Adjacent bins cannot both be strict maxima. No extra capacity limit. */
	peak_capacity = (geometry->last_roi_bin - geometry->first_roi_bin + 2U) / 2U;
	bytes = sizeof(*result) + peak_capacity * sizeof(result->peaks[0]);
	result = pvPortMalloc(bytes);
	if (!result) {
		crit_err_exit(MALLOC_ERROR);
	}
	memset(result, 0, bytes);
#if BGT60_SENSE_DIAG == 1
	snapshot = pvPortMalloc(bytes);
	command_copy = pvPortMalloc(bytes);
	if (!snapshot || !command_copy) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgtp", cmd_bgtp);
#endif
}

/**
 * bgt60_sense_algo_process
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame)
{
	const struct bgt60_sense_geometry *g = frame->geometry;
	unsigned int count = bgt60_sense_find_peaks(frame->power, g->power_bins, g->first_roi_bin, g->last_roi_bin,
		result->peaks, peak_capacity, g->bin_len_m);

	if (count > peak_capacity) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
	result->frame_id = frame->frame_id;
	result->irq_tick = frame->irq_tick;
	result->gap_id = frame->gap_id;
	result->num_peaks = count;
#if BGT60_SENSE_REPORT_BIN_FN == 1
	if (bin_fn != NULL && bgt60_sense_report_bin_due()) {
		bgt60_sense_report_bin_done(bin_fn(result));
	}
#endif
#if BGT60_SENSE_REPORT_TEXT_FN == 1
	if (bgt60_sense_report_text_due()) {
		report_text();
	}
#endif
}

/**
 * bgt60_sense_algo_gap
 */
void bgt60_sense_algo_gap(enum bgt60_sense_gap_reason reason)
{
#if BGT60_SENSE_DIAG == 1
	/* DIAG is only delivered after a successful stop/FIFO clear on the frame
	 * just processed. Publish exactly that result, not a later live frame. */
	if (reason == BGT60_SENSE_GAP_DIAG) {
		taskENTER_CRITICAL();
		memcpy(snapshot, result, bgt60_sense_distance_result_size(result));
		snapshot_valid = true;
		taskEXIT_CRITICAL();
	}
#else
	(void) reason;
#endif
}

#if BGT60_SENSE_DIAG == 1
/**
 * cmd_bgtp
 */
static void cmd_bgtp(void)
{
	/* Command task is serialized by the parent command-line module. Copy
	 * under the scheduler/IRQ lock, then print outside it with row pacing. */
	taskENTER_CRITICAL();
	bool valid = snapshot_valid;
	if (valid) {
		memcpy(command_copy, snapshot, bgt60_sense_distance_result_size(snapshot));
	}
	taskEXIT_CRITICAL();
	msg(INF, "%s", cmd_accp);
	if (!valid) {
		msg(INF, "BGTP EMPTY\n");
		return;
	}
	const TickType_t delay = ms_to_os_ticks(BGT60_SENSE_DIAG_ROW_DELAY_MS);
	msg(INF, "BGTP BEGIN 1 %u %u %u %u\n", (unsigned int) command_copy->frame_id,
	    (unsigned int) command_copy->gap_id, (unsigned int) command_copy->irq_tick,
	    (unsigned int) command_copy->num_peaks);
	vTaskDelay(delay);
	for (unsigned int i = 0; i < command_copy->num_peaks; i++) {
		const struct bgt60_sense_peak *peak = &command_copy->peaks[i];
		msg(INF, "BGTP P %u %u %u %08X%08X %.8f %.8f %.8f\n", i, (unsigned int) peak->bin,
		    (unsigned int) peak->method, (unsigned int) (peak->power >> 32), (unsigned int) peak->power,
		    peak->bin_offset, peak->range_m, peak->contrast);
		vTaskDelay(delay);
	}
	msg(INF, "BGTP END %u\n", (unsigned int) command_copy->frame_id);
}
#endif

#endif
