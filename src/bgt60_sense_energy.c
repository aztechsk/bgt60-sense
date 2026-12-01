/*
 * bgt60_sense_energy.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY

#include <task.h>
#include <string.h>
#include "bgt60_sense_energy.h"
#include "bgt60_sense_power.h"
#include "bgt60_sense_reference.h"
#include "bgt60_sense_report.h"
#if BGT60_SENSE_DIAG == 1
#include "criterr.h"
#include "fmalloc.h"
#include "cmdln.h"
#include "msgconf.h"
#include "tools.h"
#endif

static struct bgt60_sense_energy_result result;
#if BGT60_SENSE_REPORT_BIN_FN == 1
static boolean_t (*bin_fn)(const struct bgt60_sense_energy_result *);
#endif
#if BGT60_SENSE_REPORT_TEXT_FN == 1
static char text[BGT60_SENSE_REPORT_TEXT_SIZE];
#endif
#if BGT60_SENSE_DIAG == 1
static const struct bgt60_sense_geometry *geom;
static unsigned int roi_bins;
static struct bgt60_sense_energy_result snapshot;
static struct bgt60_sense_ref_bin *snapshot_ref, *command_ref;
static bool snapshot_valid;
static void cmd_bgte(void);
static void cmd_bgter(void);
static void cmd_bgtec(void);
#endif

/**
 * init_bgt60_sense_energy
 */
void init_bgt60_sense_energy(void)
{
	init_bgt60_sense();
}

/**
 * bgt60_sense_energy_capture_reference
 */
boolean_t bgt60_sense_energy_capture_reference(unsigned int frames)
{
	return (bgt60_sense_reference_capture(frames));
}

/**
 * bgt60_sense_energy_clear_reference
 */
void bgt60_sense_energy_clear_reference(void)
{
	bgt60_sense_reference_clear();
}

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_energy_set_report_bin_fn
 */
void bgt60_sense_energy_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_energy_result *))
{
	bin_fn = report_fn;
}
#endif

#if BGT60_SENSE_REPORT_TEXT_FN == 1
/**
 * append_uint
 */
static char *append_uint(char *dst, uint64_t v)
{
	char digits[20];
	unsigned int n = 0;

	do {
		digits[n++] = '0' + v % 10U;
		v /= 10U;
	} while (v);
	while (n) {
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
	/* Worst case: frame 10 digits, P/D 14 each, Q/R 15 each;
	 * 96 bytes or less including newline and NUL. No printf stack. */
	char *dst = append_str(text, "BGT60 EN f=");

	dst = append_uint(dst, result.frame_id);
	dst = append_str(dst, " P/D/Q/R=");
	dst = append_uint(dst, result.raw);
	*dst++ = '/';
	dst = append_uint(dst, result.variance);
	*dst++ = '/';
	if (result.reference_frames) {
		dst = append_uint(dst, result.change);
		*dst++ = '/';
		dst = append_uint(dst, result.residual);
	} else {
		dst = append_str(dst, "-/-");
		if (result.learning_frames) {
			dst = append_str(dst, " learn=");
			dst = append_uint(dst, result.learning_frames);
		}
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
	bgt60_sense_reference_init(geometry);
#if BGT60_SENSE_DIAG == 1
	geom = geometry;
	roi_bins = geometry->last_roi_bin - geometry->first_roi_bin + 1U;
	size_t bytes = roi_bins * sizeof(*snapshot_ref);
	snapshot_ref = pvPortMalloc(bytes);
	command_ref = pvPortMalloc(bytes);
	if (!snapshot_ref || !command_ref) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgte", cmd_bgte);
	add_command_noargs("bgter", cmd_bgter);
	add_command_noargs("bgtec", cmd_bgtec);
#endif
}

/**
 * bgt60_sense_algo_process
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame)
{
	struct bgt60_sense_power_values values;
	const struct bgt60_sense_reference_view *ref;

	ref = bgt60_sense_reference_begin_frame();
	bgt60_sense_power_reduce(&values, frame, ref->bins, ref->frames);
	result.frame_id = frame->frame_id;
	result.irq_tick = frame->irq_tick;
	result.gap_id = frame->gap_id;
	result.reference_frames = ref->frames;
	result.reference_frame_id = ref->frame_id;
	result.raw = values.raw;
	result.variance = values.variance;
	result.change = values.change;
	result.residual = values.residual;
	result.learning_frames = bgt60_sense_reference_end_frame(frame);
#if BGT60_SENSE_REPORT_BIN_FN == 1
	if (bin_fn != NULL && bgt60_sense_report_bin_due()) {
		bgt60_sense_report_bin_done(bin_fn(&result));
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
	if (reason == BGT60_SENSE_GAP_DIAG) {
		/* Snapshot of the result and exactly the reference used for it,
		 * before canceling unfinished training. The last training frame
		 * has no valid residual even if it just completed the reference. */
		taskENTER_CRITICAL();
		snapshot = result;
		if (result.reference_frames) {
			memcpy(snapshot_ref, bgt60_sense_reference_get()->bins, roi_bins * sizeof(*snapshot_ref));
		}
		snapshot_valid = true;
		taskEXIT_CRITICAL();
	}
#endif
	bgt60_sense_reference_gap(reason);
}

#if BGT60_SENSE_DIAG == 1
/**
 * cmd_bgter
 */
static void cmd_bgter(void)
{
	bgt60_sense_energy_capture_reference(8U);
	msg(INF, "%s", cmd_accp);
	msg(INF, "BGTE CAPTURE 8 QUEUED\n");
}

/**
 * cmd_bgtec
 */
static void cmd_bgtec(void)
{
	bgt60_sense_energy_clear_reference();
	msg(INF, "%s", cmd_accp);
	msg(INF, "BGTE CLEAR QUEUED\n");
}

/**
 * cmd_bgte
 */
static void cmd_bgte(void)
{
	struct bgt60_sense_energy_result copy;
	bool valid;

	taskENTER_CRITICAL();
	valid = snapshot_valid;
	if (valid) {
		copy = snapshot;
		if (copy.reference_frames) {
			memcpy(command_ref, snapshot_ref, roi_bins * sizeof(*command_ref));
		}
	}
	taskEXIT_CRITICAL();
	msg(INF, "%s", cmd_accp);
	if (!valid) {
		msg(INF, "BGTE EMPTY\n");
		return;
	}
	const TickType_t delay = ms_to_os_ticks(BGT60_SENSE_DIAG_ROW_DELAY_MS);
	msg(INF, "BGTE BEGIN 1 %u %u %u %u %u %u %u %u %u\n", (unsigned int) copy.frame_id,
	    (unsigned int) copy.gap_id, (unsigned int) copy.irq_tick, (unsigned int) geom->first_roi_bin,
	    (unsigned int) geom->last_roi_bin, (unsigned int) geom->chirps_per_frame,
	    (unsigned int) copy.reference_frames, (unsigned int) copy.reference_frame_id,
	    (unsigned int) copy.learning_frames);
	vTaskDelay(delay);
	msg(INF, "BGTE E %08X%08X %08X%08X %08X%08X %08X%08X\n",
	    (unsigned int) (copy.raw >> 32), (unsigned int) copy.raw,
	    (unsigned int) (copy.variance >> 32), (unsigned int) copy.variance,
	    (unsigned int) (copy.change >> 32), (unsigned int) copy.change,
	    (unsigned int) (copy.residual >> 32), (unsigned int) copy.residual);
	vTaskDelay(delay);
	if (copy.reference_frames) {
		for (unsigned int i = 0; i < roi_bins; i++) {
			uint64_t re = (uint64_t) command_ref[i].re, im = (uint64_t) command_ref[i].im;
			msg(INF, "BGTE B %u %08X%08X %08X%08X\n", (unsigned int) geom->first_roi_bin + i,
			    (unsigned int) (re >> 32), (unsigned int) re, (unsigned int) (im >> 32), (unsigned int) im);
			vTaskDelay(delay);
		}
	}
	msg(INF, "BGTE END %u\n", (unsigned int) copy.frame_id);
}
#endif

#endif
