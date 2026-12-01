/*
 * bgt60_sense_space.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE

#include <task.h>
#include <string.h>
#include "bgt60_sense_space.h"
#include "bgt60_sense_space_math.h"
#include "bgt60_sense_reference.h"
#include "bgt60_sense_report.h"
#include "criterr.h"
#include "fmalloc.h"
#if BGT60_SENSE_DIAG == 1
#include "cmdln.h"
#include "msgconf.h"
#include "tools.h"
#endif

static struct bgt60_sense_space_result *result;
static struct bgt60_sense_space_work *work;
#if BGT60_SENSE_REPORT_BIN_FN == 1
static boolean_t (*bin_fn)(const struct bgt60_sense_space_result *);
#endif
#if BGT60_SENSE_REPORT_TEXT_FN == 1
static char text[BGT60_SENSE_REPORT_TEXT_SIZE];
#endif
#if BGT60_SENSE_DIAG == 1
static const struct bgt60_sense_geometry *geom;
static size_t result_bytes, reference_bytes;
static struct bgt60_sense_space_result *snapshot, *command_result;
static struct bgt60_sense_ref_bin *snapshot_ref, *command_ref;
static bool snapshot_valid;
static void cmd_bgtsp(void);
static void cmd_bgtspr(void);
static void cmd_bgtspc(void);
#endif

/**
 * init_bgt60_sense_space
 */
void init_bgt60_sense_space(void)
{
	init_bgt60_sense();
}

/**
 * bgt60_sense_space_capture_reference
 */
boolean_t bgt60_sense_space_capture_reference(unsigned int frames)
{
	return (bgt60_sense_reference_capture(frames));
}

/**
 * bgt60_sense_space_clear_reference
 */
void bgt60_sense_space_clear_reference(void)
{
	bgt60_sense_reference_clear();
}

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_space_set_report_bin_fn
 */
void bgt60_sense_space_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_space_result *))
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
 * zone_value
 */
static uint64_t zone_value(unsigned int z)
{
	return (result->reference_frames ? result->zones[z].power.residual : result->zones[z].power.raw);
}

/**
 * report_text
 */
static void report_text(void)
{
	uint64_t total = 0;
	char *dst = append_str(text, "BGT60 SP f=");

	/* At most 100 bytes incl. NUL and newline: 10 frame digits, P <=14,
	 * R <=15, at most eight 4-digit shares plus seven separators.
	 * With no reference R is '-' so the learning suffix also fits. */
	dst = append_uint(dst, result->frame_id);
	dst = append_str(dst, " P/R=");
	dst = append_uint(dst, result->power.raw);
	*dst++ = '/';
	if (result->reference_frames) {
		dst = append_uint(dst, result->power.residual);
	} else {
		*dst++ = '-';
	}
	dst = append_str(dst, " z=");
	for (unsigned int z = 0; z < result->num_zones; z++) {
		total += zone_value(z);
	}
	if (total) {
		/* R < 2^48, so multiplication by 1000 cannot overflow. */
		for (unsigned int z = 0; z < result->num_zones; z++) {
			if (z) {
				*dst++ = '/';
			}
			dst = append_uint(dst, zone_value(z) * 1000U / total);
		}
	} else {
		*dst++ = '-';
	}
	if (result->learning_frames) {
		dst = append_str(dst, " learn=");
		dst = append_uint(dst, result->learning_frames);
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
	unsigned int zones = BGT60_SENSE_SPACE_ZONES;
	unsigned int bins = geometry->last_roi_bin - geometry->first_roi_bin + 1U;
	size_t bytes = sizeof(*result) + zones * sizeof(result->zones[0]);
#ifdef BGT60_SENSE_SPACE_ZONE_CUTS_M
	static const float cuts[] = BGT60_SENSE_SPACE_ZONE_CUTS_M;
	const unsigned int count = sizeof(cuts) / sizeof(cuts[0]);
#else
	const float *cuts = NULL;
	const unsigned int count = 0U;
#endif

	result = pvPortMalloc(bytes);
	if (!result) {
		crit_err_exit(MALLOC_ERROR);
	}
	memset(result, 0, bytes);
	if (!bgt60_sense_space_layout(result, geometry, zones, cuts, count)) {
		crit_err_exit(BAD_PARAMETER);
	}
	work = pvPortMalloc(sizeof(*work) + bins * sizeof(work->weights[0]));
	if (!work) {
		crit_err_exit(MALLOC_ERROR);
	}
	bgt60_sense_reference_init(geometry);
#if BGT60_SENSE_DIAG == 1
	geom = geometry;
	result_bytes = bytes;
	reference_bytes = bins * sizeof(*snapshot_ref);
	snapshot = pvPortMalloc(result_bytes);
	command_result = pvPortMalloc(result_bytes);
	snapshot_ref = pvPortMalloc(reference_bytes);
	command_ref = pvPortMalloc(reference_bytes);
	if (!snapshot || !command_result || !snapshot_ref || !command_ref) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgtsp", cmd_bgtsp);
	add_command_noargs("bgtspr", cmd_bgtspr);
	add_command_noargs("bgtspc", cmd_bgtspc);
#endif
}

/**
 * bgt60_sense_algo_process
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame)
{
	const struct bgt60_sense_reference_view *ref = bgt60_sense_reference_begin_frame();

	bgt60_sense_space_reduce(result, work, frame, ref->bins, ref->frames);
	result->frame_id = frame->frame_id;
	result->irq_tick = frame->irq_tick;
	result->gap_id = frame->gap_id;
	result->reference_frames = ref->frames;
	result->reference_frame_id = ref->frame_id;
	result->learning_frames = bgt60_sense_reference_end_frame(frame);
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
	if (reason == BGT60_SENSE_GAP_DIAG) {
		taskENTER_CRITICAL();
		memcpy(snapshot, result, result_bytes);
		if (result->reference_frames) {
			memcpy(snapshot_ref, bgt60_sense_reference_get()->bins, reference_bytes);
		}
		snapshot_valid = true;
		taskEXIT_CRITICAL();
	}
#endif
	bgt60_sense_reference_gap(reason);
}

#if BGT60_SENSE_DIAG == 1
/**
 * cmd_bgtspr
 */
static void cmd_bgtspr(void)
{
	bgt60_sense_space_capture_reference(8U);
	msg(INF, "%s", cmd_accp);
	msg(INF, "BGSP CAPTURE 8 QUEUED\n");
}

/**
 * cmd_bgtspc
 */
static void cmd_bgtspc(void)
{
	bgt60_sense_space_clear_reference();
	msg(INF, "%s", cmd_accp);
	msg(INF, "BGSP CLEAR QUEUED\n");
}

/**
 * float_bits
 */
static unsigned int float_bits(float v)
{
	uint32_t bits;

	memcpy(&bits, &v, sizeof(bits));
	return ((unsigned int) bits);
}

/**
 * dump_shape
 */
static void dump_shape(char kind, const struct bgt60_sense_space_shape *s)
{
	msg(INF, "BGSP S %c %08X %08X %u %u\n", kind, float_bits(s->centroid_bin), float_bits(s->effective_bins),
	    (unsigned int) s->bin10, (unsigned int) s->bin90);
}

/**
 * cmd_bgtsp
 */
static void cmd_bgtsp(void)
{
	const struct bgt60_sense_space_result *copy = command_result;
	bool valid;

	taskENTER_CRITICAL();
	valid = snapshot_valid;
	if (valid) {
		memcpy(command_result, snapshot, result_bytes);
		if (copy->reference_frames) {
			memcpy(command_ref, snapshot_ref, reference_bytes);
		}
	}
	taskEXIT_CRITICAL();
	msg(INF, "%s", cmd_accp);
	if (!valid) {
		msg(INF, "BGSP EMPTY\n");
		return;
	}
	const TickType_t delay = ms_to_os_ticks(BGT60_SENSE_DIAG_ROW_DELAY_MS);
	msg(INF, "BGSP BEGIN 1 %u %u %u %u %u %u %u %u %u %u %u %08X\n", (unsigned int) copy->frame_id,
	    (unsigned int) copy->gap_id, (unsigned int) copy->irq_tick, (unsigned int) geom->first_roi_bin,
	    (unsigned int) geom->last_roi_bin, (unsigned int) geom->chirps_per_frame,
	    (unsigned int) copy->reference_frames, (unsigned int) copy->reference_frame_id,
	    (unsigned int) copy->learning_frames, (unsigned int) copy->num_zones, (unsigned int) copy->flags,
	    float_bits(copy->bin_len_m));
	vTaskDelay(delay);
	const struct bgt60_sense_space_power *p = &copy->power;
	msg(INF, "BGSP E %08X%08X %08X%08X %08X%08X %08X%08X\n",
	    (unsigned int) (p->raw >> 32), (unsigned int) p->raw,
	    (unsigned int) (p->variance >> 32), (unsigned int) p->variance,
	    (unsigned int) (p->change >> 32), (unsigned int) p->change,
	    (unsigned int) (p->residual >> 32), (unsigned int) p->residual);
	vTaskDelay(delay);
	dump_shape('P', &copy->raw_shape);
	vTaskDelay(delay);
	dump_shape('R', &copy->residual_shape);
	vTaskDelay(delay);
	for (unsigned int z = 0; z < copy->num_zones; z++) {
		const struct bgt60_sense_space_zone *zone = &copy->zones[z];
		p = &zone->power;
		msg(INF, "BGSP Z %u %u %u %08X%08X %08X%08X %08X%08X %08X%08X\n", z,
		    (unsigned int) zone->first_bin, (unsigned int) zone->last_bin,
		    (unsigned int) (p->raw >> 32), (unsigned int) p->raw,
		    (unsigned int) (p->variance >> 32), (unsigned int) p->variance,
		    (unsigned int) (p->change >> 32), (unsigned int) p->change,
		    (unsigned int) (p->residual >> 32), (unsigned int) p->residual);
		vTaskDelay(delay);
	}
	if (copy->reference_frames) {
		unsigned int bins = geom->last_roi_bin - geom->first_roi_bin + 1U;
		for (unsigned int i = 0; i < bins; i++) {
			uint64_t re = (uint64_t) command_ref[i].re, im = (uint64_t) command_ref[i].im;
			msg(INF, "BGSP B %u %08X%08X %08X%08X\n", (unsigned int) geom->first_roi_bin + i,
			    (unsigned int) (re >> 32), (unsigned int) re, (unsigned int) (im >> 32), (unsigned int) im);
			vTaskDelay(delay);
		}
	}
	msg(INF, "BGSP END %u\n", (unsigned int) copy->frame_id);
}
#endif

#endif
