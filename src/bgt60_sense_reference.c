/*
 * bgt60_sense_reference.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && \
	(BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY || BGT60_SENSE_ALGO == BGT60_SENSE_SPACE)

#include <task.h>
#include <string.h>
#include "bgt60_sense_reference.h"
#include "criterr.h"
#include "fmalloc.h"

static struct bgt60_sense_ref_bin *reference;
static struct bgt60_sense_reference_view view;
static size_t reference_bytes;
static unsigned int learning_frames, capture_frames;
static int reference_request; /* 0: none, -1: clear, positive: capture count. */

/**
 * bgt60_sense_reference_init
 */
void bgt60_sense_reference_init(const struct bgt60_sense_geometry *geometry)
{
	reference_bytes = (geometry->last_roi_bin - geometry->first_roi_bin + 1U) * sizeof(*reference);
	reference = pvPortMalloc(reference_bytes);
	if (!reference) {
		crit_err_exit(MALLOC_ERROR);
	}
	view.bins = reference;
}

/**
 * bgt60_sense_reference_capture
 */
boolean_t bgt60_sense_reference_capture(unsigned int frames)
{
	if (frames == 0U || frames > BGT60_SENSE_REFERENCE_MAX_FRAMES || (frames & (frames - 1U))) {
		return (FALSE);
	}
	taskENTER_CRITICAL();
	reference_request = (int) frames;
	taskEXIT_CRITICAL();
	return (TRUE);
}

/**
 * bgt60_sense_reference_clear
 */
void bgt60_sense_reference_clear(void)
{
	taskENTER_CRITICAL();
	reference_request = -1;
	taskEXIT_CRITICAL();
}

/**
 * bgt60_sense_reference_begin_frame
 */
const struct bgt60_sense_reference_view *bgt60_sense_reference_begin_frame(void)
{
	int request;

	taskENTER_CRITICAL();
	request = reference_request;
	reference_request = 0;
	taskEXIT_CRITICAL();
	if (request) {
		view.frames = 0;
		view.frame_id = 0;
		learning_frames = 0;
		capture_frames = 0;
		if (request > 0) {
			capture_frames = (unsigned int) request;
			memset(reference, 0, reference_bytes);
		}
	}
	return (&view);
}

/**
 * bgt60_sense_reference_end_frame
 */
unsigned int bgt60_sense_reference_end_frame(const struct bgt60_sense_frame *frame)
{
	unsigned int collected;

	if (!capture_frames) {
		return (0U);
	}
	bgt60_sense_power_ref_add(reference, frame);
	collected = ++learning_frames;
	if (learning_frames == capture_frames) {
		view.frames = capture_frames;
		view.frame_id = frame->frame_id;
		capture_frames = 0;
		learning_frames = 0;
	}
	return (collected);
}

/**
 * bgt60_sense_reference_get
 */
const struct bgt60_sense_reference_view *bgt60_sense_reference_get(void)
{
	return (&view);
}

/**
 * bgt60_sense_reference_gap
 */
void bgt60_sense_reference_gap(enum bgt60_sense_gap_reason reason)
{
	capture_frames = 0;
	learning_frames = 0;
	if (reason == BGT60_SENSE_GAP_ERROR) {
		view.frames = 0;
		view.frame_id = 0;
	}
}

#endif
