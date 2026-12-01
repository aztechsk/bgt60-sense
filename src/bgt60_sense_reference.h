/**
 * bgt60_sense_reference.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_REFERENCE_H
#define BGT60_SENSE_REFERENCE_H

#include <gentyp.h>
#include "bgt60_sense_power.h"

#define BGT60_SENSE_REFERENCE_MAX_FRAMES 16U

/**
 * One system-lifetime reference, owned by the build-selected algorithm.
 * The acquisition task alone reads and changes the view and bin storage.
 * frames=0 means invalid (frame_id=0); bins points to ROI-sized storage.
 */
struct bgt60_sense_reference_view {
	const struct bgt60_sense_ref_bin *bins;
	unsigned int frames;
	uint32_t frame_id;
};

/**
 * bgt60_sense_reference_init
 *
 * Startup only. Allocate the ROI-sized reference; no runtime allocation.
 */
void bgt60_sense_reference_init(const struct bgt60_sense_geometry *geometry);

/**
 * bgt60_sense_reference_capture
 *
 * Queue 1, 2, 4, 8 or 16 training frames. Task context, latest request wins.
 */
boolean_t bgt60_sense_reference_capture(unsigned int frames);

/**
 * bgt60_sense_reference_clear
 *
 * Queue invalidation, replacing any pending request. Task context only.
 */
void bgt60_sense_reference_clear(void);

/**
 * bgt60_sense_reference_begin_frame
 *
 * Consume one pending request and return the view for this frame's reduction.
 * Copy its metadata before end_frame(), which may complete training.
 */
const struct bgt60_sense_reference_view *bgt60_sense_reference_begin_frame(void);

/**
 * bgt60_sense_reference_end_frame
 *
 * Train after reduction. Return this frame's learning count (zero if idle).
 * A completed reference first applies to the next accepted frame.
 */
unsigned int bgt60_sense_reference_end_frame(const struct bgt60_sense_frame *frame);

/**
 * bgt60_sense_reference_get
 *
 * Acquisition task only. Current live view for diagnostic snapshot copying.
 * Use the result's validity, not this view, to decide if that frame used a reference.
 */
const struct bgt60_sense_reference_view *bgt60_sense_reference_get(void);

/**
 * bgt60_sense_reference_gap
 *
 * Cancel unfinished training; ERROR also invalidates a completed reference.
 * Pending requests survive both gap types. Snapshot before calling this.
 */
void bgt60_sense_reference_gap(enum bgt60_sense_gap_reason reason);

#endif
