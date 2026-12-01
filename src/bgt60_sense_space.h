/**
 * bgt60_sense_space.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_SPACE_H
#define BGT60_SENSE_SPACE_H

#include <FreeRTOS.h>
#include <gentyp.h>
#include <stddef.h>
#include <stdint.h>
#include "bgt60_sense.h"

/**
 * @file bgt60_sense_space.h
 * @brief Radial distribution of power and reference-relative change.
 *
 * SPACE requires complex moments and partitions the inclusive ROI into
 * 1..8 nonempty contiguous zones. No angle, object dimensions, classifier,
 * automatic reference adaptation or RF calibration is inferred.
 * Except for header-only helpers and data types, these APIs are implemented
 * only with SPACE selected and both sensor test modes disabled.
 */

#define BGT60_SENSE_SPACE_MAX_ZONES 8U
#define BGT60_SENSE_SPACE_RAW_SHAPE_VALID 0x0001U
#define BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID 0x0002U

/** @brief ENERGY-compatible integrated powers, in ADC LSB^2 * 1024. */
struct bgt60_sense_space_power {
	uint64_t raw; /**< Floor of interval sum of DSP P1 divided by 2^26. */
	uint64_t variance; /**< Floor of interval sum of DSP variance divided by 2^26. */
	uint64_t change; /**< Floor of interval sum of |C-B|^2 divided by 2^26; zero if invalid. */
	uint64_t residual; /**< variance + change; zero if reference_frames=0. */
};

/**
 * @brief Shape of the RAW or RESIDUAL spectrum before final output quantization.
 *
 * Computed over the entire ROI. Each shape requires nonzero weight in its
 * spectrum; residual shape also requires a valid reference. Validity is
 * determined before final power quantization, so a valid shape may coexist
 * with zero reported power. All fields are zero if its validity bit in
 * the result flags is clear.
 */
struct bgt60_sense_space_shape {
	float centroid_bin; /**< Power-weighted bin index. */
	float effective_bins; /**< (sum X)^2 / sum X^2, between one and ROI bin count. */
	uint16_t bin10; /**< First bin reaching 10 percent cumulative power. */
	uint16_t bin90; /**< First bin reaching 90 percent cumulative power. */
};

/** @brief Inclusive interval and integrated powers for one zone. */
struct bgt60_sense_space_zone {
	uint16_t first_bin;
	uint16_t last_bin;
	struct bgt60_sense_space_power power;
};

/**
 * @brief Native immutable SPACE result, not a wire format.
 *
 * RAW and variance are valid for every result. Change and residual powers,
 * both global and per-zone, are valid only when reference_frames is nonzero;
 * a numerical zero may be valid. Check BGT60_SENSE_SPACE_RAW_SHAPE_VALID
 * and BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID in flags for the two shapes.
 */
struct bgt60_sense_space_result {
	uint32_t frame_id; /**< Boot-local accepted FIFO block counter. */
	TickType_t irq_tick; /**< Accepted IRQ tick, not hardware sample time. */
	uint32_t gap_id; /**< Number of preceding DIAG/ERROR notifications (wraps). */
	uint32_t reference_frame_id; /**< Last training frame, zero if reference_frames=0. */
	uint16_t reference_frames; /**< 1,2,4,8,16 if valid; zero if invalid. */
	uint16_t learning_frames; /**< Training progress including this frame; zero if idle. */
	uint16_t num_zones; /**< Number of zones in ascending bin order. */
	uint16_t flags; /**< Shape validity bits; invalid shape fields are zero. */
	float bin_len_m; /**< Nominal bin spacing, not calibrated. */
	struct bgt60_sense_space_power power; /**< Entire ROI, floor independently of zones. */
	struct bgt60_sense_space_shape raw_shape;
	struct bgt60_sense_space_shape residual_shape;
	struct bgt60_sense_space_zone zones[];
};

/**
 * @brief Size in bytes to copy an entire result into suitably aligned storage.
 * @param result Non-NULL valid result received by the client.
 * @return Native structure size plus the valid flexible array payload.
 * @note This is not a wire format; do not transmit native padding or endianness.
 */
static inline size_t bgt60_sense_space_result_size(const struct bgt60_sense_space_result *result)
{
	return (sizeof(*result) + result->num_zones * sizeof(result->zones[0]));
}

/**
 * @brief Compatibility startup entry point for SPACE.
 * @pre Call once with SPACE selected, instead of init_bgt60_sense(), never both.
 * @note Delegates to common startup; no additional acquisition task.
 */
void init_bgt60_sense_space(void);

/**
 * @brief Request capture of a new frozen complex reference.
 *
 * The acquisition task consumes the request at the next accepted frame boundary,
 * invalidates the old reference and collects the requested accepted frames.
 * Training frames report raw and variance only. The new reference first
 * applies to the following frame. A DIAG or ERROR gap cancels unfinished
 * training; ERROR also invalidates a completed reference. DIAG retains a
 * completed reference but does not guarantee RF phase continuity.
 *
 * @param frames Number of training frames: 1, 2, 4, 8 or 16.
 * @return TRUE if queued, FALSE for an unsupported frame count. FALSE leaves
 *         the pending request, reference and training state unchanged.
 * @pre Task context after startup, with scheduler running; never from an ISR.
 * @note Nonblocking, one request slot, latest request wins until consumed.
 *       TRUE means queued, not captured. A not-yet-consumed request survives
 *       a gap and applies to the next accepted frame. Only SPACE implements it.
 */
boolean_t bgt60_sense_space_capture_reference(unsigned int frames);

/**
 * @brief Request invalidation of the reference and cancellation of training.
 *
 * Applied at the next accepted frame boundary; replaces any pending capture.
 * Does not stop acquisition. RAW and variance remain available.
 * @pre Task context after startup, with scheduler running; never from an ISR.
 * @note Nonblocking. Only SPACE implements this function.
 */
void bgt60_sense_space_clear_reference(void);

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * @brief Register or clear the native SPACE result callback.
 *
 * Called synchronously in the acquisition task at the configured BIN cadence,
 * before TXT if both are due. TRUE accepts, FALSE records a failed delivery;
 * neither resets acquisition or causes a retry. NULL disables delivery.
 * The immutable result is valid only through return; copy it into suitably
 * aligned storage using bgt60_sense_space_result_size(). Native layout is
 * not a wire format. Check reference_frames and flags for field validity.
 * @param report_fn Callback pointer or NULL.
 * @pre Register at startup before init; do not change during acquisition.
 * @note Bounded, nonblocking execution only. Only SPACE implements it.
 */
void bgt60_sense_space_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_space_result *));
#endif

#endif
