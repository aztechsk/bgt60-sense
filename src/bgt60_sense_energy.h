/**
 * bgt60_sense_energy.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_ENERGY_H
#define BGT60_SENSE_ENERGY_H

#include <FreeRTOS.h>
#include <gentyp.h>
#include <stdint.h>
#include "bgt60_sense.h"

/**
 * @file bgt60_sense_energy.h
 * @brief Integrated ROI scene features over the shared Q31 acquisition STM.
 *
 * ENERGY requires BGT60_SENSE_DSP_MOMENTS=1. It reports mean power,
 * within-frame complex variance, coherent change and residual power against
 * an explicitly captured frozen complex reference. No detector thresholds,
 * automatic reference learning, adaptation, physical energy or RF calibration.
 * Except for header-only helpers and data types, these APIs are implemented
 * only with ENERGY selected and both sensor test modes disabled.
 */

/** @brief Native ENERGY result; all four powers use ADC LSB^2 * 1024. */
struct bgt60_sense_energy_result {
	uint32_t frame_id; /**< Boot-local accepted FIFO block counter. */
	TickType_t irq_tick; /**< Accepted IRQ tick, not hardware sample time. */
	uint32_t gap_id; /**< Number of preceding DIAG/ERROR notifications (wraps). */
	uint32_t reference_frame_id; /**< Last training frame ID; zero if reference_frames=0. */
	uint16_t reference_frames; /**< 1,2,4,8,16 for a valid reference used here; zero otherwise. */
	uint16_t learning_frames; /**< Frames collected in this capture, including this frame; zero otherwise. */
	uint64_t raw; /**< Floor of ROI sum of DSP P1 divided by 2^26. */
	uint64_t variance; /**< Floor of ROI sum of DSP variance divided by 2^26. */
	uint64_t change; /**< Floor of ROI sum of |C-B|^2 divided by 2^26; zero if invalid. */
	uint64_t residual; /**< variance + change; zero if reference_frames=0. */
};

/**
 * @brief Compatibility startup entry point for ENERGY.
 * @pre Call once with ENERGY selected, instead of init_bgt60_sense(), never both.
 * @note Delegates to common startup; no additional acquisition task.
 */
void init_bgt60_sense_energy(void);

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
 *       a gap and applies to the next accepted frame. Only ENERGY implements it.
 */
boolean_t bgt60_sense_energy_capture_reference(unsigned int frames);

/**
 * @brief Request invalidation of the reference and cancellation of training.
 *
 * Applied at the next accepted frame boundary; replaces any pending capture.
 * Does not stop acquisition. RAW and variance remain available.
 * @pre Task context after startup, with scheduler running; never from an ISR.
 * @note Nonblocking. Only ENERGY implements this function.
 */
void bgt60_sense_energy_clear_reference(void);

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * @brief Register or clear the native ENERGY result callback.
 *
 * Called synchronously in the acquisition task at the configured BIN cadence,
 * before TXT if both are due. TRUE accepts, FALSE records a failed delivery;
 * neither resets acquisition or causes a retry. NULL disables delivery.
 * The immutable result is valid only through return; copy it to retain it.
 * Native layout is not a wire format. Reference-dependent fields are valid
 * only if reference_frames is nonzero, including a valid numerical zero.
 * @param report_fn Callback pointer or NULL.
 * @pre Register at startup before init; do not change during acquisition.
 * @note Bounded, nonblocking execution only. Only ENERGY implements it.
 */
void bgt60_sense_energy_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_energy_result *));
#endif

#endif
