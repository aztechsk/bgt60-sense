/**
 * bgt60_sense_distance.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_DISTANCE_H
#define BGT60_SENSE_DISTANCE_H

#include <FreeRTOS.h>
#include <gentyp.h>
#include <stddef.h>
#include <stdint.h>
#include "bgt60_sense.h"
#include "bgt60_sense_peaks.h"

/**
 * @file bgt60_sense_distance.h
 * @brief Range peak candidate reports from the shared BGT60_SENSE STM.
 *
 * DISTANCE processes every frame using contract-1 mean power. It does not
 * apply detection thresholds, target selection, tracking, background
 * subtraction or RF calibration. Moments are optional and not used here.
 * Except for header-only helpers and data types, these APIs are implemented
 * only with DISTANCE selected and both sensor test modes disabled.
 */

/** @brief Native C result, including all ranked candidates in one allocation. */
struct bgt60_sense_distance_result {
	uint32_t frame_id; /**< Boot-local accepted FIFO block counter. */
	TickType_t irq_tick; /**< Accepted IRQ tick, not hardware sample time. */
	uint32_t gap_id; /**< Number of DIAG/ERROR gap notifications before this frame (wraps). */
	uint16_t num_peaks; /**< Number of valid entries, including zero. */
	struct bgt60_sense_peak peaks[]; /**< Decreasing power, increasing bin on ties. */
};

/**
 * @brief Size in bytes to copy an entire result into suitably aligned storage.
 * @param result Non-NULL valid result received by the client.
 * @return Native structure size plus the valid flexible array payload.
 * @note This is not a wire format; do not transmit native padding or endianness.
 */
static inline size_t bgt60_sense_distance_result_size(const struct bgt60_sense_distance_result *result)
{
	return (sizeof(*result) + result->num_peaks * sizeof(result->peaks[0]));
}

/**
 * @brief Compatibility startup entry point for DISTANCE.
 * @pre Call once with DISTANCE selected, instead of init_bgt60_sense(), never both.
 * @note Delegates to the common startup; no separate DISTANCE task is created.
 */
void init_bgt60_sense_distance(void);

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * @brief Register or clear the native binary DISTANCE result callback.
 *
 * Called synchronously by the acquisition task at the configured binary
 * reporting interval, before the text callback if both are due. The first
 * frame after startup or any gap is immediately eligible. TRUE accepts the
 * report, FALSE counts a failed delivery; neither changes acquisition or
 * causes a retry. NULL disables delivery. The result is immutable and only
 * valid until return; copy it using bgt60_sense_distance_result_size().
 *
 * @param report_fn Callback pointer or NULL.
 * @pre Register during startup before init; do not change during acquisition.
 * @note Bounded, nonblocking execution only, no runtime allocation in the module.
 *       Only the selected DISTANCE mode provides this symbol.
 */
void bgt60_sense_distance_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_distance_result *));
#endif

#endif
