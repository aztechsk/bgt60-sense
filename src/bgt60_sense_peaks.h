/**
 * bgt60_sense_peaks.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_PEAKS_H
#define BGT60_SENSE_PEAKS_H

#include <stdint.h>

/**
 * @file bgt60_sense_peaks.h
 * @brief Allocation-free extraction of strict local maxima from a range spectrum.
 */

/** @brief Interpolation used to obtain the fractional bin offset. */
enum bgt60_sense_peak_method {
	BGT60_SENSE_PEAK_LOG_POWER = 1, /**< Log-power parabola (both neighbors positive). */
	BGT60_SENSE_PEAK_LINEAR_POWER = 2 /**< Linear-power parabola (a neighbor is zero). */
};

/** @brief One spectral candidate, not an assertion of physical target presence. */
struct bgt60_sense_peak {
	uint64_t power; /**< Original center-bin power, same units as input spectrum. */
	float bin_offset; /**< Fractional offset from bin center, in [-0.5, 0.5]. */
	float range_m; /**< Nominal interpolated range in meters, not RF calibrated. */
	float contrast; /**< (center - stronger neighbor)/center; not SNR or confidence. */
	uint16_t bin; /**< Center-bin index. */
	uint8_t method; /**< One of enum bgt60_sense_peak_method. */
};

/**
 * @brief Find and rank all strict three-point local maxima in the inclusive ROI.
 *
 * The input is a full nonnegative power spectrum, including DC (bin 0) and
 * excluding Nyquist. DC and Nyquist are not used as interpolation neighbors;
 * eligible centers are 2..bins-2 intersected with the ROI. Both neighbors
 * must be strictly smaller. A neighbor may lie outside the ROI. Plateaus
 * are not candidates. Sort by decreasing exact uint64_t center power, then
 * increasing bin. Only the strongest capacity candidates are stored; each
 * retained candidate is interpolated. No implicit amplitude or contrast gate.
 *
 * @param power Non-NULL array of bins powers; must not overlap the output.
 * @param bins Number of powers (N/2).
 * @param first_roi_bin First included center bin.
 * @param last_roi_bin Last included center bin.
 * @param out Writable array of capacity peaks; may be NULL for capacity=0.
 * @param capacity Number of entries available in out.
 * @param bin_len_m Finite positive nominal bin spacing; ranges must be finite.
 * @return Total number of candidates, including any not stored. Invalid bounds,
 *         pointers or range scale return zero. At most min(return, capacity)
 *         output entries are valid. No allocation, I/O or global mutable state.
 * @note Implemented only in DISTANCE builds with both sensor test modes disabled.
 */
unsigned int bgt60_sense_find_peaks(const uint64_t *power, uint16_t bins, uint16_t first_roi_bin,
	uint16_t last_roi_bin, struct bgt60_sense_peak *out,
	unsigned int capacity, float bin_len_m);

#endif
