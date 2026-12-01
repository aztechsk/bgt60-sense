/**
 * bgt60_sense_algo.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_ALGO_H
#define BGT60_SENSE_ALGO_H

#include <FreeRTOS.h>
#include <stdint.h>

/**
 * @file bgt60_sense_algo.h
 * @brief Interface implemented by the build-selected sensing algorithm.
 *
 * The common acquisition STM invokes these functions directly. Exactly one
 * implementation is linked for an active sensing mode. Do not call them
 * from another task or access the sensor through the LL/HAL from an algorithm.
 */

/** @brief Nominal geometry and inclusive ROI of the selected RF profile. */
struct bgt60_sense_geometry {
	uint16_t samples_per_chirp; /**< ADC samples per chirp. */
	uint16_t chirps_per_frame; /**< Chirps per accepted FIFO block. */
	uint16_t power_bins; /**< N/2, including DC, excluding Nyquist. */
	uint16_t first_roi_bin; /**< First included non-DC bin. */
	uint16_t last_roi_bin; /**< Last included bin. */
	uint32_t sample_rate_hz; /**< Nominal ADC sampling rate in Hz. */
	uint32_t radar_clk_hz; /**< Assumed radar reference clock in Hz. */
	uint32_t chirp_ticks; /**< Minimum nominal chirp-start interval in radar clock ticks,
			       including the frame boundary. */
	uint32_t frame_ticks; /**< Nominal frame repetition interval in radar clock ticks. */
	float bin_len_m; /**< Nominal range-bin spacing in meters, not calibrated. */
};

/**
 * @brief Optional complex moments of one FFT bin across all chirps.
 *
 * The signed sums are exact for the Q31 FFT outputs. Divide each sum by M
 * (chirps_per_frame) and 2^18 to obtain the corresponding mean in ADC LSB.
 * The two powers are independently rounded down from the exact rational
 * values in ADC LSB^2 * 2^36. Variance uses the unrounded mean power, not
 * the truncated contract-1 power; coherent_power + variance need not equal
 * that array. Variance is zero for M=1 or identical complex FFT values.
 * No window-gain correction or RF calibration is applied.
 */
struct bgt60_sense_moments {
	int64_t sum_re; /**< Sum of real Q31 FFT components. */
	int64_t sum_im; /**< Sum of imaginary Q31 FFT components. */
	uint64_t coherent_power; /**< Floor of squared complex mean magnitude. */
	uint64_t variance; /**< Floor of mean squared complex deviation. */
};

/** @brief Read-only view of one successfully acquired and processed frame. */
struct bgt60_sense_frame {
	uint32_t frame_id; /**< Boot-local accepted FIFO block counter; wraps modulo 2^32. */
	TickType_t irq_tick; /**< RTOS tick at accepted IRQ callback; wraps at tick width. */
	uint32_t gap_id; /**< Boot-local count of preceding DIAG/ERROR notifications; wraps modulo 2^32. */
	const struct bgt60_sense_geometry *geometry; /**< System-lifetime geometry. */
	const uint16_t *adc; /**< N*M unsigned 12-bit samples, chirp-major. */
	const uint64_t *power; /**< N/2 mean-power bins, ADC LSB^2 * 2^36 (DSP contract 1). */
	const struct bgt60_sense_moments *moments; /**< N/2 bins, or NULL when moments are disabled. */
};

/** @brief Reason why acquisition is discontinuous. */
enum bgt60_sense_gap_reason {
	BGT60_SENSE_GAP_DIAG, /**< Frame generation stopped and FIFO cleared for a snapshot. */
	BGT60_SENSE_GAP_ERROR /**< Sensor hardware reset after an acquisition/start/configuration error. */
};

/**
 * @brief Initialize algorithm state before acquisition starts.
 *
 * Called once by init_bgt60_sense() after DSP initialization and before the
 * acquisition task is created. Allocate any system-lifetime algorithm
 * resources here; do not allocate/free buffers during processing or recovery.
 * The geometry is read-only and its pointer may be retained for system lifetime.
 * Fatal initialization errors must use the parent error-handling policy.
 *
 * @param geometry Non-NULL, immutable geometry of the selected profile.
 * @note Runs in startup context, not in an ISR; the scheduler need not be running.
 */
void bgt60_sense_algo_init(const struct bgt60_sense_geometry *geometry);

/**
 * @brief Process one accepted ADC frame, its mean-power spectrum and optional moments.
 *
 * Called synchronously in the acquisition task after common DSP and before
 * IRQ rearm or a diagnostic snapshot. Each successful FIFO read is delivered
 * once, including the frame claimed for BGTD. Failed reads are not delivered.
 * The frame descriptor and its ADC/power/moments buffers are valid only until return;
 * retain only the geometry pointer, or copy data into algorithm-owned storage.
 * Do not modify the buffers, block, perform slow logging, or access the sensor.
 * Optional client reporting shares the same execution budget.
 * Execution must be bounded by the available FIFO/service budget; hardware
 * continues acquisition until stopped. irq_tick is not a hardware sample time
 * and frame_id is not a hardware frame sequence or a loss counter.
 *
 * @param frame Non-NULL read-only view of the current frame.
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame);

/**
 * @brief Notify the algorithm of an intentional or error-induced acquisition gap.
 *
 * Called in the acquisition task with IRQ masked, after successful stop and
 * FIFO reset for a snapshot, or after hardware reset for error recovery.
 * May occur before the first frame or repeatedly without intervening frames.
 * A failed snapshot stop/FIFO reset produces ERROR, not DIAG; a failed restart
 * after DIAG produces a subsequent ERROR. The algorithm owns its state and
 * reference invalidation policy; time continuity across a gap is not guaranteed.
 * The same bounded, nonblocking and allocation-free rules as process() apply.
 *
 * @param reason Cause of the gap.
 */
void bgt60_sense_algo_gap(enum bgt60_sense_gap_reason reason);

#endif
