/**
 * bgt60_sense.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_H
#define BGT60_SENSE_H

#include <gentyp.h>
#include "sysconf.h"

#ifndef BGT60_SENSE_LOG
#define BGT60_SENSE_LOG 0
#endif

#ifndef BGT60_SENSE_REPORT_TEXT_FN
#define BGT60_SENSE_REPORT_TEXT_FN 0
#endif
#ifndef BGT60_SENSE_REPORT_BIN_FN
#define BGT60_SENSE_REPORT_BIN_FN 0
#endif
#ifndef BGT60_SENSE_REPORT_TEXT_EVERY_MS
#define BGT60_SENSE_REPORT_TEXT_EVERY_MS 1000U
#endif
#ifndef BGT60_SENSE_REPORT_BIN_EVERY_MS
#define BGT60_SENSE_REPORT_BIN_EVERY_MS 0U
#endif

/**
 * @file bgt60_sense.h
 * @brief FreeRTOS BGT60UTR11 radar acquisition and Q31 range-power processing.
 *
 * Built when SENSE, DISTANCE, ENERGY or SPACE is selected in sysconf.h and neither
 * the base nor the XENSIV test mode is selected. The STM owns one sensor
 * descriptor, one system-lifetime acquisition task, a binary interrupt semaphore and
 * the ADC and DSP buffers. It resets and configures the sensor, disables
 * LFSR data-test mode and starts autonomous frame acquisition. Each accepted
 * FIFO block is processed by the common Q31 range-power pipeline before IRQ rearm.
 * The internal profile contains non-coherently averaged squared FFT
 * magnitudes in uint64_t (ADC LSB^2 * 2^36). The selected algorithm receives
 * a read-only frame view through bgt60_sense_algo.h; SENSE implements
 * no-op hooks. DISTANCE provides ranked peak candidates and optional text
 * and native binary callbacks; ENERGY provides integrated scene features with an
 * explicit reference; SPACE characterizes the radial distribution of power and
 * reference-relative change. None asserts physical target presence.
 * An optional lower-priority logging task is a client of the public text callback.
 * A FIFO interrupt timeout or LL error triggers a hardware reset before
 * the configured recovery delay. A post-FRAME_START SFCTL read checks
 * GSR0, standard MISO and FIFO threshold before IRQ enable. The "bgts"
 * command reports cumulative STM,
 * SPI, LL and GSR0 diagnostics since MCU boot. With BGT60_SENSE_DIAG=1,
 * "bgtt" reports IRQ latency, FIFO, DSP and service elapsed RTOS ticks
 * for completed non-snapshot frames, and "bgtd" requests a one-shot
 * diagnostic BGTD v2/v3 dump of the next accepted frame, its configured RF
 * register image, nominal range scale, DSP contract and complete mean power
 * profile (plus complex moments in v3). The acquisition task stops frame generation and clears the FIFO
 * before dumping, then restarts. Capture intentionally interrupts acquisition;
 * capture creates no extra frame buffer or task. See doc/diagnostics.md for the
 * wire format, output pacing, error handling and validation limitations.
 *
 * @section bgt60_sense_board Board configuration (board.h)
 * - BGT60UTR_SPI_BUS_ID, BGT60UTR_SPI_CSEL_NUM: SPI HAL bus and CS identifiers.
 * - BGT60UTR_CS_CONT_ID, BGT60UTR_CS_PIN_ID: CS controller index and pin mask.
 * - BGT60UTR_RST_CONT_ID, BGT60UTR_RST_PIN_ID: reset controller index and pin mask.
 * - BGT60UTR_IRQ_CONT_ID, BGT60UTR_IRQ_PIN_ID: IRQ controller index and pin mask.
 *
 * @section bgt60_sense_config Build configuration (sysconf.h)
 * - BGT60_SENSE_ALGO: select one of the fixed identifiers BGT60_SENSE_OFF (0),
 *   BGT60_SENSE_SENSE (1), BGT60_SENSE_DISTANCE (2), BGT60_SENSE_ENERGY (3)
 *   or BGT60_SENSE_SPACE (4). Define all five IDs when selecting a mode.
 *   For active sensing, disable both sensor test modes selected through
 *   BGT60UTR_SENSOR_MODE.
 * - BGT60_SENSE_TASK_STACK_SIZE, BGT60_SENSE_TASK_PRIO: FreeRTOS task stack
 *   depth in StackType_t units and priority.
 * - BGT60UTR_SPI_SCK_HZ: requested SPI clock, at least 16 MHz and below 25 MHz.
 * - BGT60UTR_SPI_DLY_BCT_NS, BGT60UTR_SPI_DLY_BCS_NS: SPI timing in ns;
 *   CS-to-clock delay must be at least 9 ns.
 * - BGT60_SENSE_RESET_STM_TMO_MS: required positive delay after hardware
 *   reset during recovery, in ms, independent of the test STM configuration.
 * - BGT60_SENSE_FIFO_INTR_TMO_MS: optional FIFO interrupt timeout in ms
 *   (at least 200 and at least BGT60_RF_IRQ_TIMEOUT_MS, default 200).
 * - BGT60_SENSE_PROFILE: required quoted path to one generated firmware
 *   profile header, e.g. "profiles/lab-low.h". Select independently
 *   of the algorithm; all current profiles use one RX and one TX.
 * - BGT60_SENSE_RF_READBACK: optional 0 or 1 (default 1); check 30 masked
 *   configuration registers before frame start after each configuration.
 * - BGT60_SENSE_DSP_MOMENTS: optional 0 (default) or 1; compute exact complex
 *   sums, coherent power and within-frame variance in the same FFT pass.
 *   Adds 16*N bytes of startup heap payload; when diagnostics are enabled,
 *   BGTD uses v3 with the additional full-spectrum moments array. ENERGY and SPACE require 1.
 * - BGT60_SENSE_SPACE_ZONES: optional zone count 1..8 (default 3).
 * - BGT60_SENSE_SPACE_ZONE_CUTS_M: optional initializer of zone_count-1
 *   increasing finite internal boundaries in meters. Without cuts, divide J
 *   ROI bins into Z zones of J/Z bins, with one extra bin in each of the
 *   first J%Z zones.
 *   Every zone must be nonempty. Omit the cuts initializer for one zone.
 *   See doc/space.md for boundary semantics.
 * - BGT60_SENSE_REPORT_TEXT_FN, BGT60_SENSE_REPORT_BIN_FN: optional 0
 *   (default) or 1 to compile the independent client callback paths.
 *   SENSE requires both to be 0; this is checked at compile time.
 * - BGT60_SENSE_LOG: optional 0 (default) or 1 to create a startup logging
 *   task registered as the exclusive text callback client. Requires
 *   BGT60_SENSE_REPORT_TEXT_FN=1 and FreeRTOS task notifications.
 * - BGT60_SENSE_LOG_TASK_STACK_SIZE, BGT60_SENSE_LOG_TASK_PRIO: logger
 *   stack depth in StackType_t units and priority below the acquisition task.
 * - BGT60_SENSE_REPORT_TEXT_EVERY_MS (default 1000),
 *   BGT60_SENSE_REPORT_BIN_EVERY_MS (default 0): minimum attempt intervals;
 *   zero means every accepted frame. Positive intervals use the project
 *   minimum-delay tick conversion and must fit half the RTOS tick range.
 *   The first result after startup or any gap is immediately eligible.
 * - BGT60_SENSE_DIAG: optional 0 (default) or 1; enable snapshot and timing
 *   commands in the common STM, plus bgtp in DISTANCE, bgte/bgter/bgtec in ENERGY,
 *   or bgtsp/bgtspr/bgtspc in SPACE.
 *   Independent of logging.
 * - BGT60_SENSE_DIAG_ROW_DELAY_MS: optional positive delay between dump rows
 *   (default 10 ms). The terminal must be able to sustain the paced output.
 * - BGT60_SENSE_MIN_RANGE_M, BGT60_SENSE_MAX_RANGE_M: nominal ROI in meters;
 *   use finite bounds with 0 <= min < max <= nominal Nyquist range. The
 *   ROI includes bin centers at either bound, excludes DC and Nyquist, and
 *   must contain at least three bins. Invalid ROI is fatal (BAD_PARAMETER).
 *   Nominal spacing uses the ADC divider and PLL ramp step; it is not
 *   a calibrated range measurement.
 *
 * The STM uses mode 0, 8-bit units, standard MISO, held CS, polling for
 * register access and DMA for FIFO bursts. IRQ is high-level triggered.
 * The board must provide SPI pinmux, idle-high CS and an output reset pin.
 * HAL SPI/GPIO backends and shared-bus arbitration must be available. The IRQ
 * priority must permit FreeRTOS FromISR API calls. The target tick conversion
 * must satisfy the minimum-delay contract. See README.md for limitations.
 */

/**
 * @brief Initialize and start the shared BGT60UTR11 acquisition task.
 *
 * Initializes one SPI HAL device, creates the FIFO semaphore, registers the
 * diagnostic commands, allocates the DSP buffers, initializes the algorithm
 * with the nominal geometry, initializes the optional logging client and
 * creates the acquisition task. Does
 * not wait for sensor initialization or the first frame.
 *
 * @pre Call once at startup outside ISR context with SENSE, DISTANCE, ENERGY or SPACE selected,
 *      after board, HAL and system-service initialization. The STM must
 *      have exclusive access to the sensor and its platform buffers.
 * @note All resources have system lifetime; recovery does not reallocate
 *       them. Allocation and DSP initialization failures are fatal.
 * @note Implemented only for SENSE, DISTANCE, ENERGY or SPACE with both sensor test modes disabled.
 */
void init_bgt60_sense(void);

#if BGT60_SENSE_REPORT_TEXT_FN == 1
/**
 * @brief Register or clear the formatted algorithm-result callback.
 *
 * The selected algorithm supplies a newline-terminated, NUL-terminated
 * string of at most 100 bytes including newline and NUL, valid only until
 * the callback returns. Called synchronously in the acquisition task,
 * after the binary callback if both are due. TRUE accepts the report;
 * FALSE counts a failed delivery, without STM reset or retry. NULL disables
 * delivery and formatting. Registration is not synchronized with acquisition.
 *
 * @param report_fn Callback pointer or NULL.
 * @pre Register during startup before init_bgt60_sense(). If BGT60_SENSE_LOG=1,
 *      this slot is reserved for the module logger; a non-NULL external
 *      registration at initialization is a fatal BAD_PARAMETER.
 * @note Keep execution bounded and nonblocking. Copy data to retain them.
 *       Implemented only in active DISTANCE, ENERGY or SPACE builds with TXT enabled.
 */
void bgt60_sense_set_report_text_fn(boolean_t (*report_fn)(const char *));
#endif

#endif
