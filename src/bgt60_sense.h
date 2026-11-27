/*
 * bgt60_sense.h
 *
 * Autors: Jan Rusnak.
 * (c) 2025 AZTech.
 */

#ifndef BGT60_SENSE_H
#define BGT60_SENSE_H

/**
 * @file bgt60_sense.h
 * @brief FreeRTOS BGT60UTR11 radar acquisition and Q15 range-profile processing.
 *
 * Built when BGT60_SENSE_ALGO == BGT60_SENSE_SENSE in sysconf.h and neither
 * the base nor the XENSIV test mode is selected. The STM owns one sensor
 * descriptor, one system-lifetime task, a binary interrupt semaphore and
 * the ADC and DSP buffers. It resets and configures the sensor, disables
 * LFSR data-test mode and starts autonomous frame acquisition. Each accepted
 * FIFO block is processed by the common Q15 DSP pipeline before IRQ rearm.
 * No application sample or range-profile callback is provided in this mode.
 * A FIFO interrupt timeout or LL error triggers hardware-reset recovery
 * after the configured delay. The "bgts" command reports cumulative STM,
 * SPI, LL and GSR0 diagnostics since MCU boot.
 *
 * @section bgt60_sense_board Board configuration (board.h)
 * - BGT60UTR_SPI_BUS_ID, BGT60UTR_SPI_CSEL_NUM: SPI HAL bus and CS identifiers.
 * - BGT60UTR_CS_CONT_ID, BGT60UTR_CS_PIN_ID: CS controller index and pin mask.
 * - BGT60UTR_RST_CONT_ID, BGT60UTR_RST_PIN_ID: reset controller index and pin mask.
 * - BGT60UTR_IRQ_CONT_ID, BGT60UTR_IRQ_PIN_ID: IRQ controller index and pin mask.
 *
 * @section bgt60_sense_config Build configuration (sysconf.h)
 * - BGT60_SENSE_ALGO, BGT60_SENSE_SENSE and BGT60UTR_SENSOR_MODE: mode selection.
 *   Select Sense and disable both sensor test modes.
 * - BGT60_SENSE_TASK_STACK_SIZE, BGT60_SENSE_TASK_PRIO: FreeRTOS task stack
 *   depth in StackType_t units and priority.
 * - BGT60UTR_SPI_SCK_HZ: positive requested SPI clock below 25 MHz.
 * - BGT60UTR_SPI_DLY_BCT_NS, BGT60UTR_SPI_DLY_BCS_NS: SPI timing in ns;
 *   CS-to-clock delay must be at least 9 ns.
 * - BGT60_SENSE_RESET_STM_TMO_MS: required positive recovery delay in ms,
 *   independent of the test STM configuration.
 * - BGT60_SENSE_FIFO_INTR_TMO_MS: optional positive FIFO interrupt timeout
 *   in ms (default 200).
 * - BGT60_SENSE_PROFILE_512: optional profile selector, 1 (default) for
 *   512 samples/chirp and 8 chirps/frame, or 0 for 256 samples/chirp and
 *   4 chirps/frame. Both profiles use one RX channel.
 * - BGT60_SENSE_MIN_RANGE_M, BGT60_SENSE_MAX_RANGE_M: nominal ROI in meters;
 *   use finite nonnegative bounds within the selected profile with min < max.
 *   Range-bin calibration has not yet been verified.
 *
 * The STM uses mode 0, 8-bit units, standard MISO, held CS, polling for
 * register access and DMA for FIFO bursts. IRQ is high-level triggered.
 * The board must provide SPI pinmux, idle-high CS and an output reset pin.
 * HAL SPI/GPIO backends and shared-bus arbitration must be available. The IRQ
 * priority must permit FreeRTOS FromISR API calls. The target tick conversion
 * must satisfy the minimum-delay contract. See README.md for limitations.
 */

/**
 * @brief Initialize and start the base BGT60UTR11 acquisition task.
 *
 * Initializes one SPI HAL device, creates the FIFO semaphore, registers the
 * diagnostic command, allocates the DSP buffers and creates the task. Does
 * not wait for sensor initialization or the first frame.
 *
 * @pre Call once at startup outside ISR context with Sense mode selected,
 *      after board, HAL and system-service initialization. The STM must
 *      have exclusive access to the sensor and its platform buffers.
 * @note All resources have system lifetime; recovery does not reallocate
 *       them. Allocation and DSP initialization failures are fatal.
 * @note Implemented only when Sense mode is selected and tests are disabled.
 */
void init_bgt60_sense(void);

#endif
