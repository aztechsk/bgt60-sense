/**
 * bgt60_sense_config.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_CONFIG_H
#define BGT60_SENSE_CONFIG_H

#include "bgt60_sense.h"

#ifdef BGT60_SENSE_ALGO
#if BGT60_SENSE_OFF != 0 || \
	BGT60_SENSE_SENSE != 1 || \
	BGT60_SENSE_DISTANCE != 2 || \
	BGT60_SENSE_ENERGY != 3 || \
	BGT60_SENSE_SPACE != 4
#error "Invalid BGT60_SENSE algorithm identifiers"
#endif
#endif

#if defined(BGT60_SENSE_ALGO) && \
	!(defined(BGT60UTR_SENSOR_MODE) && defined(BGT60UTR_XENSIV_TEST_MODE) && \
	BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE) && \
	!(defined(BGT60UTR_SENSOR_MODE) && defined(BGT60UTR_BASE_TEST_MODE) && \
	BGT60UTR_SENSOR_MODE == BGT60UTR_BASE_TEST_MODE)
#define BGT60_SENSE_ACTIVE 1
#else
#define BGT60_SENSE_ACTIVE 0
#endif

#if BGT60_SENSE_ACTIVE == 1 && \
	!(defined(BGT60_SENSE_OFF) && BGT60_SENSE_ALGO == BGT60_SENSE_OFF) && \
	!(defined(BGT60_SENSE_SENSE) && BGT60_SENSE_ALGO == BGT60_SENSE_SENSE) && \
	!(defined(BGT60_SENSE_DISTANCE) && BGT60_SENSE_ALGO == BGT60_SENSE_DISTANCE) && \
	!(defined(BGT60_SENSE_ENERGY) && BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY) && \
	!(defined(BGT60_SENSE_SPACE) && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE)
#error "Unsupported BGT60_SENSE_ALGO: select OFF, SENSE, DISTANCE, ENERGY or SPACE"
#endif

#if BGT60_SENSE_ACTIVE == 1 && \
	((defined(BGT60_SENSE_SENSE) && BGT60_SENSE_ALGO == BGT60_SENSE_SENSE) || \
	(defined(BGT60_SENSE_DISTANCE) && BGT60_SENSE_ALGO == BGT60_SENSE_DISTANCE) || \
	(defined(BGT60_SENSE_ENERGY) && BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY) || \
	(defined(BGT60_SENSE_SPACE) && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE))
#define BGT60_SENSE_COMMON 1
#else
#define BGT60_SENSE_COMMON 0
#endif

#if BGT60_SENSE_COMMON == 1

#include <stdint.h>

#if BGT60_SENSE_REPORT_TEXT_FN != 0 && BGT60_SENSE_REPORT_TEXT_FN != 1
#error "BGT60_SENSE_REPORT_TEXT_FN must be 0 or 1"
#endif
#if BGT60_SENSE_REPORT_BIN_FN != 0 && BGT60_SENSE_REPORT_BIN_FN != 1
#error "BGT60_SENSE_REPORT_BIN_FN must be 0 or 1"
#endif

#if BGT60_SENSE_ALGO == BGT60_SENSE_SENSE
#if BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1
#error "SENSE mode does not support algorithm reports"
#endif
#endif

#if BGT60_SENSE_LOG != 0 && BGT60_SENSE_LOG != 1
#error "BGT60_SENSE_LOG must be 0 or 1"
#endif
#if BGT60_SENSE_LOG == 1
#if BGT60_SENSE_REPORT_TEXT_FN != 1
#error "BGT60_SENSE_LOG requires BGT60_SENSE_REPORT_TEXT_FN=1"
#endif
#if !defined(BGT60_SENSE_LOG_TASK_PRIO) || !defined(BGT60_SENSE_LOG_TASK_STACK_SIZE)
#error "Define BGT60_SENSE_LOG_TASK_PRIO and BGT60_SENSE_LOG_TASK_STACK_SIZE"
#endif
#endif

#ifndef BGT60_SENSE_DIAG
#define BGT60_SENSE_DIAG 0
#endif
#if BGT60_SENSE_DIAG != 0 && BGT60_SENSE_DIAG != 1
#error "BGT60_SENSE_DIAG must be 0 or 1"
#endif
#ifndef BGT60_SENSE_DIAG_ROW_DELAY_MS
#define BGT60_SENSE_DIAG_ROW_DELAY_MS 10U
#endif
#if BGT60_SENSE_DIAG == 1 && BGT60_SENSE_DIAG_ROW_DELAY_MS <= 0
#error "BGT60_SENSE_DIAG_ROW_DELAY_MS must be positive"
#endif

#if defined(BGT60_SENSE_PROFILE_512) || defined(BGT60_SENSE_LAB_ENABLE) || defined(BGT60_SENSE_LAB_HEADER)
#error "Replace the old RF profile selectors with BGT60_SENSE_PROFILE"
#endif
#ifndef BGT60_SENSE_PROFILE
#error "BGT60_SENSE_PROFILE must select a generated profile header in sysconf.h"
#endif
#include BGT60_SENSE_PROFILE
#ifndef BGT60_SENSE_RF_READBACK
#define BGT60_SENSE_RF_READBACK 1
#endif
#if BGT60_SENSE_RF_READBACK != 0 && BGT60_SENSE_RF_READBACK != 1
#error "BGT60_SENSE_RF_READBACK must be 0 or 1"
#endif

#ifndef BGT60_SENSE_DSP_MOMENTS
#define BGT60_SENSE_DSP_MOMENTS 0
#endif
#if BGT60_SENSE_DSP_MOMENTS != 0 && BGT60_SENSE_DSP_MOMENTS != 1
#error "BGT60_SENSE_DSP_MOMENTS must be 0 or 1"
#endif

#if BGT60_SENSE_ALGO == BGT60_SENSE_ENERGY && BGT60_SENSE_DSP_MOMENTS != 1
#error "ENERGY requires BGT60_SENSE_DSP_MOMENTS=1"
#endif
#if BGT60_SENSE_ALGO == BGT60_SENSE_SPACE && BGT60_SENSE_DSP_MOMENTS != 1
#error "SPACE requires BGT60_SENSE_DSP_MOMENTS=1"
#endif

#if BGT60_SENSE_ALGO == BGT60_SENSE_SPACE
#ifndef BGT60_SENSE_SPACE_ZONES
#define BGT60_SENSE_SPACE_ZONES 3U
#endif
#if BGT60_SENSE_SPACE_ZONES < 1 || BGT60_SENSE_SPACE_ZONES > 8
#error "BGT60_SENSE_SPACE_ZONES must be 1..8"
#endif
#if BGT60_SENSE_SPACE_ZONES == 1 && defined(BGT60_SENSE_SPACE_ZONE_CUTS_M)
#error "Omit BGT60_SENSE_SPACE_ZONE_CUTS_M for one zone"
#endif
#endif

#define NUM_SAMPLES_PER_FRAME BGT60_RF_SAMPLES_PER_FRAME
#define FFT_SAMPLES BGT60_RF_FFT_SAMPLES
#define NUM_CHIRPS BGT60_RF_NUM_CHIRPS

#if BGT60_RF_NUM_RX != 1 || BGT60_RF_NUM_TX != 1
#error "BGT60 SENSE requires one RX antenna (ADC1) and one TX antenna"
#elif NUM_CHIRPS <= 0 || FFT_SAMPLES <= 0
#error "BGT60 SENSE chirps per frame and samples per chirp must be positive"
#endif

#if FFT_SAMPLES != 256U && FFT_SAMPLES != 512U
#error "BGT60 SENSE requires a supported Q31 FFT length"
#endif
#if NUM_CHIRPS <= 0 || (NUM_CHIRPS & (NUM_CHIRPS - 1U)) != 0
#error "BGT60 SENSE requires a positive power-of-two chirp count"
#endif
#if BGT60_RF_CHIRP_SHIFT > 4U || NUM_CHIRPS != (1U << BGT60_RF_CHIRP_SHIFT)
#error "BGT60 SENSE chirp shift mismatch"
#endif

_Static_assert(NUM_SAMPLES_PER_FRAME == FFT_SAMPLES * NUM_CHIRPS * BGT60_RF_NUM_RX,
	"BGT60 SENSE sample count mismatch");
_Static_assert(BGT60_RF_FIFO_CREF + 1U == BGT60_RF_FIFO_WORDS, "BGT60 SENSE FIFO threshold mismatch");
_Static_assert(BGT60_RF_POWER_BINS == FFT_SAMPLES / 2U, "BGT60 SENSE power bin count mismatch");

/**
 * Keep the measurement timeout independent of the faster LFSR test.
 */
#ifndef BGT60_SENSE_FIFO_INTR_TMO_MS
#define BGT60_SENSE_FIFO_INTR_TMO_MS 200U
#endif
#ifndef BGT60_RF_IRQ_TIMEOUT_MS
#error "BGT60 SENSE profile is missing the required FIFO timeout"
#elif BGT60_SENSE_FIFO_INTR_TMO_MS < 200U || BGT60_SENSE_FIFO_INTR_TMO_MS < BGT60_RF_IRQ_TIMEOUT_MS
#error "BGT60 SENSE FIFO interrupt timeout is below the profile requirement"
#endif

#ifndef BGT60_SENSE_RESET_STM_TMO_MS
#error "BGT60_SENSE_RESET_STM_TMO_MS must be defined in sysconf.h"
#elif BGT60_SENSE_RESET_STM_TMO_MS <= 0
#error "BGT60_SENSE_RESET_STM_TMO_MS must be positive"
#endif

#endif

#endif
