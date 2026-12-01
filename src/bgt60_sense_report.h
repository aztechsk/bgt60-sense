/**
 * bgt60_sense_report.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60_SENSE_REPORT_H
#define BGT60_SENSE_REPORT_H

#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1

#include <gentyp.h>
#include <stdbool.h>

#if BGT60_SENSE_REPORT_TEXT_FN == 1 || BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_report_gap
 */
void bgt60_sense_report_gap(void);

/**
 * bgt60_sense_report_log_stats
 */
void bgt60_sense_report_log_stats(void);
#endif

#if BGT60_SENSE_REPORT_TEXT_FN == 1
/** Maximum formatted line storage, including newline and NUL. */
#define BGT60_SENSE_REPORT_TEXT_SIZE 100U
#if BGT60_SENSE_LOG == 1
/**
 * bgt60_sense_report_log_init
 *
 * Startup only, before acquisition task creation. Registers the logger client.
 */
void bgt60_sense_report_log_init(void);
#endif

/**
 * bgt60_sense_report_text_due
 *
 * Check registration and interval before formatting. Acquisition task only.
 */
bool bgt60_sense_report_text_due(void);

/**
 * bgt60_sense_report_text
 *
 * Call once after a successful text_due check; records the callback outcome.
 */
void bgt60_sense_report_text(const char *text);
#endif

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * bgt60_sense_report_bin_due
 *
 * Call only if a typed binary callback is registered. A true return starts an attempt.
 */
bool bgt60_sense_report_bin_due(void);

/**
 * bgt60_sense_report_bin_done
 *
 * Record the callback outcome exactly once after a true bin_due return.
 */
void bgt60_sense_report_bin_done(boolean_t accepted);
#endif

#endif

#endif
