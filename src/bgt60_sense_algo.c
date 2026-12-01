/*
 * bgt60_sense_algo.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && defined(BGT60_SENSE_SENSE) && BGT60_SENSE_ALGO == BGT60_SENSE_SENSE

#include "bgt60_sense_algo.h"

/**
 * bgt60_sense_algo_init
 */
void bgt60_sense_algo_init(const struct bgt60_sense_geometry *geometry)
{
	(void) geometry;
}

/**
 * bgt60_sense_algo_process
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame)
{
	(void) frame;
}

/**
 * bgt60_sense_algo_gap
 */
void bgt60_sense_algo_gap(enum bgt60_sense_gap_reason reason)
{
	(void) reason;
}

#endif
