/**
 * FreeRTOS.h - native numerical test declarations only
 */
#ifndef TEST_FREERTOS_H
#define TEST_FREERTOS_H

#include <stddef.h>
#include <stdint.h>

typedef uint32_t TickType_t;

/**
 * pvPortMalloc
 */
void *pvPortMalloc(size_t n);

#endif
