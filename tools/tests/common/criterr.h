/**
 * criterr.h - native numerical test declarations only
 */
#ifndef TEST_CRITERR_H
#define TEST_CRITERR_H

enum crit_err { UNEXP_PROG_STATE, TASK_STACK_OVERFLOW, MALLOC_ERROR, BAD_PARAMETER };

/**
 * crit_err_exit
 */
_Noreturn void crit_err_exit(enum crit_err err);

#endif
