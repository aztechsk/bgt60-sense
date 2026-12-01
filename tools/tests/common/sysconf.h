/**
 * sysconf.h - native numerical tests only
 */
#ifndef TEST_SYSCONF_H
#define TEST_SYSCONF_H

#define BGT60_SENSE_OFF 0
#define BGT60_SENSE_SENSE 1
#define BGT60_SENSE_DISTANCE 2
#define BGT60_SENSE_ENERGY 3
#define BGT60_SENSE_SPACE 4
#ifndef BGT60_SENSE_ALGO
#define BGT60_SENSE_ALGO BGT60_SENSE_DISTANCE
#endif
#define BGT60_SENSE_PROFILE "test-profile.h"
#define BGT60_SENSE_MIN_RANGE_M 0.30F
#define BGT60_SENSE_MAX_RANGE_M 1.70F
#define BGT60_SENSE_RESET_STM_TMO_MS 1000U

#endif
