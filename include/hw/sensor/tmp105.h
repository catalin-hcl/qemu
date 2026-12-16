/*
 * Texas Instruments TMP105/TMP75/TMP175/LM75B Temperature Sensor
 *
 * Browse the data sheet:
 *
 *    http://www.ti.com/lit/gpn/tmp105
 *
 * Copyright (C) 2012 Alex Horn <alex.horn@cs.ox.ac.uk>
 * Copyright (C) 2008-2012 Andrzej Zaborowski <balrogg@gmail.com>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or
 * later. See the COPYING file in the top-level directory.
 */
#ifndef HW_SENSOR_TMP105_H
#define HW_SENSOR_TMP105_H

/* TMP75, TMP175 and NXP LM75B are register-compatible with TMP105. */
#define TYPE_TMP105 "tmp105"
#define TYPE_TMP175 "tmp175"
#define TYPE_TMP75  "tmp75"
#define TYPE_LM75B  "lm75b"

/*
 * Test hooks of the lm75b model (test infrastructure, not hardware).
 *
 * They act only on an lm75b created with test-hooks=on; on any other
 * device every request returns LM75B_TEST_REFUSED and changes nothing.
 * The lm75b-testctl device exposes them to guest firmware.
 */
typedef enum LM75BTestStatus {
    LM75B_TEST_OK = 0,          /* request accepted */
    LM75B_TEST_REFUSED = 1,     /* test-hooks is off */
    LM75B_TEST_INVALID = 2,     /* invalid argument */
} LM75BTestStatus;

/* Temperatures accepted by lm75b_test_set_temperature(), in m-degrees C */
#define LM75B_TEST_TEMP_MIN     (-55000)
#define LM75B_TEST_TEMP_MAX     125000
#define LM75B_TEST_TEMP_STEP    125

LM75BTestStatus lm75b_test_set_temperature(DeviceState *dev,
                                           int64_t millicelsius);
LM75BTestStatus lm75b_test_arm_nack(DeviceState *dev);

#endif
