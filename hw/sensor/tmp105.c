/*
 * Texas Instruments TMP105/TMP75/TMP175/LM75B temperature sensor.
 *
 * Copyright (C) 2008 Nokia Corporation
 * Written by Andrzej Zaborowski <andrew@openedhand.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 or
 * (at your option) version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, see <http://www.gnu.org/licenses/>.
 *
 * Limitations:
 * - The SMBus Alert Response Address protocol and the general-call commands
 *   are not implemented.
 * - The over-limit comparison uses the full 8.8 fixed-point temperature and a
 *   ">=" boundary for every variant. The LM75B's 9-bit comparison quantisation
 *   and strict-exceed boundary are therefore only approximated.
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "qom/object.h"
#include "hw/sensor/tmp105.h"
#include "hw/sensor/tmp105_regs.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "trace.h"

OBJECT_DECLARE_TYPE(TMP105State, TMP105Class, TMP105)

struct TMP105State {
    /*< private >*/
    I2CSlave parent_obj;
    /*< public >*/

    uint8_t len;
    uint8_t buf[2];
    qemu_irq pin;

    uint8_t pointer;
    uint8_t config;
    /* Simulated temperature, set through the "temperature" property */
    int16_t temperature;
    /* Temperature register: the result of the last conversion */
    int16_t temp_reg;
    int16_t limit[2];
    uint8_t faults;
    uint8_t fault_count;
    uint8_t alarm;
    /*
     * The TMP105 initially looks for a temperature rising above T_high;
     * once this is detected, the condition it looks for next is the
     * temperature falling below T_low. This flag is false when initially
     * looking for T_high, true when looking for T_low.
     */
    bool detect_falling;
    /*
     * Set by reset on models with @power_up_temp_invalid: the next read of
     * the temperature register returns 8000h instead of the temperature.
     */
    bool temp_unread;
    /* Migration only: the temp-reg subsection was received */
    bool temp_reg_loaded;

    /* Test hooks (test infrastructure, lm75b only): see lm75b_test_*() */
    bool test_hooks;
    bool nack_armed;
    bool in_transaction;
    uint32_t transaction_count;
    uint32_t event_count;
    uint16_t event_log[LM75B_EVENT_LOG_LEN];
};

/*
 * Per-device-model parameters. The TMP105, TMP75, TMP175 and LM75B share the
 * same register map and control semantics; they differ only in a handful of
 * details captured here.
 *
 * @faultq: fault-queue length table selected by Config bits
 * @config_wmask: writable Config bits. The LM75B has no resolution (R1:R0) or
 * one-shot (OS) bits.
 * @fixed_res: converter resolution field pinned by the device, or -1 when it is
 * software-selectable.
 * @limit_lsb_mask: low-byte mask applied to the T_LOW/T_HIGH limit registers.
 * @power_up_temp_invalid: the first read of the temperature register after
 * reset returns 8000h; later reads return the temperature.
 * @shutdown_holds_temp: no conversion takes place in shutdown, so the
 * temperature register keeps its value until shutdown is left.
 */
struct TMP105Class {
    I2CSlaveClass parent_class;
    const uint8_t *faultq;
    uint8_t config_wmask;
    int8_t fixed_res;
    uint8_t limit_lsb_mask;
    bool tm_change_clears_alert;
    bool power_up_temp_invalid;
    bool shutdown_holds_temp;
};

FIELD(CONFIG, SHUTDOWN_MODE,        0, 1)
FIELD(CONFIG, THERMOSTAT_MODE,      1, 1)
FIELD(CONFIG, POLARITY,             2, 1)
FIELD(CONFIG, FAULT_QUEUE,          3, 2)
FIELD(CONFIG, CONVERTER_RESOLUTION, 5, 2)
FIELD(CONFIG, ONE_SHOT,             7, 1)

static void tmp105_interrupt_update(TMP105State *s)
{
    qemu_set_irq(s->pin, s->alarm ^ FIELD_EX8(~s->config, CONFIG, POLARITY));
}

/*
 * Copy the simulated temperature into the temperature register, as a
 * completed conversion does.
 */
static void tmp105_convert(TMP105State *s, bool one_shot)
{
    const TMP105Class *tc = TMP105_GET_CLASS(s);

    if (tc->shutdown_holds_temp &&
        FIELD_EX8(s->config, CONFIG, SHUTDOWN_MODE) && !one_shot) {
        return;
    }
    s->temp_reg = s->temperature;
}

static void tmp105_alarm_update(TMP105State *s, bool one_shot)
{
    bool fault;

    if (FIELD_EX8(s->config, CONFIG, SHUTDOWN_MODE) && !one_shot) {
        return;
    }

    /*
     * A fault is a conversion that lies outside the limit currently being
     * watched: above T_high while looking for the alarm to trip, below T_low
     * afterwards.
     */
    if (s->detect_falling) {
        fault = s->temperature < s->limit[0];
    } else {
        fault = s->temperature >= s->limit[1];
    }

    if (!fault) {
        s->fault_count = 0;
    } else if (++s->fault_count >= s->faults) {
        s->fault_count = 0;
        if (s->detect_falling) {
            /*
             * Temperature fell back below T_low. In comparator mode (TM == 0)
             * the alarm is released; in interrupt mode (TM == 1) it is
             * asserted again and the guest is expected to clear it by reading
             * a register.
             */
            s->alarm = FIELD_EX8(s->config, CONFIG, THERMOSTAT_MODE);
            s->detect_falling = false;
        } else {
            /* Temperature rose to or above T_high: assert the alarm. */
            s->alarm = 1;
            s->detect_falling = true;
        }
    }

    tmp105_interrupt_update(s);
}

static void tmp105_get_temperature(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    TMP105State *s = TMP105(obj);
    int64_t value = s->temperature * 1000 / 256;

    visit_type_int(v, name, &value, errp);
}

static void tmp105_update_temperature(TMP105State *s, int16_t temperature)
{
    s->temperature = temperature;

    tmp105_convert(s, false);
    tmp105_alarm_update(s, false);
}

/*
 * Units are 0.001 centigrades relative to 0 C.  s->temperature is 8.8
 * fixed point, so units are 1/256 centigrades.  A simple ratio will do.
 */
static void tmp105_set_temperature(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    TMP105State *s = TMP105(obj);
    int64_t temp;

    if (!visit_type_int(v, name, &temp, errp)) {
        return;
    }
    if (temp >= 128000 || temp < -128000) {
        error_setg(errp, "value %" PRId64 ".%03" PRIu64 " C is out of range",
                   temp / 1000, temp % 1000);
        return;
    }

    tmp105_update_temperature(s, (int16_t) (temp * 256 / 1000));
}

/*
 * Test hooks (test infrastructure, not hardware behaviour).
 *
 * They are reached through the lm75b-testctl device and are active only on
 * an lm75b created with test-hooks=on. Otherwise every request is refused
 * and the model behaves exactly as without hooks.
 */

/*
 * Strict counterpart of the "temperature" property: only temperatures the
 * LM75B can report (-55 to +125 C in 0.125 C steps) are accepted; any other
 * value is refused and the previous temperature is kept.
 */
LM75BTestStatus lm75b_test_set_temperature(DeviceState *dev,
                                           int64_t millicelsius)
{
    TMP105State *s = TMP105(dev);

    if (!s->test_hooks) {
        return LM75B_TEST_REFUSED;
    }
    if (millicelsius < LM75B_TEST_TEMP_MIN ||
        millicelsius > LM75B_TEST_TEMP_MAX ||
        millicelsius % LM75B_TEST_TEMP_STEP) {
        return LM75B_TEST_INVALID;
    }

    trace_tmp105_test_set_temperature(s->parent_obj.address, millicelsius);
    tmp105_update_temperature(s, (int16_t) (millicelsius * 256 / 1000));
    return LM75B_TEST_OK;
}

/* Do not acknowledge the next address phase addressed to the sensor. */
LM75BTestStatus lm75b_test_arm_nack(DeviceState *dev)
{
    TMP105State *s = TMP105(dev);

    if (!s->test_hooks) {
        return LM75B_TEST_REFUSED;
    }

    s->nack_armed = true;
    return LM75B_TEST_OK;
}

/* Clear the completed-transaction counter and the event log. */
LM75BTestStatus lm75b_test_clear_log(DeviceState *dev)
{
    TMP105State *s = TMP105(dev);

    if (!s->test_hooks) {
        return LM75B_TEST_REFUSED;
    }

    s->transaction_count = 0;
    s->event_count = 0;
    return LM75B_TEST_OK;
}

LM75BTestStatus lm75b_test_get_transaction_count(DeviceState *dev,
                                                 uint32_t *count)
{
    TMP105State *s = TMP105(dev);

    if (!s->test_hooks) {
        *count = 0;
        return LM75B_TEST_REFUSED;
    }

    *count = s->transaction_count;
    return LM75B_TEST_OK;
}

LM75BTestStatus lm75b_test_get_event_count(DeviceState *dev, uint32_t *count)
{
    TMP105State *s = TMP105(dev);

    if (!s->test_hooks) {
        *count = 0;
        return LM75B_TEST_REFUSED;
    }

    *count = s->event_count;
    return LM75B_TEST_OK;
}

LM75BTestStatus lm75b_test_get_event(DeviceState *dev, uint32_t index,
                                     uint16_t *event)
{
    TMP105State *s = TMP105(dev);

    *event = 0;
    if (!s->test_hooks) {
        return LM75B_TEST_REFUSED;
    }
    if (index >= MIN(s->event_count, LM75B_EVENT_LOG_LEN)) {
        return LM75B_TEST_INVALID;
    }

    *event = s->event_log[index];
    return LM75B_TEST_OK;
}

static void tmp105_test_log(TMP105State *s, uint8_t type, uint8_t data)
{
    if (s->event_count < LM75B_EVENT_LOG_LEN) {
        s->event_log[s->event_count] = (type << 8) | data;
    }
    if (s->event_count < UINT32_MAX) {
        s->event_count++;
    }
}

/*
 * Observe a bus event on a sensor with test hooks enabled. Returns true when
 * the address phase must not be acknowledged.
 *
 * A transaction runs from the first acknowledged START to the FINISH (STOP);
 * a repeated START belongs to it. Its first START clears the event log, and
 * its FINISH counts it as completed. A NACKed address phase is not logged; if
 * it was the first one, the transaction never started and the FINISH that
 * follows it is ignored.
 */
static bool tmp105_test_event(TMP105State *s, enum i2c_event event)
{
    uint8_t address_byte = s->parent_obj.address << 1;

    switch (event) {
    case I2C_START_SEND:
    case I2C_START_RECV:
        if (s->nack_armed) {
            s->nack_armed = false;
            trace_tmp105_test_nack(s->parent_obj.address);
            return true;
        }
        if (!s->in_transaction) {
            s->in_transaction = true;
            s->event_count = 0;
        }
        if (event == I2C_START_RECV) {
            tmp105_test_log(s, LM75B_EVENT_START_RECV, address_byte | 1);
        } else {
            tmp105_test_log(s, LM75B_EVENT_START_SEND, address_byte);
        }
        break;
    case I2C_FINISH:
        if (s->in_transaction) {
            tmp105_test_log(s, LM75B_EVENT_FINISH, 0);
            s->in_transaction = false;
            s->transaction_count++;
        }
        break;
    default:
        /* The master's NACK of the last byte read is not recorded. */
        break;
    }
    return false;
}

static void tmp105_read(TMP105State *s)
{
    const TMP105Class *tc = TMP105_GET_CLASS(s);
    int res;

    s->len = 0;

    if (FIELD_EX8(s->config, CONFIG, THERMOSTAT_MODE)) {
        s->alarm = 0;
        tmp105_interrupt_update(s);
    }

    switch (s->pointer & 3) {
    case TMP105_REG_TEMPERATURE:
        if (s->temp_unread) {
            s->temp_unread = false;
            s->buf[s->len++] = 0x80;
            s->buf[s->len++] = 0x00;
            break;
        }
        res = tc->fixed_res >= 0 ? tc->fixed_res :
              FIELD_EX8(s->config, CONFIG, CONVERTER_RESOLUTION);
        s->buf[s->len++] = (((uint16_t) s->temp_reg) >> 8);
        s->buf[s->len++] = (((uint16_t) s->temp_reg) >> 0) &
                (0xf0 << (3 - res));
        break;

    case TMP105_REG_CONFIG:
        s->buf[s->len++] = s->config;
        break;

    case TMP105_REG_T_LOW:
        s->buf[s->len++] = ((uint16_t) s->limit[0]) >> 8;
        s->buf[s->len++] = ((uint16_t) s->limit[0]) >> 0;
        break;

    case TMP105_REG_T_HIGH:
        s->buf[s->len++] = ((uint16_t) s->limit[1]) >> 8;
        s->buf[s->len++] = ((uint16_t) s->limit[1]) >> 0;
        break;
    }

    trace_tmp105_read(s->parent_obj.address, s->pointer);
}

static void tmp105_write(TMP105State *s)
{
    const TMP105Class *tc = TMP105_GET_CLASS(s);
    uint8_t config, one_shot;
    bool waking;

    trace_tmp105_write(s->parent_obj.address, s->pointer);

    switch (s->pointer & 3) {
    case TMP105_REG_TEMPERATURE:
        break;

    case TMP105_REG_CONFIG:
        config = s->buf[0] & tc->config_wmask;
        if (FIELD_EX8(config & ~s->config, CONFIG, SHUTDOWN_MODE)) {
            trace_tmp105_write_shutdown(s->parent_obj.address);
            if (FIELD_EX8(config, CONFIG, THERMOSTAT_MODE)) {
                s->alarm = 0;
            }
        }
        if (tc->tm_change_clears_alert &&
            FIELD_EX8(config ^ s->config, CONFIG, THERMOSTAT_MODE)) {
            s->alarm = 0;
            s->fault_count = 0;
            s->detect_falling = false;
        }
        waking = FIELD_EX8(s->config & ~config, CONFIG, SHUTDOWN_MODE);
        one_shot = FIELD_EX8(config, CONFIG, ONE_SHOT);
        s->config = FIELD_DP8(config, CONFIG, ONE_SHOT, 0);
        s->faults = tc->faultq[FIELD_EX8(s->config, CONFIG, FAULT_QUEUE)];
        if (one_shot && FIELD_EX8(s->config, CONFIG, SHUTDOWN_MODE)) {
            tmp105_convert(s, true);
            tmp105_alarm_update(s, true);
        } else if (waking) {
            tmp105_convert(s, false);
            tmp105_alarm_update(s, false);
        } else {
            tmp105_interrupt_update(s);
        }
        break;

    case TMP105_REG_T_LOW:
    case TMP105_REG_T_HIGH:
        if (s->len >= 3) {
            s->limit[s->pointer & 1] = (int16_t)
                    ((((uint16_t) s->buf[0]) << 8) |
                     (s->buf[1] & tc->limit_lsb_mask));
        }
        tmp105_interrupt_update(s);
        break;
    }
}

static uint8_t tmp105_rx(I2CSlave *i2c)
{
    TMP105State *s = TMP105(i2c);
    uint8_t data;

    if (s->len < 2) {
        data = s->buf[s->len++];
    } else {
        data = 0xff;
    }

    if (s->test_hooks) {
        tmp105_test_log(s, LM75B_EVENT_SLAVE_DATA, data);
    }
    return data;
}

static int tmp105_tx(I2CSlave *i2c, uint8_t data)
{
    TMP105State *s = TMP105(i2c);

    if (s->test_hooks) {
        tmp105_test_log(s, LM75B_EVENT_MASTER_DATA, data);
    }

    if (s->len == 0) {
        s->pointer = data;
        s->len++;
    } else {
        if (s->len <= 2) {
            s->buf[s->len - 1] = data;
        }
        s->len++;
        tmp105_write(s);
    }

    return 0;
}

static int tmp105_event(I2CSlave *i2c, enum i2c_event event)
{
    TMP105State *s = TMP105(i2c);

    if (s->test_hooks && tmp105_test_event(s, event)) {
        return -1;
    }

    if (event == I2C_START_RECV) {
        tmp105_read(s);
    }

    s->len = 0;
    return 0;
}

static int tmp105_pre_load(void *opaque)
{
    TMP105State *s = opaque;

    /*
     * Without the temp-unread subsection, the source had already read Temp
     * (or predates the flag): later reads return the temperature.
     */
    s->temp_unread = false;
    s->temp_reg_loaded = false;
    return 0;
}

static int tmp105_post_load(void *opaque, int version_id)
{
    TMP105State *s = opaque;
    const TMP105Class *tc = TMP105_GET_CLASS(s);

    s->faults = tc->faultq[FIELD_EX8(s->config, CONFIG, FAULT_QUEUE)];
    if (!s->temp_reg_loaded) {
        s->temp_reg = s->temperature;
    }

    tmp105_interrupt_update(s);
    return 0;
}

static bool detect_falling_needed(void *opaque)
{
    TMP105State *s = opaque;

    /*
     * We only need to migrate the detect_falling bool if it's set;
     * for migration from older machines we assume that it is false
     * (ie temperature is not out of range).
     */
    return s->detect_falling;
}

static bool fault_count_needed(void *opaque)
{
    const TMP105State *s = opaque;

    return s->fault_count != 0;
}

static const VMStateDescription vmstate_tmp105_detect_falling = {
    .name = "TMP105/detect-falling",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = detect_falling_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(detect_falling, TMP105State),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_tmp105_fault_count = {
    .name = "TMP105/fault-count",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = fault_count_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(fault_count, TMP105State),
        VMSTATE_END_OF_LIST()
    }
};

static bool temp_unread_needed(void *opaque)
{
    const TMP105State *s = opaque;

    return s->temp_unread;
}

static const VMStateDescription vmstate_tmp105_temp_unread = {
    .name = "TMP105/temp-unread",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = temp_unread_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(temp_unread, TMP105State),
        VMSTATE_END_OF_LIST()
    }
};

static bool temp_reg_needed(void *opaque)
{
    const TMP105State *s = opaque;

    /* Without the subsection, the register holds the simulated temperature */
    return s->temp_reg != s->temperature;
}

static int temp_reg_post_load(void *opaque, int version_id)
{
    TMP105State *s = opaque;

    s->temp_reg_loaded = true;
    return 0;
}

static const VMStateDescription vmstate_tmp105_temp_reg = {
    .name = "TMP105/temp-reg",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = temp_reg_needed,
    .post_load = temp_reg_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_INT16(temp_reg, TMP105State),
        VMSTATE_END_OF_LIST()
    }
};

static bool test_hooks_needed(void *opaque)
{
    const TMP105State *s = opaque;

    return s->test_hooks;
}

static const VMStateDescription vmstate_tmp105_test_hooks = {
    .name = "TMP105/test-hooks",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = test_hooks_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(nack_armed, TMP105State),
        VMSTATE_BOOL(in_transaction, TMP105State),
        VMSTATE_UINT32(transaction_count, TMP105State),
        VMSTATE_UINT32(event_count, TMP105State),
        VMSTATE_UINT16_ARRAY(event_log, TMP105State, LM75B_EVENT_LOG_LEN),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_tmp105 = {
    .name = "TMP105",
    .version_id = 0,
    .minimum_version_id = 0,
    .pre_load = tmp105_pre_load,
    .post_load = tmp105_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(len, TMP105State),
        VMSTATE_UINT8_ARRAY(buf, TMP105State, 2),
        VMSTATE_UINT8(pointer, TMP105State),
        VMSTATE_UINT8(config, TMP105State),
        VMSTATE_INT16(temperature, TMP105State),
        VMSTATE_INT16_ARRAY(limit, TMP105State, 2),
        VMSTATE_UINT8(alarm, TMP105State),
        VMSTATE_I2C_SLAVE(parent_obj, TMP105State),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_tmp105_detect_falling,
        &vmstate_tmp105_fault_count,
        &vmstate_tmp105_temp_unread,
        &vmstate_tmp105_temp_reg,
        &vmstate_tmp105_test_hooks,
        NULL
    }
};

static void tmp105_reset_hold(Object *obj, ResetType type)
{
    TMP105State *s = TMP105(obj);
    const TMP105Class *tc = TMP105_GET_CLASS(s);

    s->temperature = 0;
    s->temp_reg = 0;
    s->pointer = 0;
    s->config = 0;
    s->faults = tc->faultq[FIELD_EX8(s->config, CONFIG, FAULT_QUEUE)];
    s->fault_count = 0;
    s->alarm = 0;
    s->detect_falling = false;
    s->temp_unread = tc->power_up_temp_invalid;
    s->nack_armed = false;
    s->in_transaction = false;
    s->transaction_count = 0;
    s->event_count = 0;
    memset(s->event_log, 0, sizeof(s->event_log));

    s->limit[0] = 0x4b00; /* T_LOW, 75 degrees C */
    s->limit[1] = 0x5000; /* T_HIGH, 80 degrees C */

    tmp105_interrupt_update(s);
}

static void tmp105_realize(DeviceState *dev, Error **errp)
{
    I2CSlave *i2c = I2C_SLAVE(dev);
    TMP105State *s = TMP105(i2c);

    qdev_init_gpio_out(&i2c->qdev, &s->pin, 1);
}

static void tmp105_initfn(Object *obj)
{
    object_property_add(obj, "temperature", "int", &int_type_info,
                        tmp105_get_temperature,
                        tmp105_set_temperature, NULL, NULL);
    object_property_set_description(obj, "temperature",
                                    "Temperature, in millidegrees Celsius");
}

/*
 * Fault-queue length selected by Config F1:F0. Row 0 (1/2/4/6) is used by the
 * TMP105, TMP175 and LM75B; row 1 (1/2/3/4) by the TMP75.
 */
static const uint8_t tmp105_faultq[][4] = {
    { 1, 2, 4, 6 },
    { 1, 2, 3, 4 },
};

/* The F1:F0 field must never index past a fault-queue table row. */
QEMU_BUILD_BUG_ON((1 << R_CONFIG_FAULT_QUEUE_LENGTH) - 1 >=
                  ARRAY_SIZE(tmp105_faultq[0]));

static void tmp105_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    TMP105Class *tc = TMP105_CLASS(klass);

    dc->realize = tmp105_realize;
    k->event = tmp105_event;
    k->recv = tmp105_rx;
    k->send = tmp105_tx;
    rc->phases.hold = tmp105_reset_hold;
    dc->vmsd = &vmstate_tmp105;

    tc->faultq = tmp105_faultq[0];
    tc->config_wmask = 0xff;
    tc->fixed_res = -1;
    tc->limit_lsb_mask = 0xf0;
    tc->tm_change_clears_alert = false;
    tc->power_up_temp_invalid = false;
    tc->shutdown_holds_temp = false;
}

static void tmp175_class_init(ObjectClass *klass, const void *data)
{
    TMP105Class *tc = TMP105_CLASS(klass);

    tc->faultq = tmp105_faultq[0];
    tc->config_wmask = 0xff;
    tc->fixed_res = -1;
    tc->limit_lsb_mask = 0xf0;
    tc->tm_change_clears_alert = false;
    tc->power_up_temp_invalid = false;
    tc->shutdown_holds_temp = false;
}

static void tmp75_class_init(ObjectClass *klass, const void *data)
{
    TMP105Class *tc = TMP105_CLASS(klass);

    tc->faultq = tmp105_faultq[1];
    tc->config_wmask = 0xff;
    tc->fixed_res = -1;
    tc->limit_lsb_mask = 0xf0;
    tc->tm_change_clears_alert = true;
    tc->power_up_temp_invalid = false;
    tc->shutdown_holds_temp = false;
}

static const Property lm75b_properties[] = {
    DEFINE_PROP_BOOL("test-hooks", TMP105State, test_hooks, false),
};

static void lm75b_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    TMP105Class *tc = TMP105_CLASS(klass);

    device_class_set_props(dc, lm75b_properties);

    tc->faultq = tmp105_faultq[0];
    tc->config_wmask = 0x1f;
    tc->fixed_res = 2;
    tc->limit_lsb_mask = 0x80;
    tc->tm_change_clears_alert = false;
    tc->power_up_temp_invalid = true;
    tc->shutdown_holds_temp = true;
}

static const TypeInfo tmp105_types[] = {
    {
        .name          = TYPE_TMP105,
        .parent        = TYPE_I2C_SLAVE,
        .instance_size = sizeof(TMP105State),
        .class_size    = sizeof(TMP105Class),
        .instance_init = tmp105_initfn,
        .class_init    = tmp105_class_init,
    },
    {
        .name          = TYPE_TMP175,
        .parent        = TYPE_TMP105,
        .class_init    = tmp175_class_init,
    },
    {
        .name          = TYPE_TMP75,
        .parent        = TYPE_TMP105,
        .class_init    = tmp75_class_init,
    },
    {
        .name          = TYPE_LM75B,
        .parent        = TYPE_TMP105,
        .class_init    = lm75b_class_init,
    },
};

DEFINE_TYPES(tmp105_types)
