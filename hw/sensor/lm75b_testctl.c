/*
 * lm75b-testctl: guest access to the test hooks of an lm75b sensor
 *
 * Test infrastructure, not a model of real hardware. The device exposes a
 * small block of 32-bit I/O-port registers through which guest firmware
 * drives the test hooks of one lm75b instance (see "sensor" property), which
 * must have been created with test-hooks=on for any request to be accepted:
 *
 *   +00h COMMAND            W   1: set the simulated temperature to ARGUMENT
 *                               2: arm a forced NACK of the next address phase
 *                               3: clear the transaction counter and event log
 *   +04h ARGUMENT           RW  signed, in millidegrees Celsius (command 1)
 *   +08h STATUS             R   result of the last COMMAND write or read of
 *                               TRANSACTION_COUNT, EVENT_COUNT or EVENT_DATA:
 *                               0 accepted, 1 refused (test-hooks is off),
 *                               2 invalid argument, command or index
 *   +0Ch TRANSACTION_COUNT  R   completed transactions addressed to the sensor
 *   +10h EVENT_COUNT        R   events of the last transaction (the log keeps
 *                               the first LM75B_EVENT_LOG_LEN = 32)
 *   +14h EVENT_INDEX        RW  log entry selected for EVENT_DATA
 *   +18h EVENT_DATA         R   bits 15:8 event type (LM75B_EVENT_*),
 *                               bits 7:0 data byte
 *
 * Usage:
 *   -device lm75b,id=sensor0,address=0x48,test-hooks=on
 *   -device lm75b-testctl,sensor=sensor0[,iobase=0x540]
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/isa/isa.h"
#include "hw/sensor/tmp105.h"
#include "migration/vmstate.h"
#include "trace.h"

#define TYPE_LM75B_TESTCTL "lm75b-testctl"
OBJECT_DECLARE_SIMPLE_TYPE(LM75BTestCtlState, LM75B_TESTCTL)

REG32(COMMAND,              0x00)
REG32(ARGUMENT,             0x04)
REG32(STATUS,               0x08)
REG32(TRANSACTION_COUNT,    0x0c)
REG32(EVENT_COUNT,          0x10)
REG32(EVENT_INDEX,          0x14)
REG32(EVENT_DATA,           0x18)

#define LM75B_TESTCTL_IOSIZE    0x20

#define LM75B_TESTCTL_CMD_SET_TEMPERATURE   1
#define LM75B_TESTCTL_CMD_ARM_NACK          2
#define LM75B_TESTCTL_CMD_CLEAR_LOG         3

struct LM75BTestCtlState {
    ISADevice parent_obj;

    MemoryRegion io;
    uint32_t iobase;
    DeviceState *sensor;

    uint32_t argument;
    uint32_t status;
    uint32_t event_index;
};

static void lm75b_testctl_command(LM75BTestCtlState *s, uint32_t command)
{
    switch (command) {
    case LM75B_TESTCTL_CMD_SET_TEMPERATURE:
        s->status = lm75b_test_set_temperature(s->sensor,
                                               (int32_t)s->argument);
        break;
    case LM75B_TESTCTL_CMD_ARM_NACK:
        s->status = lm75b_test_arm_nack(s->sensor);
        break;
    case LM75B_TESTCTL_CMD_CLEAR_LOG:
        s->status = lm75b_test_clear_log(s->sensor);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: unknown command %" PRIu32 "\n",
                      __func__, command);
        s->status = LM75B_TEST_INVALID;
        break;
    }
}

static uint64_t lm75b_testctl_read(void *opaque, hwaddr addr, unsigned size)
{
    LM75BTestCtlState *s = opaque;
    uint32_t value = 0;
    uint16_t event = 0;

    switch (addr) {
    case A_COMMAND:
        break;
    case A_ARGUMENT:
        value = s->argument;
        break;
    case A_STATUS:
        value = s->status;
        break;
    case A_TRANSACTION_COUNT:
        s->status = lm75b_test_get_transaction_count(s->sensor, &value);
        break;
    case A_EVENT_COUNT:
        s->status = lm75b_test_get_event_count(s->sensor, &value);
        break;
    case A_EVENT_INDEX:
        value = s->event_index;
        break;
    case A_EVENT_DATA:
        s->status = lm75b_test_get_event(s->sensor, s->event_index, &event);
        value = event;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        break;
    }

    trace_lm75b_testctl_read(addr, value);
    return value;
}

static void lm75b_testctl_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    LM75BTestCtlState *s = opaque;

    trace_lm75b_testctl_write(addr, value);

    switch (addr) {
    case A_COMMAND:
        lm75b_testctl_command(s, value);
        break;
    case A_ARGUMENT:
        s->argument = value;
        break;
    case A_EVENT_INDEX:
        s->event_index = value;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only or bad offset 0x%" HWADDR_PRIx
                      "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps lm75b_testctl_ops = {
    .read = lm75b_testctl_read,
    .write = lm75b_testctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void lm75b_testctl_realize(DeviceState *dev, Error **errp)
{
    LM75BTestCtlState *s = LM75B_TESTCTL(dev);

    if (!s->sensor) {
        error_setg(errp, "'sensor' property must be set to an lm75b device");
        return;
    }
    if (s->iobase > 0x10000 - LM75B_TESTCTL_IOSIZE) {
        error_setg(errp, "'iobase' 0x%" PRIx32 " is out of range", s->iobase);
        return;
    }

    memory_region_init_io(&s->io, OBJECT(dev), &lm75b_testctl_ops, s,
                          TYPE_LM75B_TESTCTL, LM75B_TESTCTL_IOSIZE);
    isa_register_ioport(ISA_DEVICE(dev), &s->io, s->iobase);
}

static void lm75b_testctl_reset_hold(Object *obj, ResetType type)
{
    LM75BTestCtlState *s = LM75B_TESTCTL(obj);

    s->argument = 0;
    s->status = LM75B_TEST_OK;
    s->event_index = 0;
}

static const VMStateDescription vmstate_lm75b_testctl = {
    .name = TYPE_LM75B_TESTCTL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(argument, LM75BTestCtlState),
        VMSTATE_UINT32(status, LM75BTestCtlState),
        VMSTATE_UINT32(event_index, LM75BTestCtlState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property lm75b_testctl_properties[] = {
    DEFINE_PROP_UINT32("iobase", LM75BTestCtlState, iobase, 0x540),
    DEFINE_PROP_LINK("sensor", LM75BTestCtlState, sensor, TYPE_LM75B,
                     DeviceState *),
};

static void lm75b_testctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "LM75B test hooks (test infrastructure)";
    dc->realize = lm75b_testctl_realize;
    dc->vmsd = &vmstate_lm75b_testctl;
    rc->phases.hold = lm75b_testctl_reset_hold;
    device_class_set_props(dc, lm75b_testctl_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo lm75b_testctl_types[] = {
    {
        .name          = TYPE_LM75B_TESTCTL,
        .parent        = TYPE_ISA_DEVICE,
        .instance_size = sizeof(LM75BTestCtlState),
        .class_init    = lm75b_testctl_class_init,
    },
};

DEFINE_TYPES(lm75b_testctl_types)
