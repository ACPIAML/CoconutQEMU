/*
 * Volvo SPA+ IHU: the car around it
 *
 * The IHU is not on the car's buses. The sub-CPU is, and passes on what the
 * programs of the main CPU need in its own messages. This makes them up. The
 * numbers and formats are those that the programs in the guest expect:
 *
 *   53 83   gear
 *   53 8a   motion, for the parking camera
 *   85 85   status when it changes, 85 84 as an answer: on, ignition,
 *           backlight, infotainment, usage mode, car mode, energy and power
 *           level. 96 8f has two more bytes, which are not known
 *   a2 88   local time: year from 2000, month, day, hour, minute, second and
 *           1 if it is valid. The clock shows nothing before it gets this
 *   a9 85   speed in steps of 0.00391 m/s, high byte first
 *   ad 8f   motion, for everything else
 *   ad 93   locks: state and what has locked them
 *   ad 96   day or night
 *   ae 99   whether there is little fuel left, also ae 9a for the warning
 *   af 80   fuel used, a counter of 8 bits. af 81 is the same, but filtered
 *   af 84   distance in m, a counter of 8 bits
 *
 * The user drives with the properties of the object /machine/car. The property
 * message sends any other message, for signals that are not known yet.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/reset.h"

#define CAR_TICK_MS         200

#define USAGE_CONVENIENCE   2
#define USAGE_ACTIVE        3

enum { GEAR_P, GEAR_D, GEAR_R, GEAR_N };

#define MOTION_STANDING     1
#define MOTION_FORWARD      4
#define MOTION_BACKWARD     6

#define LOCKS_OPEN          1
#define LOCKS_LOCKED        2

/* Fuel that one step of the counter stands for. A guess */
#define FUEL_STEP_UL        100

typedef enum CarSignal {
    CAR_STATUS,
    CAR_GEAR,
    CAR_CAMERA_MOTION,
    CAR_SPEED,
    CAR_MOTION,
    CAR_LOCKS,
    CAR_NIGHT,
    CAR_LOW_FUEL,
    CAR_FUEL_WARNING,
    CAR_FUEL,
    CAR_FUEL_FILTERED,
    CAR_DISTANCE,
    CAR_SIGNALS,
} CarSignal;

#define CAR_MAX_DATA        8

#define CMD_TIME            0xa2
#define TIME_CHANGE         0x88
#define TIME_TO_MINUTE      5       /* bytes from the year to the minute */

static const struct {
    uint8_t cmd;
    uint8_t sub;
    uint8_t len;
} car_signals[CAR_SIGNALS] = {
    [CAR_STATUS] = { 0x85, 0x85, 8 },
    [CAR_GEAR] = { 0x53, 0x83, 1 },
    [CAR_CAMERA_MOTION] = { 0x53, 0x8a, 1 },
    [CAR_SPEED] = { 0xa9, 0x85, 2 },
    [CAR_MOTION] = { 0xad, 0x8f, 1 },
    [CAR_LOCKS] = { 0xad, 0x93, 2 },
    [CAR_NIGHT] = { 0xad, 0x96, 1 },
    [CAR_LOW_FUEL] = { 0xae, 0x99, 1 },
    [CAR_FUEL_WARNING] = { 0xae, 0x9a, 1 },
    [CAR_FUEL] = { 0xaf, 0x80, 1 },
    [CAR_FUEL_FILTERED] = { 0xaf, 0x81, 1 },
    [CAR_DISTANCE] = { 0xaf, 0x84, 1 },
};

OBJECT_DECLARE_SIMPLE_TYPE(IHUCarState, IHU_CAR)

struct IHUCarState {
    DeviceState parent_obj;

    Chardev *subcpu;
    DeviceState *camera;
    QEMUTimer *timer;

    /* What the guest knows. It takes no messages before it is active */
    bool active;
    uint32_t known;             /* one bit for each signal */
    uint8_t sent[CAR_SIGNALS * CAR_MAX_DATA];
    uint64_t distance_um;
    uint64_t fuel_nl;
    /* Not in snapshots: the guest's clock is behind when one is loaded */
    bool time_known;
    uint8_t time_sent[TIME_TO_MINUTE];

    /* Set by the user */
    uint8_t usage_mode;
    uint8_t car_mode;
    uint8_t gear;
    uint16_t speed;             /* km/h */
    uint32_t fuel_use;          /* ml/h */
    bool low_fuel;
    bool locked;
    bool night;
};

static uint8_t ihu_car_motion(IHUCarState *s)
{
    if (!s->speed) {
        return MOTION_STANDING;
    }
    return s->gear == GEAR_R ? MOTION_BACKWARD : MOTION_FORWARD;
}

static void ihu_car_value(IHUCarState *s, CarSignal signal, uint8_t *data)
{
    uint32_t speed;

    memset(data, 0, CAR_MAX_DATA);
    switch (signal) {
    case CAR_STATUS:
        data[0] = 1;
        data[1] = s->usage_mode >= USAGE_ACTIVE;
        data[2] = 1;
        data[3] = s->usage_mode >= USAGE_CONVENIENCE;
        data[4] = s->usage_mode;
        data[5] = s->car_mode;
        break;
    case CAR_GEAR:
        data[0] = s->gear;
        break;
    case CAR_CAMERA_MOTION:
    case CAR_MOTION:
        data[0] = ihu_car_motion(s);
        break;
    case CAR_SPEED:
        /* 1 km/h is 1 / 3.6 m/s, or 1 / (3.6 * 0.00391) steps */
        speed = (s->speed * 250000 + 3519 / 2) / 3519;
        data[0] = speed >> 8;
        data[1] = speed;
        break;
    case CAR_LOCKS:
        data[0] = s->locked ? LOCKS_LOCKED : LOCKS_OPEN;
        break;
    case CAR_NIGHT:
        data[0] = s->night;
        break;
    case CAR_LOW_FUEL:
    case CAR_FUEL_WARNING:
        data[0] = s->low_fuel;
        break;
    case CAR_FUEL:
    case CAR_FUEL_FILTERED:
        data[0] = s->fuel_nl / (FUEL_STEP_UL * 1000);
        break;
    case CAR_DISTANCE:
        data[0] = s->distance_um / 1000000;
        break;
    default:
        g_assert_not_reached();
    }
}

/* The time of the host, once a minute. The guest counts on by itself */
static void ihu_car_update_time(IHUCarState *s)
{
    g_autoptr(GDateTime) now = g_date_time_new_now_local();
    const uint8_t data[] = {
        g_date_time_get_year(now) - 2000, g_date_time_get_month(now),
        g_date_time_get_day_of_month(now), g_date_time_get_hour(now),
        g_date_time_get_minute(now), g_date_time_get_second(now), 1
    };

    if (s->active &&
        !(s->time_known && !memcmp(s->time_sent, data, TIME_TO_MINUTE)) &&
        volvo_ihu_subcpu_send(s->subcpu, CMD_TIME, TIME_CHANGE, data,
                              sizeof(data))) {
        memcpy(s->time_sent, data, TIME_TO_MINUTE);
        s->time_known = true;
    }
}

/* Tell the guest what has changed */
static void ihu_car_update(IHUCarState *s)
{
    uint8_t data[CAR_MAX_DATA];
    int i;

    for (i = 0; s->active && i < CAR_SIGNALS; i++) {
        uint8_t *sent = s->sent + i * CAR_MAX_DATA;

        ihu_car_value(s, i, data);
        if (s->known & BIT(i) && !memcmp(sent, data, CAR_MAX_DATA)) {
            continue;
        }
        if (!volvo_ihu_subcpu_send(s->subcpu, car_signals[i].cmd,
                                   car_signals[i].sub, data,
                                   car_signals[i].len)) {
            return;             /* The next tick goes on */
        }
        memcpy(sent, data, CAR_MAX_DATA);
        s->known |= BIT(i);
        if (i == CAR_GEAR) {
            volvo_ihu_camera_reverse(s->camera, s->gear == GEAR_R);
        }
    }
}

static void ihu_car_tick(void *opaque)
{
    IHUCarState *s = opaque;

    /* km/h * ms is 1000 / 3.6 um, and ml/h * ms is 1 / 3.6 nl */
    s->distance_um += (uint64_t)s->speed * CAR_TICK_MS * 10000 / 36;
    if (s->usage_mode >= USAGE_ACTIVE) {
        s->fuel_nl += (uint64_t)s->fuel_use * CAR_TICK_MS * 10 / 36;
    }
    ihu_car_update(s);
    ihu_car_update_time(s);
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + CAR_TICK_MS);
}

static void ihu_car_answer(IHUCarState *s, CarSignal signal, uint8_t cmd,
                           uint8_t sub, int len)
{
    uint8_t data[CAR_MAX_DATA + 2] = { 0 };

    ihu_car_value(s, signal, data);
    volvo_ihu_subcpu_send(s->subcpu, cmd, sub, data, len);
}

/* The guest has asked the sub-CPU for something */
void volvo_ihu_car_request(DeviceState *dev, uint8_t cmd, uint8_t sub)
{
    IHUCarState *s = IHU_CAR(dev);

    switch (cmd << 8 | sub) {
    case 0x960f:
        ihu_car_answer(s, CAR_STATUS, cmd, 0x8f, 10);
        break;
    case 0x8504:
        /* Programs ask for this when they start, and need the rest, too */
        ihu_car_answer(s, CAR_STATUS, cmd, 0x84, 8);
        s->known = 0;
        s->time_known = false;
        break;
    case 0x5303:
        ihu_car_answer(s, CAR_GEAR, cmd, 0x83, 1);
        break;
    case 0x530a:
        ihu_car_answer(s, CAR_CAMERA_MOTION, cmd, 0x8a, 1);
        break;
    case 0xb801:
        /* Sent all the time by Windows CE, but not by the bootloader */
        break;
    default:
        return;
    }
    s->active = true;
}

static void ihu_car_set_message(Object *obj, const char *value, Error **errp)
{
    IHUCarState *s = IHU_CAR(obj);
    uint8_t data[2 + 32];
    size_t len = strlen(value);
    size_t i;

    if (len < 4 || len % 2 || len / 2 > sizeof(data)) {
        error_setg(errp, "a message has 2 to %zu bytes in hex", sizeof(data));
        return;
    }
    for (i = 0; i < len / 2; i++) {
        char byte[3] = { value[2 * i], value[2 * i + 1], 0 };
        unsigned int number;

        if (!g_ascii_isxdigit(byte[0]) || !g_ascii_isxdigit(byte[1])) {
            error_setg(errp, "'%s' is not hex", byte);
            return;
        }
        qemu_strtoui(byte, NULL, 16, &number);
        data[i] = number;
    }
    if (!s->active || !volvo_ihu_subcpu_send(s->subcpu, data[0], data[1],
                                             data + 2, len / 2 - 2)) {
        error_setg(errp, "the guest does not take messages now");
    }
}

static bool ihu_car_get_active(Object *obj, Error **errp)
{
    return IHU_CAR(obj)->active;
}

static void ihu_car_reset_hold(Object *obj, ResetType type)
{
    IHUCarState *s = IHU_CAR(obj);

    s->active = false;
    s->known = 0;
    s->time_known = false;
}

static void ihu_car_realize(DeviceState *dev, Error **errp)
{
    IHUCarState *s = IHU_CAR(dev);

    /* It has no bus that would reset it */
    qemu_register_resettable(OBJECT(dev));
    s->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ihu_car_tick, s);
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + CAR_TICK_MS);
}

void volvo_ihu_car_connect(DeviceState *dev, Chardev *subcpu,
                           DeviceState *camera)
{
    IHU_CAR(dev)->subcpu = subcpu;
    IHU_CAR(dev)->camera = camera;
}

static void ihu_car_init(Object *obj)
{
    IHUCarState *s = IHU_CAR(obj);
    const ObjectPropertyFlags rw = OBJ_PROP_FLAG_READWRITE;

    s->usage_mode = USAGE_ACTIVE;
    s->gear = GEAR_P;
    object_property_add_uint8_ptr(obj, "usage-mode", &s->usage_mode, rw);
    object_property_add_uint8_ptr(obj, "car-mode", &s->car_mode, rw);
    object_property_add_uint8_ptr(obj, "gear", &s->gear, rw);
    object_property_add_uint16_ptr(obj, "speed", &s->speed, rw);
    object_property_add_uint32_ptr(obj, "fuel-use", &s->fuel_use, rw);
}

#define CAR_BOOL(field) \
static bool ihu_car_get_##field(Object *obj, Error **errp) \
{ \
    return IHU_CAR(obj)->field; \
} \
static void ihu_car_set_##field(Object *obj, bool value, Error **errp) \
{ \
    IHU_CAR(obj)->field = value; \
}
CAR_BOOL(low_fuel)
CAR_BOOL(locked)
CAR_BOOL(night)

/*
 * What the user has set is not part of a snapshot. The guest is told if it
 * knows something else.
 */
static int ihu_car_post_load(void *opaque, int version_id)
{
    IHUCarState *s = opaque;

    s->time_known = false;
    return 0;
}

static const VMStateDescription vmstate_ihu_car = {
    .name = "ihu-car",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ihu_car_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(active, IHUCarState),
        VMSTATE_UINT32(known, IHUCarState),
        VMSTATE_BUFFER(sent, IHUCarState),
        VMSTATE_UINT64(distance_um, IHUCarState),
        VMSTATE_UINT64(fuel_nl, IHUCarState),
        VMSTATE_TIMER_PTR(timer, IHUCarState),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_car_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ihu_car_realize;
    dc->vmsd = &vmstate_ihu_car;
    /* Needs to be wired to the sub-CPU */
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = ihu_car_reset_hold;
    object_class_property_add_bool(klass, "low-fuel", ihu_car_get_low_fuel,
                                   ihu_car_set_low_fuel);
    object_class_property_add_bool(klass, "locked", ihu_car_get_locked,
                                   ihu_car_set_locked);
    object_class_property_add_bool(klass, "night", ihu_car_get_night,
                                   ihu_car_set_night);
    object_class_property_add_bool(klass, "active", ihu_car_get_active, NULL);
    object_class_property_add_str(klass, "message", NULL, ihu_car_set_message);
}

static const TypeInfo ihu_car_info = {
    .name = TYPE_IHU_CAR,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(IHUCarState),
    .instance_init = ihu_car_init,
    .class_init = ihu_car_class_init,
};

static void ihu_car_register_types(void)
{
    type_register_static(&ihu_car_info);
}
type_init(ihu_car_register_types)
