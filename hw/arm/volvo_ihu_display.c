/*
 * Volvo SPA+ IHU: centre display with its touch screen
 *
 * The picture goes to the display through a serialiser, which also carries a
 * control link to the display's own controller. That controller raises a line
 * to the main CPU when it has something to say, and is then asked what over
 * the link.
 *
 * The home button below the screen is wired to the sub-CPU instead. It is the
 * Home key of the host's keyboard.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "chardev/char.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "standard-headers/linux/input-event-codes.h"
#include "ui/console.h"
#include "ui/input.h"
#include "migration/vmstate.h"

#define DISPLAY_WIDTH   768
#define DISPLAY_HEIGHT  1024

/* Registers. The count that is read includes a CRC, except for writes */
#define REG_SETTINGS    0x01    /* starts with the brightness */
#define REG_STATUS      0x10
#define REG_TOUCH       0x11
#define REG_EVENT       0x20
#define   EVENT_NONE        0
#define   EVENT_TOUCH       1
#define   EVENT_STARTED     2

#define CRC_SIZE        4
#define MAX_BRIGHTNESS  0x3ff

/* Touch report: resolution, 3 unknown bytes, count and then the contacts */
#define TOUCH_COUNT     7
#define TOUCH_CONTACT   8       /* x, y, state, 2 unknown bytes, confidence */
#define   CONTACT_DOWN      0
#define   CONTACT_MOVED     1
#define   CONTACT_UP        2
#define   CONTACT_SURE      100     /* the guest ignores doubtful contacts */

/*
 * A window delivers its events in batches, a whole swipe at once if it is slow.
 * They are queued, for the guest to see all of the movement.
 */
#define TOUCH_QUEUE_LEN 256
#define TOUCH_CATCH_UP  8       /* reads that a full queue is spread over */
#define TOUCH_MIN_TAP   60      /* ms. The guest ignores very short taps */

typedef struct TouchSample {
    uint16_t x;
    uint16_t y;
    bool down;
} TouchSample;

struct IHUDisplayState {
    SysBusDevice parent_obj;

    qemu_irq ready;
    qemu_irq home;
    bool home_down;
    QemuInputHandlerState *input;

    bool powered;
    bool started;       /* and the guest has not been told */
    bool ready_level;
    uint8_t settings[256];

    TouchSample pointer;        /* as it is now */
    TouchSample queue[TOUCH_QUEUE_LEN];
    int queue_head;
    int queue_used;
    TouchSample reported;       /* what the guest knows */
    TouchSample start;          /* where the contact began, and when (ms) */
    int64_t start_time;
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUDisplayState, IHU_DISPLAY)

static void ihu_display_update(IHUDisplayState *s)
{
    bool level = s->powered &&
                 (s->started || s->queue_used || s->reported.down);

    if (level != s->ready_level) {
        s->ready_level = level;
        qemu_set_irq(s->ready, level);
    }
}

static void ihu_display_clear_touch(IHUDisplayState *s)
{
    s->queue_used = 0;
    s->pointer.down = false;
    s->reported.down = false;
}

static void ihu_display_set_power(void *opaque, int n, int level)
{
    IHUDisplayState *s = opaque;

    if (s->powered != !!level) {
        s->powered = level;
        s->started = level;
        ihu_display_clear_touch(s);
        ihu_display_update(s);
    }
}

/* CRC-32 of the register number and data, highest bit of each byte first */
static uint32_t ihu_display_crc(uint8_t reg, const uint8_t *data, int len)
{
    uint32_t crc = UINT32_MAX;
    int i, bit;

    for (i = -1; i < len; i++) {
        crc ^= (uint32_t)(i < 0 ? reg : data[i]) << 24;
        for (bit = 0; bit < 8; bit++) {
            crc = (crc << 1) ^ (crc >> 31 ? 0x04c11db7 : 0);
        }
    }
    return ~revbit32(crc);
}

static TouchSample *ihu_display_queued(IHUDisplayState *s, int n)
{
    return &s->queue[(s->queue_head + n) % TOUCH_QUEUE_LEN];
}

static void ihu_display_read_touch(IHUDisplayState *s, uint8_t *data)
{
    uint8_t *contact = data + TOUCH_CONTACT;
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    bool was_down = s->reported.down;
    bool hold = was_down && now - s->start_time < TOUCH_MIN_TAP &&
                s->reported.x == s->start.x && s->reported.y == s->start.y;
    int moves = 0;

    stw_be_p(data, DISPLAY_WIDTH);
    stw_be_p(data + 2, DISPLAY_HEIGHT);

    if (s->queue_used && !(hold && !ihu_display_queued(s, 0)->down)) {
        /* Skip some of the movement if there is much of it, but nothing else */
        while (was_down && moves < s->queue_used &&
               ihu_display_queued(s, moves)->down) {
            moves++;
        }
        moves = MAX(DIV_ROUND_UP(moves, TOUCH_CATCH_UP), 1);
        s->reported = *ihu_display_queued(s, moves - 1);
        s->queue_head = (s->queue_head + moves) % TOUCH_QUEUE_LEN;
        s->queue_used -= moves;
        if (!was_down) {
            s->start = s->reported;
            s->start_time = now;
        }
    }
    if (!was_down && !s->reported.down) {
        return;
    }
    data[TOUCH_COUNT] = 1;
    stw_be_p(contact, s->reported.x);
    stw_be_p(contact + 2, s->reported.y);
    contact[4] = !s->reported.down ? CONTACT_UP :
                 was_down ? CONTACT_MOVED : CONTACT_DOWN;
    contact[7] = CONTACT_SURE;
}

static void ihu_display_read(IHUDisplayState *s, uint8_t reg, uint8_t *data,
                             int len)
{
    uint8_t buf[256] = { };

    switch (reg) {
    case REG_STATUS:
        memcpy(buf + 2, s->settings, 2);
        break;
    case REG_TOUCH:
        ihu_display_read_touch(s, buf);
        break;
    case REG_EVENT:
        if (s->started) {
            buf[0] = EVENT_STARTED;
            s->started = false;
        } else {
            buf[0] = s->ready_level ? EVENT_TOUCH : EVENT_NONE;
        }
        break;
    default:
        break;
    }
    ihu_display_update(s);
    if (len >= CRC_SIZE) {
        len -= CRC_SIZE;
        stl_be_p(buf + len, ihu_display_crc(reg, buf, len));
        len += CRC_SIZE;
    }
    memcpy(data, buf, len);
}

static void ihu_display_input_event(DeviceState *dev, QemuConsole *src,
                                    QemuInputEvent *evt)
{
    IHUDisplayState *s = IHU_DISPLAY(dev);
    uint16_t *axis;

    /* The other outputs of the SoC are not this display */
    if (src && qemu_console_get_index(src) != 0) {
        return;
    }
    if (evt->type == INPUT_EVENT_KIND_ABS) {
        bool is_x = evt->abs.axis == INPUT_AXIS_X;

        axis = is_x ? &s->pointer.x : &s->pointer.y;
        *axis = qemu_input_scale_axis(evt->abs.value,
                                      INPUT_EVENT_ABS_MIN, INPUT_EVENT_ABS_MAX,
                                      0, (is_x ? DISPLAY_WIDTH :
                                          DISPLAY_HEIGHT) - 1);
    } else if (evt->type == INPUT_EVENT_KIND_BTN &&
               evt->btn.button == INPUT_BUTTON_LEFT) {
        s->pointer.down = evt->btn.down;
    } else if (evt->type == INPUT_EVENT_KIND_KEY &&
               evt->key.key == KEY_HOME && evt->key.down != s->home_down &&
               (s->powered || s->home_down)) {
        s->home_down = evt->key.down;
        qemu_set_irq(s->home, s->home_down);
    }
}

static void ihu_display_input_sync(DeviceState *dev)
{
    IHUDisplayState *s = IHU_DISPLAY(dev);
    TouchSample last = s->reported;

    if (s->queue_used) {
        last = *ihu_display_queued(s, s->queue_used - 1);
    }
    /* Movement does not matter while nothing touches the screen */
    if (!s->powered || (!s->pointer.down && !last.down) ||
        (s->pointer.down == last.down && s->pointer.x == last.x &&
         s->pointer.y == last.y)) {
        return;
    }
    if (s->queue_used == TOUCH_QUEUE_LEN) {
        s->queue_used--;
    }
    *ihu_display_queued(s, s->queue_used++) = s->pointer;
    ihu_display_update(s);
}

static const QemuInputHandler ihu_display_input = {
    .name = "Volvo IHU touch screen",
    .mask = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS | INPUT_EVENT_MASK_KEY,
    .event = ihu_display_input_event,
    .sync = ihu_display_input_sync,
};

static void ihu_display_reset_hold(Object *obj, ResetType type)
{
    IHUDisplayState *s = IHU_DISPLAY(obj);

    s->powered = false;
    s->started = false;
    s->home_down = false;
    ihu_display_clear_touch(s);
    memset(s->settings, 0, sizeof(s->settings));
    stw_be_p(s->settings, MAX_BRIGHTNESS);
    ihu_display_update(s);
}

static void ihu_display_realize(DeviceState *dev, Error **errp)
{
    IHUDisplayState *s = IHU_DISPLAY(dev);

    s->input = qemu_input_handler_register(dev, &ihu_display_input);
    qemu_input_handler_activate(s->input);
}

static void ihu_display_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);

    qdev_init_gpio_in_named(dev, ihu_display_set_power, "power", 1);
    qdev_init_gpio_out_named(dev, &IHU_DISPLAY(obj)->ready, "ready", 1);
    qdev_init_gpio_out_named(dev, &IHU_DISPLAY(obj)->home, "home", 1);
}

static int ihu_display_post_load(void *opaque, int version_id)
{
    IHUDisplayState *s = opaque;

    /* Whoever touched the screen then does not do so now */
    if (s->pointer.down) {
        s->pointer.down = false;
        if (s->queue_used == TOUCH_QUEUE_LEN) {
            s->queue_used--;
        }
        *ihu_display_queued(s, s->queue_used++) = s->pointer;
    }
    return 0;
}

static const VMStateDescription vmstate_ihu_touch = {
    .name = "ihu-touch",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(x, TouchSample),
        VMSTATE_UINT16(y, TouchSample),
        VMSTATE_BOOL(down, TouchSample),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_ihu_display = {
    .name = "ihu-display",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ihu_display_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(powered, IHUDisplayState),
        VMSTATE_BOOL(started, IHUDisplayState),
        VMSTATE_BOOL(ready_level, IHUDisplayState),
        VMSTATE_BUFFER(settings, IHUDisplayState),
        VMSTATE_STRUCT(pointer, IHUDisplayState, 1, vmstate_ihu_touch,
                       TouchSample),
        VMSTATE_STRUCT_ARRAY(queue, IHUDisplayState, TOUCH_QUEUE_LEN, 1,
                             vmstate_ihu_touch, TouchSample),
        VMSTATE_INT32(queue_head, IHUDisplayState),
        VMSTATE_INT32(queue_used, IHUDisplayState),
        VMSTATE_STRUCT(reported, IHUDisplayState, 1, vmstate_ihu_touch,
                       TouchSample),
        VMSTATE_STRUCT(start, IHUDisplayState, 1, vmstate_ihu_touch,
                       TouchSample),
        VMSTATE_INT64(start_time, IHUDisplayState),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_display_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ihu_display_realize;
    dc->vmsd = &vmstate_ihu_display;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = ihu_display_reset_hold;
}

/*
 * Control link (SCIFA1)
 *
 * Packets are 0x79, address (bit 0 set to read), register, count and, for
 * writes, the data. The answer is 0xc3 followed by any data read. Other
 * devices than the display are plain register files.
 */
#define LINK_SYNC           0x79
#define LINK_ACK            0xc3

#define LINK_DISPLAY        0x6c
#define LINK_SERIALISER     0x80
#define   SER_LINE_FAULT        8
#define     LINES_ARE_GOOD          0x0a    /* two lines, 2 is good */

struct IHULVDS {
    Chardev parent;

    IHUDisplayState *display;
    uint8_t head[4];
    uint8_t head_len;
    uint8_t data_len;
    uint8_t regs[128][256];
};
OBJECT_DECLARE_SIMPLE_TYPE(IHULVDS, CHARDEV_IHU_LVDS)

static const VMStateDescription vmstate_ihu_lvds = {
    .name = "ihu-lvds",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(head, IHULVDS),
        VMSTATE_UINT8(head_len, IHULVDS),
        VMSTATE_UINT8(data_len, IHULVDS),
        VMSTATE_UINT8_2DARRAY(regs, IHULVDS, 128, 256),
        VMSTATE_END_OF_LIST()
    },
};

void volvo_ihu_lvds_connect(Chardev *chr, DeviceState *display)
{
    CHARDEV_IHU_LVDS(chr)->display = IHU_DISPLAY(display);
    vmstate_register_any(NULL, &vmstate_ihu_lvds, CHARDEV_IHU_LVDS(chr));
}

static void ihu_lvds_byte(IHULVDS *s, uint8_t ch)
{
    uint8_t addr = s->head[1] & 0xfe;
    uint8_t *regs = s->regs[addr >> 1];
    uint8_t out[1 + 255];
    int i, len = 1;

    if (s->head_len < sizeof(s->head)) {
        if (!s->head_len && ch != LINK_SYNC) {
            return;
        }
        s->head[s->head_len++] = ch;
        s->data_len = 0;
        if (s->head_len < sizeof(s->head)) {
            return;
        }
    } else {
        i = (uint8_t)(s->head[2] + s->data_len);
        if (addr == LINK_DISPLAY) {
            if (s->head[2] == REG_SETTINGS) {
                s->display->settings[s->data_len] = ch;
            }
        } else {
            regs[i] = ch;
        }
        s->data_len++;
    }

    out[0] = LINK_ACK;
    if (s->head[1] & 1) {
        len += s->head[3];
        if (addr == LINK_DISPLAY) {
            ihu_display_read(s->display, s->head[2], out + 1, s->head[3]);
        } else {
            for (i = 1; i < len; i++) {
                out[i] = regs[(uint8_t)(s->head[2] + i - 1)];
            }
        }
    } else if (s->data_len < s->head[3]) {
        return;
    }
    s->head_len = 0;
    if (qemu_chr_be_can_write(CHARDEV(s)) >= len) {
        qemu_chr_be_write(CHARDEV(s), out, len);
    }
}

static int ihu_lvds_write(Chardev *chr, const uint8_t *buf, int len)
{
    IHULVDS *s = CHARDEV_IHU_LVDS(chr);
    int i;

    for (i = 0; i < len; i++) {
        ihu_lvds_byte(s, buf[i]);
    }
    return len;
}

static void ihu_lvds_init(Object *obj)
{
    IHULVDS *s = CHARDEV_IHU_LVDS(obj);

    s->regs[LINK_SERIALISER >> 1][SER_LINE_FAULT] = LINES_ARE_GOOD;
}

static void ihu_lvds_class_init(ObjectClass *klass, const void *data)
{
    CHARDEV_CLASS(klass)->chr_write = ihu_lvds_write;
}

static const TypeInfo ihu_display_types[] = {
    {
        .name = TYPE_IHU_DISPLAY,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IHUDisplayState),
        .instance_init = ihu_display_init,
        .class_init = ihu_display_class_init,
    }, {
        .name = TYPE_CHARDEV_IHU_LVDS,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(IHULVDS),
        .instance_init = ihu_lvds_init,
        .class_init = ihu_lvds_class_init,
    },
};
DEFINE_TYPES(ihu_display_types)
