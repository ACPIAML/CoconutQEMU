/*
 * Volvo SPA+ IHU: stand-in for the CSR8311 Bluetooth controller (HSCIF1)
 *
 * It speaks HCI over the UART transport (H4) and is alone in the world: it can
 * be set up, but finds no other device. The guest's phone functions start when
 * the controller answers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "chardev/char.h"
#include "hw/arm/volvo_ihu.h"
#include "migration/vmstate.h"

/* H4 packet types */
#define H4_COMMAND  0x01
#define H4_ACL      0x02
#define H4_SCO      0x03
#define H4_EVENT    0x04
/* Not a packet: the driver sends 12 bytes that start like this to select H4 */
#define H4_SELECT       0x81
#define H4_SELECT_LEN   12

#define EVT_INQUIRY_COMPLETE    0x01
#define EVT_CONNECTION_COMPLETE 0x03
#define EVT_NAME_COMPLETE       0x07
#define EVT_COMMAND_COMPLETE    0x0e
#define EVT_COMMAND_STATUS      0x0f
#define EVT_VENDOR              0xff

#define CMD_INQUIRY             0x0401
#define CMD_CREATE_CONNECTION   0x0405
#define CMD_REMOTE_NAME         0x0419
#define CMD_WRITE_NAME          0x0c13
#define CMD_READ_NAME           0x0c14
#define CMD_COMPLETED_PACKETS   0x0c35
#define CMD_READ_FEATURES       0x1003
#define CMD_READ_EXT_FEATURES   0x1004
#define CMD_BCCMD               0xfc00

#define HCI_PAGE_TIMEOUT        0x04    /* status */
#define HCI_NAME_LEN            248

/*
 * CSR's own commands ("BCCMD"): channel 0xc2, then 16-bit words. These are
 * type, length in words, sequence number, variable, status and the value.
 */
#define BCCMD_CHANNEL       0xc2
#define BCCMD_HEADER        11
#define BCCMD_TYPE_RESPONSE 1
#define BCCMD_COLD_RESET    0x4001
#define BCCMD_WARM_RESET    0x4002

#define REPLY_DELAY_US      200
#define RESET_DELAY_US      (20 * 1000)

struct IHUBluetooth {
    Chardev parent;

    uint8_t buf[5 + UINT16_MAX];/* packet from the guest */
    uint32_t pos;
    Fifo8 out;
    QEMUTimer *timer;
    char name[HCI_NAME_LEN];
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUBluetooth, CHARDEV_IHU_BLUETOOTH)

/* What follows the status in the answers to commands that read something */
static const struct {
    uint16_t opcode;
    uint8_t len;
    uint8_t data[64];
} bt_answers[] = {
    { 0x0c15, 2, { 0x40, 0x1f } },          /* connection accept timeout */
    { 0x0c17, 2, { 0x00, 0x20 } },          /* page timeout */
    { 0x0c19, 1 },                          /* scan enable */
    { 0x0c1b, 4, { 0x00, 0x08, 0x12, 0x00 } }, /* page scan activity */
    { 0x0c1d, 4, { 0x00, 0x10, 0x12, 0x00 } }, /* inquiry scan activity */
    { 0x0c1f, 1 },                          /* authentication enable */
    { 0x0c23, 3 },                          /* class of device */
    { 0x0c25, 2, { 0x60, 0x00 } },          /* voice setting */
    { 0x0c38, 1, { 2 } },                   /* supported IACs */
    { 0x0c39, 4, { 1, 0x33, 0x8b, 0x9e } }, /* current IAC */
    { 0x0c43, 1 },                          /* inquiry scan type */
    { 0x0c45, 1 },                          /* inquiry mode */
    { 0x0c47, 1 },                          /* page scan type */
    { 0x0c55, 1 },                          /* simple pairing mode */
    { 0x0c57, 32 },                         /* out of band data */
    { 0x0c58, 1 },                          /* inquiry transmit power */
    { 0x0c5a, 1 },                          /* erroneous data reporting */
    { 0x0c6c, 2 },                          /* LE host support */
    /* Version 4.0, CSR8311 A08, made by CSR (10) */
    { 0x1001, 8, { 6, 0x31, 0x20, 6, 10, 0, 0x31, 0x20 } },
    { 0x1002, 64, { [0 ... 21] = 0xff } },  /* supported commands */
    { CMD_READ_FEATURES, 8,
      { 0xff, 0xff, 0x8b, 0xfe, 0x98, 0xff, 0x59, 0x83 } },
    /* ACL and SCO buffers: 310 and 64 bytes, 10 and 8 of them */
    { 0x1005, 7, { 310 & 0xff, 310 >> 8, 64, 10, 0, 8, 0 } },
    { 0x1009, 6, { 0xa5, 0xa5, 0x00, 0x5b, 0x02, 0x00 } }, /* address */
    { 0x2002, 3 },                          /* LE shares the ACL buffers */
    { 0x2003, 8 },                          /* LE features */
    { 0x2007, 1 },                          /* LE transmit power */
    { 0x200f, 1 },                          /* LE white list size */
    { 0x201c, 8 },                          /* LE states */
};

static void ihu_bt_drain(void *opaque)
{
    IHUBluetooth *s = opaque;
    Chardev *chr = CHARDEV(s);

    while (!fifo8_is_empty(&s->out)) {
        uint32_t len = MIN(qemu_chr_be_can_write(chr),
                           fifo8_num_used(&s->out));
        const uint8_t *data;

        if (!len) {
            break;
        }
        data = fifo8_pop_bufptr(&s->out, len, &len);
        qemu_chr_be_write(chr, data, len);
    }
}

static void ihu_bt_event(IHUBluetooth *s, uint8_t event, const uint8_t *data,
                         uint8_t len, int64_t delay_us)
{
    const uint8_t header[] = { H4_EVENT, event, len };

    if (fifo8_num_free(&s->out) < sizeof(header) + len) {
        qemu_log_mask(LOG_GUEST_ERROR, "Bluetooth: event %02x lost\n", event);
        return;
    }
    fifo8_push_all(&s->out, header, sizeof(header));
    fifo8_push_all(&s->out, data, len);
    timer_mod(s->timer,
              qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + delay_us);
}

static void ihu_bt_status(IHUBluetooth *s, uint16_t opcode, int64_t delay_us)
{
    /* Success, and one more command is welcome */
    const uint8_t data[] = { 0, 1, opcode & 0xff, opcode >> 8 };

    ihu_bt_event(s, EVT_COMMAND_STATUS, data, sizeof(data), delay_us);
}

static void ihu_bt_complete(IHUBluetooth *s, uint16_t opcode,
                            const void *value, uint8_t len)
{
    uint8_t data[4 + HCI_NAME_LEN] = { 1, opcode & 0xff, opcode >> 8, 0 };

    assert(len <= HCI_NAME_LEN);
    if (len) {
        memcpy(data + 4, value, len);
    }
    ihu_bt_event(s, EVT_COMMAND_COMPLETE, data, 4 + len, REPLY_DELAY_US);
}

static void ihu_bt_bccmd(IHUBluetooth *s, uint8_t *data, uint8_t len)
{
    uint16_t variable;

    if (len < BCCMD_HEADER || data[0] != BCCMD_CHANNEL) {
        qemu_log_mask(LOG_UNIMP, "Bluetooth: vendor channel %02x\n",
                      len ? data[0] : 0);
        return;
    }
    variable = lduw_le_p(data + 7);
    qemu_log_mask(LOG_UNIMP, "Bluetooth: BCCMD type %d variable %04x\n",
                  lduw_le_p(data + 1), variable);
    if (variable == BCCMD_COLD_RESET || variable == BCCMD_WARM_RESET) {
        /* No answer, but it says when it is back */
        ihu_bt_status(s, 0, RESET_DELAY_US);
        return;
    }
    stw_le_p(data + 1, BCCMD_TYPE_RESPONSE);
    stw_le_p(data + 9, 0);
    ihu_bt_event(s, EVT_VENDOR, data, len, REPLY_DELAY_US);
}

static void ihu_bt_command(IHUBluetooth *s, uint16_t opcode, uint8_t *data,
                           uint8_t len)
{
    uint8_t reply[1 + 6 + HCI_NAME_LEN] = { HCI_PAGE_TIMEOUT };
    int i;

    switch (opcode) {
    case CMD_COMPLETED_PACKETS:
        return;
    case CMD_BCCMD:
        ihu_bt_bccmd(s, data, len);
        return;
    case CMD_INQUIRY:
        ihu_bt_status(s, opcode, REPLY_DELAY_US);
        reply[0] = 0;
        ihu_bt_event(s, EVT_INQUIRY_COMPLETE, reply, 1, REPLY_DELAY_US);
        return;
    case CMD_CREATE_CONNECTION:
        /* Nobody is there. After the status: handle, address, type, 0 */
        ihu_bt_status(s, opcode, REPLY_DELAY_US);
        memcpy(reply + 3, data, MIN(len, 6));
        reply[9] = 1;
        ihu_bt_event(s, EVT_CONNECTION_COMPLETE, reply, 11, REPLY_DELAY_US);
        return;
    case CMD_REMOTE_NAME:
        ihu_bt_status(s, opcode, REPLY_DELAY_US);
        memcpy(reply + 1, data, MIN(len, 6));
        ihu_bt_event(s, EVT_NAME_COMPLETE, reply, sizeof(reply),
                     REPLY_DELAY_US);
        return;
    case CMD_WRITE_NAME:
        memcpy(s->name, data, MIN(len, HCI_NAME_LEN));
        ihu_bt_complete(s, opcode, NULL, 0);
        return;
    case CMD_READ_NAME:
        ihu_bt_complete(s, opcode, s->name, HCI_NAME_LEN);
        return;
    case CMD_READ_EXT_FEATURES:
        /* Page, last page and the features on it */
        reply[0] = len ? data[0] : 0;
        reply[1] = 1;
        for (i = 0; !reply[0] && i < ARRAY_SIZE(bt_answers); i++) {
            if (bt_answers[i].opcode == CMD_READ_FEATURES) {
                memcpy(reply + 2, bt_answers[i].data, bt_answers[i].len);
            }
        }
        ihu_bt_complete(s, opcode, reply, 2 + 8);
        return;
    }

    for (i = 0; i < ARRAY_SIZE(bt_answers); i++) {
        if (bt_answers[i].opcode == opcode) {
            ihu_bt_complete(s, opcode, bt_answers[i].data, bt_answers[i].len);
            return;
        }
    }
    qemu_log_mask(LOG_UNIMP, "Bluetooth: command %04x, %d bytes\n", opcode,
                  len);
    ihu_bt_complete(s, opcode, NULL, 0);
}

/* The length of the packet in the buffer, as far as it is known */
static uint32_t ihu_bt_packet_len(IHUBluetooth *s)
{
    switch (s->buf[0]) {
    case H4_COMMAND:
    case H4_SCO:
        return s->pos < 4 ? 4 : 4 + s->buf[3];
    case H4_ACL:
        return s->pos < 5 ? 5 : 5 + lduw_le_p(s->buf + 3);
    case H4_SELECT:
        return H4_SELECT_LEN;
    default:
        return 0;
    }
}

static int ihu_bt_write(Chardev *chr, const uint8_t *buf, int len)
{
    IHUBluetooth *s = CHARDEV_IHU_BLUETOOTH(chr);
    int i;

    for (i = 0; i < len; i++) {
        uint32_t packet_len;

        s->buf[s->pos++] = buf[i];
        packet_len = ihu_bt_packet_len(s);
        if (packet_len > sizeof(s->buf) || !packet_len) {
            qemu_log_mask(LOG_GUEST_ERROR, "Bluetooth: bad packet, type %02x\n",
                          s->buf[0]);
            s->pos = 0;
        } else if (s->pos == packet_len) {
            s->pos = 0;
            if (s->buf[0] == H4_COMMAND) {
                ihu_bt_command(s, lduw_le_p(s->buf + 1), s->buf + 4,
                               s->buf[3]);
            } else if (s->buf[0] == H4_SELECT) {
                ihu_bt_status(s, 0, REPLY_DELAY_US);
            }
        }
    }
    return len;
}

static const VMStateDescription vmstate_ihu_bluetooth = {
    .name = "ihu-bluetooth",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(buf, IHUBluetooth),
        VMSTATE_UINT32(pos, IHUBluetooth),
        VMSTATE_FIFO8(out, IHUBluetooth),
        VMSTATE_TIMER_PTR(timer, IHUBluetooth),
        VMSTATE_BUFFER_UNSAFE(name, IHUBluetooth, 0, HCI_NAME_LEN),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_bt_init(Object *obj)
{
    IHUBluetooth *s = CHARDEV_IHU_BLUETOOTH(obj);

    fifo8_create(&s->out, 4096);
    s->timer = timer_new_us(QEMU_CLOCK_VIRTUAL, ihu_bt_drain, s);
    vmstate_register_any(NULL, &vmstate_ihu_bluetooth, s);
}

static void ihu_bt_finalize(Object *obj)
{
    IHUBluetooth *s = CHARDEV_IHU_BLUETOOTH(obj);

    vmstate_unregister(NULL, &vmstate_ihu_bluetooth, s);
    timer_free(s->timer);
    fifo8_destroy(&s->out);
}

static void ihu_bt_accept_input(Chardev *chr)
{
    IHUBluetooth *s = CHARDEV_IHU_BLUETOOTH(chr);

    if (!fifo8_is_empty(&s->out) && !timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) +
                  REPLY_DELAY_US);
    }
}

static void ihu_bt_class_init(ObjectClass *klass, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(klass);

    cc->chr_write = ihu_bt_write;
    cc->chr_accept_input = ihu_bt_accept_input;
}

static const TypeInfo ihu_bt_types[] = {
    {
        .name = TYPE_CHARDEV_IHU_BLUETOOTH,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(IHUBluetooth),
        .instance_init = ihu_bt_init,
        .instance_finalize = ihu_bt_finalize,
        .class_init = ihu_bt_class_init,
    },
};
DEFINE_TYPES(ihu_bt_types)
