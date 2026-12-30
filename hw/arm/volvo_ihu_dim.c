/*
 * Volvo SPA+ IHU: the DIM, the driver display behind the steering wheel
 *
 * The IHU sends it a picture, for the map, which is the second output of the
 * display unit. Texts and icons come over the car's Ethernet: the DIM is a TCP
 * server, and gets messages with the same header as those of the VCM. The data
 * is not encoded.
 *
 * The DIM answers when it has got the screen of an app. The IHU sends the next
 * one after that, or the same one again if there is no answer within 0.8 s. It
 * would miss an answer that comes at once, as it only starts to wait after it
 * has sent the message. It takes any answer for the one it waits for, so other
 * messages must not get one.
 *
 * There is only as much TCP here as one connection on a network without losses
 * needs: a segment that is not the next one is dropped, and nothing is sent
 * twice.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "net/checksum.h"
#include "net/eth.h"
#include "net/net.h"

#define IP_DIM          0xc6121801  /* 198.18.24.1 */
#define PORT_MESSAGES   50000

#define IP_LEN          20
#define TCP_LEN         20
#define ETH_IP_LEN      (ETH_HLEN + IP_LEN)
#define ETH_TCP_LEN     (ETH_IP_LEN + TCP_LEN)
#define TCP_WINDOW      0xffff
#define TCP_FIRST_SEQ   1

/* The header of a message, see volvo_ihu_vcm.c */
#define MSG_OPERATION   2
#define MSG_LENGTH      4
#define MSG_HANDLE      8
#define MSG_VERSION     12
#define MSG_TYPE        13
#define MSG_RAW         14
#define MSG_DATA        16
#define MSG_LENGTH_FROM 8
#define MSG_MAX         0x64000     /* the size of the IHU's buffer */
#define KEPT_MAX        (4 * KiB)   /* no pictures, but all texts */

#define MSG_TYPE_RESPONSE   0x04
#define MSG_TYPE_ERROR      0xe0

#define SERVICE_DIM         0xba
#define OP_APP              0x0a01  /* the whole screen of an app */
#define OP_SOUND            0x0a05  /* what is playing */
#define OP_NAVIGATION       0x0a06
#define OP_RESPONSE         0x0a07
#define RESPONSE_LEN        (MSG_DATA + 5)
#define RESPONSE_ACK        0xaa
#define RESPONSE_NS         (50 * SCALE_MS)

/* The last message of a kind */
typedef struct DIMMessage {
    uint32_t len;
    uint8_t data[KEPT_MAX];
} DIMMessage;

struct IHUDIMState {
    SysBusDevice parent_obj;

    NetClientState *nc;         /* the car's Ethernet */
    QEMUTimer *timer;           /* sends the answer */

    bool connected;
    /* Addresses and ports, from the beginning of a frame of the IHU */
    uint8_t peer[ETH_IP_LEN + 4];
    uint16_t ip_id;
    uint32_t receive_next;      /* sequence numbers */
    uint32_t send_next;

    uint8_t header[MSG_DATA];   /* of the message that is arriving */
    uint32_t received;          /* how much of it is here */
    DIMMessage arriving, sound, navigation;
    uint32_t handle;            /* of the message to answer */
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUDIMState, IHU_DIM)

static const uint8_t dim_mac[ETH_ALEN] = { 2, 0, 0, 0, 0x18, 1 };

/* Send a segment to where a frame of the guest has come from */
static void dim_send(IHUDIMState *s, const uint8_t *to, uint8_t flags,
                     uint32_t seq, uint32_t ack, const uint8_t *data,
                     size_t len)
{
    uint8_t frame[ETH_TCP_LEN + RESPONSE_LEN] = { 0 };
    uint8_t *ip = frame + ETH_HLEN, *tcp = frame + ETH_IP_LEN;
    size_t size = ETH_TCP_LEN + len;

    assert(size <= sizeof(frame));
    memcpy(frame, to + ETH_ALEN, ETH_ALEN);
    memcpy(frame + ETH_ALEN, dim_mac, ETH_ALEN);
    stw_be_p(frame + 12, ETH_P_IP);
    ip[0] = 0x45;
    stw_be_p(ip + 2, size - ETH_HLEN);
    stw_be_p(ip + 4, s->ip_id++);
    ip[8] = 64;
    ip[9] = IP_PROTO_TCP;
    stl_be_p(ip + 12, IP_DIM);
    memcpy(ip + 16, to + ETH_HLEN + 12, 4);
    memcpy(tcp, to + ETH_IP_LEN + 2, 2);
    memcpy(tcp + 2, to + ETH_IP_LEN, 2);
    stl_be_p(tcp + 4, seq);
    stl_be_p(tcp + 8, ack);
    stw_be_p(tcp + 12, TCP_LEN / 4 << 12 | flags);
    stw_be_p(tcp + 14, TCP_WINDOW);
    if (len) {
        memcpy(frame + ETH_TCP_LEN, data, len);
    }
    net_checksum_calculate(frame, size, CSUM_IP | CSUM_TCP);
    /* The shortest frame has no room for less */
    qemu_send_packet(s->nc, frame, MAX(size, ETH_ZLEN));
}

static void dim_answer(void *opaque)
{
    IHUDIMState *s = opaque;
    uint8_t answer[RESPONSE_LEN] = { 0 };

    stw_be_p(answer, SERVICE_DIM);
    stw_be_p(answer + MSG_OPERATION, OP_RESPONSE);
    stl_be_p(answer + MSG_LENGTH, RESPONSE_LEN - MSG_LENGTH_FROM);
    stl_be_p(answer + MSG_HANDLE, s->handle);
    answer[MSG_VERSION] = 2;
    answer[MSG_TYPE] = MSG_TYPE_RESPONSE;
    answer[MSG_RAW] = 1;
    answer[MSG_DATA] = 1;       /* version, and two bytes for a number */
    answer[MSG_DATA + 3] = RESPONSE_ACK;
    dim_send(s, s->peer, TH_ACK | TH_PUSH, s->send_next, s->receive_next,
             answer, RESPONSE_LEN);
    s->send_next += RESPONSE_LEN;
}

static void dim_disconnect(IHUDIMState *s)
{
    s->connected = false;
    s->received = 0;
    s->sound.len = 0;
    s->navigation.len = 0;
    timer_del(s->timer);
}

/* All of a message is here */
static void dim_message(IHUDIMState *s)
{
    uint16_t operation = lduw_be_p(s->header + MSG_OPERATION);
    DIMMessage *kept = NULL;

    if (s->header[MSG_TYPE] == MSG_TYPE_ERROR) {
        return;                 /* The IHU has given up on a message */
    }
    switch (operation) {
    case OP_APP:
        s->handle = ldl_be_p(s->header + MSG_HANDLE);
        timer_mod(s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RESPONSE_NS);
        break;
    case OP_SOUND:
        kept = &s->sound;
        break;
    case OP_NAVIGATION:
        kept = &s->navigation;
        break;
    }
    if (kept) {
        kept->len = MIN(s->received - MSG_DATA, KEPT_MAX);
        memcpy(kept->data, s->arriving.data, kept->len);
    } else {
        qemu_log_mask(LOG_UNIMP, "DIM: operation %x with %u bytes\n",
                      operation, s->received);
    }
}

/* Returns false if this cannot be a message */
static bool dim_data(IHUDIMState *s, const uint8_t *data, size_t len)
{
    while (len) {
        uint32_t size, part;

        if (s->received < MSG_DATA) {
            part = MIN(len, MSG_DATA - s->received);
            memcpy(s->header + s->received, data, part);
        } else {
            size = ldl_be_p(s->header + MSG_LENGTH) + MSG_LENGTH_FROM;
            part = MIN(len, size - s->received);
            if (s->received - MSG_DATA < KEPT_MAX) {
                memcpy(s->arriving.data + s->received - MSG_DATA, data,
                       MIN(part, KEPT_MAX - (s->received - MSG_DATA)));
            }
        }
        s->received += part;
        data += part;
        len -= part;
        if (s->received < MSG_DATA) {
            break;
        }
        size = ldl_be_p(s->header + MSG_LENGTH);
        if (size < MSG_DATA - MSG_LENGTH_FROM || size > MSG_MAX) {
            qemu_log_mask(LOG_GUEST_ERROR, "DIM: message of %u bytes\n", size);
            return false;
        }
        if (s->received == size + MSG_LENGTH_FROM) {
            dim_message(s);
            s->received = 0;
        }
    }
    return true;
}

static void dim_segment(IHUDIMState *s, const uint8_t *frame, size_t size)
{
    const uint8_t *tcp = frame + ETH_IP_LEN;
    size_t header = (tcp[12] >> 4) * 4;
    uint32_t seq = ldl_be_p(tcp + 4);
    uint8_t flags = tcp[13];
    const uint8_t *data = tcp + header;
    uint32_t len, known;

    if (header < TCP_LEN || size < ETH_IP_LEN + header) {
        return;
    }
    len = size - ETH_IP_LEN - header;

    if ((flags & TH_SYN) && lduw_be_p(tcp + 2) == PORT_MESSAGES) {
        /* If there was a connection, the IHU has forgotten it */
        dim_disconnect(s);
        s->connected = true;
        memcpy(s->peer, frame, sizeof(s->peer));
        s->receive_next = seq + 1;
        s->send_next = TCP_FIRST_SEQ + 1;
        dim_send(s, frame, TH_SYN | TH_ACK, TCP_FIRST_SEQ,
                 s->receive_next, NULL, 0);
        return;
    }
    /* The address of the IHU and both ports */
    if (!s->connected ||
        memcmp(frame + ETH_HLEN + 12, s->peer + ETH_HLEN + 12, 4) ||
        memcmp(tcp, s->peer + ETH_IP_LEN, 4)) {
        if (!(flags & TH_RST)) {
            len += !!(flags & TH_SYN) + !!(flags & TH_FIN);
            dim_send(s, frame, TH_RST | TH_ACK, ldl_be_p(tcp + 8),
                     seq + len, NULL, 0);
        }
        return;
    }
    if (flags & TH_RST) {
        dim_disconnect(s);
        return;
    }

    known = s->receive_next - seq;
    if (known > len || (len && known == len && !(flags & TH_FIN))) {
        /* Not the next one, or an old one to see if the DIM is still there */
        dim_send(s, frame, TH_ACK, s->send_next, s->receive_next, NULL, 0);
        return;
    }
    data += known;
    len -= known;
    if (len) {
        s->receive_next += len;
        dim_send(s, frame, TH_ACK, s->send_next, s->receive_next, NULL, 0);
        if (!dim_data(s, data, len)) {
            dim_send(s, frame, TH_RST | TH_ACK, s->send_next,
                     s->receive_next, NULL, 0);
            dim_disconnect(s);
            return;
        }
    }
    if (flags & TH_FIN) {
        s->receive_next++;
        dim_send(s, frame, TH_FIN | TH_ACK, s->send_next, s->receive_next,
                 NULL, 0);
        dim_disconnect(s);
    }
}

/* A frame from the guest. Returns whether it was for the DIM. */
bool volvo_ihu_dim_receive(DeviceState *dev, const uint8_t *data, size_t size)
{
    IHUDIMState *s = IHU_DIM(dev);
    const uint8_t *ip = data + ETH_HLEN;
    size_t len;

    if (volvo_ihu_arp_reply(s->nc, data, size, IP_DIM, dim_mac)) {
        return true;
    }
    if (size < ETH_TCP_LEN || lduw_be_p(data + 12) != ETH_P_IP ||
        ip[0] != 0x45 || ldl_be_p(ip + 16) != IP_DIM) {
        return false;
    }
    /* Short frames have padding */
    len = ETH_HLEN + lduw_be_p(ip + 2);
    if (ip[9] == IP_PROTO_TCP && len >= ETH_TCP_LEN && len <= size) {
        dim_segment(s, data, len);
    }
    return true;
}

void volvo_ihu_dim_connect(DeviceState *dev, NetClientState *nc)
{
    IHU_DIM(dev)->nc = nc;
}

static void dim_reset_hold(Object *obj, ResetType type)
{
    IHUDIMState *s = IHU_DIM(obj);

    dim_disconnect(s);
    s->ip_id = 0;
}

static void dim_realize(DeviceState *dev, Error **errp)
{
    IHUDIMState *s = IHU_DIM(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dim_answer, s);
}

static bool dim_get_connected(Object *obj, Error **errp)
{
    return IHU_DIM(obj)->connected;
}

/* The data of a message in hexadecimal digits */
static char *dim_digits(DIMMessage *message)
{
    GString *text = g_string_sized_new(message->len * 2 + 1);

    for (int i = 0; i < message->len; i++) {
        g_string_append_printf(text, "%02x", message->data[i]);
    }
    return g_string_free(text, false);
}

static char *dim_get_sound(Object *obj, Error **errp)
{
    return dim_digits(&IHU_DIM(obj)->sound);
}

static char *dim_get_navigation(Object *obj, Error **errp)
{
    return dim_digits(&IHU_DIM(obj)->navigation);
}

static bool dim_message_valid(void *opaque, int version_id)
{
    DIMMessage *message = opaque;

    return message->len <= KEPT_MAX;
}

static const VMStateDescription vmstate_dim_message = {
    .name = "volvo-ihu-dim-message",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(len, DIMMessage),
        VMSTATE_VALIDATE("a message fits", dim_message_valid),
        VMSTATE_BUFFER(data, DIMMessage),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_dim = {
    .name = "volvo-ihu-dim",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, IHUDIMState),
        VMSTATE_BOOL(connected, IHUDIMState),
        VMSTATE_BUFFER(peer, IHUDIMState),
        VMSTATE_UINT16(ip_id, IHUDIMState),
        VMSTATE_UINT32(receive_next, IHUDIMState),
        VMSTATE_UINT32(send_next, IHUDIMState),
        VMSTATE_BUFFER(header, IHUDIMState),
        VMSTATE_UINT32(received, IHUDIMState),
        VMSTATE_STRUCT(arriving, IHUDIMState, 1, vmstate_dim_message,
                       DIMMessage),
        VMSTATE_STRUCT(sound, IHUDIMState, 1, vmstate_dim_message, DIMMessage),
        VMSTATE_STRUCT(navigation, IHUDIMState, 1, vmstate_dim_message,
                       DIMMessage),
        VMSTATE_UINT32(handle, IHUDIMState),
        VMSTATE_END_OF_LIST()
    },
};

static void dim_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = dim_realize;
    dc->vmsd = &vmstate_dim;
    object_class_property_add_bool(klass, "connected", dim_get_connected,
                                   NULL);
    object_class_property_add_str(klass, "sound", dim_get_sound, NULL);
    object_class_property_add_str(klass, "navigation", dim_get_navigation,
                                  NULL);
    RESETTABLE_CLASS(klass)->phases.hold = dim_reset_hold;
    /* Needs to be wired to the car's Ethernet */
    dc->user_creatable = false;
}

static const TypeInfo dim_info = {
    .name = TYPE_IHU_DIM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IHUDIMState),
    .class_init = dim_class_init,
};

static void dim_register_types(void)
{
    type_register_static(&dim_info);
}
type_init(dim_register_types)
