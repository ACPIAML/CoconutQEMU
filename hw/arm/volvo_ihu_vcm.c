/*
 * Volvo SPA+ IHU: the VCM, the car's module for mobile data and Wi-Fi
 *
 * It is on the car's Ethernet, together with the IHU, and is the IHU's gateway
 * and name server. The two exchange messages in UDP packets:
 *
 *   0 u16 service, 2 u16 operation, 4 u32 length of what follows,
 *   8 u32 handle of the sender, 12 u8 version (2), 13 u8 type, 14 u8 1 if the
 *   data is not encoded, 15 u8 0, 16- data in ASN.1 PER
 *
 * An answer has the handle of its request. Each message is acknowledged with
 * its first 13 bytes and type 0x70. Both sides also tell all others once per
 * second that they are there.
 *
 * It also is the car's GPS receiver. It knows the time, but has no position
 * unless it is given one, in degrees north and east: position=57.7,11.97
 *
 * The guest has no way to the host or to the internet, unless there is a
 * network backend for that:
 *
 *   -netdev user,id=net,net=198.18.0.0/16,host=198.18.32.1,dns=198.18.32.3
 *   -global volvo-ihu-vcm.internet=net
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "system/rtc.h"
#include "net/checksum.h"
#include "net/eth.h"
#include "net/net.h"

#define IP_NET          0xc6120000  /* 198.18.0.0/16 */
#define IP_NET_MASK     0xffff0000
#define IP_VCM          0xc6122001  /* 198.18.32.1 */
#define IP_DNS          0xc6122003  /* where the backend answers for it */
#define IP_BROADCAST    0xc612ffff

#define ARP_OP_REQUEST  1
#define ARP_OP_REPLY    2

#define PORT_MESSAGES   50000
#define PORT_DNS        53

#define ETH_IP_LEN      (ETH_HLEN + 20)
#define ETH_UDP_LEN     (ETH_IP_LEN + 8)
#define ETH_ARP_LEN     (ETH_HLEN + 28)
#define MAX_FRAME       1514

/* Offsets in messages */
#define MSG_SERVICE     0
#define MSG_OPERATION   2
#define MSG_LENGTH      4
#define MSG_HANDLE      8
#define MSG_VERSION     12
#define MSG_TYPE        13
#define MSG_RAW         14
#define MSG_DATA        16
#define MSG_LENGTH_FROM 8           /* what the length counts */

#define MSG_TYPE_GET        0x00
#define MSG_TYPE_SET        0x02
#define MSG_TYPE_RESPONSE   0x04
#define MSG_TYPE_NOTIFY     0x05
#define MSG_TYPE_PRESENCE   0x06
#define MSG_TYPE_ACK        0x70

#define NODE_VCM        1
#define PRESENCE_NS     NANOSECONDS_PER_SECOND
#define NETWORKS_PERIOD 5           /* seconds between lists of networks */

/* The high byte of an operation also tells the service, which is that | 0xa0 */
#define OP_CONNECTIVITY     0x030a
#define OP_INTERNET_SOURCE  0x030f
#define OP_WLAN_MODE        0x0400
#define OP_WLAN_NETWORKS    0x040d
#define OP_GNSS_POSITION    0x0902
#define OP_DOWNLOAD_STATUS  0x0b01

#define WLAN_MODE_CLIENT    1       /* use a network, do not make one */
#define WLAN_NAME           "Coconut"
#define WLAN_SIGNAL         60      /* dBm + 100 */
#define WLAN_SECURITY       5       /* seen in a car, probably WPA2 */

#define GPS_EPOCH           315964800   /* 6 January 1980 */
#define GPS_LEAP_SECONDS    18          /* since then */
#define WEEK_SECONDS        (7 * 24 * 60 * 60)
#define GNSS_NO_FIX         0
#define GNSS_FIX_3D         3
#define GNSS_SATELLITES     8           /* any number that is enough */
#define GNSS_UNKNOWN_COUNT  31
#define GNSS_UNKNOWN_DOP    255
#define GNSS_GOOD_DOP       10          /* 1.0 */

struct IHUVCMState {
    SysBusDevice parent_obj;

    NetClientState *car;        /* the car's Ethernet */
    NetClientState *outside;    /* the backend, if any */
    DeviceState *dim;           /* also on the car's Ethernet */
    char *internet;
    bool has_position;
    double latitude, longitude; /* degrees */
    QEMUTimer *timer;

    uint8_t guest_mac[ETH_ALEN];
    uint8_t presence;
    uint8_t wlan_mode;
    uint8_t networks_timer;
    uint16_t ip_id;
    uint32_t ihu;               /* its IP address, if it is there */
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUVCMState, IHU_VCM)

static const uint8_t vcm_mac[ETH_ALEN] = { 2, 0, 0, 0, 0x10, 1 };
static const uint8_t broadcast_mac[ETH_ALEN] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff
};

/* Data is packed without alignment, with the most significant bit first */
typedef struct Bits {
    uint8_t data[64];
    unsigned count;
} Bits;

static void put_bits(Bits *b, unsigned n, uint32_t value)
{
    while (n--) {
        if (extract32(value, n, 1)) {
            b->data[b->count / 8] |= 0x80 >> (b->count % 8);
        }
        b->count++;
    }
}

static bool vcm_online(IHUVCMState *s)
{
    return s->outside && s->wlan_mode == WLAN_MODE_CLIENT;
}

/* Send a UDP packet to the guest's network. The caller has put in the data. */
static void vcm_send_udp(IHUVCMState *s, uint8_t *frame, const uint8_t *mac,
                         uint32_t ip, uint16_t port, size_t len)
{
    uint8_t *iph = frame + ETH_HLEN, *udp = frame + ETH_IP_LEN;

    memcpy(frame, mac, ETH_ALEN);
    memcpy(frame + ETH_ALEN, vcm_mac, ETH_ALEN);
    stw_be_p(frame + 12, ETH_P_IP);
    memset(iph, 0, ETH_UDP_LEN - ETH_HLEN);
    iph[0] = 0x45;
    stw_be_p(iph + 2, ETH_UDP_LEN - ETH_HLEN + len);
    stw_be_p(iph + 4, s->ip_id++);
    iph[8] = 64;
    iph[9] = IP_PROTO_UDP;
    stl_be_p(iph + 12, IP_VCM);
    stl_be_p(iph + 16, ip);
    stw_be_p(udp, PORT_MESSAGES);
    stw_be_p(udp + 2, port);
    stw_be_p(udp + 4, 8 + len);
    net_checksum_calculate(frame, ETH_UDP_LEN + len, CSUM_IP | CSUM_UDP);
    qemu_send_packet(s->car, frame, ETH_UDP_LEN + len);
}

static void vcm_send_message(IHUVCMState *s, const uint8_t *request,
                             uint32_t ip, uint8_t type, const uint8_t *data,
                             size_t len)
{
    uint8_t frame[MAX_FRAME] = { 0 };
    uint8_t *msg = frame + ETH_UDP_LEN;

    memcpy(msg, request, MSG_TYPE);
    stl_be_p(msg + MSG_LENGTH, MSG_DATA - MSG_LENGTH_FROM + len);
    msg[MSG_TYPE] = type;
    if (len) {
        memcpy(msg + MSG_DATA, data, len);
    }
    vcm_send_udp(s, frame, s->guest_mac, ip, PORT_MESSAGES, MSG_DATA + len);
}

/* Time and position. The names of the flags are not known */
static void vcm_put_gnss(IHUVCMState *s, Bits *b)
{
    bool fix = s->has_position;
    int dop = fix ? GNSS_GOOD_DOP : GNSS_UNKNOWN_DOP;
    struct tm now;
    int64_t gps;
    int i, j;

    qemu_get_timedate(&now, 0);
    gps = mktimegm(&now) - GPS_EPOCH + GPS_LEAP_SECONDS;

    put_bits(b, 2, 0);              /* no extensions, as all the single 0s */
    put_bits(b, 1, 0);
    put_bits(b, 7, now.tm_year - 100);
    put_bits(b, 4, now.tm_mon);     /* from 0, as is the day */
    put_bits(b, 5, now.tm_mday - 1);
    put_bits(b, 5, now.tm_hour);
    put_bits(b, 6, now.tm_min);
    put_bits(b, 6, MIN(now.tm_sec, 59));

    put_bits(b, 1, 0);
    put_bits(b, 10, gps / WEEK_SECONDS % 1024);
    put_bits(b, 30, gps % WEEK_SECONDS * 1000);

    /* 180 degrees are 2^31. The numbers count from the lowest value */
    put_bits(b, 2, 0);
    put_bits(b, 32, MIN((s->longitude + 180) / 360 * 0x1p32, UINT32_MAX));
    put_bits(b, 32, (s->latitude + 90) / 180 * 0x1p31);
    put_bits(b, 16, 1000);          /* altitude in 0.1 m, from -100 m */

    put_bits(b, 1, 0);
    put_bits(b, 17, 0);             /* speed over ground */
    put_bits(b, 17, 0);
    put_bits(b, 18, 100000);        /* 0: this one can be negative */
    put_bits(b, 16, 0);             /* heading in 0.01 degrees */

    put_bits(b, 1, 0);
    put_bits(b, 2, 3);              /* probably: the times are valid, */
    put_bits(b, 4, fix ? 0xf : 0);  /* and the rest */
    put_bits(b, 1, 0);
    put_bits(b, 3, fix ? GNSS_FIX_3D : GNSS_NO_FIX);
    put_bits(b, 2, 0);

    /* Two systems, with six numbers of satellites that the guest adds up */
    put_bits(b, 1, 0);
    for (i = 0; i < 2; i++) {
        put_bits(b, 1, 0);
        for (j = 0; j < 6; j++) {
            put_bits(b, 5, i || j ? GNSS_UNKNOWN_COUNT :
                     fix ? GNSS_SATELLITES : 0);
        }
    }
    put_bits(b, 1, 0);
    for (i = 0; i < 4; i++) {
        put_bits(b, 8, dop);
    }
    put_bits(b, 7, 0);              /* no list of satellites */
}

/* The value of an operation. False if it is not known. */
static bool vcm_value(IHUVCMState *s, uint16_t operation, uint8_t type,
                      Bits *b)
{
    bool online = vcm_online(s);
    const char *name = WLAN_NAME;

    switch (operation) {
    case OP_CONNECTIVITY:
        put_bits(b, 1, online);
        return true;
    case OP_INTERNET_SOURCE:
        put_bits(b, 8, 0);
        return true;
    case OP_WLAN_MODE:
        put_bits(b, 1, 0);          /* no extensions */
        put_bits(b, 2, s->wlan_mode);
        return true;
    case OP_WLAN_NETWORKS:
        put_bits(b, 1, 0);
        if (type == MSG_TYPE_RESPONSE) {
            put_bits(b, 1, online); /* has the name of the current network */
            put_bits(b, 2, s->wlan_mode);
        }
        put_bits(b, 1, online);
        if (type == MSG_TYPE_RESPONSE && online) {
            put_bits(b, 6, strlen(name));
            for (int i = 0; name[i]; i++) {
                put_bits(b, 8, name[i]);
            }
        }
        put_bits(b, 7, online);     /* number of networks */
        if (online) {
            put_bits(b, 1, 0);
            put_bits(b, 1, 1);      /* tells if it is connected */
            put_bits(b, 6, strlen(name));
            for (int i = 0; name[i]; i++) {
                put_bits(b, 8, name[i]);
            }
            put_bits(b, 7, WLAN_SIGNAL);
            put_bits(b, 3, WLAN_SECURITY);
            put_bits(b, 1, 1);
        }
        return true;
    case OP_GNSS_POSITION:
        vcm_put_gnss(s, b);
        return true;
    case OP_DOWNLOAD_STATUS:
        put_bits(b, 1, 0);
        put_bits(b, 1, 0);          /* no list */
        put_bits(b, 2, 0);
        return true;
    }
    return false;
}

static void vcm_notify(IHUVCMState *s, uint16_t operation)
{
    uint8_t header[MSG_TYPE] = { 0 };
    uint8_t service = 0xa0 | operation >> 8;
    Bits b = { };

    if (s->ihu && vcm_value(s, operation, MSG_TYPE_NOTIFY, &b)) {
        stw_be_p(header + MSG_SERVICE, service);
        stw_be_p(header + MSG_OPERATION, operation);
        header[MSG_HANDLE] = service;
        header[MSG_HANDLE + 1] = operation;
        header[MSG_HANDLE + 2] = MSG_TYPE_NOTIFY;
        header[MSG_VERSION] = 2;
        vcm_send_message(s, header, s->ihu, MSG_TYPE_NOTIFY, b.data,
                         DIV_ROUND_UP(b.count, 8));
    }
}

static void vcm_message(IHUVCMState *s, const uint8_t *msg, size_t len,
                        uint32_t from)
{
    g_autoptr(GString) hex = NULL;
    uint16_t operation;
    uint8_t type;
    Bits b = { };

    if (len < MSG_DATA) {
        return;
    }
    operation = lduw_be_p(msg + MSG_OPERATION);
    type = msg[MSG_TYPE];
    if (type == MSG_TYPE_ACK || type == MSG_TYPE_PRESENCE) {
        return;
    }
    vcm_send_message(s, msg, from, MSG_TYPE_ACK, NULL, 0);

    if (type == MSG_TYPE_SET && operation == OP_WLAN_MODE && len > MSG_DATA) {
        s->wlan_mode = extract32(msg[MSG_DATA], 5, 2);
        vcm_value(s, operation, MSG_TYPE_RESPONSE, &b);
        vcm_send_message(s, msg, from, MSG_TYPE_RESPONSE, b.data,
                         DIV_ROUND_UP(b.count, 8));
        vcm_notify(s, OP_WLAN_MODE);
        vcm_notify(s, OP_CONNECTIVITY);
        vcm_notify(s, OP_WLAN_NETWORKS);
        return;
    }
    if (type == MSG_TYPE_GET &&
        vcm_value(s, operation, MSG_TYPE_RESPONSE, &b)) {
        vcm_send_message(s, msg, from, MSG_TYPE_RESPONSE, b.data,
                         DIV_ROUND_UP(b.count, 8));
        return;
    }
    hex = qemu_hexdump_line(NULL, msg + MSG_DATA, MIN(len - MSG_DATA, 64),
                            0, 0);
    qemu_log_mask(LOG_UNIMP, "VCM: operation %x type %x data %s\n",
                  operation, type, hex->str);
}

/* The IHU tells that it is there. Tell it how things are at the beginning. */
static void vcm_ihu_present(IHUVCMState *s, const uint8_t *data, uint32_t from)
{
    memcpy(s->guest_mac, data + ETH_ALEN, ETH_ALEN);
    if (!s->ihu) {
        s->ihu = from;
        vcm_notify(s, OP_WLAN_MODE);
        vcm_notify(s, OP_CONNECTIVITY);
    }
}

static void vcm_presence(void *opaque)
{
    IHUVCMState *s = opaque;
    uint8_t frame[MAX_FRAME] = { 0 };
    uint8_t *msg = frame + ETH_UDP_LEN;

    stw_be_p(msg + MSG_SERVICE, 0xffff);
    stw_be_p(msg + MSG_OPERATION, 0xff01);
    stl_be_p(msg + MSG_LENGTH, MSG_DATA + 4 - MSG_LENGTH_FROM);
    stl_be_p(msg + MSG_HANDLE, 0xff010600 | s->presence++);
    msg[MSG_VERSION] = 2;
    msg[MSG_TYPE] = MSG_TYPE_PRESENCE;
    msg[MSG_RAW] = 1;
    msg[MSG_DATA] = NODE_VCM;
    vcm_send_udp(s, frame, broadcast_mac, IP_BROADCAST, PORT_MESSAGES,
                 MSG_DATA + 4);
    vcm_notify(s, OP_GNSS_POSITION);
    if (++s->networks_timer >= NETWORKS_PERIOD) {
        s->networks_timer = 0;
        vcm_notify(s, OP_WLAN_NETWORKS);
    }
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PRESENCE_NS);
}

static bool vcm_is_arp_request(const uint8_t *data, size_t size)
{
    return size >= ETH_ARP_LEN && lduw_be_p(data + 12) == ETH_P_ARP &&
           lduw_be_p(data + ETH_HLEN + 6) == ARP_OP_REQUEST;
}

static void vcm_send_arp_reply(NetClientState *nc, const uint8_t *data,
                               const uint8_t *mac)
{
    const uint8_t *arp = data + ETH_HLEN;
    uint8_t frame[ETH_ZLEN] = { 0 };

    memcpy(frame, arp + 8, ETH_ALEN);
    memcpy(frame + ETH_ALEN, mac, ETH_ALEN);
    memcpy(frame + 12, data + 12, 2 + 6);       /* same kinds of address */
    stw_be_p(frame + ETH_HLEN + 6, ARP_OP_REPLY);
    memcpy(frame + ETH_HLEN + 8, mac, ETH_ALEN);
    memcpy(frame + ETH_HLEN + 14, arp + 24, 4);
    memcpy(frame + ETH_HLEN + 18, arp + 8, 10);
    qemu_send_packet(nc, frame, sizeof(frame));
}

bool volvo_ihu_arp_reply(NetClientState *nc, const uint8_t *data, size_t size,
                         uint32_t ip, const uint8_t *mac)
{
    if (!vcm_is_arp_request(data, size) ||
        ldl_be_p(data + ETH_HLEN + 24) != ip) {
        return false;
    }
    vcm_send_arp_reply(nc, data, mac);
    return true;
}

/* Give a packet a new address and correct its checksums */
static void vcm_change_address(uint8_t *frame, size_t size, unsigned offset,
                               uint32_t ip)
{
    stl_be_p(frame + ETH_HLEN + offset, ip);
    net_checksum_calculate(frame, size, CSUM_IP | CSUM_UDP | CSUM_TCP);
}

static bool vcm_is_ip(const uint8_t *data, size_t size)
{
    return size >= ETH_UDP_LEN && size <= MAX_FRAME &&
           lduw_be_p(data + 12) == ETH_P_IP && data[ETH_HLEN] == 0x45;
}

/* A frame from the guest */
static ssize_t vcm_car_receive(NetClientState *nc, const uint8_t *data,
                               size_t size)
{
    IHUVCMState *s = *(IHUVCMState **)(nc + 1);
    uint8_t frame[MAX_FRAME];
    uint32_t from, to;
    uint16_t port, len;
    uint8_t proto;

    if (volvo_ihu_arp_reply(s->car, data, size, IP_VCM, vcm_mac) ||
        volvo_ihu_dim_receive(s->dim, data, size) ||
        !vcm_is_ip(data, size)) {
        return size;
    }
    proto = data[ETH_HLEN + 9];
    from = ldl_be_p(data + ETH_HLEN + 12);
    to = ldl_be_p(data + ETH_HLEN + 16);
    port = lduw_be_p(data + ETH_IP_LEN + 2);
    memcpy(s->guest_mac, data + ETH_ALEN, ETH_ALEN);

    if (to == IP_VCM && proto == IP_PROTO_UDP && port == PORT_MESSAGES) {
        len = lduw_be_p(data + ETH_IP_LEN + 4);
        if (len >= 8 && ETH_IP_LEN + len <= size) {
            vcm_message(s, data + ETH_UDP_LEN, len - 8, from);
        }
        return size;
    }
    if (to == IP_BROADCAST && proto == IP_PROTO_UDP &&
        port == PORT_MESSAGES) {
        vcm_ihu_present(s, data, from);
        return size;
    }
    if (!vcm_online(s)) {
        return size;
    }
    if (to == IP_VCM && port == PORT_DNS &&
        (proto == IP_PROTO_UDP || proto == IP_PROTO_TCP)) {
        memcpy(frame, data, size);
        vcm_change_address(frame, size, 16, IP_DNS);
        qemu_send_packet(s->outside, frame, size);
    } else if ((to & IP_NET_MASK) != IP_NET && to >> 28 < 14 &&
               to >> 24 != 127 && to >> 24 != 0) {
        /* Other addresses in the car and local ones would be the host */
        qemu_send_packet(s->outside, data, size);
    }
    return size;
}

/* A frame from the internet, or a question who has the IHU's address */
static ssize_t vcm_outside_receive(NetClientState *nc, const uint8_t *data,
                                   size_t size)
{
    IHUVCMState *s = *(IHUVCMState **)(nc + 1);
    uint8_t frame[MAX_FRAME];

    if (vcm_is_arp_request(data, size)) {
        vcm_send_arp_reply(s->outside, data, vcm_mac);
    } else if (vcm_is_ip(data, size) && vcm_online(s)) {
        memcpy(frame, data, size);
        memcpy(frame, s->guest_mac, ETH_ALEN);
        memcpy(frame + ETH_ALEN, vcm_mac, ETH_ALEN);
        if (ldl_be_p(data + ETH_HLEN + 12) == IP_DNS) {
            vcm_change_address(frame, size, 12, IP_VCM);
        }
        qemu_send_packet(s->car, frame, size);
    }
    return size;
}

static NetClientInfo vcm_car_info = {
    .type = NET_CLIENT_DRIVER_NONE,
    .size = sizeof(NetClientState) + sizeof(IHUVCMState *),
    .receive = vcm_car_receive,
};

static NetClientInfo vcm_outside_info = {
    .type = NET_CLIENT_DRIVER_NONE,
    .size = sizeof(NetClientState) + sizeof(IHUVCMState *),
    .receive = vcm_outside_receive,
};

static NetClientState *vcm_new_client(IHUVCMState *s, NetClientInfo *info,
                                      NetClientState *peer, const char *name)
{
    NetClientState *nc = qemu_new_net_client(info, peer, TYPE_IHU_VCM, name);

    *(IHUVCMState **)(nc + 1) = s;
    return nc;
}

void volvo_ihu_vcm_connect(DeviceState *dev, NICConf *conf, DeviceState *dim)
{
    IHU_VCM(dev)->dim = dim;
    volvo_ihu_dim_connect(dim, IHU_VCM(dev)->car);
    conf->peers.ncs[0] = IHU_VCM(dev)->car;
    conf->peers.queues = 1;
}

static void vcm_realize(DeviceState *dev, Error **errp)
{
    IHUVCMState *s = IHU_VCM(dev);

    if (s->internet) {
        NetClientState *backend = qemu_find_netdev(s->internet);

        if (!backend || backend->peer) {
            error_setg(errp, "internet: no free network backend '%s'",
                       s->internet);
            return;
        }
        s->outside = vcm_new_client(s, &vcm_outside_info, backend,
                                    "vcm-internet");
    }
    s->car = vcm_new_client(s, &vcm_car_info, NULL, "vcm-car");
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcm_presence, s);
}

static void vcm_reset_hold(Object *obj, ResetType type)
{
    IHUVCMState *s = IHU_VCM(obj);

    memcpy(s->guest_mac, broadcast_mac, ETH_ALEN);
    s->presence = 0;
    s->wlan_mode = WLAN_MODE_CLIENT;
    s->networks_timer = 0;
    s->ip_id = 0;
    s->ihu = 0;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PRESENCE_NS);
}

static const VMStateDescription vmstate_vcm = {
    .name = "volvo-ihu-vcm",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(guest_mac, IHUVCMState, ETH_ALEN),
        VMSTATE_UINT8(presence, IHUVCMState),
        VMSTATE_UINT8(wlan_mode, IHUVCMState),
        VMSTATE_UINT8(networks_timer, IHUVCMState),
        VMSTATE_UINT16(ip_id, IHUVCMState),
        VMSTATE_UINT32(ihu, IHUVCMState),
        VMSTATE_TIMER_PTR(timer, IHUVCMState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property vcm_properties[] = {
    DEFINE_PROP_STRING("internet", IHUVCMState, internet),
};

static char *vcm_get_position(Object *obj, Error **errp)
{
    IHUVCMState *s = IHU_VCM(obj);

    return s->has_position ? g_strdup_printf("%.7f,%.7f", s->latitude,
                                             s->longitude) : g_strdup("");
}

/* Nothing if the car does not know where it is */
static void vcm_set_position(Object *obj, const char *value, Error **errp)
{
    IHUVCMState *s = IHU_VCM(obj);
    double latitude = 0, longitude = 0;
    const char *end;

    if (*value && (qemu_strtod_finite(value, &end, &latitude) ||
                   *end != ',' ||
                   qemu_strtod_finite(end + 1, NULL, &longitude) ||
                   fabs(latitude) > 90 || fabs(longitude) > 180)) {
        error_setg(errp, "a position is LATITUDE,LONGITUDE in degrees");
        return;
    }
    s->has_position = *value;
    s->latitude = latitude;
    s->longitude = longitude;
}

static void vcm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = vcm_realize;
    dc->vmsd = &vmstate_vcm;
    device_class_set_props(dc, vcm_properties);
    object_class_property_add_str(klass, "position", vcm_get_position,
                                  vcm_set_position);
    RESETTABLE_CLASS(klass)->phases.hold = vcm_reset_hold;
    /* Needs to be wired to the Ethernet controller */
    dc->user_creatable = false;
}

static const TypeInfo vcm_info = {
    .name = TYPE_IHU_VCM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IHUVCMState),
    .class_init = vcm_class_init,
};

static void vcm_register_types(void)
{
    type_register_static(&vcm_info);
}
type_init(vcm_register_types)
