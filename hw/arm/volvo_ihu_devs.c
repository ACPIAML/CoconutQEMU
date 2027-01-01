/*
 * Volvo SPA+ IHU: stand-ins for the chips around the SoC
 *
 * These follow the protocols as the bootloader uses them. They answer well
 * enough for it to continue, and do not model what the chips really do.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "chardev/char.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "system/runstate.h"
#include "migration/vmstate.h"

static void ihu_chr_reply(Chardev *chr, const uint8_t *buf, int len)
{
    if (qemu_chr_be_can_write(chr) >= len) {
        qemu_chr_be_write(chr, buf, len);
    }
}

/*
 * Sub-CPU link (HSCIF0)
 *
 *   sender: ENQ                                              ACK
 *   receiver:    ACK                                  ACK or NAK
 *   sender:          STX, length, payload, ETX, checksum
 *
 * The length counts everything after it. The checksum is the sum of the
 * length, payload and ETX. A payload starts with a command, a sub-command and
 * an address byte; replies have bit 7 set in the sub-command.
 *
 * Command 0xff carries function calls between programs ("Resona" in the
 * guest's log), some of which live on the sub-CPU. The sub-command is the
 * part called, and the data is:
 *
 *   0 caller, 1 part called, 2 version, 3 flags, 4 zero, 5-6 sequence number,
 *   7 part and 8 group and 9-10 number of the function, 11- arguments
 */
#define STX 0x02
#define ETX 0x03
#define ENQ 0x05
#define ACK 0x06
#define NAK 0x15

#define SUBCPU_ADDR_TO_MAIN 0x28

#define SUBCPU_HEADER       3   /* command, sub-command, address */
#define SUBCPU_MAX_DATA     40
#define SUBCPU_QUEUE_LEN    16
#define SUBCPU_TRAFFIC_MAX  (256 * KiB)     /* characters */

#define SUBCPU_CMD_CALL     0xff
#define CALL_HEADER         11
#define CALL_VERSION        0x24
#define PART_OUTPUT         1   /* on the sub-CPU, as is the next one */
#define PART_TINY_AUDIO     2
#define PART_AUDIO_MODE     9   /* AMM.exe */

typedef enum SubCPUState {
    SUBCPU_IDLE,
    SUBCPU_WAIT_STX,
    SUBCPU_WAIT_LENGTH,
    SUBCPU_WAIT_DATA,
    SUBCPU_SENT_ENQ,
    SUBCPU_SENT_DATA,
} SubCPUState;

typedef struct SubCPUMessage {
    uint8_t len;
    uint8_t payload[SUBCPU_HEADER + SUBCPU_MAX_DATA];
} SubCPUMessage;

struct IHUSubCPU {
    Chardev parent;

    uint32_t state;     /* SubCPUState */
    uint8_t buf[256];
    uint8_t len;
    uint8_t pos;
    SubCPUMessage queue[SUBCPU_QUEUE_LEN];
    uint8_t queue_head;
    uint8_t queue_used;
    uint16_t call_seq;
    qemu_irq display_power;
    DeviceState *dsp;
    DeviceState *car;
    DeviceState *camera;
    Notifier powerdown;
    QEMUTimer *power_off;
    bool switching_off;

    /* For the property with this name, and not part of the machine's state */
    GString *traffic;
    unsigned int traffic_lost;
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUSubCPU, CHARDEV_IHU_SUBCPU)

static const VMStateDescription vmstate_ihu_subcpu_message = {
    .name = "ihu-subcpu-message",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(len, SubCPUMessage),
        VMSTATE_BUFFER(payload, SubCPUMessage),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_ihu_subcpu = {
    .name = "ihu-subcpu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(state, IHUSubCPU),
        VMSTATE_BUFFER(buf, IHUSubCPU),
        VMSTATE_UINT8(len, IHUSubCPU),
        VMSTATE_UINT8(pos, IHUSubCPU),
        VMSTATE_STRUCT_ARRAY(queue, IHUSubCPU, SUBCPU_QUEUE_LEN, 1,
                             vmstate_ihu_subcpu_message, SubCPUMessage),
        VMSTATE_UINT8(queue_head, IHUSubCPU),
        VMSTATE_UINT8(queue_used, IHUSubCPU),
        VMSTATE_UINT16(call_seq, IHUSubCPU),
        VMSTATE_TIMER_PTR(power_off, IHUSubCPU),
        VMSTATE_BOOL(switching_off, IHUSubCPU),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_subcpu_powerdown(Notifier *notifier, void *data);
static void ihu_subcpu_power_off(void *opaque);

void volvo_ihu_subcpu_connect(Chardev *chr, qemu_irq display_power,
                              DeviceState *dsp)
{
    IHUSubCPU *s = CHARDEV_IHU_SUBCPU(chr);

    s->display_power = display_power;
    s->dsp = dsp;
    s->power_off = timer_new_ms(QEMU_CLOCK_VIRTUAL, ihu_subcpu_power_off, s);
    s->powerdown.notify = ihu_subcpu_powerdown;
    qemu_register_powerdown_notifier(&s->powerdown);
    vmstate_register_any(NULL, &vmstate_ihu_subcpu, s);
}

/*
 * Requests with a fixed answer. volvo_ihu_car.c and volvo_ihu_camera.c have
 * others
 */
static const struct {
    uint8_t cmd;
    uint8_t sub;
    uint8_t answer;         /* sub-command */
    uint8_t len;
    uint8_t data[SUBCPU_MAX_DATA];
} subcpu_answers[] = {
    /* The bootloader expects this */
    { 0x96, 0x1e, 0x9e, 1, { 0 } },
    /*
     * How the car is equipped. The sub-CPU sends this without being asked, and
     * the guest starts none of its applications before it has it. The values
     * are those that a unit had saved: hardware ID, radio region, FM range
     * (in 10 kHz) and step (in kHz), AM range and step (in kHz).
     */
    { 0x96, 0x0f, 0x8a, 36, {
        [0x00] = 3,
        [0x04] = 5, 1, 1, 1,
        [0x1a] = 8700 & 0xff, 8700 >> 8, 10800 & 0xff, 10800 >> 8, 100,
        [0x1f] = 531 & 0xff, 531 >> 8, 1602 & 0xff, 1602 >> 8, 9,
    } },
    /* Driver profile. 0 means not known, and the guest then waits for it */
    { 0xb5, 0x03, 0x83, 1, { 1 } },
    /* Volume compensation */
    { 0x91, 0x18, 0x98, 1, { 0 } },
    /* Driver's seat position */
    { 0xa4, 0x06, 0x86, 1, { 0 } },
    /* The guest shuts down: its programs have been told */
    { 0x81, 0x03, 0x83, 1, { 0 } },
};

/*
 * Each message is a line: time in ms, direction, command and sub-command, and
 * data. The direction is '<' from the guest, '>' to it, and '!' if the guest
 * has refused it.
 */
static void ihu_subcpu_record(IHUSubCPU *s, char direction,
                              const uint8_t *payload, int data_len)
{
    int i;

    if (s->traffic->len >= SUBCPU_TRAFFIC_MAX) {
        s->traffic_lost++;
        return;
    }
    g_string_append_printf(s->traffic, "%" PRId64 " %c %02x%02x ",
                           qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL), direction,
                           payload[0], payload[1]);
    for (i = 0; i < data_len; i++) {
        g_string_append_printf(s->traffic, "%02x", payload[SUBCPU_HEADER + i]);
    }
    g_string_append_c(s->traffic, '\n');
}

/*
 * What was said since this was last read. A last line can say "lost" and how
 * many messages there was no room for.
 */
static char *ihu_subcpu_get_traffic(Object *obj, Error **errp)
{
    IHUSubCPU *s = CHARDEV_IHU_SUBCPU(obj);
    char *text;

    if (s->traffic_lost) {
        g_string_append_printf(s->traffic, "lost %u\n", s->traffic_lost);
        s->traffic_lost = 0;
    }
    text = g_strndup(s->traffic->str, s->traffic->len);
    g_string_truncate(s->traffic, 0);
    return text;
}

/* Offer the oldest waiting message to the guest */
static void ihu_subcpu_kick(IHUSubCPU *s)
{
    if (s->state == SUBCPU_IDLE && s->queue_used) {
        s->state = SUBCPU_SENT_ENQ;
        ihu_chr_reply(CHARDEV(s), (const uint8_t[]) { ENQ }, 1);
    }
}

static void ihu_subcpu_queue(IHUSubCPU *s, uint8_t cmd, uint8_t sub,
                             const uint8_t *data, int len)
{
    SubCPUMessage *msg;

    assert(len <= SUBCPU_MAX_DATA);
    if (s->queue_used == SUBCPU_QUEUE_LEN) {
        qemu_log_mask(LOG_GUEST_ERROR, "sub-CPU: %02x %02x dropped, the guest "
                      "does not take messages\n", cmd, sub);
        return;
    }
    msg = &s->queue[(s->queue_head + s->queue_used++) % SUBCPU_QUEUE_LEN];
    msg->payload[0] = cmd;
    msg->payload[1] = sub;
    msg->payload[2] = SUBCPU_ADDR_TO_MAIN;
    memcpy(msg->payload + SUBCPU_HEADER, data, len);
    msg->len = SUBCPU_HEADER + len;
}

static void ihu_subcpu_queue_pop(IHUSubCPU *s)
{
    s->queue_head = (s->queue_head + 1) % SUBCPU_QUEUE_LEN;
    s->queue_used--;
}

/* Leaves room for answers in the queue */
bool volvo_ihu_subcpu_send(Chardev *chr, uint8_t cmd, uint8_t sub,
                           const uint8_t *data, int len)
{
    IHUSubCPU *s = CHARDEV_IHU_SUBCPU(chr);

    if (s->queue_used >= SUBCPU_QUEUE_LEN / 2) {
        return false;
    }
    ihu_subcpu_queue(s, cmd, sub, data, len);
    ihu_subcpu_kick(s);
    return true;
}

void volvo_ihu_subcpu_set_car(Chardev *chr, DeviceState *car,
                              DeviceState *camera)
{
    IHUSubCPU *s = CHARDEV_IHU_SUBCPU(chr);

    s->car = car;
    s->camera = camera;
}

/* The guest learns which button is pressed, and 0 when none is any more */
#define SUBCPU_CMD_BUTTON   0x01
#define BUTTON_PRESSED      0x81
#define BUTTON_HOME         0x5a

static void ihu_subcpu_home_button(void *opaque, int n, int level)
{
    IHUSubCPU *s = opaque;

    ihu_subcpu_queue(s, SUBCPU_CMD_BUTTON, BUTTON_PRESSED,
                     (const uint8_t[]) { level ? BUTTON_HOME : 0 }, 1);
    ihu_subcpu_kick(s);
}

qemu_irq volvo_ihu_subcpu_home_button(Chardev *chr)
{
    return qemu_allocate_irq(ihu_subcpu_home_button, CHARDEV_IHU_SUBCPU(chr),
                             0);
}

/*
 * Switching off. The guest is asked to shut down, stops its programs, saves
 * their data and says when it is done. That takes it about 25 seconds. It then
 * still parks the hard disk before it is ready to lose its power.
 *
 * The data of the request is the reason. Others than 0 make the guest forget
 * the user's data or go back to how it left the factory.
 */
#define SUBCPU_CMD_POWER    0x81
#define POWER_SHUT_DOWN     0x85
#define POWER_DONE          0x06
#define POWER_OFF_DELAY_MS  4000

static void ihu_subcpu_powerdown(Notifier *notifier, void *data)
{
    IHUSubCPU *s = container_of(notifier, IHUSubCPU, powerdown);

    if (!s->switching_off) {
        s->switching_off = true;
        ihu_subcpu_queue(s, SUBCPU_CMD_POWER, POWER_SHUT_DOWN,
                         (const uint8_t[]) { 0 }, 1);
        ihu_subcpu_kick(s);
    }
}

static void ihu_subcpu_power_off(void *opaque)
{
    qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
}

#define AUDIO_SOURCE_FM     0x11

/* What the guest calls each audio source, and how the sub-CPU names it */
static const struct {
    uint8_t id;
    uint8_t category;
    uint8_t kind;
} audio_sources[] = {
    { AUDIO_SOURCE_FM, 0x11, 0x01 },
    { 0x13, 0x11, 0x11 },   /* AM */
    { 0x16, 0x11, 0x21 },   /* MW */
    { 0x17, 0x11, 0x31 },   /* LW */
    { 0x18, 0x11, 0x41 },   /* SW */
    { 0x19, 0x11, 0x71 },   /* DAB */
    { 0x1b, 0x11, 0x61 },   /* Sirius */
    { 0x21, 0x12, 0x11 },   /* CD */
    { 0x22, 0x12, 0x12 },   /* CD with MP3 files */
    { 0x24, 0x12, 0x21 },   /* DVD */
    { 0x42, 0x17, 0x00 },   /* TV */
    { 0x51, 0x18, 0x00 },   /* AUX */
    { 0x53, 0x14, 0x11 },   /* USB */
    { 0x54, 0x15, 0x11 },   /* SD card */
    { 0x55, 0x1b, 0x11 },   /* iPod */
    { 0x56, 0x1c, 0x11 },   /* MTP */
    { 0x57, 0x1a, 0x00 },   /* Bluetooth audio */
    { 0x59, 0x12, 0x31 },   /* Blu-ray */
    { 0x5d, 0x1b, 0x13 },   /* CarPlay */
    { 0x81, 0x1e, 0x11 },   /* MirrorLink */
    { 0x86, 0x23, 0x00 },   /* Android Auto */
    { 0x91, 0x20, 0x00 },   /* DLNA */
    { 0x92, 0x21, 0x00 },   /* Qt applications */
    { 0xc1, 0x22, 0x00 },   /* Owner's manual */
};

/* Call a function of a program on the main CPU */
static void ihu_subcpu_call(IHUSubCPU *s, uint8_t from, uint8_t to,
                            uint32_t function, const uint8_t *args, int len)
{
    uint8_t out[SUBCPU_MAX_DATA] = { from, to, CALL_VERSION };

    assert(CALL_HEADER + len <= sizeof(out));
    stw_le_p(out + 5, s->call_seq++);
    out[7] = function >> 24;
    out[8] = function >> 16;
    stw_le_p(out + 9, function);
    memcpy(out + CALL_HEADER, args, len);
    ihu_subcpu_queue(s, SUBCPU_CMD_CALL, to, out, CALL_HEADER + len);
}

static void ihu_subcpu_called(IHUSubCPU *s, const uint8_t *data, int len)
{
    /* What to resume: two states, mode and source */
    static const uint8_t resume[] = { 0, 0, 0, AUDIO_SOURCE_FM };
    uint8_t outputs[4 + 6] = { 1 };     /* count, then 6 bytes for each */
    uint32_t function;
    int i;

    if (len < CALL_HEADER) {
        return;
    }
    function = data[7] << 24 | data[8] << 16 | lduw_le_p(data + 9);
    data += CALL_HEADER;
    len -= CALL_HEADER;
    switch (function) {
    case 0x01000001:
        /*
         * Connect a source to an output: output, source, state, flag. The
         * answer lists the sources that are connected.
         */
        if (len < 4) {
            break;
        }
        qemu_log_mask(LOG_UNIMP, "sub-CPU: output %d plays source %02x, "
                      "state %d, flag %d\n", data[0], data[1], data[2],
                      data[3]);
        for (i = 0; i < ARRAY_SIZE(audio_sources); i++) {
            if (audio_sources[i].id == data[1]) {
                outputs[4] = audio_sources[i].category;
                outputs[5] = audio_sources[i].kind;
                ihu_subcpu_call(s, PART_OUTPUT, PART_AUDIO_MODE, 0x01010000,
                                outputs, sizeof(outputs));
            }
        }
        break;
    case 0x02000000:
        /* What was playing before the unit was switched off? */
        ihu_subcpu_call(s, PART_TINY_AUDIO, PART_AUDIO_MODE, 0x02010000,
                        resume, sizeof(resume));
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "sub-CPU: call to function %08x\n", function);
        break;
    }
}

static void ihu_subcpu_message(IHUSubCPU *s)
{
    Chardev *chr = CHARDEV(s);
    uint8_t sum = s->len;
    int data_len = s->len - SUBCPU_HEADER - 2;
    int i;

    s->state = SUBCPU_IDLE;
    for (i = 0; i < s->len - 1; i++) {
        sum += s->buf[i];
    }
    if (data_len < 0 || s->buf[s->len - 2] != ETX ||
        s->buf[s->len - 1] != sum) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: malformed message\n", __func__);
        ihu_chr_reply(chr, (const uint8_t[]) { NAK }, 1);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "sub-CPU: request %02x %02x, %d data bytes\n",
                  s->buf[0], s->buf[1], data_len);
    ihu_subcpu_record(s, '<', s->buf, data_len);
    ihu_chr_reply(chr, (const uint8_t[]) { ACK }, 1);

    if (s->buf[0] == SUBCPU_CMD_CALL) {
        ihu_subcpu_called(s, s->buf + SUBCPU_HEADER, data_len);
    } else if (s->buf[0] == 0x9c && s->buf[1] == 0x01 && data_len) {
        qemu_set_irq(s->display_power, s->buf[SUBCPU_HEADER]);
    } else if (s->buf[0] == 0x95 && s->buf[1] == 0x04 && data_len && s->dsp) {
        /* Sound, whether it is for a touch, 0xff. The DSP gets the first two */
        volvo_ihu_dsp_sound(s->dsp, s->buf[SUBCPU_HEADER]);
    } else if (s->buf[0] == SUBCPU_CMD_POWER && s->buf[1] == POWER_DONE &&
               s->switching_off) {
        timer_mod(s->power_off, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  POWER_OFF_DELAY_MS);
    }
    if (s->car) {
        volvo_ihu_car_request(s->car, s->buf[0], s->buf[1]);
        volvo_ihu_camera_request(s->camera, s->buf[0], s->buf[1],
                                 s->buf + SUBCPU_HEADER, data_len);
    }
    for (i = 0; i < ARRAY_SIZE(subcpu_answers); i++) {
        if (s->buf[0] == subcpu_answers[i].cmd &&
            s->buf[1] == subcpu_answers[i].sub) {
            ihu_subcpu_queue(s, s->buf[0], subcpu_answers[i].answer,
                             subcpu_answers[i].data, subcpu_answers[i].len);
        }
    }
    ihu_subcpu_kick(s);
}

static void ihu_subcpu_send(IHUSubCPU *s)
{
    const SubCPUMessage *msg = &s->queue[s->queue_head];
    uint8_t out[sizeof(msg->payload) + 4];
    uint8_t len = msg->len + 2;
    uint8_t sum = len + ETX;
    int i;

    out[0] = STX;
    out[1] = len;
    for (i = 0; i < msg->len; i++) {
        out[2 + i] = msg->payload[i];
        sum += msg->payload[i];
    }
    out[2 + i] = ETX;
    out[3 + i] = sum;
    s->state = SUBCPU_SENT_DATA;
    ihu_chr_reply(CHARDEV(s), out, len + 2);
}

static void ihu_subcpu_byte(IHUSubCPU *s, uint8_t ch)
{
    const SubCPUMessage *msg;

    switch (s->state) {
    case SUBCPU_WAIT_LENGTH:
        s->len = ch;
        s->pos = 0;
        s->state = ch ? SUBCPU_WAIT_DATA : SUBCPU_IDLE;
        return;
    case SUBCPU_WAIT_DATA:
        s->buf[s->pos++] = ch;
        if (s->pos == s->len) {
            ihu_subcpu_message(s);
        }
        return;
    case SUBCPU_WAIT_STX:
        if (ch == STX) {
            s->state = SUBCPU_WAIT_LENGTH;
            return;
        }
        break;
    case SUBCPU_SENT_ENQ:
        if (ch == ACK) {
            ihu_subcpu_send(s);
            return;
        }
        break;
    case SUBCPU_SENT_DATA:
        msg = &s->queue[s->queue_head];
        ihu_subcpu_record(s, ch == ACK ? '>' : '!', msg->payload,
                          msg->len - SUBCPU_HEADER);
        /* Whatever the answer is, do not send this one again */
        ihu_subcpu_queue_pop(s);
        s->state = SUBCPU_IDLE;
        if (ch != ENQ) {
            ihu_subcpu_kick(s);
            return;
        }
        break;
    default:
        break;
    }
    /* A new request goes first. What is waiting is offered again after it */
    s->state = SUBCPU_IDLE;
    if (ch == ENQ) {
        s->state = SUBCPU_WAIT_STX;
        ihu_chr_reply(CHARDEV(s), (const uint8_t[]) { ACK }, 1);
    }
}

static int ihu_subcpu_write(Chardev *chr, const uint8_t *buf, int len)
{
    IHUSubCPU *s = CHARDEV_IHU_SUBCPU(chr);
    int i;

    for (i = 0; i < len; i++) {
        ihu_subcpu_byte(s, buf[i]);
    }
    return len;
}

static void ihu_subcpu_init(Object *obj)
{
    CHARDEV_IHU_SUBCPU(obj)->traffic = g_string_new(NULL);
}

static void ihu_subcpu_finalize(Object *obj)
{
    g_string_free(CHARDEV_IHU_SUBCPU(obj)->traffic, true);
}

static void ihu_subcpu_class_init(ObjectClass *klass, const void *data)
{
    CHARDEV_CLASS(klass)->chr_write = ihu_subcpu_write;
    object_class_property_add_str(klass, "traffic", ihu_subcpu_get_traffic,
                                  NULL);
}

/*
 * FPGA on the external bus. Registers read back what was written, apart from
 * a serial port to another chip: a frame is written to 0xd30 (bit 15: write,
 * bits 14-8: register, bits 7-0: data) and its answer is read from 0xd20. That
 * is the INAP375T, which sends picture and network to the driver display. Its
 * link is always up.
 *
 * There is also a 16550 at 0x400, one register every two bytes. Nothing is
 * connected to it. Its driver serves interrupts until none is pending, so the
 * registers have to say that.
 */
#define FPGA_SIZE       0x1000
#define FPGA_UART_IIR   0x404   /* FCR when written */
#define   UART_NO_IRQ           0x01
#define   UART_FIFO             0x01
#define   UART_FIFO_ON          0xc0
#define FPGA_UART_LSR   0x40a
#define   UART_SENT             0x60
#define FPGA_UART_MSR   0x40c
#define FPGA_SPI_STATUS 0xd14
#define   SPI_RX_READY      1
#define FPGA_SPI_RX     0xd20
#define FPGA_SPI_TX     0xd30
#define INAP_LINK       0x4a
#define INAP_STATUS     0x50
#define   INAP_OK           0x02    /* in both */

struct IHUFPGAState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint8_t mem[FPGA_SIZE];
    uint8_t spi_regs[128];
    uint8_t spi_rx;
    bool spi_ready;
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUFPGAState, IHU_FPGA)

static uint64_t ihu_fpga_read(void *opaque, hwaddr offset, unsigned size)
{
    IHUFPGAState *s = opaque;

    switch (offset) {
    case FPGA_SPI_STATUS:
        return s->spi_ready ? SPI_RX_READY : 0;
    case FPGA_SPI_RX:
        s->spi_ready = false;
        return s->spi_rx;
    case FPGA_UART_IIR:
        return UART_NO_IRQ |
               (s->mem[FPGA_UART_IIR] & UART_FIFO ? UART_FIFO_ON : 0);
    case FPGA_UART_LSR:
        return UART_SENT;
    case FPGA_UART_MSR:
        return 0;
    }
    qemu_log_mask(LOG_UNIMP, "FPGA: read%d %03x\n", size * 8, (int)offset);
    return ldn_le_p(s->mem + offset, size);
}

static void ihu_fpga_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    IHUFPGAState *s = opaque;
    uint8_t reg = extract32(value, 8, 7);

    if (offset == FPGA_SPI_TX) {
        s->spi_rx = s->spi_regs[reg];
        if (reg == INAP_LINK || reg == INAP_STATUS) {
            s->spi_rx |= INAP_OK;
        }
        if (value & 0x8000) {
            s->spi_regs[reg] = value;
        }
        s->spi_ready = true;
        return;
    }
    qemu_log_mask(LOG_UNIMP, "FPGA: write%d %03x = %x\n", size * 8,
                  (int)offset, (unsigned)value);
    stn_le_p(s->mem + offset, size, value);
}

static const MemoryRegionOps ihu_fpga_ops = {
    .read = ihu_fpga_read,
    .write = ihu_fpga_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void ihu_fpga_reset_hold(Object *obj, ResetType type)
{
    IHUFPGAState *s = IHU_FPGA(obj);

    memset(s->mem, 0, sizeof(s->mem));
    memset(s->spi_regs, 0, sizeof(s->spi_regs));
    s->spi_ready = false;
}

static void ihu_fpga_init(Object *obj)
{
    IHUFPGAState *s = IHU_FPGA(obj);

    memory_region_init_io(&s->iomem, obj, &ihu_fpga_ops, s, TYPE_IHU_FPGA,
                          FPGA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_ihu_fpga = {
    .name = "ihu-fpga",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(mem, IHUFPGAState),
        VMSTATE_BUFFER(spi_regs, IHUFPGAState),
        VMSTATE_UINT8(spi_rx, IHUFPGAState),
        VMSTATE_BOOL(spi_ready, IHUFPGAState),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_fpga_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->vmsd = &vmstate_ihu_fpga;
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = ihu_fpga_reset_hold;
}

/*
 * The SoC's SH-4 core, which plays the startup animations. It is driven through
 * two mailboxes in shared RAM, one per animation player:
 *
 *   0x000 command
 *   0x080 the last command the SH-4 has seen
 *   0x084 state
 *   0x088 frame counters: last frame and current frame
 *   0x090 five error codes
 *
 * No SH-4 code runs here: a started animation is over at once.
 *
 * Later it cancels noise and mixes sounds. Windows CE watches that in a third
 * block:
 *
 *   0x008 1 while the program runs
 *   0x080 noise cancelling: time in ms, 0x0c4 mode, 0 is off
 *   0x100 sounds: time in ms
 *
 * If a time stands still, the guest writes a report to its log, stops some
 * audio channels and resets the SH-4, again and again. Noise cancelling is off,
 * so only the other time is needed.
 */
#define SH_MBOX_SIZE    0x200
#define SH_MBOX_PLAYER  0x100
#define SH_MBOX_COMMAND 0x00
#define SH_MBOX_SEEN    0x80
#define SH_MBOX_STATE   0x84
#define   SH_STOP       0x55000155  /* also the state when stopped */
#define   SH_START      0x55000255  /* also the state when playing */

#define SH_STATUS_SIZE  0x300
#define SH_STATUS_RUNS  0x008
#define SH_STATUS_TICK  0x100

struct IHUSHMailboxState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint8_t mem[SH_MBOX_SIZE];
    MemoryRegion status_iomem;
    uint8_t status[SH_STATUS_SIZE];
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUSHMailboxState, IHU_SH_MAILBOX)

static uint64_t ihu_sh_mailbox_read(void *opaque, hwaddr offset, unsigned size)
{
    IHUSHMailboxState *s = opaque;

    return ldn_le_p(s->mem + offset, size);
}

static void ihu_sh_mailbox_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    IHUSHMailboxState *s = opaque;
    uint8_t *player = s->mem + (offset & SH_MBOX_PLAYER);

    stn_le_p(s->mem + offset, size, value);
    if (offset % SH_MBOX_PLAYER == SH_MBOX_COMMAND && size == 4) {
        stl_le_p(player + SH_MBOX_SEEN, value);
        if (value == SH_START || value == SH_STOP) {
            stl_le_p(player + SH_MBOX_STATE, value);
        }
    }
}

static const MemoryRegionOps ihu_sh_mailbox_ops = {
    .read = ihu_sh_mailbox_read,
    .write = ihu_sh_mailbox_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t ihu_sh_status_read(void *opaque, hwaddr offset, unsigned size)
{
    IHUSHMailboxState *s = opaque;

    if (offset == SH_STATUS_TICK && ldl_le_p(s->status + SH_STATUS_RUNS) == 1) {
        return (uint32_t)qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    }
    return ldn_le_p(s->status + offset, size);
}

static void ihu_sh_status_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    IHUSHMailboxState *s = opaque;

    stn_le_p(s->status + offset, size, value);
}

static const MemoryRegionOps ihu_sh_status_ops = {
    .read = ihu_sh_status_read,
    .write = ihu_sh_status_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void ihu_sh_mailbox_reset_hold(Object *obj, ResetType type)
{
    IHUSHMailboxState *s = IHU_SH_MAILBOX(obj);

    memset(s->mem, 0, sizeof(s->mem));
    memset(s->status, 0, sizeof(s->status));
}

static void ihu_sh_mailbox_init(Object *obj)
{
    IHUSHMailboxState *s = IHU_SH_MAILBOX(obj);

    memory_region_init_io(&s->iomem, obj, &ihu_sh_mailbox_ops, s,
                          TYPE_IHU_SH_MAILBOX, SH_MBOX_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->status_iomem, obj, &ihu_sh_status_ops, s,
                          "volvo-ihu-sh-status", SH_STATUS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->status_iomem);
}

static const VMStateDescription vmstate_ihu_sh_mailbox = {
    .name = "ihu-sh-mailbox",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(mem, IHUSHMailboxState),
        VMSTATE_BUFFER_V(status, IHUSHMailboxState, 2),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_sh_mailbox_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->vmsd = &vmstate_ihu_sh_mailbox;
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = ihu_sh_mailbox_reset_hold;
}

static const TypeInfo ihu_types[] = {
    {
        .name = TYPE_CHARDEV_IHU_SUBCPU,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(IHUSubCPU),
        .instance_init = ihu_subcpu_init,
        .instance_finalize = ihu_subcpu_finalize,
        .class_init = ihu_subcpu_class_init,
    }, {
        .name = TYPE_IHU_FPGA,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IHUFPGAState),
        .instance_init = ihu_fpga_init,
        .class_init = ihu_fpga_class_init,
    }, {
        .name = TYPE_IHU_SH_MAILBOX,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IHUSHMailboxState),
        .instance_init = ihu_sh_mailbox_init,
        .class_init = ihu_sh_mailbox_class_init,
    },
};
DEFINE_TYPES(ihu_types)
