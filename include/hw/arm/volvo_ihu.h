/*
 * Volvo SPA+ IHU: stand-ins for the chips around the SoC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_VOLVO_IHU_H
#define HW_ARM_VOLVO_IHU_H

#include "exec/hwaddr.h"
#include "net/net.h"
#include "target/arm/cpu-qom.h"

/* Character devices that answer like the chip on the other end */
#define TYPE_CHARDEV_IHU_SUBCPU "chardev-ihu-subcpu"
#define TYPE_CHARDEV_IHU_LVDS   "chardev-ihu-lvds"
#define TYPE_CHARDEV_IHU_BLUETOOTH "chardev-ihu-bluetooth"

/* The centre display is on the far side of the LVDS link */
#define TYPE_IHU_DISPLAY    "volvo-ihu-display"
void volvo_ihu_lvds_connect(Chardev *chr, DeviceState *display);
void volvo_ihu_subcpu_connect(Chardev *chr, qemu_irq display_power,
                              DeviceState *dsp);
qemu_irq volvo_ihu_subcpu_home_button(Chardev *chr);
void volvo_ihu_subcpu_set_car(Chardev *chr, DeviceState *car,
                              DeviceState *camera);
/* Returns whether there was room for the message */
bool volvo_ihu_subcpu_send(Chardev *chr, uint8_t cmd, uint8_t sub,
                           const uint8_t *data, int len);

/* Speed, gear and other signals of the car, sent through the sub-CPU */
#define TYPE_IHU_CAR        "volvo-ihu-car"
#define TYPE_IHU_EXECUTION  "volvo-ihu-execution"
void volvo_ihu_car_connect(DeviceState *dev, Chardev *subcpu,
                           DeviceState *camera);
void volvo_ihu_car_request(DeviceState *dev, uint8_t cmd, uint8_t sub);

/* The parking cameras. Their picture goes to the SoC's video input */
#define TYPE_IHU_CAMERA     "volvo-ihu-camera"
void volvo_ihu_camera_connect(DeviceState *dev, Chardev *subcpu);
void volvo_ihu_camera_request(DeviceState *dev, uint8_t cmd, uint8_t sub,
                              const uint8_t *data, int len);
void volvo_ihu_camera_reverse(DeviceState *dev, bool reverse);
const uint32_t *volvo_ihu_camera_picture(void *opaque, unsigned *width,
                                         unsigned *height);

/* The car's Ethernet, with the module for mobile data at the other end */
#define TYPE_IHU_VCM        "volvo-ihu-vcm"
void volvo_ihu_vcm_connect(DeviceState *dev, NICConf *conf, DeviceState *dim);
/* If a frame asks for the address of ip, tell it. Returns whether it did. */
bool volvo_ihu_arp_reply(NetClientState *nc, const uint8_t *data, size_t size,
                         uint32_t ip, const uint8_t *mac);

/* The driver display, on the same network */
#define TYPE_IHU_DIM        "volvo-ihu-dim"
void volvo_ihu_dim_connect(DeviceState *dev, NetClientState *nc);
bool volvo_ihu_dim_receive(DeviceState *dev, const uint8_t *data, size_t size);

/* Plays short sounds that the guest asks for by number */
#define TYPE_IHU_DSP        "volvo-ihu-dsp"
void volvo_ihu_dsp_sound(DeviceState *dev, unsigned number);
void volvo_ihu_dsp_read_emmc(DeviceState *dev, BlockBackend *blk);

#define TYPE_IHU_FPGA       "volvo-ihu-fpga"
#define TYPE_IHU_SH_MAILBOX "volvo-ihu-sh-mailbox"
#define TYPE_IHU_DEBUG      "volvo-ihu-debug-board"

/* OpenGL ES on the host, see volvo_ihu_gl.c */
void volvo_ihu_gl_init(void);
void volvo_ihu_gl_add_cpu(ARMCPU *cpu);
bool volvo_ihu_gl_hook(hwaddr ram, uint64_t size);

/* A program inside Windows CE that works for the host, see volvo_ihu_agent.c */
#define IHU_AGENT_FIRST     0xf000
enum {
    IHU_AGENT_BOOT = IHU_AGENT_FIRST,
    IHU_AGENT_BOOT_READ,
    IHU_AGENT_BOOT_DONE,
    IHU_AGENT_READ,
    IHU_AGENT_WRITE,
};
void volvo_ihu_agent_class_init(ObjectClass *oc);
void volvo_ihu_agent_init(void);
void volvo_ihu_agent_trap(CPUArchState *env, unsigned op);
/* Returns the number of words, or 0 if there is nothing to start */
unsigned volvo_ihu_agent_boot_code(uint32_t *code, unsigned max_words,
                                   uint32_t (*find)(void *opaque,
                                                    const char *name),
                                   void *opaque, unsigned hook);

#endif
