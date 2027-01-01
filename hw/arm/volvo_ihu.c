/*
 * Volvo SPA+ infotainment head unit (Mitsubishi Electric, R-Car H2)
 *
 * Boot it from a QSPI flash dump:
 *   -M volvo-ihu -drive if=mtd,format=raw,file=qspi.bin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/rcar_h2.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "chardev/char.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/net/lan9303.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"

/*
 * Stand-in for I2C chips that only need to accept writes and read them back.
 * The first byte of a write selects the register.
 */
#define TYPE_IHU_I2C_REGS "volvo-ihu-i2c-regs"
OBJECT_DECLARE_SIMPLE_TYPE(IHUI2CRegsState, IHU_I2C_REGS)

struct IHUI2CRegsState {
    I2CSlave parent_obj;

    uint8_t regs[256];
    uint8_t index;
    bool have_index;
};

static int ihu_i2c_regs_event(I2CSlave *i2c, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        IHU_I2C_REGS(i2c)->have_index = false;
    }
    return 0;
}

static int ihu_i2c_regs_send(I2CSlave *i2c, uint8_t data)
{
    IHUI2CRegsState *s = IHU_I2C_REGS(i2c);

    if (s->have_index) {
        s->regs[s->index++] = data;
    } else {
        s->index = data;
        s->have_index = true;
    }
    return 0;
}

static uint8_t ihu_i2c_regs_recv(I2CSlave *i2c)
{
    IHUI2CRegsState *s = IHU_I2C_REGS(i2c);

    return s->regs[s->index++];
}

static const VMStateDescription vmstate_ihu_i2c_regs = {
    .name = "ihu-i2c-regs",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, IHUI2CRegsState),
        VMSTATE_BUFFER(regs, IHUI2CRegsState),
        VMSTATE_UINT8(index, IHUI2CRegsState),
        VMSTATE_BOOL(have_index, IHUI2CRegsState),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_i2c_regs_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    DEVICE_CLASS(klass)->vmsd = &vmstate_ihu_i2c_regs;
    sc->event = ihu_i2c_regs_event;
    sc->send = ihu_i2c_regs_send;
    sc->recv = ihu_i2c_regs_recv;
}

static const TypeInfo ihu_i2c_regs_info = {
    .name = TYPE_IHU_I2C_REGS,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(IHUI2CRegsState),
    .class_init = ihu_i2c_regs_class_init,
};

static void ihu_register_types(void)
{
    type_register_static(&ihu_i2c_regs_info);
}
type_init(ihu_register_types)

#define IHU_RAM_SIZE    (4 * GiB)

/*
 * The CPUs run with 32-bit addresses and use the first 3 GiB. The last one is
 * a RAM disk that is only reached by DMA. DMA also sees both ends of the first
 * part at a second address.
 */
static const struct {
    const char *name;
    hwaddr base;
    hwaddr offset;      /* in the machine's RAM */
    uint64_t size;
} volvo_ihu_ram[] = {
    { "volvo-ihu.ram-low",   0x020000000, 0,             3 * GiB },
    { "volvo-ihu.ram-c0",    0x180000000, 0xa0000000,    512 * MiB },
    { "volvo-ihu.ram-20",    0x1a0000000, 0,             512 * MiB },
    { "volvo-ihu.ram-disk",  0x1c0000000, 3 * GiB,       1 * GiB },
};

/* The boot ROM copies this much of the flash into SRAM and jumps to it. */
#define IPL_SIZE    (16 * KiB)

static void volvo_ihu_cpu_reset(void *opaque)
{
    CPUState *cs = CPU(opaque);

    cpu_reset(cs);
    cpu_set_pc(cs, RCAR_H2_SRAM_BASE);
}

/* Connect a stand-in unless the user gave this port a -serial option */
static Chardev *volvo_ihu_connect_serial(RCarH2State *soc, int port,
                                         const char *id, const char *type)
{
    Chardev *chr;

    if (serial_hd(port)) {
        return NULL;
    }
    chr = qemu_chardev_new(id, type, NULL, NULL, &error_fatal);
    qdev_prop_set_chr(DEVICE(&soc->scif[port]), "chardev", chr);
    return chr;
}

/* The display's "ready" line is wired to a GPIO input */
#define IHU_GPIO5_INDT          0xe605500c
#define IHU_GPIO5_DISPLAY_READY 19

static void volvo_ihu_display_ready(void *opaque, int n, int level)
{
    RCarH2State *soc = opaque;

    rcar_regbank_set_bit(&soc->regs, IHU_GPIO5_INDT, IHU_GPIO5_DISPLAY_READY,
                         level);
}

/* The guest's display driver resets the GPU when it is loaded */
#define IHU_GPU_SOFT_RESET  0xfd000100

/*
 * After Windows CE has cleared the TLBs of all CPUs, it interrupts the other
 * CPUs and waits for them, with the kernel's lock held. They only execute
 * CLREX and DSB, and another TLB instruction comes before that. This is for
 * Cortex-A15 erratum 798181, which does not exist here. It happens more than
 * a thousand times per second, and is slow without real CPUs, so leave it out
 * of the code in RAM.
 */
#define ARM_NOP             0xe1a00000
#define ARM_BL              0xeb
#define ARM_TLBIMVAIS_R0    0xee080f33
#define IHU_KERNEL_AREA     0x40000000
#define IHU_KERNEL_SEARCH   (32 * MiB)
#define IHU_FLUSH_TLB_DUMMY (0x10 / 4)

static void volvo_ihu_skip_erratum(void)
{
    static const uint32_t code[] = {
        0xe1a01005,             /* mov r1, r5 */
        0xe1a00006,             /* mov r0, r6 */
        0,                      /* bl  <flush all TLBs> */
        0xe3012001,             /* movw r2, #0x1001 */
        0xe3a03000,             /* mov r3, #0 */
        0xe3a01000,             /* mov r1, #0 */
        0xe3a00001,             /* mov r0, #1 */
        0,                      /* bl  <interrupt other CPUs> */
    };
    hwaddr len = IHU_KERNEL_SEARCH;
    uint32_t *ram = address_space_map(&address_space_memory,
                                      IHU_KERNEL_AREA, &len, false,
                                      MEMTXATTRS_UNSPECIFIED);
    uint32_t words = len / 4, found = 0;
    uint32_t i, k, flush;

    for (i = 0; ram && i + ARRAY_SIZE(code) <= words && !found; i++) {
        for (k = 0; k < ARRAY_SIZE(code); k++) {
            uint32_t insn = le32_to_cpu(ram[i + k]);

            if (k == ARRAY_SIZE(code) - 1 && insn == ARM_NOP) {
                /* The driver has reset the GPU before */
                address_space_unmap(&address_space_memory, ram, len, false, 0);
                return;
            }
            if (code[k] ? insn != code[k] : insn >> 24 != ARM_BL) {
                break;
            }
        }
        if (k == ARRAY_SIZE(code)) {
            found = i;
        }
    }
    if (found) {
        flush = found + 2 + 2 + sextract32(le32_to_cpu(ram[found + 2]), 0, 24) +
                IHU_FLUSH_TLB_DUMMY;
        if (flush >= words || le32_to_cpu(ram[flush]) != ARM_TLBIMVAIS_R0) {
            found = 0;
        }
    }
    if (ram) {
        address_space_unmap(&address_space_memory, ram, len, false, 0);
    }
    if (!found) {
        warn_report("TLB workaround not found in the kernel, it stays slow");
        return;
    }
    address_space_stl_le(&address_space_memory,
                         IHU_KERNEL_AREA + (hwaddr)flush * 4, ARM_NOP,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory,
                         IHU_KERNEL_AREA +
                         (hwaddr)(found + ARRAY_SIZE(code) - 1) * 4, ARM_NOP,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void volvo_ihu_gpu_started(void)
{
    volvo_ihu_skip_erratum();
    volvo_ihu_gl_hook(volvo_ihu_ram[0].base, volvo_ihu_ram[0].size);
}

static void volvo_ihu_init(MachineState *machine)
{
    RCarH2State *soc;
    DriveInfo *dinfo = drive_get(IF_MTD, 0, 0);
    DeviceState *flash, *mbox, *display, *dsp, *debug, *vcm, *dim, *car,
                *camera;
    Chardev *lvds, *subcpu;
    Object *execution;
    int i;

    if (machine->ram_size != IHU_RAM_SIZE) {
        error_report("RAM size must be 4 GiB");
        exit(1);
    }

    soc = RCAR_H2(object_new(TYPE_RCAR_H2));
    object_property_add_child(OBJECT(machine), "soc", OBJECT(soc));
    execution = object_new(TYPE_IHU_EXECUTION);
    object_property_add_child(OBJECT(machine), "execution", execution);
    object_unref(execution);
    object_unref(OBJECT(soc));
    qdev_prop_set_uint32(DEVICE(soc), "num-cpus", machine->smp.cpus);
    lvds = volvo_ihu_connect_serial(soc, 3, "lvds", TYPE_CHARDEV_IHU_LVDS);
    subcpu = volvo_ihu_connect_serial(soc, 2, "subcpu",
                                      TYPE_CHARDEV_IHU_SUBCPU);
    volvo_ihu_connect_serial(soc, 9, "bluetooth", TYPE_CHARDEV_IHU_BLUETOOTH);
    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(&soc->sound), "audiodev",
                             machine->audiodev);
    }
    vcm = qdev_new(TYPE_IHU_VCM);
    object_property_add_child(OBJECT(machine), "vcm", OBJECT(vcm));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(vcm), &error_fatal);
    dim = qdev_new(TYPE_IHU_DIM);
    object_property_add_child(OBJECT(machine), "dim", OBJECT(dim));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dim), &error_fatal);
    volvo_ihu_vcm_connect(vcm, &soc->ether.conf, dim);
    /* So that -vnc can choose one of its two screens */
    DEVICE(&soc->du)->id = g_strdup("display");
    qdev_realize(DEVICE(soc), NULL, &error_fatal);
    sysbus_create_simple(TYPE_IHU_FPGA, 0x18000000, NULL);

    debug = qdev_new(TYPE_IHU_DEBUG);
    object_property_add_child(OBJECT(machine), "debug-board", OBJECT(debug));
    object_property_set_link(OBJECT(debug), "serial", OBJECT(&soc->scif[0]),
                             &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(debug), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(debug), 0, 0x04000000);

    display = qdev_new(TYPE_IHU_DISPLAY);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(display), &error_fatal);
    qdev_connect_gpio_out_named(display, "ready", 0,
                                qemu_allocate_irq(volvo_ihu_display_ready,
                                                  soc, 0));
    if (lvds) {
        volvo_ihu_lvds_connect(lvds, display);
    }

    dsp = qdev_new(TYPE_IHU_DSP);
    if (machine->audiodev) {
        qdev_prop_set_string(dsp, "audiodev", machine->audiodev);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dsp), &error_fatal);
    if (subcpu) {
        volvo_ihu_subcpu_connect(subcpu,
                                 qdev_get_gpio_in_named(display, "power", 0),
                                 dsp);
        qdev_connect_gpio_out_named(display, "home", 0,
                                    volvo_ihu_subcpu_home_button(subcpu));
        car = qdev_new(TYPE_IHU_CAR);
        object_property_add_child(OBJECT(machine), "car", OBJECT(car));
        camera = qdev_new(TYPE_IHU_CAMERA);
        object_property_add_child(OBJECT(machine), "camera", OBJECT(camera));
        volvo_ihu_camera_connect(camera, subcpu);
        qdev_realize_and_unref(camera, NULL, &error_fatal);
        rcar_vin_connect(&soc->vin, volvo_ihu_camera_picture, camera);
        volvo_ihu_car_connect(car, subcpu, camera);
        qdev_realize_and_unref(car, NULL, &error_fatal);
        volvo_ihu_subcpu_set_car(subcpu, car, camera);
    }

    /* Covers parts of the on-chip RAMs */
    mbox = qdev_new(TYPE_IHU_SH_MAILBOX);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(mbox), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(mbox), 0, 0xe63c0000, 1);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(mbox), 1, 0xe63a2000, 1);

    for (i = 0; i < ARRAY_SIZE(volvo_ihu_ram); i++) {
        MemoryRegion *mr = g_new(MemoryRegion, 1);

        memory_region_init_alias(mr, OBJECT(machine), volvo_ihu_ram[i].name,
                                 machine->ram, volvo_ihu_ram[i].offset,
                                 volvo_ihu_ram[i].size);
        memory_region_add_subregion(get_system_memory(), volvo_ihu_ram[i].base,
                                    mr);
    }

    flash = qdev_new("mx25l3205d");
    if (dinfo) {
        qdev_prop_set_drive(flash, "drive", blk_by_legacy_dinfo(dinfo));
    }
    qdev_realize_and_unref(flash, BUS(soc->qspi.bus), &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(&soc->qspi), "cs", 0,
                                qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));

    if (dinfo) {
        g_autofree uint8_t *ipl = g_malloc(IPL_SIZE);

        if (blk_pread(blk_by_legacy_dinfo(dinfo), 0, IPL_SIZE, ipl, 0) < 0) {
            error_report("cannot read the IPL from the QSPI flash");
            exit(1);
        }
        rom_add_blob_fixed("ipl", ipl, IPL_SIZE, RCAR_H2_SRAM_BASE);
    }

    dinfo = drive_get(IF_SD, 0, 0);
    if (dinfo) {
        DeviceState *emmc = qdev_new(TYPE_EMMC);

        volvo_ihu_dsp_read_emmc(dsp, blk_by_legacy_dinfo(dinfo));
        qdev_prop_set_drive_err(emmc, "drive", blk_by_legacy_dinfo(dinfo),
                                &error_fatal);
        qdev_realize_and_unref(emmc, BUS(&soc->mmcif[1].sdbus), &error_fatal);
    }

    dinfo = drive_get(IF_IDE, 0, 0);
    if (dinfo) {
        DeviceState *hdd = qdev_new("ide-hd");

        qdev_prop_set_uint32(hdd, "unit", 0);
        qdev_prop_set_drive_err(hdd, "drive", blk_by_legacy_dinfo(dinfo),
                                &error_fatal);
        /* The firmware takes a drive for an SSD unless it knows the maker */
        qdev_prop_set_string(hdd, "model", "TOSHIBA (emulated)");
        qdev_prop_set_uint16(hdd, "rotation_rate", 5400);
        qdev_realize_and_unref(hdd, BUS(&soc->sata[0].bus), &error_fatal);
    }

    i2c_slave_create_simple(soc->i2c[2].bus, TYPE_LAN9303, 0x0a);
    /* Display dot clock generator */
    i2c_slave_create_simple(soc->i2c[2].bus, TYPE_IHU_I2C_REGS, 0x5a);

    volvo_ihu_gl_init();
    volvo_ihu_agent_init();
    soc->regs.watch_addr = IHU_GPU_SOFT_RESET;
    soc->regs.watch = volvo_ihu_gpu_started;

    for (i = 0; i < machine->smp.cpus; i++) {
        volvo_ihu_gl_add_cpu(&soc->cpu[i]);
        qemu_register_reset(volvo_ihu_cpu_reset, &soc->cpu[i]);
    }
}

static void volvo_ihu_machine_init(MachineClass *mc)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-a15"),
        NULL
    };

    mc->desc = "Volvo SPA+ IHU (Renesas R-Car H2)";
    mc->init = volvo_ihu_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a15");
    mc->valid_cpu_types = valid_cpu_types;
    mc->min_cpus = 2;   /* the bootloader waits for the second core */
    mc->max_cpus = RCAR_H2_MAX_CPUS;
    mc->default_cpus = RCAR_H2_MAX_CPUS;
    mc->default_ram_size = IHU_RAM_SIZE;
    mc->default_ram_id = "volvo-ihu.ram";
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
    machine_add_audiodev_property(mc);
    volvo_ihu_agent_class_init(OBJECT_CLASS(mc));
}
DEFINE_MACHINE("volvo-ihu", volvo_ihu_machine_init)
