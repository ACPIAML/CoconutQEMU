/*
 * Renesas R-Car H2 (R8A7790) SoC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/rcar_h2.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "target/arm/gtimer.h"

#define GIC_BASE        0xf1000000
#define GIC_NUM_IRQ     416         /* highest used is SPI 379 */
#define ARCH_TIMER_HZ   10000000    /* EXTAL (20 MHz) / 2 */

static const RCarRegName rcar_h2_names[] = {
    { 0xe6020000, 0x10000, "rwdt" },
    { 0xe6030000, 0x10000, "swdt" },
    { 0xe6050000, 0x1000, "gpio0" },
    { 0xe6051000, 0x1000, "gpio1" },
    { 0xe6052000, 0x1000, "gpio2" },
    { 0xe6053000, 0x1000, "gpio3" },
    { 0xe6054000, 0x1000, "gpio4" },
    { 0xe6055000, 0x1000, "gpio5" },
    { 0xe6060000, 0x1000, "pfc" },
    { 0xe60b0000, 0x1000, "iic3" },
    { 0xe6150000, 0x1000, "cpg" },
    { 0xe6151000, 0x1000, "apmu-ca7" },
    { 0xe6152000, 0x1000, "apmu-ca15" },
    { 0xe6160000, 0x1000, "rst" },
    { 0xe6180000, 0x1000, "sysc" },
    { 0xe61c0000, 0x1000, "irqc" },
    { 0xe61f0000, 0x1000, "thermal" },
    { 0xe6500000, 0x1000, "iic0" },
    { 0xe6510000, 0x1000, "iic1" },
    { 0xe6520000, 0x1000, "iic2" },
    { 0xe6590000, 0x1000, "usbhs" },
    { 0xe6790000, 0x10000, "dbsc" },
    { 0xe6800000, 0x1000, "avb" },
    { 0xe6e00000, 0x1000, "msiof2" },
    { 0xe6e10000, 0x1000, "msiof1" },
    { 0xe6e20000, 0x1000, "msiof0" },
    { 0xe6e30000, 0x7000, "pwm" },
    { 0xe6e80000, 0x1000, "can0" },
    { 0xe6e88000, 0x1000, "can1" },
    { 0xe6ef0000, 0x4000, "vin" },
    { 0xec500000, 0x200000, "audio" },
    { 0xee000000, 0x10000, "xhci" },
    { 0xee080000, 0x70000, "usb-pci" },
    { 0xee100000, 0x100000, "sdhi" },
    { 0xee300000, 0x2000, "sata0" },
    { 0xee500000, 0x2000, "sata1" },
    { 0xee700000, 0x1000, "ether" },
    { 0xfd000000, 0x1000000, "sgx-rgx" },
    { 0xfe900000, 0x100000, "vsp" },
    { 0xfeb00000, 0x80000, "du" },
    { 0xfeb90000, 0x8000, "lvds" },
    { 0xff000000, 0x1000, "prr" },
    { }
};

static const RCarRegFixup rcar_h2_fixups[] = {
    { 0xe6150004, 0x80000000, 0 },      /* FRQCRB: KICK self-clears */
    { 0xe61500d0, 0, 0x00000b00 },      /* PLLECR: PLL0, 1 and 3 are locked */
    /* MSTPSRn: a module stops as soon as its bit in SMSTPCRn is set */
    { 0xe6150030, 0, 0, 0xe6150130 },
    { 0xe6150038, 0, 0, 0xe6150134 },
    { 0xe6150040, 0, 0, 0xe6150138 },
    { 0xe6150048, 0, 0, 0xe615013c },
    { 0xe615004c, 0, 0, 0xe6150140 },
    { 0xe615003c, 0, 0, 0xe6150144 },
    { 0xe61501c4, 0, 0, 0xe615014c },
    { 0xe61509a0, 0, 0, 0xe6150990 },
    { 0xe61509a4, 0, 0, 0xe6150994 },
    { 0xe61509a8, 0, 0, 0xe6150998 },
    { 0xe61509ac, 0, 0, 0xe615099c },
    /* GPIO4: active low inputs, bit 11 USB overcurrent and bit 27 a fault */
    { 0xe605400c, 0, 0x08000800 },
    { 0xe605500c, 0, 0x00000880 },      /* GPIO5: FPGA INIT and DONE are high */
    { 0xe6590188, 0, 0x00000100 },      /* UGSTS: the USB PLL is locked */
    { 0xe6790240, 0, 1 },               /* DBSC: DRAM initialised */
    { 0xe67902a0, 0, 1 },               /* DBSC: PHY operation complete */
    { 0xff000044, UINT32_MAX, 0x00004520 }, /* PRR: R8A7790 ES3.0 */
    { }
};

/* On-chip RAM */
static const struct {
    const char *name;
    hwaddr base;
    uint64_t size;
} rcar_h2_sram[] = {
    { "rcar-h2.sram",   RCAR_H2_SRAM_BASE, 256 * KiB },
    { "rcar-h2.icram0", 0xe63a0000, 72 * KiB },
    { "rcar-h2.icram1", 0xe63c0000, 4 * KiB },
    /* Used for the SH-4A firmware. The size is a guess. */
    { "rcar-h2.meram",  0xe8080000, 2 * MiB },
};

static const uint16_t rcar_h2_usb_irq[RCAR_H2_NUM_USB] = { 108, 112, 113 };

static const struct {
    hwaddr base;
    uint16_t irq[3];
} rcar_h2_tmu[RCAR_H2_NUM_TMU] = {
    { 0xe61e0000, { 136, 137, 138 } },
    { 0xfff60000, { 128, 129, 130 } },
    { 0xfff70000, { 303, 304, 305 } },
    { 0xfff80000, { 131, 132, 133 } },
};

static const struct {
    hwaddr base;
    uint16_t irq;
} rcar_h2_i2c[RCAR_H2_NUM_I2C] = {
    { 0xe6508000, 287 },
    { 0xe6518000, 288 },
    { 0xe6530000, 286 },
    { 0xe6540000, 290 },
};

static const struct {
    const char *name;
    RCarSCIFKind kind;
    hwaddr base;
    uint16_t irq;
    uint8_t dma_tx;     /* DMARS values */
    uint8_t dma_rx;
} rcar_h2_scif[RCAR_H2_NUM_SCIF] = {
    /* The first one is serial0. SCIFB0 carries the boot log on the IHU. */
    { "scifb0", RCAR_SCIF_SCIFB, 0xe6c20000, 148, 0x3d, 0x3e },
    { "scifa0", RCAR_SCIF_SCIFA, 0xe6c40000, 144, 0x21, 0x22 },
    { "hscif0", RCAR_SCIF_HSCIF, 0xe62c0000, 154, 0x39, 0x3a },
    { "scifa1", RCAR_SCIF_SCIFA, 0xe6c50000, 145, 0x25, 0x26 },
    { "scifa2", RCAR_SCIF_SCIFA, 0xe6c60000, 151, 0x27, 0x28 },
    { "scifb1", RCAR_SCIF_SCIFB, 0xe6c30000, 149, 0x19, 0x1a },
    { "scifb2", RCAR_SCIF_SCIFB, 0xe6ce0000, 150, 0x1d, 0x1e },
    { "scif0",  RCAR_SCIF_SCIF,  0xe6e60000, 152, 0x29, 0x2a },
    { "scif1",  RCAR_SCIF_SCIF,  0xe6e68000, 153, 0x2d, 0x2e },
    { "hscif1", RCAR_SCIF_HSCIF, 0xe62c8000, 155, 0x4d, 0x4e },
};

static const struct {
    hwaddr base;
    uint16_t irq_error;
    uint16_t irq[RCAR_DMAC_CHANNELS];
} rcar_h2_dmac[RCAR_H2_NUM_DMAC] = {
    { 0xe6700000, 197, { 200, 201, 202, 203, 204, 205, 206, 207,
                         208, 209, 210, 211, 212, 213, 214 } },
    { 0xe6720000, 220, { 216, 217, 218, 219, 308, 309, 310, 311,
                         312, 313, 314, 315, 316, 317, 318 } },
};

/* The audio DMA controllers have two channels less, and their own requests */
#define RCAR_H2_AUDMAC_CHANNELS 13

static const struct {
    hwaddr base;
    uint16_t irq_error;
    uint16_t irq;           /* of channel 0, the others follow */
} rcar_h2_audmac[RCAR_H2_NUM_AUDMAC] = {
    { 0xec700000, 346, 320 },
    { 0xec720000, 347, 333 },
};

/* Requests of the sampling rate converters for data */
static const uint8_t rcar_h2_src_dmars[RCAR_SOUND_STREAMS] = {
    0x85, 0x87, 0x89, 0x8b, 0x8d, 0x8f, 0x91, 0x93, 0x95, 0x97,
};

static void rcar_h2_init(Object *obj)
{
    RCarH2State *s = RCAR_H2(obj);
    int i;

    object_initialize_child(obj, "gic", &s->gic, TYPE_ARM_GIC);
    object_initialize_child(obj, "regs", &s->regs, TYPE_RCAR_REGBANK);
    object_initialize_child(obj, "extbus", &s->extbus, TYPE_RCAR_REGBANK);
    object_initialize_child(obj, "cpuctl", &s->cpuctl, TYPE_RCAR_CPUCTL);
    object_initialize_child(obj, "sysc", &s->sysc, TYPE_RCAR_SYSC);
    object_initialize_child(obj, "mlb", &s->mlb, TYPE_RCAR_MLB);
    for (i = 0; i < RCAR_H2_NUM_SATA; i++) {
        object_initialize_child(obj, "sata[*]", &s->sata[i], TYPE_RCAR_SATA);
    }
    for (i = 0; i < RCAR_H2_NUM_USB; i++) {
        object_initialize_child(obj, "usb[*]", &s->usb[i], TYPE_RCAR_USB);
    }
    object_initialize_child(obj, "ether", &s->ether, TYPE_RCAR_ETHER);
    object_initialize_child(obj, "2dg", &s->g2d, TYPE_RCAR_2DG);
    object_initialize_child(obj, "vcp3", &s->vcp3, TYPE_RCAR_VCP3);
    for (i = 0; i < ARRAY_SIZE(s->fdp1); i++) {
        object_initialize_child(obj, "fdp1[*]", &s->fdp1[i], TYPE_RCAR_FDP1);
    }
    object_initialize_child(obj, "vsps", &s->vsps, TYPE_RCAR_VSP1);
    object_initialize_child(obj, "du", &s->du, TYPE_RCAR_DU);
    object_initialize_child(obj, "vin", &s->vin, TYPE_RCAR_VIN);
    object_initialize_child(obj, "qspi", &s->qspi, TYPE_RCAR_QSPI);
    for (i = 0; i < RCAR_H2_NUM_I2C; i++) {
        object_initialize_child(obj, "i2c[*]", &s->i2c[i], TYPE_RCAR_I2C);
    }
    for (i = 0; i < RCAR_H2_NUM_MMCIF; i++) {
        object_initialize_child(obj, "mmcif[*]", &s->mmcif[i],
                                TYPE_RCAR_MMCIF);
    }
    for (i = 0; i < RCAR_H2_NUM_DMAC; i++) {
        object_initialize_child(obj, "dmac[*]", &s->dmac[i], TYPE_RCAR_DMAC);
    }
    for (i = 0; i < RCAR_H2_NUM_AUDMAC; i++) {
        object_initialize_child(obj, "audmac[*]", &s->audmac[i],
                                TYPE_RCAR_DMAC);
    }
    object_initialize_child(obj, "sound", &s->sound, TYPE_RCAR_SOUND);
    for (i = 0; i < RCAR_H2_NUM_TMU; i++) {
        object_initialize_child(obj, "tmu[*]", &s->tmu[i], TYPE_RCAR_TMU);
    }
    for (i = 0; i < RCAR_H2_NUM_SCIF; i++) {
        object_initialize_child(obj, rcar_h2_scif[i].name, &s->scif[i],
                                TYPE_RCAR_SCIF);
    }
}

static qemu_irq rcar_h2_spi(RCarH2State *s, int n)
{
    return qdev_get_gpio_in(DEVICE(&s->gic), n);
}

/* Both DMA controllers see every request line; DMARS selects one. */
static void rcar_h2_connect_dma(RCarH2State *s, DeviceState *dev,
                                const char *name, int dmars)
{
    qdev_connect_gpio_out_named(dev, name, 0,
                                qdev_get_gpio_in(DEVICE(s), dmars));
}

static void rcar_h2_dma_request(void *opaque, int n, int level)
{
    RCarH2State *s = opaque;
    int i;

    for (i = 0; i < RCAR_H2_NUM_DMAC; i++) {
        qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->dmac[i]), n), level);
    }
}

static void rcar_h2_audio_request(void *opaque, int n, int level)
{
    RCarH2State *s = opaque;
    int i;

    for (i = 0; i < RCAR_H2_NUM_AUDMAC; i++) {
        qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->audmac[i]),
                                      rcar_h2_src_dmars[n]), level);
    }
}

static bool rcar_h2_realize_gic(RCarH2State *s, Error **errp)
{
    DeviceState *gic = DEVICE(&s->gic);
    SysBusDevice *sbd = SYS_BUS_DEVICE(gic);
    static const hwaddr offsets[] = { 0x1000, 0x2000, 0x4000, 0x6000 };
    static const int timer_ppi[] = {
        [GTIMER_PHYS] = 30,
        [GTIMER_VIRT] = 27,
        [GTIMER_HYP]  = 26,
        [GTIMER_SEC]  = 29,
    };
    int i, j;

    qdev_prop_set_uint32(gic, "num-cpu", s->num_cpus);
    qdev_prop_set_uint32(gic, "num-irq", GIC_NUM_IRQ);
    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_bit(gic, "has-security-extensions", true);
    qdev_prop_set_bit(gic, "has-virtualization-extensions", true);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    for (i = 0; i < ARRAY_SIZE(offsets); i++) {
        sysbus_mmio_map(sbd, i, GIC_BASE + offsets[i]);
    }

    for (i = 0; i < s->num_cpus; i++) {
        DeviceState *cpu = DEVICE(&s->cpu[i]);
        int ppi = GIC_NUM_IRQ - 32 + i * 32;

        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, i + s->num_cpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, i + 2 * s->num_cpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, i + 3 * s->num_cpus,
                           qdev_get_gpio_in(cpu, ARM_CPU_VFIQ));
        sysbus_connect_irq(sbd, i + 4 * s->num_cpus,
                           qdev_get_gpio_in(gic, ppi + 25));
        for (j = 0; j < ARRAY_SIZE(timer_ppi); j++) {
            qdev_connect_gpio_out(cpu, j,
                                  qdev_get_gpio_in(gic, ppi + timer_ppi[j]));
        }
    }
    return true;
}

static bool rcar_h2_realize_regbank(RCarRegbankState *bank, hwaddr base,
                                    uint64_t size, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(bank);

    qdev_prop_set_uint64(DEVICE(bank), "base", base);
    qdev_prop_set_uint64(DEVICE(bank), "size", size);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    sysbus_mmio_map_overlap(sbd, 0, base, -1000);
    return true;
}

static void rcar_h2_realize(DeviceState *dev, Error **errp)
{
    RCarH2State *s = RCAR_H2(dev);
    MemoryRegion *mem = get_system_memory();
    int i, j;

    if (s->num_cpus < 1 || s->num_cpus > RCAR_H2_MAX_CPUS) {
        error_setg(errp, "num-cpus must be between 1 and %d",
                   RCAR_H2_MAX_CPUS);
        return;
    }

    qdev_init_gpio_in(dev, rcar_h2_dma_request, RCAR_DMAC_REQUESTS);
    qdev_init_gpio_in_named(dev, rcar_h2_audio_request, "src-drq",
                            RCAR_SOUND_STREAMS);

    for (i = 0; i < s->num_cpus; i++) {
        Object *cpu;

        object_initialize_child(OBJECT(dev), "cpu[*]", &s->cpu[i],
                                ARM_CPU_TYPE_NAME("cortex-a15"));
        cpu = OBJECT(&s->cpu[i]);
        object_property_set_int(cpu, "reset-cbar", GIC_BASE, &error_abort);
        object_property_set_int(cpu, "cntfrq", ARCH_TIMER_HZ, &error_abort);
        object_property_set_bool(cpu, "start-powered-off", i > 0,
                                 &error_abort);
        if (!qdev_realize(DEVICE(cpu), NULL, errp)) {
            return;
        }
    }
    if (!rcar_h2_realize_gic(s, errp)) {
        return;
    }

    for (i = 0; i < ARRAY_SIZE(rcar_h2_sram); i++) {
        if (!memory_region_init_ram(&s->sram[i], OBJECT(dev),
                                    rcar_h2_sram[i].name, rcar_h2_sram[i].size,
                                    errp)) {
            return;
        }
        memory_region_add_subregion(mem, rcar_h2_sram[i].base, &s->sram[i]);
    }

    /* Everything without a model of its own */
    s->regs.names = rcar_h2_names;
    s->regs.fixups = rcar_h2_fixups;
    if (!rcar_h2_realize_regbank(&s->regs, 0xe6000000, 0x1a000000, errp) ||
        !rcar_h2_realize_regbank(&s->extbus, 0, RCAR_H2_EXTBUS_SIZE, errp)) {
        return;
    }

    qdev_prop_set_uint32(DEVICE(&s->cpuctl), "num-cpus", s->num_cpus);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->cpuctl), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpuctl), 0, 0xe6152000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpuctl), 1, 0xe6160000);
    /* The firmware uses the Cortex-A15 registers through this address */
    memory_region_init_alias(&s->apmu_alias, OBJECT(dev), "rcar-apmu-alias",
                             &s->cpuctl.apmu, 0, RCAR_CPUCTL_APMU_SIZE);
    memory_region_add_subregion(mem, 0xe6154000, &s->apmu_alias);

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->sysc), errp) ||
        !sysbus_realize(SYS_BUS_DEVICE(&s->mlb), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sysc), 0, 0xe6180000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->mlb), 0, 0xec520000);

    for (i = 0; i < RCAR_H2_NUM_SATA; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->sata[i]);

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, 0xee300000 + i * 0x200000);
        sysbus_connect_irq(sbd, 0, rcar_h2_spi(s, 105 + i));
    }

    for (i = 0; i < RCAR_H2_NUM_USB; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->usb[i]);
        hwaddr base = 0xee080000 + i * 0x20000;

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, base + 0x10820);
        sysbus_mmio_map(sbd, 1, base);
        sysbus_mmio_map(sbd, 2, base + 0x1000);
        sysbus_connect_irq(sbd, 0, rcar_h2_spi(s, rcar_h2_usb_irq[i]));
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->ether), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ether), 0, 0xee700000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->ether), 0, rcar_h2_spi(s, 162));

    for (i = 0; i < RCAR_H2_NUM_DMAC; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->dmac[i]);

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, rcar_h2_dmac[i].base);
        sysbus_connect_irq(sbd, 0, rcar_h2_spi(s, rcar_h2_dmac[i].irq_error));
        for (j = 0; j < RCAR_DMAC_CHANNELS; j++) {
            sysbus_connect_irq(sbd, j + 1,
                               rcar_h2_spi(s, rcar_h2_dmac[i].irq[j]));
        }
    }

    for (i = 0; i < RCAR_H2_NUM_AUDMAC; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->audmac[i]);

        qdev_prop_set_bit(DEVICE(sbd), "descriptors", true);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, rcar_h2_audmac[i].base);
        sysbus_connect_irq(sbd, 0,
                           rcar_h2_spi(s, rcar_h2_audmac[i].irq_error));
        for (j = 0; j < RCAR_H2_AUDMAC_CHANNELS; j++) {
            sysbus_connect_irq(sbd, j + 1,
                               rcar_h2_spi(s, rcar_h2_audmac[i].irq + j));
        }
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->sound), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sound), 0, 0xec500000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sound), 1, 0xec000000);
    for (i = 0; i < RCAR_SOUND_STREAMS; i++) {
        qdev_connect_gpio_out_named(DEVICE(&s->sound), "drq", i,
                                    qdev_get_gpio_in_named(dev, "src-drq", i));
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->g2d), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->g2d), 0, 0xe6ec0000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->g2d), 0, rcar_h2_spi(s, 114));

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->vcp3), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->vcp3), 0, 0xfe900000);
    for (i = 0; i < RCAR_VCP3_CHANNELS * 2; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->vcp3), i, rcar_h2_spi(s, 258 + i));
    }

    for (i = 0; i < ARRAY_SIZE(s->fdp1); i++) {
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->fdp1[i]), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->fdp1[i]), 0,
                        0xfe940000 + i * 0x4000);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->fdp1[i]), 0,
                           rcar_h2_spi(s, 262 + i));
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->vsps), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->vsps), 0, 0xfe928000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vsps), 0, rcar_h2_spi(s, 267));

    /* The first of four. The others are not used */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->vin), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->vin), 0, 0xe6ef0000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vin), 0, rcar_h2_spi(s, 188));

    s->du.vin = &s->vin;
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->du), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->du), 0, 0xfeb00000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->du), 0, rcar_h2_spi(s, 256));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->du), 1, rcar_h2_spi(s, 268));

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->qspi), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->qspi), 0, 0xe6b10000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->qspi), 0, rcar_h2_spi(s, 184));
    rcar_h2_connect_dma(s, DEVICE(&s->qspi), "drq-tx", 0x17);
    rcar_h2_connect_dma(s, DEVICE(&s->qspi), "drq-rx", 0x18);

    for (i = 0; i < RCAR_H2_NUM_I2C; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->i2c[i]);

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, rcar_h2_i2c[i].base);
        sysbus_connect_irq(sbd, 0, rcar_h2_spi(s, rcar_h2_i2c[i].irq));
    }

    for (i = 0; i < RCAR_H2_NUM_MMCIF; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->mmcif[i]);

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, 0xee200000 + i * 0x20000);
        sysbus_connect_irq(sbd, 0, rcar_h2_spi(s, 169 + i));
        rcar_h2_connect_dma(s, DEVICE(sbd), "drq-tx", 0xd1 + i * 0x10);
        rcar_h2_connect_dma(s, DEVICE(sbd), "drq-rx", 0xd2 + i * 0x10);
    }

    for (i = 0; i < RCAR_H2_NUM_TMU; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->tmu[i]);

        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, rcar_h2_tmu[i].base);
        for (j = 0; j < RCAR_TMU_CHANNELS; j++) {
            sysbus_connect_irq(sbd, j, rcar_h2_spi(s, rcar_h2_tmu[i].irq[j]));
        }
    }

    for (i = 0; i < RCAR_H2_NUM_SCIF; i++) {
        DeviceState *scif = DEVICE(&s->scif[i]);

        qdev_prop_set_uint8(scif, "kind", rcar_h2_scif[i].kind);
        /* The board may have connected something already */
        if (serial_hd(i)) {
            qdev_prop_set_chr(scif, "chardev", serial_hd(i));
        }
        if (!sysbus_realize(SYS_BUS_DEVICE(scif), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(scif), 0, rcar_h2_scif[i].base);
        sysbus_connect_irq(SYS_BUS_DEVICE(scif), 0,
                           rcar_h2_spi(s, rcar_h2_scif[i].irq));
        rcar_h2_connect_dma(s, scif, "drq-tx", rcar_h2_scif[i].dma_tx);
        rcar_h2_connect_dma(s, scif, "drq-rx", rcar_h2_scif[i].dma_rx);
    }
}

static const Property rcar_h2_properties[] = {
    DEFINE_PROP_UINT32("num-cpus", RCarH2State, num_cpus, 1),
};

static void rcar_h2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_h2_realize;
    dc->user_creatable = false;     /* uses serial_hd() */
    device_class_set_props(dc, rcar_h2_properties);
}

static const TypeInfo rcar_h2_info = {
    .name = TYPE_RCAR_H2,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(RCarH2State),
    .instance_init = rcar_h2_init,
    .class_init = rcar_h2_class_init,
};

static void rcar_h2_register_types(void)
{
    type_register_static(&rcar_h2_info);
}
type_init(rcar_h2_register_types)
