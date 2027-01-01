/*
 * Renesas R-Car H2 (R8A7790) SoC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_RCAR_H2_H
#define HW_ARM_RCAR_H2_H

#include "hw/char/rcar_scif.h"
#include "hw/display/rcar_2dg.h"
#include "hw/display/rcar_fdp1.h"
#include "hw/display/rcar_vcp3.h"
#include "hw/display/rcar_vin.h"
#include "hw/display/rcar_vsp1.h"
#include "hw/display/rcar_du.h"
#include "hw/audio/rcar_sound.h"
#include "hw/dma/rcar_dmac.h"
#include "hw/i2c/rcar_i2c.h"
#include "hw/ide/rcar_sata.h"
#include "hw/intc/arm_gic.h"
#include "hw/misc/rcar_cpuctl.h"
#include "hw/misc/rcar_mlb.h"
#include "hw/misc/rcar_regbank.h"
#include "hw/misc/rcar_sysc.h"
#include "hw/net/rcar_ether.h"
#include "hw/sd/rcar_mmcif.h"
#include "hw/ssi/rcar_qspi.h"
#include "hw/timer/rcar_tmu.h"
#include "hw/usb/rcar_usb.h"
#include "target/arm/cpu.h"

#define TYPE_RCAR_H2 "rcar-h2"
OBJECT_DECLARE_SIMPLE_TYPE(RCarH2State, RCAR_H2)

#define RCAR_H2_MAX_CPUS    4       /* Cortex-A15 cluster only */
#define RCAR_H2_NUM_TMU     4
#define RCAR_H2_NUM_DMAC    2
#define RCAR_H2_NUM_AUDMAC  2
#define RCAR_H2_NUM_SCIF    10
#define RCAR_H2_NUM_I2C     4
#define RCAR_H2_NUM_MMCIF   2
#define RCAR_H2_NUM_SATA    2
#define RCAR_H2_NUM_USB     3

#define RCAR_H2_SRAM_BASE   0xe6300000
#define RCAR_H2_EXTBUS_SIZE 0x20000000

struct RCarH2State {
    DeviceState parent_obj;

    uint32_t num_cpus;
    ARMCPU cpu[RCAR_H2_MAX_CPUS];
    GICState gic;
    MemoryRegion sram[4];
    RCarRegbankState regs;
    RCarRegbankState extbus;
    RCarCPUCtlState cpuctl;
    RCarSYSCState sysc;
    RCarMLBState mlb;
    RCarSATAState sata[RCAR_H2_NUM_SATA];
    RCarUSBState usb[RCAR_H2_NUM_USB];
    RCarEtherState ether;
    MemoryRegion apmu_alias;
    RCar2DGState g2d;
    RCarVCP3State vcp3;
    RCarFDP1State fdp1[3];
    RCarVSP1State vsps;
    RCarDUState du;
    RCarVINState vin;
    RCarQSPIState qspi;
    RCarI2CState i2c[RCAR_H2_NUM_I2C];
    RCarMMCIFState mmcif[RCAR_H2_NUM_MMCIF];
    RCarDMACState dmac[RCAR_H2_NUM_DMAC];
    RCarDMACState audmac[RCAR_H2_NUM_AUDMAC];
    RCarSoundState sound;
    RCarTMUState tmu[RCAR_H2_NUM_TMU];
    RCarSCIFState scif[RCAR_H2_NUM_SCIF];
};

#endif
