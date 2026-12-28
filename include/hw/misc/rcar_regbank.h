/*
 * Catch-all register bank for unmodelled R-Car peripherals
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RCAR_REGBANK_H
#define HW_MISC_RCAR_REGBANK_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_REGBANK "rcar-regbank"
OBJECT_DECLARE_SIMPLE_TYPE(RCarRegbankState, RCAR_REGBANK)

/* Name of an address range, used in the log. */
typedef struct RCarRegName {
    hwaddr base;
    hwaddr size;
    const char *name;
} RCarRegName;

/*
 * 32-bit register whose read value is (stored & ~clear) | set. The stored value
 * is that of the register at source, if there is one.
 */
typedef struct RCarRegFixup {
    hwaddr addr;
    uint32_t clear;
    uint32_t set;
    hwaddr source;
} RCarRegFixup;

struct RCarRegbankState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    GHashTable *regs;           /* word address -> value */

    uint64_t base;
    uint64_t size;
    const RCarRegName *names;   /* terminated by a NULL name */
    const RCarRegFixup *fixups; /* terminated by addr 0 */

    /* Called at the first write to this address after a reset */
    hwaddr watch_addr;
    void (*watch)(void);
    bool watch_done;

    /* The registers as pairs of address and value, while they are saved */
    uint32_t num_saved;
    uint32_t *saved;

    /* Used to collapse polling loops in the log */
    hwaddr last_addr;
    uint64_t last_value;
    bool last_write;
    uint32_t repeats;
};

/* Change one bit of a register, such as that of an input pin */
void rcar_regbank_set_bit(RCarRegbankState *s, hwaddr addr, int bit,
                          bool level);

#endif
