/*
 * Volvo SPA+ IHU: breakpoints and steps without GDB
 *
 * Coconut sets these with properties of the object /machine/execution, over
 * QMP. They are those of GDB, but can belong to one process: Windows CE has
 * many at the same addresses.
 *
 * breakpoints  All of them, one in a line: number, kind, address, size and page
 *              table. The kind is 'x' for execution, and 'r', 'w' or 'a' for
 *              reading, writing or both. The page table is the physical address
 *              that is in TTBR0 for the process, or 0 for all processes. The
 *              others are in hexadecimal, too, apart from the number.
 * hits         Why the machine has stopped, one line for each core:
 *              "break CORE NUMBER PC", "watch CORE NUMBER PC ADDRESS KIND" or
 *              "step CORE PC". Empty if it was for another reason.
 * step         Written with the number of a core: lets it do one instruction,
 *              while the others stand still.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "exec/breakpoint.h"
#include "exec/cpu-common.h"
#include "exec/watchpoint.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/cpu.h"
#include "system/cpus.h"
#include "system/runstate.h"
#include "target/arm/cpu.h"
#include "target/arm/internals.h"
#include "target/arm/cpregs.h"

#define MAX_CORES       4
#define MAX_POINTS      256
#define NOWHERE      UINT64_MAX
/* CE splits addresses in half: a table has 8 KB, and TTBR0 has flags below */
#define TABLE_MASK      0xffffe000

typedef struct IHUPoint {
    unsigned int number;
    char kind;
    uint32_t address;
    uint32_t size;
    uint32_t table;
} IHUPoint;

/* Only used by the thread of the core, or while that stands still */
typedef struct IHUCore {
    GArray *points;
    uint64_t resumed_at;        /* do not stop there again before it moves */
} IHUCore;

struct IHUExecution {
    Object parent_obj;

    char *list;
    GString *hits;
    bool stepping;
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUExecution, IHU_EXECUTION)

/* There is one machine. The hooks are called without an object */
static IHUCore cores[MAX_CORES];
static IHUExecution *execution;

static bool ihu_point_applies(CPUState *cpu, const IHUPoint *point)
{
    CPUARMState *env = &ARM_CPU(cpu)->env;

    return !point->table ||
           ((A32_BANKED_CURRENT_REG_GET(env, ttbr0) ^ point->table) &
            TABLE_MASK) == 0;
}

static const IHUPoint *ihu_find_point(CPUState *cpu, bool watch,
                                      uint64_t address, bool any_process)
{
    GArray *points = cpu->cpu_index < MAX_CORES ?
                     cores[cpu->cpu_index].points : NULL;
    guint i;

    for (i = 0; points && i < points->len; i++) {
        const IHUPoint *point = &g_array_index(points, IHUPoint, i);

        if ((point->kind != 'x') == watch && address >= point->address &&
            address - point->address < (watch ? point->size : 1) &&
            (any_process || ihu_point_applies(cpu, point))) {
            return point;
        }
    }
    return NULL;
}

/* Called before each block of code while there are breakpoints */
static bool ihu_skip_breakpoint(CPUState *cpu, vaddr pc)
{
    if (cpu->cpu_index < MAX_CORES) {
        IHUCore *core = &cores[cpu->cpu_index];

        if (core->resumed_at == pc) {
            return true;
        }
        core->resumed_at = NOWHERE;
    }
    return ihu_find_point(cpu, false, pc, true) &&
           !ihu_find_point(cpu, false, pc, false);
}

static bool ihu_skip_watchpoint(CPUState *cpu, CPUWatchpoint *watch)
{
    return ihu_find_point(cpu, true, watch->hitaddr, true) &&
           !ihu_find_point(cpu, true, watch->hitaddr, false);
}

/* A core has stopped. Returns false if that was for GDB */
static bool ihu_stopped(CPUState *cpu)
{
    uint32_t pc = ARM_CPU(cpu)->env.regs[15];
    CPUWatchpoint *watch = cpu->watchpoint_hit;
    const IHUPoint *point;

    if (watch) {
        point = ihu_find_point(cpu, true, watch->hitaddr, false);
        if (!point) {
            return false;
        }
        cpu->watchpoint_hit = NULL;
        g_string_append_printf(execution->hits, "watch %d %u %08x %08x %c\n",
                               cpu->cpu_index, point->number, pc,
                               (uint32_t)watch->hitaddr,
                               watch->flags & BP_WATCHPOINT_HIT_WRITE ?
                               'w' : 'r');
        return true;
    }
    if (execution->stepping && cpu_single_stepping(cpu)) {
        g_string_append_printf(execution->hits, "step %d %08x\n",
                               cpu->cpu_index, pc);
        return true;
    }
    point = ihu_find_point(cpu, false, pc, false);
    if (!point) {
        return false;
    }
    g_string_append_printf(execution->hits, "break %d %u %08x\n",
                           cpu->cpu_index, point->number, pc);
    return true;
}

static const CPUDebugHooks ihu_debug_hooks = {
    .skip_breakpoint = ihu_skip_breakpoint,
    .skip_watchpoint = ihu_skip_watchpoint,
    .stopped = ihu_stopped,
};

static void ihu_execution_changed(void *opaque, bool running, RunState state)
{
    IHUExecution *s = opaque;
    CPUState *cpu;

    if (running) {
        g_string_truncate(s->hits, 0);
    }
    CPU_FOREACH(cpu) {
        if (cpu->cpu_index >= MAX_CORES) {
            continue;
        }
        if (running) {
            cores[cpu->cpu_index].resumed_at = ARM_CPU(cpu)->env.regs[15];
        } else if (s->stepping) {
            cpu_single_step(cpu, 0);
        }
    }
    if (!running) {
        s->stepping = false;
    }
}

/* On the thread of the core */
static void ihu_set_points(CPUState *cpu, run_on_cpu_data data)
{
    IHUCore *core = &cores[cpu->cpu_index];
    GArray *points = data.host_ptr;
    guint i;

    cpu_breakpoint_remove_all(cpu, BP_GDB);
    cpu_watchpoint_remove_all(cpu, BP_GDB);
    if (core->points) {
        g_array_unref(core->points);
    }
    core->points = g_array_ref(points);
    for (i = 0; i < points->len; i++) {
        const IHUPoint *point = &g_array_index(points, IHUPoint, i);
        int flags = BP_GDB;

        if (point->kind == 'x') {
            cpu_breakpoint_insert(cpu, point->address, BP_GDB, NULL);
            continue;
        }
        flags |= point->kind == 'r' ? BP_MEM_READ :
                 point->kind == 'w' ? BP_MEM_WRITE : BP_MEM_ACCESS;
        cpu_watchpoint_insert(cpu, point->address, point->size, flags, NULL);
    }
}

static bool ihu_parse_point(const char *line, IHUPoint *point)
{
    int end = 0;

    return sscanf(line, "%u %c %" SCNx32 " %" SCNx32 " %" SCNx32 "%n",
                  &point->number, &point->kind, &point->address, &point->size,
                  &point->table, &end) == 5 && !line[end] &&
           strchr("xrwa", point->kind) && point->size &&
           point->size - 1 <= UINT32_MAX - point->address;
}

static char *ihu_execution_get_points(Object *obj, Error **errp)
{
    return g_strdup(IHU_EXECUTION(obj)->list);
}

static void ihu_execution_set_points(Object *obj, const char *value,
                                     Error **errp)
{
    IHUExecution *s = IHU_EXECUTION(obj);
    g_autoptr(GArray) points = g_array_new(false, false, sizeof(IHUPoint));
    g_auto(GStrv) lines = g_strsplit(value, "\n", -1);
    CPUState *cpu;
    int i;

    for (i = 0; lines[i]; i++) {
        IHUPoint point;

        if (!lines[i][0]) {
            continue;
        }
        if (!ihu_parse_point(lines[i], &point) || points->len == MAX_POINTS) {
            error_setg(errp, "bad or too many breakpoints: '%s'", lines[i]);
            return;
        }
        g_array_append_val(points, point);
    }
    CPU_FOREACH(cpu) {
        if (cpu->cpu_index < MAX_CORES) {
            run_on_cpu(cpu, ihu_set_points, RUN_ON_CPU_HOST_PTR(points));
        }
    }
    g_free(s->list);
    s->list = g_strdup(value);
}

static char *ihu_execution_get_hits(Object *obj, Error **errp)
{
    return g_strdup(IHU_EXECUTION(obj)->hits->str);
}

static void ihu_execution_step(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    IHUExecution *s = IHU_EXECUTION(obj);
    CPUState *cpu;
    uint32_t core;

    if (!visit_type_uint32(v, name, &core, errp)) {
        return;
    }
    cpu = qemu_get_cpu(core);
    if (!cpu || runstate_is_running() || runstate_needs_reset()) {
        error_setg(errp, "only a core of a paused machine can step");
        return;
    }
    if (vm_prepare_start(true)) {
        error_setg(errp, "the machine does not go on");
        return;
    }
    s->stepping = true;
    /* Interrupts would lead away from what is being looked at */
    cpu_single_step(cpu, SSTEP_ENABLE | SSTEP_NOIRQ | SSTEP_NOTIMER);
    cpu_resume(cpu);
    qemu_clock_enable(QEMU_CLOCK_VIRTUAL, true);
}

static void ihu_execution_init(Object *obj)
{
    IHUExecution *s = IHU_EXECUTION(obj);
    int i;

    s->list = g_strdup("");
    s->hits = g_string_new(NULL);
    for (i = 0; i < MAX_CORES; i++) {
        cores[i].resumed_at = NOWHERE;
    }
    execution = s;
    cpu_debug_hooks = &ihu_debug_hooks;
    qemu_add_vm_change_state_handler(ihu_execution_changed, s);
}

static void ihu_execution_class_init(ObjectClass *klass, const void *data)
{
    object_class_property_add_str(klass, "breakpoints",
                                  ihu_execution_get_points,
                                  ihu_execution_set_points);
    object_class_property_add_str(klass, "hits", ihu_execution_get_hits, NULL);
    object_class_property_add(klass, "step", "uint32", NULL, NULL,
                              ihu_execution_step, NULL, NULL);
}

static const TypeInfo ihu_execution_info = {
    .name = TYPE_IHU_EXECUTION,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(IHUExecution),
    .instance_init = ihu_execution_init,
    .class_init = ihu_execution_class_init,
};

static void ihu_execution_register_types(void)
{
    type_register_static(&ihu_execution_info);
}
type_init(ihu_execution_register_types)
