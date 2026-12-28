/*
 * Volvo SPA+ IHU: a program inside Windows CE that works for the host
 *
 * With the machine options agent=CHARDEV and agent-program=FILE, a program is
 * started in the guest and gets a byte stream to the character device. It needs
 * no driver, because any program can use the instruction that also carries the
 * OpenGL ES calls, see volvo_ihu_gl.c.
 *
 * The first program that initializes EGL runs the code below. It asks the host
 * for the file, writes it to the guest's temporary directory, and starts it.
 * The code is put in RAM only, in place of a function that is hooked. The
 * flash contents are not involved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "accel/tcg/cpu-mmu-index.h"
#include "accel/tcg/probe.h"
#include "chardev/char-fe.h"
#include "hw/arm/volvo_ihu.h"
#include "migration/vmstate.h"
#include "system/reset.h"
#include "target/arm/cpu.h"
#include "target/arm/internals.h"

#define GUEST_PAGE      1024
#define FIFO_SIZE       (64 * 1024)
#define MAX_COPY        4096

enum { BOOT_IDLE, BOOT_COPYING, BOOT_DONE };

typedef struct IHUAgent {
    char *chardev, *file;
    CharFrontend chr;
    char *program;
    size_t program_size;
    uint32_t program_pos;
    uint32_t boot;
    uint8_t fifo[FIFO_SIZE];
    uint32_t head, used;
} IHUAgent;

static IHUAgent agent;

/* The table of addresses that follows the code */
static const char * const functions[] = {
    "CreateFileW", "WriteFile", "CloseHandle", "CreateProcessW",
};

static const uint32_t boot_code[] = {
#include "volvo_ihu_agent_boot.h.inc"
};

static const char boot_path[] = "\\Temp\\coconut-agent.exe";

/* Copy between the guest and a buffer. Must not be called with the BQL held */
static void agent_copy(CPUARMState *env, uint32_t va, void *buf, size_t len,
                       bool write)
{
    int idx = cpu_mmu_index(env_cpu(env), false);

    while (len) {
        size_t n = MIN(len, GUEST_PAGE - (va & (GUEST_PAGE - 1)));
        void *host = probe_access(env, va, n,
                                  write ? MMU_DATA_STORE : MMU_DATA_LOAD, idx,
                                  0);

        if (host && write) {
            memcpy(host, buf, n);
        } else if (host) {
            memcpy(buf, host, n);
        }
        va += n;
        buf = (uint8_t *)buf + n;
        len -= n;
    }
}

/*
 * All accesses to guest memory may fault, and the instruction then runs again.
 * So first make sure that the buffer can be written, and only then take data.
 */
static void agent_check(CPUARMState *env, uint32_t va, size_t len)
{
    int idx = cpu_mmu_index(env_cpu(env), false);

    while (len) {
        size_t n = MIN(len, GUEST_PAGE - (va & (GUEST_PAGE - 1)));

        probe_access(env, va, n, MMU_DATA_STORE, idx, 0);
        va += n;
        len -= n;
    }
}

void volvo_ihu_agent_trap(CPUARMState *env, unsigned op)
{
    uint8_t buf[MAX_COPY];
    uint32_t va = env->regs[0];
    uint32_t len = MIN(env->regs[1], MAX_COPY), i;

    switch (op) {
    case IHU_AGENT_BOOT:
        /* Returns whether the caller shall start the program */
        bql_lock();
        env->regs[0] = agent.boot == BOOT_IDLE && agent.program;
        if (env->regs[0]) {
            agent.boot = BOOT_COPYING;
            agent.program_pos = 0;
        }
        bql_unlock();
        break;
    case IHU_AGENT_BOOT_READ:
        agent_check(env, va, len);
        bql_lock();
        len = MIN(len, agent.program_size - MIN(agent.program_pos,
                                                agent.program_size));
        memcpy(buf, agent.program + agent.program_pos, len);
        agent.program_pos += len;
        bql_unlock();
        agent_copy(env, va, buf, len, true);
        env->regs[0] = len;
        break;
    case IHU_AGENT_BOOT_DONE:
        bql_lock();
        /* If it failed, the next program may try */
        agent.boot = va ? BOOT_DONE : BOOT_IDLE;
        if (!va) {
            warn_report("ihu-agent: the guest could not start it");
        }
        bql_unlock();
        break;
    case IHU_AGENT_READ:
        agent_check(env, va, len);
        bql_lock();
        len = MIN(len, agent.used);
        for (i = 0; i < len; i++) {
            buf[i] = agent.fifo[(agent.head + i) % FIFO_SIZE];
        }
        agent.head = (agent.head + len) % FIFO_SIZE;
        agent.used -= len;
        if (len) {
            qemu_chr_fe_accept_input(&agent.chr);
        }
        bql_unlock();
        agent_copy(env, va, buf, len, true);
        env->regs[0] = len;
        break;
    case IHU_AGENT_WRITE:
        agent_copy(env, va, buf, len, false);
        bql_lock();
        env->regs[0] = MAX(qemu_chr_fe_write(&agent.chr, buf, len), 0);
        bql_unlock();
        break;
    default:
        env->regs[0] = 0;
    }
}

unsigned volvo_ihu_agent_boot_code(uint32_t *code, unsigned max_words,
                                   uint32_t (*find)(void *opaque,
                                                    const char *name),
                                   void *opaque, unsigned hook)
{
    unsigned words = ARRAY_SIZE(boot_code), i;

    if (!agent.program ||
        words + ARRAY_SIZE(functions) + sizeof(boot_path) / 2 + 1 > max_words) {
        return 0;
    }
    memcpy(code, boot_code, sizeof(boot_code));
    /* It ends with the call that was hooked: movw, mcr, bx lr */
    code[words - 3] |= (hook & 0xf000) << 4 | (hook & 0xfff);
    for (i = 0; i < ARRAY_SIZE(functions); i++) {
        code[words] = find(opaque, functions[i]);
        if (!code[words++]) {
            warn_report("ihu-agent: the guest has no %s", functions[i]);
            return 0;
        }
    }
    for (i = 0; i < sizeof(boot_path); i += 2) {
        code[words++] = boot_path[i] | (uint32_t)boot_path[i + 1] << 16;
    }
    return words;
}

static int agent_can_receive(void *opaque)
{
    return FIFO_SIZE - agent.used;
}

static void agent_receive(void *opaque, const uint8_t *buf, int size)
{
    int i;

    for (i = 0; i < size; i++) {
        agent.fifo[(agent.head + agent.used++) % FIFO_SIZE] = buf[i];
    }
}

static void agent_reset(void *opaque)
{
    agent.boot = BOOT_IDLE;
    agent.head = agent.used = 0;
    qemu_chr_fe_accept_input(&agent.chr);
}

static const VMStateDescription vmstate_ihu_agent = {
    .name = "ihu-agent",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(program_pos, IHUAgent),
        VMSTATE_UINT32(boot, IHUAgent),
        VMSTATE_BUFFER(fifo, IHUAgent),
        VMSTATE_UINT32(head, IHUAgent),
        VMSTATE_UINT32(used, IHUAgent),
        VMSTATE_END_OF_LIST()
    },
};

static char *agent_get_chardev(Object *obj, Error **errp)
{
    return g_strdup(agent.chardev);
}

static void agent_set_chardev(Object *obj, const char *value, Error **errp)
{
    g_free(agent.chardev);
    agent.chardev = g_strdup(value);
}

static char *agent_get_file(Object *obj, Error **errp)
{
    return g_strdup(agent.file);
}

static void agent_set_file(Object *obj, const char *value, Error **errp)
{
    g_free(agent.file);
    agent.file = g_strdup(value);
}

void volvo_ihu_agent_class_init(ObjectClass *oc)
{
    object_class_property_add_str(oc, "agent", agent_get_chardev,
                                  agent_set_chardev);
    object_class_property_set_description(oc, "agent",
        "Character device to talk to a program inside Windows CE");
    object_class_property_add_str(oc, "agent-program", agent_get_file,
                                  agent_set_file);
    object_class_property_set_description(oc, "agent-program",
        "File with that program");
}

void volvo_ihu_agent_init(void)
{
    g_autoptr(GError) error = NULL;
    Chardev *chr;

    /* Always, for snapshots to fit whether there is a program or not */
    vmstate_register_any(NULL, &vmstate_ihu_agent, &agent);
    if (!agent.chardev && !agent.file) {
        return;
    }
    if (!agent.chardev || !agent.file) {
        error_report("agent and agent-program belong together");
        exit(1);
    }
    chr = qemu_chr_find(agent.chardev);
    if (!chr) {
        error_report("agent: no character device %s", agent.chardev);
        exit(1);
    }
    if (!g_file_get_contents(agent.file, &agent.program, &agent.program_size,
                             &error)) {
        error_report("agent-program: %s", error->message);
        exit(1);
    }
    qemu_chr_fe_init(&agent.chr, chr, &error_fatal);
    qemu_chr_fe_set_handlers(&agent.chr, agent_can_receive, agent_receive,
                             NULL, NULL, NULL, NULL, true);
    qemu_register_reset(agent_reset, NULL);
}
