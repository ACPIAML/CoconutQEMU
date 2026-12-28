/*
 * Volvo SPA+ IHU: used when QEMU is built without EGL and OpenGL ES
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "hw/arm/volvo_ihu.h"

void volvo_ihu_gl_init(void)
{
    warn_report("ihu-gl: built without OpenGL ES, the guest cannot draw");
}

void volvo_ihu_gl_add_cpu(ARMCPU *cpu)
{
}

bool volvo_ihu_gl_hook(hwaddr ram, uint64_t size)
{
    return false;
}
