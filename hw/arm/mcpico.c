/*
 * mcpico board: RP2350 (Pico 2) running the mcpico radio firmware,
 * with the Motorola MC micro transceiver modeled as the "world"
 * around the chip (HMP `world` command).
 *
 * Usage:
 *   qemu-system-arm -M mcpico -kernel mcpico.bin \
 *                   [-flash-overlay state.ovl] -display none
 *
 * The firmware is loaded raw at 0x10000000 - byte-identical to the
 * flash contents after a real BOOTSEL/UF2 upload. -icount shift=auto
 * is injected automatically for deterministic virtual timing.
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/arm/rp2350.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-clock.h"
#include "system/reset.h"
#include "system/system.h"

typedef struct McpicoMachineState {
    MachineState parent;
    RP2350State soc;
    Clock *sysclk;
    Clock *refclk;
} McpicoMachineState;

#define TYPE_MCPICO_MACHINE MACHINE_TYPE_NAME("mcpico")
DECLARE_INSTANCE_CHECKER(McpicoMachineState, MCPICO_MACHINE,
                         TYPE_MCPICO_MACHINE)

static void mcpico_cpu_reset(void *opaque)
{
    ARMCPU *cpu = opaque;

    cpu_reset(CPU(cpu));
}

static void mcpico_init(MachineState *machine)
{
    McpicoMachineState *m = MCPICO_MACHINE(machine);

    /* clocks: 150 MHz system clock (SysTick source), 1 MHz reference */
    m->sysclk = clock_new(OBJECT(machine), "sysclk");
    clock_set_hz(m->sysclk, 150000000);
    m->refclk = clock_new(OBJECT(machine), "refclk");
    clock_set_hz(m->refclk, 1000000);

    object_initialize_child(OBJECT(machine), "soc", &m->soc,
                            TYPE_RP2350_SOC);
    qdev_connect_clock_in(DEVICE(&m->soc), "sysclk", m->sysclk);
    qdev_connect_clock_in(DEVICE(&m->soc), "refclk", m->refclk);
    sysbus_realize(SYS_BUS_DEVICE(&m->soc), &error_fatal);

    if (!machine->kernel_filename) {
        error_report("mcpico: no firmware given (use -kernel mcpico.bin)");
        exit(1);
    }
    rp2350_load_firmware(&m->soc, machine->kernel_filename);

    /* apply persisted flash sectors over the loaded image */
    {
        const char *overlay = qemu_get_flash_overlay_path();

        if (overlay && rp2350_flash_overlay_init(&m->soc, overlay) != 0) {
            exit(1);
        }
    }

    qemu_register_reset(mcpico_cpu_reset, ARM_CPU(first_cpu));
}

static void mcpico_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "mcpico radio (RP2350, Motorola MC micro world model)";
    mc->init = mcpico_init;
    mc->max_cpus = 1;
    mc->default_cpus = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
    mc->ignore_memory_transaction_failures = true;
}

static const TypeInfo mcpico_machine_info = {
    .name = TYPE_MCPICO_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(McpicoMachineState),
    .class_init = mcpico_machine_class_init,
    .interfaces = arm_machine_interfaces,
};

static void mcpico_machine_register_types(void)
{
    type_register_static(&mcpico_machine_info);
}

type_init(mcpico_machine_register_types)
