/*
 * USWB11A2 wallbox EV charger board
 *
 * HC32F460 Cortex-M4F SoC running wallbox firmware.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/hc32f460.h"
#include "hw/arm/at24c02.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/qdev-clock.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "qemu/error-report.h"

/* ── Firmware function stubs ─────────────────────────────────────
 *
 * These firmware functions access hardware that isn't modeled (USB host
 * controller, MFRC522 RFID reader).  We patch them with BX LR (0x4770)
 * so they return immediately.
 *
 * We load the firmware directly into flash RAM (bypassing the ROM blob
 * mechanism) and patch it in-place.  This avoids rom_reset overwriting
 * our patches on every system reset.
 */
static const uint32_t stub_addresses[] = {
    0x00023162,  /* usb_host_state_machine */
    0x00020D30,  /* usb_get_connection_state */
    0x00022D30,  /* usb_msc_reset */
    0x00020D38,  /* usb_host_controller_init */
    0x000228E4,  /* usbh_isr_handler */
    0x00017870,  /* mfrc522_init */
};

static void uswb11a2_cpu_reset(void *opaque)
{
    ARMCPU *cpu = opaque;
    cpu_reset(CPU(cpu));
}

/* AT24C02 EEPROM instance (board-level, file-backed) */
static AT24C02State eeprom;

static void uswb11a2_init(MachineState *machine)
{
    DeviceState *dev;
    HC32F460State *soc;
    Clock *sysclk, *refclk;
    void *flash_ptr;
    gchar *buf = NULL;
    gsize buf_len;

    /* Create clocks — armv7m uses this for SysTick.
     * Real HCLK = 160 MHz, SysTick LOAD = 159999 → 1 ms FreeRTOS tick. */
    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, HC32F460_SYSCLK_FRQ);

    refclk = clock_new(OBJECT(machine), "REFCLK");
    clock_set_hz(refclk, 1 * 1000 * 1000);  /* 1 MHz reference */

    /* Initialize and realize the SoC */
    dev = qdev_new(TYPE_HC32F460_SOC);
    qdev_connect_clock_in(dev, "sysclk", sysclk);
    qdev_connect_clock_in(dev, "refclk", refclk);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    soc = HC32F460_SOC(dev);

    /* Initialize AT24C02 EEPROM (I2C address 0x50, file-backed) */
    at24c02_init(&eeprom, "eeprom.bin", 0x50);
    hc32f460_i2c_attach_eeprom(&eeprom);

    /* Load firmware directly into flash RAM, bypassing ROM blob mechanism.
     * armv7m_load_kernel uses load_image_targphys_as which creates a ROM
     * blob — rom_reset replays it at every reset, overwriting our patches.
     * Instead, we load the file ourselves and copy into the flash RAM. */
    if (machine->kernel_filename) {
        if (!g_file_get_contents(machine->kernel_filename,
                                 &buf, &buf_len, NULL)) {
            error_report("Could not load kernel '%s'",
                         machine->kernel_filename);
            exit(1);
        }
        if (buf_len > HC32F460_FLASH_SIZE) {
            error_report("Kernel image too large: %zu > %d",
                         buf_len, HC32F460_FLASH_SIZE);
            g_free(buf);
            exit(1);
        }

        flash_ptr = memory_region_get_ram_ptr(&soc->flash);
        memcpy(flash_ptr, buf, buf_len);
        g_free(buf);

        /* Patch function stubs: write BX LR (Thumb: 0x4770) */
        for (size_t i = 0; i < ARRAY_SIZE(stub_addresses); i++) {
            uint32_t addr = stub_addresses[i] & ~1;
            if (addr + 2 <= HC32F460_FLASH_SIZE) {
                uint8_t *p = (uint8_t *)flash_ptr + addr;
                p[0] = 0x70;  /* BX LR low byte */
                p[1] = 0x47;  /* BX LR high byte */
            }
        }
    }

    /* Register CPU reset handler (same role as armv7m_load_kernel's
     * qemu_register_reset — M-profile CPUs need explicit reset). */
    qemu_register_reset(uswb11a2_cpu_reset, soc->armv7m.cpu);
}

static void uswb11a2_machine_init(MachineClass *mc)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-m4"),
        NULL
    };

    mc->desc = "USWB11A2 wallbox EV charger (HC32F460)";
    mc->init = uswb11a2_init;
    mc->valid_cpu_types = valid_cpu_types;
    mc->ignore_memory_transaction_failures = true;
}

DEFINE_MACHINE_ARM("uswb11a2", uswb11a2_machine_init)
