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
#include "hw/arm/mfrc522.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/qdev-clock.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "qemu/error-report.h"
#include "qom/object.h"
#include "system/system.h"     /* qemu_get_flash_overlay_path */

/* ── Custom MachineState carrying user-settable hardware config ──
 *
 * The wallbox PCB has four BCD rotary switches (CH1 smartmeter addr,
 * CH2 RS485 node ID, CH3 max charge current step) plus a PF2 hardware
 * role strap.  Their positions are physical hardware that's set before
 * power-on, so we expose them as -M uswb11a2,rotary-*=... properties
 * and apply them to the SoC's world model before realize.
 */
typedef struct USWB11A2MachineState {
    MachineState parent;
    char *rotary_node;          /* "0".."9"           */
    char *rotary_current_max;   /* "0".."4" — CH3 max-charge-current step */
    char *rotary_meter;         /* "0".."99"          */
    char *rotary_role;          /* "master" / "slave" */
    bool  world_3phase;         /* true = init with V_L2=V_L3=230V */
} USWB11A2MachineState;

#define TYPE_USWB11A2_MACHINE MACHINE_TYPE_NAME("uswb11a2")
DECLARE_INSTANCE_CHECKER(USWB11A2MachineState, USWB11A2_MACHINE,
                         TYPE_USWB11A2_MACHINE)

/* ── Firmware function stubs ─────────────────────────────────────
 *
 * Firmware functions that access hardware we never modelled used to be
 * patched here with BX LR (0x4770) so they return immediately.  We load
 * the firmware directly into flash RAM (bypassing the ROM blob
 * mechanism) and patch it in-place.  This avoids rom_reset overwriting
 * our patches on every system reset.
 *
 * Both formerly-stubbed peripherals (MFRC522 RFID and USBFS host) now
 * have real device models attached via the SoC, so the stub list is
 * empty.  Stubbing usb_get_connection_state was actively harmful: with
 * the entry rewritten to `bx lr` the function never executed its
 * `mov r1, r0; ldr r0, [r1, #0x62c]` body, so r0 was returned unchanged
 * (= the USB struct base 0x1FFF83C0) instead of the connection-state
 * field.  bootloader_task_handler then mirrored 0x1FFF83C0 (non-zero)
 * into _g_usb_connection_state, and appstate_service_action_menu's
 * `cbz` test routed every button-37 short press in service mode into
 * appstate_firmware_update_trigger — the busy-loop that starves DWIN.
 */
static const uint32_t stub_addresses[] = {
    /* No stubs — MFRC522 attached via hc32f460_i2c_attach_rfid(),
     * USBFS attached via the DWC2 model in hc32f460_soc_realize. */
    0
};
#define STUB_ADDRESSES_USED 0   /* set to ARRAY_SIZE(stub_addresses) when re-adding stubs */

static void uswb11a2_cpu_reset(void *opaque)
{
    ARMCPU *cpu = opaque;
    cpu_reset(CPU(cpu));
}

/* AT24C02 EEPROM instance (board-level, file-backed) */
static AT24C02State eeprom;

/* MFRC522 RFID reader instance (board-level, no persistence — card data
 * is supplied at runtime via the `world rfid` HMP). */
static MFRC522State rfid;

/* ── Property accessors (string-typed, parsed at apply time) ──────
 *
 * QEMU machine properties on a class are typically wired as string
 * getters/setters; we just store the raw string here and validate +
 * convert in apply_rotary_props() during machine init.
 */

#define ROTARY_PROP_STR(field, propname)                                    \
    static char *get_##field(Object *obj, Error **errp)                     \
    {                                                                       \
        USWB11A2MachineState *m = USWB11A2_MACHINE(obj);                    \
        return g_strdup(m->field ? m->field : "");                          \
    }                                                                       \
    static void set_##field(Object *obj, const char *value, Error **errp)   \
    {                                                                       \
        USWB11A2MachineState *m = USWB11A2_MACHINE(obj);                    \
        g_free(m->field);                                                   \
        m->field = g_strdup(value);                                         \
    }

ROTARY_PROP_STR(rotary_node,        "rotary-node")
ROTARY_PROP_STR(rotary_current_max, "rotary-current-max")
ROTARY_PROP_STR(rotary_meter,       "rotary-meter")
ROTARY_PROP_STR(rotary_role,        "rotary-role")

#undef ROTARY_PROP_STR

static bool get_world_3phase(Object *obj, Error **errp)
{
    return USWB11A2_MACHINE(obj)->world_3phase;
}
static void set_world_3phase(Object *obj, bool value, Error **errp)
{
    USWB11A2_MACHINE(obj)->world_3phase = value;
}

/* Parse and apply rotary properties to the SoC world model.
 * Called between qdev_new() and sysbus_realize() so the realize-time
 * BCD MUX initialization picks up the user-supplied settings. */
static void apply_rotary_props(USWB11A2MachineState *m, HC32F460State *soc)
{
    char *endp;
    long v;

    if (m->rotary_node && *m->rotary_node) {
        v = strtol(m->rotary_node, &endp, 0);
        if (*endp != '\0' || v < 0 || v > 9) {
            error_report("rotary-node must be an integer in 0..9 (got '%s')",
                         m->rotary_node);
            exit(1);
        }
        soc->world.rotary_node_id = (uint8_t)v;
    }
    if (m->rotary_current_max && *m->rotary_current_max) {
        v = strtol(m->rotary_current_max, &endp, 0);
        if (*endp != '\0' || v < 0 || v > 4) {
            error_report("rotary-current-max must be an integer in 0..4 "
                         "(got '%s')", m->rotary_current_max);
            exit(1);
        }
        soc->world.rotary_current_step = (uint8_t)v;
    }
    if (m->rotary_meter && *m->rotary_meter) {
        v = strtol(m->rotary_meter, &endp, 0);
        if (*endp != '\0' || v < 0 || v > 99) {
            error_report("rotary-meter must be an integer in 0..99 (got '%s')",
                         m->rotary_meter);
            exit(1);
        }
        soc->world.rotary_meter_tens = (uint8_t)(v / 10);
        soc->world.rotary_meter_ones = (uint8_t)(v % 10);
    }
    if (m->rotary_role && *m->rotary_role) {
        if (strcmp(m->rotary_role, "master") == 0) {
            soc->world.rotary_role_slave = false;
        } else if (strcmp(m->rotary_role, "slave") == 0) {
            soc->world.rotary_role_slave = true;
        } else {
            error_report("rotary-role must be 'master' or 'slave' (got '%s')",
                         m->rotary_role);
            exit(1);
        }
    }

    /* 3-phase grid: bring up V_L2 and V_L3 to 230V (factory default leaves
     * them at 0 = 1-phase).  Firmware's phase_detect_and_init then sees
     * three live phases and sets g_phase_mode_detected = 1, which switches
     * the DWIN sender to the 3-phase VP set (0x6300/0x6400/0x6500). */
    if (m->world_3phase) {
        soc->world.v_rms_l2 = 230.0;
        soc->world.v_rms_l3 = 230.0;
    }
}

/* Stashed at machine init time so the `world hard-reset` path can
 * reload flash from disk without the MachineState handle. */
static char *g_uswb11a2_kernel_filename;
/* Set by uswb11a2_request_hard_reset() before
 * qemu_system_reset_request().  uswb11a2_board_reset reads it,
 * clears the flag, and runs the hard-reset extras (RAM wipe + flash
 * reload) before the regular per-device reset path runs. */
static bool g_uswb11a2_hard_reset_pending;

/* Load (or reload) the kernel file into the flash RAM backing.
 * Used at machine init and from the hard-reset path. */
static void uswb11a2_load_flash(HC32F460State *soc, const char *filename)
{
    gchar *buf = NULL;
    gsize  buf_len;
    void  *flash_ptr;

    if (!g_file_get_contents(filename, &buf, &buf_len, NULL)) {
        error_report("Could not load kernel '%s'", filename);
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
    if (buf_len < HC32F460_FLASH_SIZE) {
        memset((uint8_t *)flash_ptr + buf_len, 0xFF,
               HC32F460_FLASH_SIZE - buf_len);
    }
    /* Mark the flash region dirty so any TCG-cached translations of
     * the previous content are invalidated. */
    memory_region_set_dirty(&soc->flash, 0, HC32F460_FLASH_SIZE);
    g_free(buf);

    /* Patch function stubs: write BX LR (Thumb: 0x4770) */
    for (size_t i = 0; i < STUB_ADDRESSES_USED; i++) {
        uint32_t addr = stub_addresses[i] & ~1;
        if (addr + 2 <= HC32F460_FLASH_SIZE) {
            uint8_t *p = (uint8_t *)flash_ptr + addr;
            p[0] = 0x70;  /* BX LR low byte */
            p[1] = 0x47;  /* BX LR high byte */
        }
    }
}

/* Hard-reset request from the `world hard-reset` HMP command.  Sets a
 * flag that uswb11a2_board_reset checks on the next reset cycle.  The
 * caller still has to trigger the actual reset via
 * qemu_system_reset_request(). */
void uswb11a2_request_hard_reset(void)
{
    g_uswb11a2_hard_reset_pending = true;
}

/* Read the stashed kernel image into `buf` (up to HC32F460_FLASH_SIZE).
 * Used by the snapshot post_load hook to re-sync the flash overlay file
 * with the snapshot's flash MR state.  Returns the number of bytes
 * copied, or -1 on error.  Pads short kernels with 0xFF (matching the
 * machine-init layout). */
ssize_t uswb11a2_read_kernel_bytes(uint8_t *buf, size_t buf_size)
{
    gchar *raw = NULL;
    gsize  raw_len;

    if (!g_uswb11a2_kernel_filename || buf_size < HC32F460_FLASH_SIZE) {
        return -1;
    }
    if (!g_file_get_contents(g_uswb11a2_kernel_filename, &raw, &raw_len, NULL)) {
        return -1;
    }
    if (raw_len > HC32F460_FLASH_SIZE) {
        raw_len = HC32F460_FLASH_SIZE;
    }
    memcpy(buf, raw, raw_len);
    if (raw_len < HC32F460_FLASH_SIZE) {
        memset(buf + raw_len, 0xFF, HC32F460_FLASH_SIZE - raw_len);
    }
    g_free(raw);
    return HC32F460_FLASH_SIZE;
}

/* Reload the original kernel image into the flash RAM.  Used by the
 * `world flash reset` HMP after wiping the overlay file, so the flash
 * MR reflects the on-disk kernel immediately (without waiting for a
 * full QEMU restart).  No-op if no kernel filename was stashed. */
void uswb11a2_reload_kernel(void)
{
    HC32F460State *soc;
    Object *obj;

    if (!g_uswb11a2_kernel_filename) {
        return;
    }
    obj = object_resolve_path_type("", TYPE_HC32F460_SOC, NULL);
    if (!obj) {
        return;
    }
    soc = HC32F460_SOC(obj);
    uswb11a2_load_flash(soc, g_uswb11a2_kernel_filename);
}

/* Board-level reset hook (registered alongside the CPU reset).  On a
 * normal reset this is a no-op — RAM and flash persist across the
 * NVIC-style soft reset, matching real silicon.  On a hard reset
 * (flag set by uswb11a2_request_hard_reset) it wipes both SRAM banks
 * to zero and reloads flash from the kernel file, simulating a true
 * power-cycle that loses RAM contents and re-fetches the on-flash
 * image as it was on disk. */
static void uswb11a2_board_reset(void *opaque)
{
    HC32F460State *soc = opaque;

    if (!g_uswb11a2_hard_reset_pending) {
        return;
    }
    g_uswb11a2_hard_reset_pending = false;

    void *p3  = memory_region_get_ram_ptr(&soc->sram3);
    void *p12 = memory_region_get_ram_ptr(&soc->sram12);
    if (p3)  memset(p3,  0, HC32F460_SRAM3_SIZE);
    if (p12) memset(p12, 0, HC32F460_SRAM12_SIZE);

    if (g_uswb11a2_kernel_filename) {
        uswb11a2_load_flash(soc, g_uswb11a2_kernel_filename);
    }
}

static void uswb11a2_init(MachineState *machine)
{
    USWB11A2MachineState *m = USWB11A2_MACHINE(machine);
    DeviceState *dev;
    HC32F460State *soc;
    Clock *sysclk, *refclk;

    /* Create clocks — armv7m uses this for SysTick.
     * Real HCLK = 160 MHz, SysTick LOAD = 159999 → 1 ms FreeRTOS tick. */
    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, HC32F460_SYSCLK_FRQ);

    refclk = clock_new(OBJECT(machine), "REFCLK");
    clock_set_hz(refclk, 1 * 1000 * 1000);  /* 1 MHz reference */

    /* Create the SoC instance.  instance_init runs hc32f460_world_init()
     * which sets factory-default rotary positions; we override them with
     * user-supplied values BEFORE realize so the realize-time BCD MUX
     * setup reflects the chosen configuration. */
    dev = qdev_new(TYPE_HC32F460_SOC);
    qdev_connect_clock_in(dev, "sysclk", sysclk);
    qdev_connect_clock_in(dev, "refclk", refclk);
    soc = HC32F460_SOC(dev);
    apply_rotary_props(m, soc);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);

    /* Initialize AT24C02 EEPROM (I2C address 0x50, file-backed) */
    at24c02_init(&eeprom, "eeprom.bin", 0x50);
    hc32f460_i2c_attach_eeprom(&eeprom);

    /* MFRC522 RFID reader on the bit-banged GPIO I2C bus
     * (PD11=SCL, PD10/PD12=SDA per role strap, PA9=NRST).
     * The firmware's mfrc522_init now runs (no longer stubbed) and
     * configures the chip via I2C transactions handled by the device.
     *
     * The wallbox firmware sends 0x50 / 0x51 as the literal address
     * byte (8-bit form with R/W in bit 0) — equivalent to the 7-bit
     * slave address 0x28. */
    mfrc522_init(&rfid, 0x28);
    hc32f460_i2c_attach_rfid(&rfid);

    /* Load firmware directly into flash RAM, bypassing ROM blob mechanism.
     * armv7m_load_kernel uses load_image_targphys_as which creates a ROM
     * blob — rom_reset replays it at every reset, overwriting our patches.
     * Instead, we load the file ourselves and copy into the flash RAM.
     * Stash the path so the `world hard-reset` command can reload it. */
    if (machine->kernel_filename) {
        g_free(g_uswb11a2_kernel_filename);
        g_uswb11a2_kernel_filename = g_strdup(machine->kernel_filename);
        uswb11a2_load_flash(soc, g_uswb11a2_kernel_filename);
    }

    /* If -flash-overlay was given, open/create the overlay file and
     * apply any persisted sectors over the just-loaded kernel before
     * the vCPU starts.  Fatal on a corrupt overlay header. */
    {
        const char *overlay_path = qemu_get_flash_overlay_path();
        if (overlay_path &&
            hc32f460_flash_overlay_init(soc, overlay_path) != 0) {
            exit(1);
        }
    }

    /* Register CPU reset handler (same role as armv7m_load_kernel's
     * qemu_register_reset — M-profile CPUs need explicit reset).
     * The board-level reset handler runs before it and applies the
     * RAM-wipe + flash-reload extras for `world hard-reset`. */
    qemu_register_reset(uswb11a2_board_reset, soc);
    qemu_register_reset(uswb11a2_cpu_reset, soc->armv7m.cpu);
}

static void uswb11a2_machine_init(MachineClass *mc)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-m4"),
        NULL
    };
    ObjectClass *oc = OBJECT_CLASS(mc);

    mc->desc = "USWB11A2 wallbox EV charger (HC32F460)";
    mc->init = uswb11a2_init;
    mc->valid_cpu_types = valid_cpu_types;
    mc->ignore_memory_transaction_failures = true;

    object_class_property_add_str(oc, "rotary-node",
                                  get_rotary_node, set_rotary_node);
    object_class_property_set_description(oc, "rotary-node",
        "RS485 node ID rotary switch CH2 — 0=standalone, 1=master, "
        "2..9=slave 1..8 (default: 0)");

    object_class_property_add_str(oc, "rotary-current-max",
                                  get_rotary_current_max,
                                  set_rotary_current_max);
    object_class_property_set_description(oc, "rotary-current-max",
        "Max charge-current rotary switch CH3, 0..4 (default: 4) — "
        "selects a row in the firmware's phase × role current-ceiling table "
        "(e.g. master 1-phase: 0/1=9A, 2=13A, 3/4=16A)");

    object_class_property_add_str(oc, "rotary-meter",
                                  get_rotary_meter, set_rotary_meter);
    object_class_property_set_description(oc, "rotary-meter",
        "Smartmeter RS485 address rotary switch CH1, 0..99 (default: 0)");

    object_class_property_add_str(oc, "rotary-role",
                                  get_rotary_role, set_rotary_role);
    object_class_property_set_description(oc, "rotary-role",
        "Hardware role strap PF2 — 'master' or 'slave' (default: master)");

    object_class_property_add_bool(oc, "world-3phase",
                                   get_world_3phase, set_world_3phase);
    object_class_property_set_description(oc, "world-3phase",
        "World model: bring up V_L2/V_L3 at 230V so the firmware "
        "detects 3-phase mains (default: off → 1-phase only)");
}

DEFINE_MACHINE_EXTENDED("uswb11a2", MACHINE, USWB11A2MachineState,
                        uswb11a2_machine_init, false, arm_machine_interfaces)
