/*
 * HC32F460 SoC — Huada Semiconductor Cortex-M4F microcontroller
 *
 * SoC model: CPU core + memory + peripherals for USWB11A2 wallbox
 * firmware emulation through FreeRTOS task scheduling and USART output.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/arm/hc32f460.h"
#include "hw/core/irq.h"
#include "hw/arm/boot.h"
#include "hw/misc/unimp.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "system/system.h"
#include "monitor/monitor.h"
#include "monitor/hmp.h"
#include "qobject/qdict.h"
#include "hw/arm/at24c02.h"
#include "hw/arm/mfrc522.h"

#include <math.h>

/* Global SoC instance pointer for HMP world commands */
static HC32F460State *g_hc32f460_soc;

/* ── EFM (Embedded Flash Memory controller) ─────────────────────
 *
 * Five firmware-visible registers (verified by decompiling every
 * efm_* function in dumps/flash.bin):
 *
 *   0x000 FAPRT  unlock gate.  Writing 0x3210 or 0x123 unlocks; any
 *                other value re-locks.  Reads as 0 unlocked / 1 locked
 *                (the firmware's relock path checks `==1`, the LVD-config
 *                path checks `==0`).
 *   0x008 FRMC   wait-state / LVM bits.  Backing store, no live semantics.
 *   0x00C FWMC   bit 0 = PEMOD enable, bits[6:4] = mode (4 = sector
 *                erase, 1 = single program).  Read at trigger time to
 *                pick the operation; backing store otherwise.
 *   0x010 FSR    bit 8 = RDY.  We complete erase/program synchronously
 *                inside the trigger store handler, so always report ready.
 *   0x014 FSCLR  W1C error/OPTEND clear.  Writes ignored, reads return 0.
 *
 * The actual erase/program work happens in hc32f460_flash_write below
 * (the rom_device write trap on the flash MR), gated on FAPRT/FWMC.
 */

#define EFM_FAPRT_UNLOCK_KEY1   0x3210
#define EFM_FAPRT_UNLOCK_KEY2   0x0123
#define EFM_FWMC_PEMOD          0x01
#define EFM_FWMC_MODE_MASK      0x70
#define EFM_FWMC_MODE_PROGRAM   0x10
#define EFM_FWMC_MODE_ERASE     0x40
#define EFM_FSR_RDY             0x100
#define EFM_FLASH_SECTOR_SIZE   0x2000      /* 8 KB */

static uint64_t hc32f460_efm_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    switch (offset) {
    case 0x000:                 /* FAPRT */
        return s->efm_unlocked ? 0 : 1;
    case 0x008:                 /* FRMC */
        return s->efm_frmc;
    case 0x00C:                 /* FWMC */
        return s->efm_fwmc;
    case 0x010:                 /* FSR — synchronous ops, always ready */
        return EFM_FSR_RDY;
    case 0x014:                 /* FSCLR */
        return 0;
    default:
        return 0;
    }
}

static void hc32f460_efm_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);
    uint32_t v = (uint32_t)value;

    switch (offset) {
    case 0x000:                 /* FAPRT */
        s->efm_unlocked = (v == EFM_FAPRT_UNLOCK_KEY1 ||
                           v == EFM_FAPRT_UNLOCK_KEY2);
        break;
    case 0x008:                 /* FRMC */
        s->efm_frmc = v;
        break;
    case 0x00C:                 /* FWMC — armed mode for the next flash store */
        s->efm_fwmc = v;
        break;
    case 0x014:                 /* FSCLR — ack errors/OPTEND, no state to clear */
        break;
    default:
        break;
    }
}

static const MemoryRegionOps hc32f460_efm_ops = {
    .read = hc32f460_efm_read,
    .write = hc32f460_efm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── Flash overlay: write-through file backing for EFM ops ────────
 *
 * File layout (see plan in /Users/eligs/.claude/plans/flash-overlay-
 * persistence.md):
 *
 *   0x00..0x07   magic    "USWBFLSH"
 *   0x08..0x0B   version  u32 LE, currently 1
 *   0x0C..0x0F   sector_size  u32 LE, currently 8192 (0x2000)
 *   0x10..0x17   sector_bitmap  u64 LE, bit n ⇔ sector n overlaid
 *   0x18..0xFF   reserved (zero)
 *   0x100 + n*0x2000   sector data (sparse — only set sectors take disk)
 */
#define FLASH_OVERLAY_MAGIC       "USWBFLSH"
#define FLASH_OVERLAY_MAGIC_LEN   8
#define FLASH_OVERLAY_VERSION     1u
#define FLASH_OVERLAY_HEADER_SIZE 0x100
#define FLASH_OVERLAY_NUM_SECTORS (HC32F460_FLASH_SIZE / EFM_FLASH_SECTOR_SIZE)

/* Offset of sector n's data in the overlay file. */
#define FLASH_OVERLAY_SECTOR_OFFSET(n) \
    (FLASH_OVERLAY_HEADER_SIZE + (uint64_t)(n) * EFM_FLASH_SECTOR_SIZE)

static bool flash_overlay_write_header(HC32F460State *s)
{
    uint8_t hdr[FLASH_OVERLAY_HEADER_SIZE] = { 0 };
    memcpy(hdr, FLASH_OVERLAY_MAGIC, FLASH_OVERLAY_MAGIC_LEN);
    stl_le_p(&hdr[0x08], FLASH_OVERLAY_VERSION);
    stl_le_p(&hdr[0x0C], EFM_FLASH_SECTOR_SIZE);
    stq_le_p(&hdr[0x10], s->flash_overlay_bitmap);
    if (pwrite(s->flash_overlay_fd, hdr, sizeof(hdr), 0) != sizeof(hdr)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "flash-overlay: header pwrite failed (%s): %s\n",
                      s->flash_overlay_path, strerror(errno));
        return false;
    }
    return true;
}

/* Called from the EFM write trap after the in-RAM update has been
 * applied.  `sector_idx` identifies the affected 8 KB sector;
 * `byte_off` and `len` specify the byte range within the sector that
 * was modified (for ERASE this is the whole sector). */
static void flash_overlay_record_write(HC32F460State *s, unsigned sector_idx,
                                       unsigned byte_off, unsigned len)
{
    if (s->flash_overlay_fd < 0) {
        return;
    }

    uint8_t *ram = memory_region_get_ram_ptr(&s->flash);
    uint64_t sector_file_off = FLASH_OVERLAY_SECTOR_OFFSET(sector_idx);
    bool first_touch = !(s->flash_overlay_bitmap & (1ULL << sector_idx));

    if (first_touch) {
        /* Snapshot the full 8 KB sector — captures the kernel baseline
         * plus the change we just merged.  Subsequent writes within
         * this sector only patch the modified bytes. */
        if (pwrite(s->flash_overlay_fd,
                   ram + sector_idx * EFM_FLASH_SECTOR_SIZE,
                   EFM_FLASH_SECTOR_SIZE,
                   sector_file_off) != EFM_FLASH_SECTOR_SIZE) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "flash-overlay: sector %u snapshot pwrite failed: %s\n",
                          sector_idx, strerror(errno));
            return;
        }
        s->flash_overlay_bitmap |= (1ULL << sector_idx);
        if (!flash_overlay_write_header(s)) {
            return;
        }
    } else {
        unsigned base = sector_idx * EFM_FLASH_SECTOR_SIZE + byte_off;
        if (pwrite(s->flash_overlay_fd, ram + base, len,
                   sector_file_off + byte_off) != (ssize_t)len) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "flash-overlay: sector %u patch pwrite failed: %s\n",
                          sector_idx, strerror(errno));
        }
    }
}

int hc32f460_flash_overlay_init(HC32F460State *s, const char *path)
{
    int fd;
    struct stat st;
    uint8_t hdr[FLASH_OVERLAY_HEADER_SIZE];

    fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) {
        error_report("flash-overlay: cannot open '%s': %s",
                     path, strerror(errno));
        return -1;
    }

    if (fstat(fd, &st) != 0) {
        error_report("flash-overlay: fstat '%s' failed: %s",
                     path, strerror(errno));
        close(fd);
        return -1;
    }

    s->flash_overlay_fd = fd;
    s->flash_overlay_path = g_strdup(path);

    if (st.st_size == 0) {
        /* Freshly created — write a clean header, no sectors overlaid. */
        s->flash_overlay_bitmap = 0;
        if (!flash_overlay_write_header(s)) {
            return -1;
        }
        return 0;
    }

    if (st.st_size < FLASH_OVERLAY_HEADER_SIZE) {
        error_report("flash-overlay: '%s' is %lld bytes, smaller than "
                     "the %d-byte header", path, (long long)st.st_size,
                     FLASH_OVERLAY_HEADER_SIZE);
        return -1;
    }

    if (pread(fd, hdr, sizeof(hdr), 0) != (ssize_t)sizeof(hdr)) {
        error_report("flash-overlay: header pread '%s' failed: %s",
                     path, strerror(errno));
        return -1;
    }

    if (memcmp(hdr, FLASH_OVERLAY_MAGIC, FLASH_OVERLAY_MAGIC_LEN) != 0) {
        error_report("flash-overlay: '%s' has wrong magic (expected '%s')",
                     path, FLASH_OVERLAY_MAGIC);
        return -1;
    }

    uint32_t ver = ldl_le_p(&hdr[0x08]);
    if (ver != FLASH_OVERLAY_VERSION) {
        error_report("flash-overlay: '%s' has version %u, expected %u",
                     path, ver, FLASH_OVERLAY_VERSION);
        return -1;
    }

    uint32_t ssize = ldl_le_p(&hdr[0x0C]);
    if (ssize != EFM_FLASH_SECTOR_SIZE) {
        error_report("flash-overlay: '%s' sector_size=%u, expected %u",
                     path, ssize, EFM_FLASH_SECTOR_SIZE);
        return -1;
    }

    s->flash_overlay_bitmap = ldq_le_p(&hdr[0x10]);

    /* Apply each overlaid sector over the kernel-loaded flash MR. */
    uint8_t *ram = memory_region_get_ram_ptr(&s->flash);
    unsigned applied = 0;
    for (unsigned n = 0; n < FLASH_OVERLAY_NUM_SECTORS; n++) {
        if (!(s->flash_overlay_bitmap & (1ULL << n))) {
            continue;
        }
        if (pread(fd, ram + n * EFM_FLASH_SECTOR_SIZE,
                  EFM_FLASH_SECTOR_SIZE,
                  FLASH_OVERLAY_SECTOR_OFFSET(n)) != EFM_FLASH_SECTOR_SIZE) {
            error_report("flash-overlay: sector %u pread '%s' failed: %s",
                         n, path, strerror(errno));
            return -1;
        }
        memory_region_set_dirty(&s->flash,
                                n * EFM_FLASH_SECTOR_SIZE,
                                EFM_FLASH_SECTOR_SIZE);
        applied++;
    }

    qemu_log("flash-overlay: '%s' applied %u/%u sector%s\n",
             path, applied, FLASH_OVERLAY_NUM_SECTORS,
             applied == 1 ? "" : "s");
    return 0;
}

/* Flash MR write trap.  Reads bypass this handler (rom_device serves
 * them from the host RAM backing).  Writes only land if EFM is armed
 * for an erase or program; everything else is dropped, so a stray
 * pointer can't accidentally rewrite flash. */
static void hc32f460_flash_write(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);
    uint8_t *ram;
    uint32_t mode;

    if (!s->efm_unlocked || !(s->efm_fwmc & EFM_FWMC_PEMOD)) {
        return;
    }

    ram = memory_region_get_ram_ptr(&s->flash);
    mode = s->efm_fwmc & EFM_FWMC_MODE_MASK;

    if (mode == EFM_FWMC_MODE_ERASE) {
        hwaddr sector_base = offset & ~(hwaddr)(EFM_FLASH_SECTOR_SIZE - 1);
        unsigned sector_idx = sector_base / EFM_FLASH_SECTOR_SIZE;
        memset(ram + sector_base, 0xFF, EFM_FLASH_SECTOR_SIZE);
        memory_region_set_dirty(&s->flash, sector_base, EFM_FLASH_SECTOR_SIZE);
        flash_overlay_record_write(s, sector_idx, 0, EFM_FLASH_SECTOR_SIZE);
        return;
    }

    if (mode == EFM_FWMC_MODE_PROGRAM) {
        if (offset + size > HC32F460_FLASH_SIZE) {
            return;
        }
        /* Real-flash AND-merge: programming can only flip 1→0.  Read
         * existing bytes, AND in the new value, write back.  Warn if
         * any bit the firmware wants to *set* (1) is currently 0 — the
         * cell can't be re-set without an erase, so AND-merge silently
         * keeps it 0.  Indicates the firmware skipped an erase, or our
         * model missed one. */
        for (unsigned i = 0; i < size; i++) {
            uint8_t cur = ram[offset + i];
            uint8_t new_byte = (uint8_t)(value >> (i * 8));
            uint8_t merged = cur & new_byte;
            if (new_byte & ~cur) {
                qemu_log_mask(LOG_GUEST_ERROR,
                    "hc32f460_efm: program of non-blank flash @ 0x%05" HWADDR_PRIx
                    " (cur=0x%02x new=0x%02x merged=0x%02x)\n",
                    (hwaddr)(offset + i), cur, new_byte, merged);
            }
            ram[offset + i] = merged;
        }
        memory_region_set_dirty(&s->flash, offset, size);
        unsigned sector_idx = offset / EFM_FLASH_SECTOR_SIZE;
        unsigned byte_off = offset & (EFM_FLASH_SECTOR_SIZE - 1);
        flash_overlay_record_write(s, sector_idx, byte_off, size);
        return;
    }
}

static const MemoryRegionOps hc32f460_flash_ops = {
    .write = hc32f460_flash_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── AOS (Advanced Operating System — event routing) ────────────
 *
 * Routes internal events between peripherals (e.g., TMRA overflow
 * → ADC trigger, ADC complete → DMA trigger).  Register layout:
 *   0x00  INTSFTTRG     Software trigger (write-only)
 *   0x04  DCU_TRGSEL1-4 DCU trigger selects
 *   0x14  DMA1_TRGSEL0-3
 *   0x24  DMA2_TRGSEL0-3
 *   0x34  DMA_RC_TRGSEL
 *   0x38  TMR6_TRGSEL0-1
 *   0x40  TMR0_TRGSEL
 *   0x44  PEVNT_TRGSEL12-34
 *   0x4C  TMRA_TRGSEL0-1
 *   0x54  OTS_TRGSEL
 *   0x58  ADC1_TRGSEL0-1
 *   0x60  ADC2_TRGSEL0-1
 *   0x68  COMTRG1-2
 *   0x100+ PEVNT port event registers
 *
 * Each trigger select register holds a 9-bit event source ID in
 * bits [8:0].  When a peripheral fires an event, hc32f460_aos_notify()
 * scans the TRGSEL registers to find matching targets and triggers them.
 */

/* AOS trigger select register offsets (each is a 32-bit register) */
#define AOS_DMA1_TRGSEL0   0x14
#define AOS_DMA2_TRGSEL0   0x24
#define AOS_ADC1_TRGSEL0   0x58
#define AOS_ADC2_TRGSEL0   0x60

/* Forward declarations for AOS dispatch targets */
void hc32f460_dma_trigger_channel(HC32F460State *s, int dma_unit, int channel);

/*
 * hc32f460_aos_notify — fire an internal event through the AOS router.
 *
 * Scans DMA trigger select registers for matching event source IDs
 * and triggers the corresponding DMA channel.  This is how real
 * hardware chains peripherals: USART TX-empty → AOS → DMA, or
 * timer overflow → AOS → ADC start.
 */
static void hc32f460_aos_notify(HC32F460State *s, uint16_t event_src)
{
    uint32_t trgsel;

    /* Check DMA1 channels 0-3 */
    for (int ch = 0; ch < 4; ch++) {
        memcpy(&trgsel, &s->aos_regs[AOS_DMA1_TRGSEL0 + ch * 4], 4);
        if ((trgsel & 0x1FF) == event_src) {
            hc32f460_dma_trigger_channel(s, 0, ch);
        }
    }

    /* Check DMA2 channels 0-3 */
    for (int ch = 0; ch < 4; ch++) {
        memcpy(&trgsel, &s->aos_regs[AOS_DMA2_TRGSEL0 + ch * 4], 4);
        if ((trgsel & 0x1FF) == event_src) {
            hc32f460_dma_trigger_channel(s, 1, ch);
        }
    }
}

static uint64_t hc32f460_aos_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_AOS_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &s->aos_regs[offset], size);
        return val;
    }
    return 0;
}

static void hc32f460_aos_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_AOS_SIZE) {
        memcpy(&s->aos_regs[offset], &value, size);
    }
}

static const MemoryRegionOps hc32f460_aos_ops = {
    .read = hc32f460_aos_read,
    .write = hc32f460_aos_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── SRAMC (SRAM Controller) ────────────────────────────────────
 *
 * Stores writes and returns them on read so firmware can verify
 * its own SRAM configuration (wait states, parity/ECC).
 */

static uint32_t sramc_regs[HC32F460_SRAMC_SIZE / 4];

static uint64_t hc32f460_sramc_read(void *opaque, hwaddr offset, unsigned size)
{
    if (offset < HC32F460_SRAMC_SIZE && (offset % 4) == 0) {
        return sramc_regs[offset / 4];
    }
    return 0;
}

static void hc32f460_sramc_write(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size)
{
    if (offset < HC32F460_SRAMC_SIZE && (offset % 4) == 0) {
        sramc_regs[offset / 4] = (uint32_t)value;
    }
}

static const MemoryRegionOps hc32f460_sramc_ops = {
    .read = hc32f460_sramc_read,
    .write = hc32f460_sramc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── CMU (Clock Management Unit) ─────────────────────────────────
 *
 * Read/write backing store initialized to 0xFF so status registers
 * read as "all clocks ready" and config registers (PLLCFGR etc.)
 * support read-modify-write sequences.
 *
 * This region also covers PWC upper registers (PWRC0+ at offsets
 * 0x400-0x42F) since they share the same address space.
 */

static uint64_t hc32f460_cmu_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_CMU_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &s->cmu_regs[offset], size);
        return val;
    }
    return 0xFFFFFFFF;
}

static void hc32f460_cmu_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_CMU_SIZE) {
        memcpy(&s->cmu_regs[offset], &value, size);
    }
}

static const MemoryRegionOps hc32f460_cmu_ops = {
    .read = hc32f460_cmu_read,
    .write = hc32f460_cmu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── INTC (Interrupt Controller) ─────────────────────────────────
 *
 * Maps 128 interrupt sources to 32 NVIC IRQ lines.
 * SEL registers at offsets 0x5C..0x25B hold the source ID per slot.
 * Reset value is 0x1FF (unassigned).
 *
 * Two firing styles are supported:
 *
 *   - hc32f460_intc_fire_source() — pulses the matching NVIC slots.
 *     Used by edge-style sources (Timer6 overflow, DMA BTC, etc.) that
 *     have no persistent "is interrupting" state.
 *
 *   - hc32f460_intc_set_source_level() — propagates a level (0/1) to
 *     all matching NVIC slots and remembers the source's current
 *     level so a later SEL write reapplies it correctly.  Used by
 *     level-style sources (DWC2 USB, etc.) whose IRQ output stays
 *     asserted as long as unmasked status bits are set, and only
 *     de-asserts after the firmware's ISR clears those bits.
 *
 * intc_source_level[] is module-scope state shared with the level-mode
 * routing helpers below.  It survives reset by being explicitly zeroed
 * in hc32f460_soc_reset.  The 512-entry size matches the 9-bit source
 * ID width of the SEL register.
 */
#define HC32F460_INTC_NUM_SOURCES   512

/* INTC source IDs the wallbox firmware uses (informational; the firmware
 * names them via INT_SRC_* in its SDK headers).  Only sources we route
 * via level mode need a constant here. */
#define EVT_SRC_USBFS_GLB           275

static uint8_t intc_source_level[HC32F460_INTC_NUM_SOURCES];

static void hc32f460_intc_apply_slot_level(HC32F460State *s, int slot)
{
    int src = s->intc_sel[slot] & 0x1FF;
    qemu_set_irq(s->nvic_irq[slot], intc_source_level[src]);
}

static void hc32f460_intc_set_source_level(HC32F460State *s,
                                            int source_id, int level)
{
    if (source_id < 0 || source_id >= HC32F460_INTC_NUM_SOURCES) {
        return;
    }
    intc_source_level[source_id] = level ? 1 : 0;
    /* Propagate to every NVIC slot currently routing this source.  When
     * multiple sources share a slot (rare; firmware typically maps 1:1)
     * the latest writer wins — fine for the wallbox's actual usage. */
    for (int i = 0; i < HC32F460_NUM_IRQ; i++) {
        if ((s->intc_sel[i] & 0x1FF) == (uint32_t)source_id) {
            qemu_set_irq(s->nvic_irq[i], level ? 1 : 0);
        }
    }
}

/* Level-mode bridge from the DWC2 model's IRQ output to the INTC mux.
 * Allocated via qemu_allocate_irq in hc32f460_soc_realize and connected
 * to the controller's sysbus IRQ output. */
static void hc32f460_intc_usbfs_handler(void *opaque, int n, int level)
{
    HC32F460State *s = opaque;
    hc32f460_intc_set_source_level(s, EVT_SRC_USBFS_GLB, level);
}

static uint64_t hc32f460_intc_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset >= 0x5C && offset < 0x5C + 128 * 4) {
        int idx = (offset - 0x5C) / 4;
        return s->intc_sel[idx];
    }
    return 0;
}

static void hc32f460_intc_write(void *opaque, hwaddr offset,
                                 uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset >= 0x5C && offset < 0x5C + 128 * 4) {
        int idx = (offset - 0x5C) / 4;
        s->intc_sel[idx] = (uint32_t)value;
        /* Reapply the new source's currently-tracked level to this NVIC
         * slot.  Fixes the corner case where DWC2 (or another level
         * source) asserts its IRQ before the firmware programs SEL — we
         * still drive the slot high once it gets routed. */
        hc32f460_intc_apply_slot_level(s, idx);
    }
}

static const MemoryRegionOps hc32f460_intc_ops = {
    .read = hc32f460_intc_read,
    .write = hc32f460_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── GPIO (port data registers) ─────────────────────────────────
 *
 * 6 ports (A-E, H) x 0x10 bytes = 0x60 total.
 * PIDR returns PODR (loopback).
 *
 * Register offsets within each 0x10 block (per HC32F460 datasheet):
 *   +0x00 PIDR  (input data, read-only — returns PODR)
 *   +0x04 PODR  (output data, read-write)
 *   +0x06 POER  (output enable, read-write)
 *   +0x08 POSR  (set bits, write-only: PODR |= value)
 *   +0x0A PORR  (reset bits, write-only: PODR &= ~value)
 *   +0x0C POTR  (toggle bits, write-only: PODR ^= value)
 */

#define GPIO_NUM_PORTS  6
#define GPIO_PORT_SIZE  0x10

/* Default PODR per port — models external pull-ups/pull-downs on input pins.
 *
 * Active-low inputs (buttons, switches) need HIGH = inactive.
 * Status/feedback pins (RCD trip, relay feedback) need LOW = no event.
 *
 * Port A: 0xFFFF — PA10 button (active-low) → high
 * Port B: 0xFFFF — PB2 e-stop (active-low), PB4-6 BCD slave → high
 * Port C: 0xDFFF — PC13 RCD test drive must be LOW (bit 13 = 0)
 * Port D: 0xF9FF — PD9/PD10 relay feedback LOW (bits 9,10 = 0)
 * Port E: 0xFFBF — PE6 RCD trip feedback LOW (bit 6 = 0),
 *                  PE2 cover detect HIGH (bit 2 = 1, switch 38 idle =
 *                  cover in place, settings menu hidden — boot default;
 *                  display-emulator confirmed: HIGH=normal, LOW=settings),
 *                  PE3 button 37 idle HIGH
 * Port F: 0xFFFF — PF2 role strap (read once at boot)
 */
static struct {
    uint16_t podr;
    uint16_t poer;
} gpio_ports[GPIO_NUM_PORTS] = {
    /* Keep these defaults in sync with gpio_port_defaults[] further
     * down — the SoC reset handler restores from that table when
     * `world reset` cold-restarts the wallbox. */
    { 0xFFFF, 0 },  /* Port A */
    { 0xFFFF, 0 },  /* Port B */
    { 0xDFFF, 0 },  /* Port C */
    { 0xF9FF, 0 },  /* Port D */
    { 0xFFBF, 0 },  /* Port E */
    { 0xFFFF, 0 },  /* Port F */
};

/* Bus-attached I²C slaves.  Both pointers are declared here (above
 * any HMP code that needs them) and assigned by the public attach
 * functions defined further down. */
static MFRC522State *i2c_rfid;
static AT24C02State *i2c_eeprom;
static inline bool gpio_line_high(int port, int bit);

/* Per-pin direction lookup.  HC32F460 stores per-pin config in PCR
 * registers laid out as `0x40053C00 + port*0x40 + pin*4`, which fall
 * inside the gpio_cfg MMIO region (base 0x40053BF0, size 0x160).  PCR
 * bit 1 (POUT) selects driven output (1) vs Hi-Z input (0); on a real
 * I²C bidirectional line the firmware flips this bit between reads
 * and writes, so PODR alone isn't authoritative.
 *
 * At reset the gpio_cfg backing buffer is zero, so every pin starts as
 * input — matching real silicon defaults.  The firmware configures
 * each pin via gpio_configure_pin @ 0x16bac before driving it. */
static inline bool gpio_pin_is_output(int port, int bit)
{
    if (!g_hc32f460_soc || port < 0 || port >= GPIO_NUM_PORTS
        || bit < 0 || bit >= 16) {
        return false;
    }
    unsigned off = 0x10 + port * 0x40 + bit * 4;
    if (off + 2 > HC32F460_GPIO_CFG_SIZE) {
        return false;
    }
    uint16_t pcr;
    memcpy(&pcr, &g_hc32f460_soc->gpio_cfg_regs[off], 2);
    return (pcr & 0x0002) != 0;
}

static uint64_t hc32f460_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    int port = offset / GPIO_PORT_SIZE;
    int reg  = offset % GPIO_PORT_SIZE;

    if (port >= GPIO_NUM_PORTS) {
        return 0;
    }

    switch (reg) {
    case 0x00: /* PIDR — loopback from PODR with optional MFRC522 SDA
                * merge.  HW: the wallbox has a single-transistor
                * open-collector BJT inverter on the OUTPUT path only.
                * The input path goes directly to the bus.  So:
                *   Bus level = (master_PODR == 0) AND (slave released)
                *               // master_PODR=1 turns BJT on → bus LOW
                *   PIDR (input direct from bus) = bus level. */
    {
        uint16_t pidr = gpio_ports[port].podr;
        if (port == 3 && i2c_rfid && g_hc32f460_soc) {
            bool slave = g_hc32f460_soc->world.rotary_role_slave;
            int  sda_bit = slave ? 12 : 10;
            bool master_drives_low = (pidr >> sda_bit) & 1; /* PD10=1 → BJT on → bus LOW */
            /* When pin is configured as input, the MCU output driver
             * is disabled — PODR is irrelevant on real silicon.
             * Ignore master's drive in that case so the firmware's
             * "switch to input mode without resetting PODR" pattern
             * works (i2c_rfid_receive_byte after a previous ACK that
             * left PD10 high). */
            if (!gpio_pin_is_output(port, sda_bit)) {
                master_drives_low = false;
            }
            bool slave_sda_bus     = mfrc522_get_sda(i2c_rfid);
            bool bus_high          = !master_drives_low && slave_sda_bus;
            if (bus_high) {
                pidr |= (1u << sda_bit);
            } else {
                pidr &= ~(1u << sda_bit);
            }
        }
        /* AT24C02 EEPROM on PE0 (SDA) / PE1 (SCL) — bit-banged by
         * i2c_eeprom_write_byte @ 0x1558c and friends.  Same output-path
         * inverter as the MFRC522 bus, so the PIDR-side merge mirrors
         * the open-drain math: bus high when master released (PE0=0)
         * AND slave released (at24c02_get_sda() == true). */
        if (port == 4 && i2c_eeprom) {
            bool master_drives_low = (pidr >> 0) & 1;       /* PE0=1 → bus LOW */
            if (!gpio_pin_is_output(port, 0)) {
                master_drives_low = false;
            }
            bool slave_sda_bus     = at24c02_get_sda(i2c_eeprom);
            bool bus_high          = !master_drives_low && slave_sda_bus;
            if (bus_high) {
                pidr |= 0x0001u;
            } else {
                pidr &= ~0x0001u;
            }
        }
        return pidr;
    }
    case 0x04: /* PODR */
        return gpio_ports[port].podr;
    case 0x06: /* POER */
        return gpio_ports[port].poer;
    default:
        return 0;
    }
}

/* MFRC522 attached on the bit-banged GPIO I²C bus (PD11=SCL,
 * PD10/PD12=SDA, PA9=NRST).  Pointer is declared above, near gpio_read,
 * so the open-drain merge in PIDR reads can see the slave's SDA. */
void hc32f460_i2c_attach_rfid(MFRC522State *rfid)
{
    i2c_rfid = rfid;
}

/* Forward GPIO transitions on PD11 / PD10 / PD12 / PA9 to the MFRC522.
 * The device's set_scl/set_sda do their own edge detection, so calling
 * unconditionally with the latest level is safe (no-op when unchanged).
 *
 * Pin map:
 *   SCL  = PD11           (master & slave)
 *   SDA  = PD10 master    / PD12 slave   (selected by PF2 role strap)
 *   NRST = PA9 (active low)
 *
 * Polarity quirk: the wallbox PCB has BJT inverters on both SDA and
 * SCL between the MCU and the MFRC522 chip — confirmed by the firmware
 * driving SDA LOW for I²C bit '1' (i2c_rfid_transmit_byte @ 0x15070
 * + i2c_rfid_sda_low/_high @ 0x17a08/0x17a2c).  We restore standard
 * I²C semantics by inverting both lines on the way to the MFRC522
 * device model and on the way back through the PIDR read.
 *
 * For now NRST is treated normally (active-low, no inverter assumed).
 *
 * Order matters: push SDA first so any START/STOP edge is registered
 * against the current SCL level before SCL transitions. */
static inline bool gpio_line_high(int port, int bit)
{
    /* Plain PODR for now — POER isn't authoritative because the firmware
     * uses bit-set/reset registers we may not be tracking comprehensively
     * for output-enable.  The PCB has external pull-ups and the firmware
     * always drives both lines, so PODR is the actual line. */
    return (gpio_ports[port].podr >> bit) & 1;
}

static void hc32f460_rfid_bus_update(void)
{
    if (!i2c_rfid || !g_hc32f460_soc) {
        return;
    }
    bool slave   = g_hc32f460_soc->world.rotary_role_slave;
    /* HW inverters on SDA and SCL — flip MCU level to get bus level.
     * When the master pin is configured as input, the MCU output driver
     * is disabled — the bus floats released (HIGH on a real open-drain
     * bus with pull-ups).  Treat the master side as released so the
     * slave only sees its own drive. */
    bool scl_bus = gpio_pin_is_output(3, 11) ? !gpio_line_high(3, 11)
                                             : true;
    int  sda_bit = slave ? 12 : 10;
    bool sda_bus = gpio_pin_is_output(3, sda_bit)
                   ? !gpio_line_high(3, sda_bit) : true;
    /* NRST: PA9 — no inverter assumed */
    bool nrst    = gpio_line_high(0, 9);

    static bool prev_nrst = true;
    if (prev_nrst && !nrst) {
        mfrc522_reset(i2c_rfid);
    }
    prev_nrst = nrst;

    mfrc522_set_sda(i2c_rfid, sda_bus);
    mfrc522_set_scl(i2c_rfid, scl_bus);
}

/* Forward GPIO transitions on PE0 (SDA) / PE1 (SCL) to the AT24C02
 * EEPROM device.  The firmware drives this bus via plain GPIO
 * bit-banging — i2c_eeprom_write_byte @ 0x1558c uses
 * gpio_set_pin_high/low(4, 1) for PE0 and (4, 2) for PE1 — so the
 * board-level HW I²C controller MMIO is never touched (the
 * i2c_bus_* path that exists further down in this file is dead
 * code for this device).
 *
 * Output-path inverter on both lines (same BJT shape as the MFRC522
 * bus): firmware drives bit '1' as MCU LOW so the inverter releases
 * the bus HIGH, and MCU HIGH pulls the bus LOW.  We flip the MCU
 * level on the way out and on the way back through the PIDR merge
 * (in hc32f460_gpio_read above) so the AT24C02 sees standard I²C
 * semantics. */
static void hc32f460_eeprom_bus_update(void)
{
    if (!i2c_eeprom) {
        return;
    }
    /* See hc32f460_rfid_bus_update for the input-mode rationale.  The
     * firmware switches PE0 to input during read bytes (and leaves a
     * stale PODR=1 from the prior ACK); without checking PCR direction
     * the slave would see master clamping SDA low and read garbage. */
    bool sda_bus = gpio_pin_is_output(4, 0) ? !gpio_line_high(4, 0)
                                            : true;       /* PE0 */
    bool scl_bus = gpio_pin_is_output(4, 1) ? !gpio_line_high(4, 1)
                                            : true;       /* PE1 */
    at24c02_set_sda(i2c_eeprom, sda_bus);
    at24c02_set_scl(i2c_eeprom, scl_bus);
}

/* QEMUTimer used by `world button trigger` to release PE3 after a
 * short hold.  Allocated in hc32f460_soc_realize. */
static QEMUTimer *button_release_timer;

/* Release callback: drive PE3 high (button physically released).
 * Idempotent — safe to call when the button is already high. */
static void button_release_cb(void *opaque)
{
    gpio_ports[4].podr |= (1u << 3);
}

/* QEMUTimer + release callback for `world select` — Button 2 (PA10),
 * the manual "select / cycle charge current" button.  Mirrors the
 * Button 37 path but on Port A bit 10. */
static QEMUTimer *select_release_timer;

static void select_release_cb(void *opaque)
{
    gpio_ports[0].podr |= (1u << 10);
}

/* Forward-decl: estop_release_cb needs to recompute PD9 immediately
 * after raising PB2, so the relay-contact monitor sees the mirror
 * resume tracking PD8 without waiting for the next GPIO write. */
static void hc32f460_gpio_update_feedback(void);

/* QEMUTimer + release callback for `world estop trigger` —
 * Switch 5 (PB2 active-low), the emergency-stop button.  The button
 * is wired in series with the 4P contactor coil's +10VS return
 * path, so while it's pressed the coil is unpowered regardless of
 * what PD8 is commanding.  The release callback drives PB2 back
 * high; the GPIO feedback function reacts to the live PB2 state to
 * decide whether to force PD9 (mirror) LOW. */
static QEMUTimer *estop_release_timer;

static void estop_release_cb(void *opaque)
{
    gpio_ports[1].podr |= (1u << 2);
    /* Recompute PD9 + downstream feedback now that PB2 is high. */
    hc32f460_gpio_update_feedback();
}

/* Apply the PF2 hardware role strap based on the current world model
 * setting.  PF2 low = master PCB, PF2 high = slave PCB.  The firmware
 * reads this once at boot in role_detect() and stores it in
 * g_master_slave_flag, which then selects the master vs slave MUX
 * pin set. */
static void hc32f460_rotary_apply_role(void)
{
    HC32F460State *s = g_hc32f460_soc;
    if (!s) {
        return;
    }
    if (s->world.rotary_role_slave) {
        gpio_ports[5].podr |= (1u << 2);
    } else {
        gpio_ports[5].podr &= ~(1u << 2);
    }
}

/* Drive the rotary-switch BCD multiplexer data pins based on which
 * select line is currently asserted.
 *
 * The wallbox PCB has four BCD rotary switches read through a 4-channel
 * MUX.  Firmware sets exactly one select pin high to enable a switch,
 * then reads the four data pins as an active-low BCD nibble.  The
 * select/data pin map depends on the PF2 hardware role strap:
 *
 *   Master mode (PF2 low):
 *     select  PC8/PC9/PC6/PC7 → CH1U / CH1T / CH2 / CH3
 *     data    PD12/PD14/PD13/PD15 → bit 0 / 1 / 2 / 3 (active-low)
 *   Slave mode (PF2 high):
 *     select  PD5/PD6/PD3/PD4 → CH1U / CH1T / CH2 / CH3
 *     data    PD7 / PB4 / PB6 / PB5 → bit 0 / 1 / 2 / 3 (active-low)
 *
 * If no select line (or more than one) is high we drive the data pins
 * idle-high (no switch active → all bits 0 in active-low encoding).
 */
static void hc32f460_rotary_update(void)
{
    HC32F460State *s = g_hc32f460_soc;
    if (!s) {
        return;
    }
    WorldModelState *w = &s->world;

    uint8_t bcd = 0;
    bool any_selected = false;

    if (!w->rotary_role_slave) {
        /* Master: select on port C bits 6-9 */
        uint16_t sel = gpio_ports[2].podr;
        int n_high = 0;
        if (sel & (1u << 8)) { bcd = w->rotary_meter_ones; n_high++; }
        if (sel & (1u << 9)) { bcd = w->rotary_meter_tens; n_high++; }
        if (sel & (1u << 6)) { bcd = w->rotary_node_id;    n_high++; }
        if (sel & (1u << 7)) { bcd = w->rotary_current_step; n_high++; }
        any_selected = (n_high == 1);

        /* Drive port D bits 12/14/13/15 as active-low BCD nibble.
         * bit cleared in PODR = pin LOW = bit set in BCD value. */
        uint16_t pd_mask = (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15);
        uint16_t pd_low  = 0;
        if (any_selected) {
            if (bcd & 1u) pd_low |= (1u << 12);
            if (bcd & 2u) pd_low |= (1u << 14);
            if (bcd & 4u) pd_low |= (1u << 13);
            if (bcd & 8u) pd_low |= (1u << 15);
        }
        gpio_ports[3].podr = (gpio_ports[3].podr | pd_mask) & ~pd_low;
    } else {
        /* Slave: select on port D bits 3-6 */
        uint16_t sel = gpio_ports[3].podr;
        int n_high = 0;
        if (sel & (1u << 5)) { bcd = w->rotary_meter_ones; n_high++; }
        if (sel & (1u << 6)) { bcd = w->rotary_meter_tens; n_high++; }
        if (sel & (1u << 3)) { bcd = w->rotary_node_id;    n_high++; }
        if (sel & (1u << 4)) { bcd = w->rotary_current_step; n_high++; }
        any_selected = (n_high == 1);

        /* Drive PD7 + PB4/PB5/PB6 as active-low BCD nibble */
        uint16_t pd_low = 0, pb_low = 0;
        if (any_selected) {
            if (bcd & 1u) pd_low |= (1u << 7);
            if (bcd & 2u) pb_low |= (1u << 4);
            if (bcd & 4u) pb_low |= (1u << 6);
            if (bcd & 8u) pb_low |= (1u << 5);
        }
        gpio_ports[3].podr = (gpio_ports[3].podr | (1u << 7)) & ~pd_low;
        uint16_t pb_mask = (1u << 4) | (1u << 5) | (1u << 6);
        gpio_ports[1].podr = (gpio_ports[1].podr | pb_mask) & ~pb_low;
    }
}

/* Model hardware cross-coupling between GPIO outputs and inputs.
 * Called after any PODR change to update feedback pins.
 *
 * - PC13 (RCD test drive) → PE6 (RCD trip feedback): PE6 follows PC13
 *   with ~200ms real-world delay, but we model it as instantaneous since
 *   the firmware already polls with vTaskDelay(5) in the test loop.
 * - PD8 (4P contactor drive, low=energise) → PD9 (aux contact mirror):
 *   when relay coil is energised the NC mirror opens and the pull-up
 *   pulls PD9 high; de-energised it's grounded LOW.  Without this link
 *   relay_contact_monitor @ 0x149bc raises ERROR 10 (bit 0x200) ~5 s
 *   into a charge because PD9 reads LOW while phase_l3_active=1 and
 *   g_relay1_monitor_en=1 (set by cp_set_phase_config for every
 *   charging phase config — 1ph/3ph/mixed, master and slave).
 * - Rotary switch BCD MUX: data pins follow the selected switch.
 * - MFRC522 RFID bit-banged I²C: GPIO transitions on PD11/PD10/PD12/PA9
 *   are forwarded to the attached MFRC522 device.
 */
static void hc32f460_gpio_update_feedback(void)
{
    /* PC13 → PE6: RCD test actuates trip output */
    if (gpio_ports[2].podr & 0x2000) {
        gpio_ports[4].podr |= 0x0040;   /* PE6 high (RCD tripped) */
    } else {
        gpio_ports[4].podr &= ~0x0040;  /* PE6 low  (RCD reset) */
    }

    /* PD8 → PD9 (inverted): relay coil drive vs. aux contact feedback.
     *
     * E-STOP hardware override: Switch 5 (PB2 active-low) is wired in
     * series with the 4P contactor coil's +10VS return path.  While
     * the button is pressed the coil is unpowered no matter what PD8
     * commands, so the mechanical contactor opens and the NC mirror
     * grounds PD9 LOW.  Model this by treating PB2 LOW as forcing the
     * mirror LOW regardless of PD8 — the firmware sees an open
     * contactor and (separately, via PB2's debounced channel-state
     * byte at 0x2000C17C) transitions into appstate_emergency_stop_hold. */
    bool pb2_low = !((gpio_ports[1].podr >> 2) & 1);
    if (pb2_low || (gpio_ports[3].podr & 0x0100)) {
        gpio_ports[3].podr &= ~0x0200u;     /* PD9 LOW: contactor open */
    } else {
        gpio_ports[3].podr |= 0x0200u;      /* PD9 HIGH: contactor closed */
    }

    hc32f460_rotary_update();
    hc32f460_rfid_bus_update();
    hc32f460_eeprom_bus_update();
}

static void hc32f460_gpio_write(void *opaque, hwaddr offset,
                                 uint64_t value, unsigned size)
{
    int port = offset / GPIO_PORT_SIZE;
    int reg  = offset % GPIO_PORT_SIZE;

    if (port >= GPIO_NUM_PORTS) {
        return;
    }

    switch (reg) {
    case 0x04: /* PODR */
        gpio_ports[port].podr = (uint16_t)value;
        break;
    case 0x06: /* POER */
        gpio_ports[port].poer = (uint16_t)value;
        break;
    case 0x08: /* PORR — reset bits (pin LOW) */
        gpio_ports[port].podr &= ~(uint16_t)value;
        break;
    case 0x0A: /* POSR — set bits (pin HIGH) */
        gpio_ports[port].podr |= (uint16_t)value;
        break;
    case 0x0C: /* POTR — toggle bits */
        gpio_ports[port].podr ^= (uint16_t)value;
        break;
    default:
        break;
    }

    hc32f460_gpio_update_feedback();
}

static const MemoryRegionOps hc32f460_gpio_ops = {
    .read = hc32f460_gpio_read,
    .write = hc32f460_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── GPIO config (PSPCR + PCR/PFSR pin function select) ──────────
 *
 * The firmware configures pin alternate functions via PFSR registers
 * (e.g., USART TX/RX pin muxing).  PSPCR at offset 0x0C is the
 * write-protection key (0xA501 unlock, 0xA500 lock).
 * Simple byte-level read/write backing store.
 */

static uint64_t hc32f460_gpio_cfg_read(void *opaque, hwaddr offset,
                                        unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_GPIO_CFG_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &s->gpio_cfg_regs[offset], size);
        return val;
    }
    return 0;
}

static void hc32f460_gpio_cfg_write(void *opaque, hwaddr offset,
                                     uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_GPIO_CFG_SIZE) {
        memcpy(&s->gpio_cfg_regs[offset], &value, size);
    }
}

static const MemoryRegionOps hc32f460_gpio_cfg_ops = {
    .read = hc32f460_gpio_cfg_read,
    .write = hc32f460_gpio_cfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── PWC (Power Controller — FCG clock gates) ────────────────────
 *
 * FCG0-FCG3 at offsets 0x00-0x0C gate peripheral clocks.
 * FCG0PC at 0x10 is the FCG0 protection register.
 * Firmware writes config and reads back to verify.
 */

static uint64_t hc32f460_pwc_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_PWC_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &s->pwc_regs[offset], size);
        return val;
    }
    return 0;
}

static void hc32f460_pwc_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_PWC_SIZE) {
        memcpy(&s->pwc_regs[offset], &value, size);
    }
}

static const MemoryRegionOps hc32f460_pwc_ops = {
    .read = hc32f460_pwc_read,
    .write = hc32f460_pwc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── PWC upper (FPRC + PWRC power config) ────────────────────────
 *
 * FPRC at offset 0x0E is the function protection register:
 *   write 0xA501 to unlock, 0xA500 to lock.
 * PWRC0-PWRC3 follow at offsets 0x10-0x13.
 */

static uint64_t hc32f460_pwc_ctrl_read(void *opaque, hwaddr offset,
                                        unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_PWC_CTRL_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &s->pwc_ctrl_regs[offset], size);
        return val;
    }
    return 0;
}

static void hc32f460_pwc_ctrl_write(void *opaque, hwaddr offset,
                                     uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);

    if (offset + size <= HC32F460_PWC_CTRL_SIZE) {
        memcpy(&s->pwc_ctrl_regs[offset], &value, size);
    }
}

static const MemoryRegionOps hc32f460_pwc_ctrl_ops = {
    .read = hc32f460_pwc_ctrl_read,
    .write = hc32f460_pwc_ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── WDT (Watchdog Timer) ────────────────────────────────────────
 *
 *   0x40049000  CR    32-bit  count cycle / clock div / refresh
 *                              window / sleep refresh / trigger
 *   0x40049004  SR    16-bit  current down-counter
 *   0x40049008  RR    16-bit  refresh "kick": write 0x0123, 0x3210
 *
 * Firmware path (WDT_Init = FUN_0001b540, WDT_Feed = FUN_0001b69c):
 * passes WDT_Init params { CountCycle=3, ClockDiv=0x0D,
 *   RefreshRange=1, LPMCount=stop, ExceptionType=RST } packed as
 * CR = 0x800101D3.  Per the HC32 LL header bit definitions:
 *   bit 16 (SLPOFF) = 1 → WDT stops counting in sleep mode
 *   bit 31 (ITS)    = 1 → exception type = RESET (not interrupt)
 *
 *   period = 65536 counts × 8192 div / 10 000 Hz LRC ≈ 53.7 s
 *   refresh cadence from btn_task ≈ 20–100 ms → ~500× margin
 *
 * Model behaviour:
 *   - First non-zero CR write latches the period and arms a QEMU
 *     virtual-clock timer.
 *   - SR returns the synthetic remaining count derived from the
 *     timer deadline (scaled to the configured count cycle).
 *   - RR consumes the two-key 0x0123 → 0x3210 sequence; valid pair
 *     re-arms the timer and clears the sticky "tripped" flag.
 *   - On timeout we emit a LOG_GUEST_ERROR and set `wdt_tripped`
 *     but do NOT request a system reset.  Real silicon would
 *     reset; we skip that to avoid disrupting paused debug
 *     sessions.  `world wdt` exposes the state for inspection. */

#define HC32F460_WDT_LRC_HZ 10000u

static const uint32_t wdt_count_cycle_table[4] = {
    256, 4096, 16384, 65536
};

static const uint16_t wdt_clock_div_table[16] = {
    [0x2] = 4,
    [0x6] = 64,   [0x7] = 128,  [0x8] = 256,
    [0x9] = 512,  [0xA] = 1024, [0xB] = 2048,
    [0xD] = 8192,
};

static int64_t hc32f460_wdt_compute_period_ns(uint32_t cr)
{
    unsigned cycle_idx = cr & 0xFu;
    unsigned div_idx   = (cr >> 4) & 0xFu;
    if (cycle_idx >= ARRAY_SIZE(wdt_count_cycle_table)) {
        return 0;
    }
    uint32_t cycle = wdt_count_cycle_table[cycle_idx];
    uint32_t div   = wdt_clock_div_table[div_idx];
    if (div == 0) {
        return 0;
    }
    return (int64_t)cycle * (int64_t)div *
           NANOSECONDS_PER_SECOND / HC32F460_WDT_LRC_HZ;
}

static void hc32f460_wdt_rearm(HC32F460State *s)
{
    if (!s->wdt_started || s->wdt_period_ns <= 0) {
        return;
    }
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->wdt_deadline_ns = now + s->wdt_period_ns;
    timer_mod(s->wdt_timer, s->wdt_deadline_ns);
}

static void hc32f460_wdt_timer_cb(void *opaque)
{
    HC32F460State *s = HC32F460_SOC(opaque);
    if (!s->wdt_tripped) {
        qemu_log_mask(LOG_GUEST_ERROR,
            "hc32f460-wdt: timeout — firmware failed to refresh within "
            "%.3f s (CR=0x%08x).  Continuing without reset.\n",
            s->wdt_period_ns / 1e9, s->wdt_cr);
        s->wdt_tripped = true;
    }
}

static uint64_t hc32f460_wdt_read(void *opaque, hwaddr offset, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);
    switch (offset) {
    case 0x00: /* CR */
        return s->wdt_cr;
    case 0x04: { /* SR — synthetic 16-bit remaining count */
        if (!s->wdt_started || s->wdt_period_ns <= 0) {
            return 0;
        }
        unsigned cycle_idx = s->wdt_cr & 0xFu;
        if (cycle_idx >= ARRAY_SIZE(wdt_count_cycle_table)) {
            return 0;
        }
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        int64_t remaining = s->wdt_deadline_ns - now;
        if (remaining <= 0) {
            return 0;
        }
        uint64_t cycle = wdt_count_cycle_table[cycle_idx];
        uint64_t count = (uint64_t)remaining * cycle / s->wdt_period_ns;
        return count & 0xFFFFu;
    }
    case 0x08: /* RR */
        return 0;
    default:
        return 0;
    }
}

static void hc32f460_wdt_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    HC32F460State *s = HC32F460_SOC(opaque);
    switch (offset) {
    case 0x00: /* CR */
        s->wdt_cr = (uint32_t)value;
        if (!s->wdt_started && s->wdt_cr != 0) {
            s->wdt_period_ns = hc32f460_wdt_compute_period_ns(s->wdt_cr);
            s->wdt_started = true;
            hc32f460_wdt_rearm(s);
        }
        break;
    case 0x04: /* SR — read-only */
        break;
    case 0x08: { /* RR — two-key refresh */
        uint16_t key = (uint16_t)value;
        if (s->wdt_rr_state == 0 && key == 0x0123) {
            s->wdt_rr_state = 1;
        } else if (s->wdt_rr_state == 1 && key == 0x3210) {
            s->wdt_rr_state = 0;
            /* Real hardware: once the WDT fires (reset or NMI), only
             * a system reset clears the sticky state.  Don't clear
             * `wdt_tripped` on refresh — keep it visible via HMP so a
             * test that exercises the trip path can see it stuck. */
            hc32f460_wdt_rearm(s);
        } else {
            s->wdt_rr_state = 0;
        }
        break;
    }
    default:
        break;
    }
}

static const MemoryRegionOps hc32f460_wdt_ops = {
    .read = hc32f460_wdt_read,
    .write = hc32f460_wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── USART (4 instances) ─────────────────────────────────────────
 *
 * HC32F460 USART register layout (per CM_USART_TypeDef):
 *   +0x00 SR   (Status — read-only)
 *   +0x04 TDR  (Transmit Data — 16-bit, write)
 *   +0x06 RDR  (Receive Data — 16-bit, read-only)
 *   +0x08 BRR  (Baud Rate — 32-bit)
 *   +0x0C CR1  (Control 1 — 32-bit)
 *   +0x10 CR2  (Control 2 — 32-bit)
 *   +0x14 CR3  (Control 3 — 32-bit)
 *   +0x18 PR   (Prescaler — 32-bit)
 *
 * SR returns TXE | TC.  When USART4 is transmitting a byte (timer
 * running), TC is cleared until the byte-on-wire time elapses.
 */

typedef struct {
    int index;          /* USART instance number (0-3) */
    HC32F460State *soc;
} USARTOpaque;

static USARTOpaque usart_opaque[HC32F460_NUM_USART];

/* DWIN frame logger — decodes USART4 TX into one line per frame.
 *
 * DWIN frame format emitted by modbus_send_register:
 *   [0] 0x5A  [1] 0xA5  [2] LEN  [3] CMD=0x82  [4..5] VP_REG (big-endian)
 *   [6..6+nbytes-1] DATA (nbytes = LEN-5)        [end-2..end-1] CRC16 (LE)
 *
 * Toggled at runtime via `world dwinlog on|off`.
 */
static bool dwin_log_enabled = false;

#define DWIN_LOG_BUF_SIZE 256

static struct {
    uint8_t  buf[DWIN_LOG_BUF_SIZE];
    int      idx;          /* bytes captured so far in current candidate frame */
    int      expected;     /* total expected bytes for the frame, or -1 if unknown */
} dwin_log;

static void dwin_log_dump_frame(int64_t now_ns)
{
    int len = dwin_log.expected;
    if (len < 8 || dwin_log.buf[0] != 0x5A || dwin_log.buf[1] != 0xA5 ||
        dwin_log.buf[3] != 0x82) {
        return;
    }
    uint16_t vp = ((uint16_t)dwin_log.buf[4] << 8) | dwin_log.buf[5];
    int data_len = len - 8;       /* total - (5A A5 LEN 82 R R) - CRC(2) */
    fprintf(stderr, "[DWIN tx t=%lld.%03llds] VP=0x%04X data=",
            (long long)(now_ns / 1000000000),
            (long long)((now_ns / 1000000) % 1000), vp);
    if (data_len <= 0) {
        fprintf(stderr, "(empty)");
    } else if (data_len == 2) {
        uint16_t v = ((uint16_t)dwin_log.buf[6] << 8) | dwin_log.buf[7];
        fprintf(stderr, "0x%04X (%u)", v, v);
    } else if (data_len == 4) {
        uint16_t a = ((uint16_t)dwin_log.buf[6] << 8) | dwin_log.buf[7];
        uint16_t b = ((uint16_t)dwin_log.buf[8] << 8) | dwin_log.buf[9];
        fprintf(stderr, "0x%04X 0x%04X", a, b);
    } else {
        for (int i = 0; i < data_len && i < 16; i++) {
            fprintf(stderr, "%02X", dwin_log.buf[6 + i]);
        }
        if (data_len > 16) fprintf(stderr, "...");
    }
    fprintf(stderr, "  (len=%u)\n", (unsigned)dwin_log.buf[2]);
}

static void dwin_log_byte(uint8_t b)
{
    if (!dwin_log_enabled) {
        return;
    }
    /* Resync if first two bytes don't match header */
    if (dwin_log.idx == 0 && b != 0x5A) {
        return;
    }
    if (dwin_log.idx == 1 && b != 0xA5) {
        dwin_log.idx = 0;
        dwin_log.expected = -1;
        if (b == 0x5A) dwin_log.idx = 1;  /* possibly start of new frame */
        return;
    }
    if (dwin_log.idx >= DWIN_LOG_BUF_SIZE) {
        dwin_log.idx = 0;
        dwin_log.expected = -1;
        return;
    }
    dwin_log.buf[dwin_log.idx++] = b;
    if (dwin_log.idx == 3) {
        /* LEN byte: total frame length = 3 (header) + LEN (CMD+VP+DATA+CRC) */
        dwin_log.expected = 3 + b;
        if (dwin_log.expected > DWIN_LOG_BUF_SIZE) {
            dwin_log.idx = 0;
            dwin_log.expected = -1;
        }
    }
    if (dwin_log.expected > 0 && dwin_log.idx >= dwin_log.expected) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        dwin_log_dump_frame(now);
        dwin_log.idx = 0;
        dwin_log.expected = -1;
    }
}

/* HC32F460 event source IDs (from en_event_src_t in DDL) */
#define EVT_SRC_USART1_RI   279     /* USART1 receive (RXNE) — Gate485 RX */
#define EVT_SRC_USART1_TI   280
#define EVT_SRC_USART2_RI   284     /* USART2 receive (RXNE) — Net485 RX */
#define EVT_SRC_USART2_TI   285
#define EVT_SRC_USART3_RI   289     /* USART3 receive (RXNE) — Modbus debug RX */
#define EVT_SRC_USART3_TI   290
#define EVT_SRC_USART4_TI   295
#define EVT_SRC_TMRA_1_OVF  256
#define EVT_SRC_TMRA_2_OVF  259
#define EVT_SRC_TMRA_3_OVF  262
#define EVT_SRC_TMRA_4_OVF  265
#define EVT_SRC_TMRA_5_OVF  268
#define EVT_SRC_TMRA_6_OVF  272
#define EVT_SRC_ADC1_EOCA   448
#define EVT_SRC_ADC2_EOCA   452

/*
 * Byte-on-wire time in nanoseconds for the USART at index `idx`,
 * computed at TX time from the firmware's current BRR + CR1.OVER8 +
 * PR.PSC against the DDL formula
 *   B = (PCLK1 / PSC) × (128 + DIV_F) /
 *       (8 × (2 − OVER8) × (DIV_I + 1) × 256)
 * with byte time = 10 bits / B (8N1 framing).
 *
 * Previously USART2 had a flat 2 µs delay and USART4 a constant
 * USART4_BYTE_NS — both effectively decoupled from the firmware's
 * actual baud.  Reading the live registers makes the model track
 * any runtime reconfig and faithfully paces TX at the wire rate
 * (Net485 ≈ 2.08 ms/byte at 4 800, DWIN ≈ 173.6 µs/byte at 57 600).
 */
static uint64_t usart_byte_on_wire_ns(HC32F460State *s, int idx)
{
    static const uint32_t psc_div[4] = { 1, 4, 16, 64 };

    uint32_t brr  = s->usart_brr[idx];
    uint32_t cr1  = s->usart_cr1[idx];
    uint32_t pr   = s->usart_pr[idx];

    uint32_t div_int  = (brr >> 8) & 0xFF;
    uint32_t div_frac = brr & 0x7F;
    uint32_t over8    = (cr1 >> 15) & 1u;
    uint32_t psc      = psc_div[pr & 0x3];

    /* Pre-config safety: before the firmware writes BRR/PR the
     * computation is meaningless.  Fall back to 1 µs so the timer
     * still fires promptly — TX before init is a firmware bug we
     * shouldn't compound by stalling forever. */
    if (div_int == 0 && div_frac == 0) {
        return 1000;
    }

    uint64_t c     = (uint64_t)HC32F460_PCLK1_FRQ / psc;
    uint64_t numer = c * (128 + div_frac);
    uint64_t denom = 8ull * (2 - over8) * (div_int + 1) * 256;
    uint64_t baud  = numer / denom;
    if (baud == 0) {
        return 1000;
    }
    return 10ull * 1000000000ull / baud;   /* 10 bits per 8N1 byte */
}

/*
 * USART4 TX timer callback — fires after one byte has been transmitted
 * on the wire.  Signals USART4_TI (TX buffer empty) through AOS, which
 * routes it to whatever DMA channel the firmware configured.
 */
static void hc32f460_usart4_tx_complete(void *opaque)
{
    HC32F460State *s = opaque;
    hc32f460_aos_notify(s, EVT_SRC_USART4_TI);
}

/* USART2 (Net485) byte-on-wire timer.  Scheduled from the TDR write
 * handler; on fire, pulses EVT_SRC_USART2_TI so the firmware's
 * isr_net485_txe ISR runs cleanly between byte writes (avoids the
 * NVIC re-trigger race when level transitions happen back-to-back
 * inside the same MMIO handler). */
static void hc32f460_usart2_tx_complete(void *opaque)
{
    HC32F460State *s = opaque;
    hc32f460_intc_set_source_level(s, EVT_SRC_USART2_TI, 1);
    hc32f460_intc_set_source_level(s, EVT_SRC_USART2_TI, 0);
}

/* USART3 (Modbus debug) byte-on-wire timer.  TX is DMA-driven by
 * `modbus_send_response_dma`, so fire EVT_SRC_USART3_TI through AOS
 * like USART4 does — AOS routes the event to whatever DMA channel
 * the firmware configured for USART3 TX. */
static void hc32f460_usart3_tx_complete(void *opaque)
{
    HC32F460State *s = opaque;
    hc32f460_aos_notify(s, EVT_SRC_USART3_TI);
}

/* ── Per-USART RX FIFO + chardev plumbing ─────────────────────────
 *
 * Currently wired only for USART1 (the Gate485 smart-meter bus); the
 * other USART slots have empty queues and no chardev callbacks.  When
 * a chardev byte arrives we enqueue it, set USART_SR.RXNE, and pulse
 * the RX-IRQ event source for that USART so any firmware that's
 * INTC-routed it gets the interrupt.  The firmware reads USART_RDR
 * to dequeue, which clears RXNE when the queue drains.
 */
static int usart_rx_event_id(int idx)
{
    /* USART1 (Gate485), USART2 (Net485), USART3 (Modbus debug) are
     * wired to chardevs.  USART4 (DWIN) is TX-only.  Unrouted slots
     * return -1 so chardev callbacks would no-op for them. */
    switch (idx) {
    case 0: return EVT_SRC_USART1_RI;
    case 1: return EVT_SRC_USART2_RI;
    case 2: return EVT_SRC_USART3_RI;
    default: return -1;
    }
}

static bool usart_rx_queue_empty(HC32F460State *s, int idx)
{
    return s->usart_rx_head[idx] == s->usart_rx_tail[idx];
}

static unsigned usart_rx_queue_count(HC32F460State *s, int idx)
{
    return (unsigned)(uint8_t)(s->usart_rx_tail[idx] - s->usart_rx_head[idx]);
}

static void usart_rx_enqueue(HC32F460State *s, int idx,
                              const uint8_t *bytes, int len)
{
    int evt = usart_rx_event_id(idx);

    for (int i = 0; i < len; i++) {
        unsigned cap = sizeof(s->usart_rx_buf[idx]);
        if (usart_rx_queue_count(s, idx) >= cap) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "USART%d RX FIFO overflow (cap %u) — byte dropped\n",
                          idx + 1, cap);
            continue;
        }
        s->usart_rx_buf[idx][s->usart_rx_tail[idx] % cap] = bytes[i];
        s->usart_rx_tail[idx]++;
    }

    /* Drive the source level high so the INTC mux raises the slot.
     * The firmware's RXNE ISR drains one byte per invocation; we keep
     * the line high until the queue is empty (level mode handles the
     * re-trigger naturally). */
    if (evt >= 0 && !usart_rx_queue_empty(s, idx)) {
        hc32f460_intc_set_source_level(s, evt, 1);
    }
}

static int hc32f460_usart1_chr_can_receive(void *opaque)
{
    HC32F460State *s = opaque;
    unsigned cap = sizeof(s->usart_rx_buf[0]);
    return cap - usart_rx_queue_count(s, 0);
}

static void hc32f460_usart1_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    HC32F460State *s = opaque;
    usart_rx_enqueue(s, 0, buf, size);
}

static int hc32f460_usart2_chr_can_receive(void *opaque)
{
    HC32F460State *s = opaque;
    unsigned cap = sizeof(s->usart_rx_buf[1]);
    return cap - usart_rx_queue_count(s, 1);
}

static void hc32f460_usart2_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    HC32F460State *s = opaque;
    usart_rx_enqueue(s, 1, buf, size);
}

static int hc32f460_usart3_chr_can_receive(void *opaque)
{
    HC32F460State *s = opaque;
    unsigned cap = sizeof(s->usart_rx_buf[2]);
    return cap - usart_rx_queue_count(s, 2);
}

static void hc32f460_usart3_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    HC32F460State *s = opaque;
    usart_rx_enqueue(s, 2, buf, size);
}

static uint64_t hc32f460_usart_read(void *opaque, hwaddr offset, unsigned size)
{
    USARTOpaque *u = opaque;
    HC32F460State *s = u->soc;
    int idx = u->index;

    switch (offset) {
    case USART_SR: {
        uint64_t sr = USART_SR_TXE | USART_SR_TC;
        /* TC is cleared while the byte-on-wire timer is running —
         * mirrors hardware behaviour where TC stays low until the
         * shift register fully empties.  TXE stays high because our
         * model collapses TDR + shift-register into one slot (we
         * push to the chardev synchronously inside the TDR write
         * handler, so by SR-read time TDR is already 'empty').
         * Both USART2 (Net485) and USART4 (DWIN) have their own
         * byte-time timers; the other two USARTs always report ready. */
        if (idx == 1 && timer_pending(s->usart2_tx_timer)) {
            sr = USART_SR_TXE;
        } else if (idx == 2 && timer_pending(s->usart3_tx_timer)) {
            sr = USART_SR_TXE;
        } else if (idx == 3 && timer_pending(s->usart4_tx_timer)) {
            sr = USART_SR_TXE;
        }
        if (!usart_rx_queue_empty(s, idx)) {
            sr |= USART_SR_RXNE;
        }
        return sr;
    }
    case USART_TDR: {
        /* HC32F460 collapses TDR (offset 4) and RDR (offset 6) onto a
         * single 32-bit-aligned register at offset 4: the low 16 bits
         * are the TX buffer (write-only), the high 16 bits are the RX
         * buffer (read-only).  `usart_receive_data` @ flash 0x1AE84
         * does `*(int*)(base+4)` then `(x << 7) >> 23` to pull bits
         * 16..23.  Honour that for size=4 reads.  size=2 access at
         * offset 6 (handled below in the byte-fallthrough block) also
         * pops a byte for direct-RDR-read callers. */
        if (size == 4 && !usart_rx_queue_empty(s, idx)) {
            unsigned cap = sizeof(s->usart_rx_buf[idx]);
            uint8_t  b   = s->usart_rx_buf[idx][s->usart_rx_head[idx] % cap];
            s->usart_rx_head[idx]++;
            if (usart_rx_queue_empty(s, idx)) {
                int evt = usart_rx_event_id(idx);
                if (evt >= 0) {
                    hc32f460_intc_set_source_level(s, evt, 0);
                }
            }
            return (uint64_t)b << 16;
        }
        return 0;
    }
    case USART_RDR: {
        if (usart_rx_queue_empty(s, idx)) {
            return 0;
        }
        unsigned cap = sizeof(s->usart_rx_buf[idx]);
        uint8_t  b   = s->usart_rx_buf[idx][s->usart_rx_head[idx] % cap];
        s->usart_rx_head[idx]++;
        /* Drop the INTC source level once the queue drains so the
         * firmware's ISR doesn't keep re-firing on an empty queue. */
        if (usart_rx_queue_empty(s, idx)) {
            int evt = usart_rx_event_id(idx);
            if (evt >= 0) {
                hc32f460_intc_set_source_level(s, evt, 0);
            }
        }
        return b;
    }
    case USART_BRR:
        return s->usart_brr[idx];
    case USART_CR1:
        return s->usart_cr1[idx];
    case USART_CR2:
        return s->usart_cr2[idx];
    case USART_CR3:
        return s->usart_cr3[idx];
    case USART_PR:
        return s->usart_pr[idx];
    default:
        /* Byte-level access to CR1/CR2/CR3/PR (firmware does this) */
        if (offset >= USART_BRR && offset < USART_BRR + 4) {
            uint8_t *p = (uint8_t *)&s->usart_brr[idx];
            return p[offset - USART_BRR];
        }
        if (offset >= USART_CR1 && offset < USART_CR1 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr1[idx];
            return p[offset - USART_CR1];
        }
        if (offset >= USART_CR2 && offset < USART_CR2 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr2[idx];
            return p[offset - USART_CR2];
        }
        if (offset >= USART_CR3 && offset < USART_CR3 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr3[idx];
            return p[offset - USART_CR3];
        }
        if (offset >= USART_PR && offset < USART_PR + 4) {
            uint8_t *p = (uint8_t *)&s->usart_pr[idx];
            return p[offset - USART_PR];
        }
        return 0;
    }
}

static void hc32f460_usart_write(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size)
{
    USARTOpaque *u = opaque;
    HC32F460State *s = u->soc;
    int idx = u->index;

    switch (offset) {
    case USART_SR:
        /* Status register is read-only; writes ignored */
        break;
    case USART_TDR: {
        uint8_t byte = (uint8_t)value;
        /* USART4 (idx 3): output to display emulator via chardev,
         * then schedule TX-complete after byte-on-wire time. */
        if (idx == 3) {
            dwin_log_byte(byte);
            if (qemu_chr_fe_backend_connected(&s->usart4_chr)) {
                qemu_chr_fe_write_all(&s->usart4_chr, &byte, 1);
            } else if (s->usart4_pty_fd >= 0) {
                write(s->usart4_pty_fd, &byte, 1);
            }
            /* Schedule TX-complete after one byte transmission time
             * computed from the firmware's current BRR/CR1/PR.  The
             * callback triggers DMA2 ch3 (USART4 TC → AOS → DMA),
             * which writes the next byte to TDR, restarting the
             * cycle. */
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            timer_mod(s->usart4_tx_timer,
                      now + (int64_t)usart_byte_on_wire_ns(s, 3));
        } else if (idx == 1) {
            /* USART2 = Net485.  Push every TDR byte to the attached
             * chardev so a host-side peer (net485_emitter.py) or a
             * hub bridging multiple QEMU instances can see what the
             * firmware is sending.  Schedule a deferred TI pulse so
             * the firmware's TXE byte pump (`isr_net485_txe`) runs
             * on a fresh CPU cycle — pulsing TI synchronously inside
             * this handler causes NVIC edge races.  The delay is one
             * byte-on-wire time computed from the firmware's BRR;
             * for Net485 (4 800 baud, 10 bits/byte) that's ≈ 2.08 ms,
             * giving the model proper wire-rate pacing so a 12-byte
             * Net485 burst takes ≈ 25 ms instead of completing in a
             * single virtual instant.
             *
             * Note on PTY readers: chardev forwarding to the PTY is
             * byte-perfect, but a reader that opens the PTY in
             * default canonical (cooked) mode will lose bytes due to
             * termios filtering (ICRNL, ISTRIP, line buffering, …).
             * Always open the PTY with `iflag = oflag = lflag = 0`
             * before reading — the emitter's `open_serial()` does
             * this, plain `cat <pty>` does not.  Multi-QEMU
             * bridging via `-net485 unix:<path>,server,nowait` is
             * the simplest setup (no termios surface area at all). */
            if (qemu_chr_fe_backend_connected(&s->usart2_chr)) {
                qemu_chr_fe_write_all(&s->usart2_chr, &byte, 1);
            }
            timer_mod(s->usart2_tx_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)usart_byte_on_wire_ns(s, 1));
        } else if (idx == 2) {
            /* USART3 = Modbus debug.  TX is DMA-driven (the firmware
             * sets up DMA + AOS to chain bytes).  Forward each byte
             * to the attached `-debug` chardev so host scripts can
             * issue FC03/FC10 requests and read the firmware's
             * responses.  Schedule a one-byte-time AOS USART3_TI
             * notify so the next DMA cycle pumps the following byte. */
            if (qemu_chr_fe_backend_connected(&s->usart3_chr)) {
                qemu_chr_fe_write_all(&s->usart3_chr, &byte, 1);
            }
            timer_mod(s->usart3_tx_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)usart_byte_on_wire_ns(s, 2));
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "USART%d TX: 0x%02X '%c'\n",
                          idx + 1, byte,
                          (byte >= 0x20 && byte < 0x7F) ? (char)byte : '.');
        }
        break;
    }
    case USART_BRR:
        s->usart_brr[idx] = (uint32_t)value;
        break;
    case USART_CR1:
        s->usart_cr1[idx] = (uint32_t)value;
        break;
    case USART_CR2:
        s->usart_cr2[idx] = (uint32_t)value;
        break;
    case USART_CR3:
        s->usart_cr3[idx] = (uint32_t)value;
        break;
    case USART_PR:
        s->usart_pr[idx] = (uint32_t)value;
        break;
    default:
        /* Byte-level access to config registers */
        if (offset >= USART_BRR && offset < USART_BRR + 4) {
            uint8_t *p = (uint8_t *)&s->usart_brr[idx];
            p[offset - USART_BRR] = (uint8_t)value;
        } else if (offset >= USART_CR1 && offset < USART_CR1 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr1[idx];
            p[offset - USART_CR1] = (uint8_t)value;
        } else if (offset >= USART_CR2 && offset < USART_CR2 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr2[idx];
            p[offset - USART_CR2] = (uint8_t)value;
        } else if (offset >= USART_CR3 && offset < USART_CR3 + 4) {
            uint8_t *p = (uint8_t *)&s->usart_cr3[idx];
            p[offset - USART_CR3] = (uint8_t)value;
        } else if (offset >= USART_PR && offset < USART_PR + 4) {
            uint8_t *p = (uint8_t *)&s->usart_pr[idx];
            p[offset - USART_PR] = (uint8_t)value;
        }
        break;
    }
}

static const MemoryRegionOps hc32f460_usart_ops = {
    .read = hc32f460_usart_read,
    .write = hc32f460_usart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── Timer6 (3 units) ───────────────────────────────────────────────
 *
 * HC32F460 Timer6 — 16-bit general-purpose timer with compare match,
 * overflow, and underflow interrupts.
 *
 * The wallbox firmware uses Timer6 Unit 1 as the 1 ms application tick
 * source.  The underflow interrupt (INTC source 103) fires every period
 * and its ISR (systick_energy_isr) increments g_systick_ms, driving the
 * entire application state machine.
 *
 * Register layout (per CM_TMR6_TypeDef, offsets in bytes):
 *   0x00  CNTER   Counter value
 *   0x04  PERAR   Period register A
 *   0x08  PERBR   Period register B
 *   ...
 *   0x10  GCMAR   General compare match A
 *   ...
 *   0x50  GCONR   General control (START, MODE, CKDIV, DIR)
 *   0x54  ICONR   Interrupt control (enable bits)
 *   ...
 *   0x70  STFLR   Status flags (OVFF, UDFF, CMAF, …)
 */

/* Register offsets */
#define TMR6_CNTER  0x00
#define TMR6_PERAR  0x04
#define TMR6_GCONR  0x50
#define TMR6_ICONR  0x54
#define TMR6_STFLR  0x70

/* GCONR bits (from HC32F460 SVD / hc32f460.h):
 *   Bit 0:    START
 *   Bits 3:1: MODE (0=sawtooth, 4=triangle_A, 5=triangle_B)
 *   Bits 6:4: CKDIV (0=/1, 1=/2, 2=/4, 3=/8, 4=/16, 5=/64, 6=/256, 7=/1024)
 *   Bit 8:    DIR
 */
#define TMR6_GCONR_START    (1u << 0)
#define TMR6_GCONR_MODE_POS 1
#define TMR6_GCONR_MODE_MSK (0x7u << TMR6_GCONR_MODE_POS)
#define TMR6_GCONR_CKDIV_POS 4
#define TMR6_GCONR_CKDIV_MSK (0x7u << TMR6_GCONR_CKDIV_POS)

#define TMR6_MD_SAWTOOTH    0
#define TMR6_MD_TRIANGLE_A  4
#define TMR6_MD_TRIANGLE_B  5

/* ICONR bits */
#define TMR6_ICONR_INTENA    (1u << 0)    /* Compare match A */
#define TMR6_ICONR_INTENOVF  (1u << 6)    /* Overflow */
#define TMR6_ICONR_INTENUDF  (1u << 7)    /* Underflow */

/* STFLR bits */
#define TMR6_STFLR_CMAF      (1u << 0)
#define TMR6_STFLR_OVFF      (1u << 6)
#define TMR6_STFLR_UDFF      (1u << 7)

/* INTC interrupt source IDs for Timer6 units */
static const int tmr6_src_ovf[HC32F460_NUM_TMR6] = { 102, 118, 134 };
static const int tmr6_src_udf[HC32F460_NUM_TMR6] = { 103, 119, 135 };
static const int tmr6_src_gcma[HC32F460_NUM_TMR6] = { 96, 112, 128 };

/* Clock divider LUT: CKDIV field value → divisor */
static const uint32_t tmr6_ckdiv_table[] = {
    1, 2, 4, 8, 16, 64, 256, 1024
};

typedef struct {
    int index;
    HC32F460State *soc;
} TMR6Opaque;

static TMR6Opaque tmr6_opaque[HC32F460_NUM_TMR6];

/* Look up which NVIC IRQ(s) an INTC source is mapped to and pulse them */
static void hc32f460_intc_fire_source(HC32F460State *s, int source_id)
{
    for (int i = 0; i < HC32F460_NUM_IRQ; i++) {
        if ((s->intc_sel[i] & 0x1FF) == (uint32_t)source_id) {
            qemu_irq_pulse(s->nvic_irq[i]);
        }
    }
}

static void hc32f460_tmr6_tick(void *opaque)
{
    TMR6Opaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;
    uint32_t *regs = s->tmr6_regs[idx];
    uint32_t iconr = regs[TMR6_ICONR / 4];
    uint32_t gconr = regs[TMR6_GCONR / 4];
    uint32_t perar = regs[TMR6_PERAR / 4];

    /* Set overflow + underflow flags (simplified: both fire per period) */
    regs[TMR6_STFLR / 4] |= TMR6_STFLR_OVFF | TMR6_STFLR_UDFF;

    /* Fire NVIC IRQs for enabled interrupt sources */
    if (iconr & TMR6_ICONR_INTENOVF) {
        hc32f460_intc_fire_source(s, tmr6_src_ovf[idx]);
    }
    if (iconr & TMR6_ICONR_INTENUDF) {
        hc32f460_intc_fire_source(s, tmr6_src_udf[idx]);
    }

    /* Reschedule if still running */
    if (!(gconr & TMR6_GCONR_START)) {
        return;
    }

    uint32_t ckdiv_field = (gconr & TMR6_GCONR_CKDIV_MSK) >> TMR6_GCONR_CKDIV_POS;
    uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmr6_ckdiv_table))
                     ? tmr6_ckdiv_table[ckdiv_field] : 1;
    uint32_t mode = (gconr & TMR6_GCONR_MODE_MSK) >> TMR6_GCONR_MODE_POS;

    /* Timer6 is clocked from PCLK0.  Triangle mode period = 2×PERAR,
     * sawtooth mode period = PERAR+1. */
    int64_t period_ticks;
    if (mode == TMR6_MD_TRIANGLE_A || mode == TMR6_MD_TRIANGLE_B) {
        period_ticks = (int64_t)perar * 2;
    } else {
        period_ticks = (int64_t)(perar + 1);
    }

    int64_t period_ns = (period_ticks * ckdiv * 1000000000LL) / HC32F460_PCLK0_FRQ;
    if (period_ns < 1000) {
        period_ns = 1000;  /* floor at 1 µs */
    }

    timer_mod(s->tmr6_timer[idx],
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
}

static void hc32f460_tmr6_update_timer(HC32F460State *s, int idx)
{
    uint32_t *regs = s->tmr6_regs[idx];
    uint32_t gconr = regs[TMR6_GCONR / 4];
    uint32_t perar = regs[TMR6_PERAR / 4];

    if (gconr & TMR6_GCONR_START) {
        /* Only schedule QEMU timer if interrupts are enabled — units
         * with no interrupt (e.g. Timer6 Unit 3 as capture clock) are
         * free-running hardware counters, not periodic event sources. */
        uint32_t iconr = s->tmr6_regs[idx][TMR6_ICONR / 4];
        if (!(iconr & (TMR6_ICONR_INTENOVF | TMR6_ICONR_INTENUDF
                       | TMR6_ICONR_INTENA))) {
            timer_del(s->tmr6_timer[idx]);
            return;
        }

        uint32_t ckdiv_field = (gconr & TMR6_GCONR_CKDIV_MSK)
                               >> TMR6_GCONR_CKDIV_POS;
        uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmr6_ckdiv_table))
                         ? tmr6_ckdiv_table[ckdiv_field] : 1;
        uint32_t mode = (gconr & TMR6_GCONR_MODE_MSK) >> TMR6_GCONR_MODE_POS;

        int64_t period_ticks;
        if (mode == TMR6_MD_TRIANGLE_A || mode == TMR6_MD_TRIANGLE_B) {
            period_ticks = (int64_t)perar * 2;
        } else {
            period_ticks = (int64_t)(perar + 1);
        }

        int64_t period_ns = (period_ticks * ckdiv * 1000000000LL)
                            / HC32F460_PCLK0_FRQ;
        if (period_ns < 1000) {
            period_ns = 1000;
        }

        timer_mod(s->tmr6_timer[idx],
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
    } else {
        timer_del(s->tmr6_timer[idx]);
    }
}

static uint64_t hc32f460_tmr6_read(void *opaque, hwaddr offset, unsigned size)
{
    TMR6Opaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;

    if (offset < HC32F460_TMR6_REG_SIZE && (offset % 4) == 0) {
        return s->tmr6_regs[idx][offset / 4];
    }
    return 0;
}

static void hc32f460_tmr6_write(void *opaque, hwaddr offset,
                                 uint64_t value, unsigned size)
{
    TMR6Opaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;

    if (offset >= HC32F460_TMR6_REG_SIZE || (offset % 4) != 0) {
        return;
    }

    uint32_t old_val = s->tmr6_regs[idx][offset / 4];
    s->tmr6_regs[idx][offset / 4] = (uint32_t)value;

    switch (offset) {
    case TMR6_GCONR:
        /* START bit changed → start or stop the timer */
        if ((value ^ old_val) & TMR6_GCONR_START) {
            hc32f460_tmr6_update_timer(s, idx);
        }
        break;
    case TMR6_STFLR:
        /* Firmware writes 0 to clear flags — accept the write (already stored) */
        break;
    case TMR6_ICONR:
        /* Interrupt enable changed — (re)evaluate timer scheduling.
         * Firmware often writes GCONR (START) before ICONR, so the
         * timer may not have started yet. */
        if (s->tmr6_regs[idx][TMR6_GCONR / 4] & TMR6_GCONR_START) {
            hc32f460_tmr6_update_timer(s, idx);
        }
        break;
    case TMR6_PERAR:
        /* Period changed while running → update timer */
        if (s->tmr6_regs[idx][TMR6_GCONR / 4] & TMR6_GCONR_START) {
            hc32f460_tmr6_update_timer(s, idx);
        }
        break;
    default:
        break;
    }
}

static const MemoryRegionOps hc32f460_tmr6_ops = {
    .read = hc32f460_tmr6_read,
    .write = hc32f460_tmr6_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ── DMA (2 units, 4 channels each) ──────────────────────────────────
 *
 * HC32F460 DMA controller with 4 channels per unit.  The wallbox firmware
 * uses DMA1 channel 0 to transfer ADC1 results (16 halfwords from
 * ADC1_DR → 0x1FFF8D00) and DMA1 channel 3 for ADC2 (1 halfword from
 * ADC2_DR → 0x1FFF8D20).
 *
 * Register layout (from CM_DMA_TypeDef):
 *   0x00  EN          DMA global enable
 *   0x04  INTSTAT0    Error interrupt status (read-only)
 *   0x08  INTSTAT1    TC/BTC interrupt status (read-only)
 *   0x0C  INTMASK0    Error interrupt mask
 *   0x10  INTMASK1    TC/BTC interrupt mask
 *   0x14  INTCLR0     Error interrupt clear (write-only)
 *   0x18  INTCLR1     TC/BTC interrupt clear (write-only)
 *   0x1C  CHEN        Channel enable
 *   0x20  REQSTAT     Request status (read-only)
 *   0x24  CHSTAT      Channel status (read-only)
 *   0x2C  RCFGCTL     Reconfig control
 *   0x30  SWREQ       Software request (write-only)
 *   0x40+ch*0x40: Per-channel registers (SAR, DAR, DTCTL, RPT, ...)
 *
 * INTC interrupt sources for DMA1 BTC: ch0=40, ch1=41, ch2=42, ch3=43
 * INTC interrupt sources for DMA2 BTC: ch0=48, ch1=49, ch2=50, ch3=51
 */

/* DMA register offsets */
#define DMA_EN        0x00
#define DMA_INTSTAT0  0x04
#define DMA_INTSTAT1  0x08
#define DMA_INTMASK0  0x0C
#define DMA_INTMASK1  0x10
#define DMA_INTCLR0   0x14
#define DMA_INTCLR1   0x18
#define DMA_CHEN      0x1C
#define DMA_SWREQ     0x30

/* INTSTAT1 / INTCLR1 bits */
#define DMA_INTSTAT1_BTC_POS  16

/* Per-channel register base: 0x40 + channel * 0x40 */
#define DMA_CH_BASE(ch)   (0x40 + (ch) * 0x40)
#define DMA_CH_SAR(ch)    (DMA_CH_BASE(ch) + 0x00)
#define DMA_CH_DAR(ch)    (DMA_CH_BASE(ch) + 0x04)
#define DMA_CH_DTCTL(ch)  (DMA_CH_BASE(ch) + 0x08)
#define DMA_CH_CHCTL(ch)  (DMA_CH_BASE(ch) + 0x1C)

/* INTC source IDs for DMA BTC (Block Transfer Complete) */
static const int dma_src_btc[HC32F460_NUM_DMA][HC32F460_DMA_NUM_CH] = {
    { 40, 41, 42, 43 },    /* DMA1 BTC0-3 */
    { 44, 45, 46, 47 },    /* DMA2 BTC0-3 */
};

typedef struct {
    int index;
    HC32F460State *soc;
} DMAOpaque;

static DMAOpaque dma_opaque[HC32F460_NUM_DMA];

static uint64_t hc32f460_dma_read(void *opaque, hwaddr offset, unsigned size)
{
    DMAOpaque *d = opaque;
    HC32F460State *s = d->soc;
    int idx = d->index;

    if (offset + size <= HC32F460_DMA_REG_SIZE && (offset % 4) == 0) {
        return s->dma_regs[idx][offset / 4];
    }
    return 0;
}

static void hc32f460_dma_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    DMAOpaque *d = opaque;
    HC32F460State *s = d->soc;
    int idx = d->index;

    if (offset + size > HC32F460_DMA_REG_SIZE || (offset % 4) != 0) {
        return;
    }

    switch (offset) {
    case DMA_INTSTAT0:
    case DMA_INTSTAT1:
        /* Read-only status registers — ignore writes */
        break;
    case DMA_INTCLR0:
        /* Clear error flags */
        s->dma_regs[idx][DMA_INTSTAT0 / 4] &= ~(uint32_t)value;
        break;
    case DMA_INTCLR1:
        /* Clear TC/BTC flags */
        s->dma_regs[idx][DMA_INTSTAT1 / 4] &= ~(uint32_t)value;
        break;
    case DMA_SWREQ:
        /* Software request: trigger channels whose bits are set */
        for (int ch = 0; ch < HC32F460_DMA_NUM_CH; ch++) {
            if (value & (1u << ch)) {
                hc32f460_dma_trigger_channel(s, idx, ch);
            }
        }
        break;
    default:
        s->dma_regs[idx][offset / 4] = (uint32_t)value;
        break;
    }
}

static const MemoryRegionOps hc32f460_dma_ops = {
    .read = hc32f460_dma_read,
    .write = hc32f460_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/**
 * hc32f460_dma_fire_btc - Signal DMA Block Transfer Complete for a channel.
 *
 * Optional shortcut: sets the BTC flag in INTSTAT1 and fires the
 * corresponding INTC source without performing a transfer.  Use when the
 * world model has already written data directly to the destination buffer.
 */
void hc32f460_dma_fire_btc(HC32F460State *s, int dma_unit, int channel)
{
    if (dma_unit >= HC32F460_NUM_DMA || channel >= HC32F460_DMA_NUM_CH) {
        return;
    }
    /* Set BTC flag for this channel */
    s->dma_regs[dma_unit][DMA_INTSTAT1 / 4] |=
        (1u << (DMA_INTSTAT1_BTC_POS + channel));
    /* Fire INTC source only if interrupt is not masked.
     * HC32F460 INTMASK1: bit SET = interrupt MASKED (disabled).
     * Firmware leaves INTMASK1=0 (all unmasked) for normal operation. */
    uint32_t intmask1 = s->dma_regs[dma_unit][DMA_INTMASK1 / 4];
    if (!(intmask1 & (1u << (DMA_INTSTAT1_BTC_POS + channel)))) {
        hc32f460_intc_fire_source(s, dma_src_btc[dma_unit][channel]);
    }
}

/**
 * hc32f460_dma_trigger_channel - Trigger a DMA channel to perform its
 * configured block transfer.
 *
 * Reads SAR, DAR, DTCTL, CHCTL from the channel's registers, performs the
 * memory copy in the system address space, then signals BTC.  This is the
 * primary mechanism used by peripheral hardware (ADC complete → DMA).
 *
 * CHCTL.HSIZE: 00=8-bit, 01=16-bit, 10=32-bit
 * CHCTL.SINC:  00=fixed, 01=increment, 10=decrement
 * CHCTL.DINC:  00=fixed, 01=increment, 10=decrement
 * DTCTL.BLKSIZE[9:0]: number of data units per block
 * DTCTL.CNT[25:16]:   number of blocks per complete transfer
 *
 * Each trigger event transfers one block (BLKSIZE data units).  After
 * each block, SAR is updated in the register backing store and CNT is
 * decremented.  When CNT reaches 0, BTC is signaled.  This models real
 * hardware where e.g. USART TX-complete chains one byte at a time.
 */
void hc32f460_dma_trigger_channel(HC32F460State *s, int dma_unit, int channel)
{
    if (dma_unit >= HC32F460_NUM_DMA || channel >= HC32F460_DMA_NUM_CH) {
        return;
    }

    uint32_t *regs = s->dma_regs[dma_unit];

    /* Check DMA enabled and channel enabled */
    if (!(regs[DMA_EN / 4] & 1)) {
        return;
    }
    if (!(regs[DMA_CHEN / 4] & (1u << channel))) {
        return;
    }

    /* Per-channel register offsets */
    uint32_t sar   = regs[DMA_CH_SAR(channel) / 4];
    uint32_t dar   = regs[DMA_CH_DAR(channel) / 4];
    uint32_t dtctl = regs[DMA_CH_DTCTL(channel) / 4];
    uint32_t chctl = regs[DMA_CH_CHCTL(channel) / 4];

    uint32_t blksize = dtctl & 0x3FF;  /* BLKSIZE[9:0] */
    uint32_t cnt = (dtctl >> 16) & 0x3FF;  /* CNT[9:0] */
    if (blksize == 0) {
        blksize = 1;
    }

    /* Data width from HSIZE */
    uint32_t hsize = (chctl >> 8) & 0x3;
    uint32_t unit_bytes;
    switch (hsize) {
    case 0:  unit_bytes = 1; break;
    case 1:  unit_bytes = 2; break;
    default: unit_bytes = 4; break;
    }

    /* Address increment mode */
    uint32_t sinc = chctl & 0x3;        /* SINC[1:0] */
    uint32_t dinc = (chctl >> 2) & 0x3; /* DINC[1:0] */

    int32_t src_step = 0, dst_step = 0;
    if (sinc == 1) src_step = (int32_t)unit_bytes;
    else if (sinc == 2) src_step = -(int32_t)unit_bytes;
    if (dinc == 1) dst_step = (int32_t)unit_bytes;
    else if (dinc == 2) dst_step = -(int32_t)unit_bytes;

    /* Repeat mode: CHCTL bits SRPTEN (bit 4) and DRPTEN (bit 5) */
    bool srpten = (chctl >> 4) & 1;
    bool drpten = (chctl >> 5) & 1;

#define DMA_CH_RPT(ch)  (DMA_CH_BASE(ch) + 0x0C)

    /* ── Fast path: ADC MMIO → SRAM direct copy ──────────────────────
     *
     * When source is within our ADC backing store and destination is in
     * SRAM (RAM-backed), bypass the expensive address_space API (which
     * costs ~5 µs/op due to memory region dispatch) and use a direct
     * memcpy.  This eliminates ~90% of host overhead from the 10 kHz
     * ADC/DMA pipeline (320,000 ops/s → 1 memcpy/trigger). */
    bool fast_path = false;

    /* Detect ADC1/ADC2 source address range */
    int adc_unit = -1;
    uint32_t adc_offset = 0;
    if (sar >= HC32F460_ADC1_BASE &&
        sar < HC32F460_ADC1_BASE + HC32F460_ADC_REG_SIZE) {
        adc_unit = 0;
        adc_offset = sar - HC32F460_ADC1_BASE;
    } else if (sar >= HC32F460_ADC2_BASE &&
               sar < HC32F460_ADC2_BASE + HC32F460_ADC_REG_SIZE) {
        adc_unit = 1;
        adc_offset = sar - HC32F460_ADC2_BASE;
    }

    /* Detect SRAM3 or SRAM12 destination */
    void *dst_ram_ptr = NULL;
    uint32_t dst_offset = 0;
    if (dar >= HC32F460_SRAM3_BASE &&
        dar < HC32F460_SRAM3_BASE + HC32F460_SRAM3_SIZE) {
        dst_ram_ptr = memory_region_get_ram_ptr(&s->sram3);
        dst_offset = dar - HC32F460_SRAM3_BASE;
    } else if (dar >= HC32F460_SRAM12_BASE &&
               dar < HC32F460_SRAM12_BASE + HC32F460_SRAM12_SIZE) {
        dst_ram_ptr = memory_region_get_ram_ptr(&s->sram12);
        dst_offset = dar - HC32F460_SRAM12_BASE;
    }

    /* Use fast path if both source and dest are directly accessible,
     * and the transfer is a simple sequential copy (inc/inc). */
    if (adc_unit >= 0 && dst_ram_ptr && sinc == 1 && dinc == 1) {
        uint32_t total_bytes = blksize * unit_bytes;
        uint8_t *src_ptr = (uint8_t *)s->adc_regs[adc_unit] + adc_offset;
        uint8_t *dst_ptr = (uint8_t *)dst_ram_ptr + dst_offset;
        memcpy(dst_ptr, src_ptr, total_bytes);

        /* Update SAR/DAR as if the loop ran */
        sar += total_bytes;
        dar += total_bytes;
        fast_path = true;
    }

    if (!fast_path) {
        /* Slow path: use address_space API for arbitrary transfers */
        AddressSpace *as = &address_space_memory;

        for (uint32_t i = 0; i < blksize; i++) {
            uint8_t buf[4];
            address_space_read(as, sar, MEMTXATTRS_UNSPECIFIED,
                               buf, unit_bytes);
            address_space_write(as, dar, MEMTXATTRS_UNSPECIFIED,
                                buf, unit_bytes);
            sar += src_step;
            dar += dst_step;
        }
    }

    /* Update SAR and DAR in register backing store */
    regs[DMA_CH_SAR(channel) / 4] = sar;
    regs[DMA_CH_DAR(channel) / 4] = dar;

    /* Decrement CNT */
    if (cnt > 0) {
        cnt--;
        dtctl = (dtctl & ~(0x3FFu << 16)) | ((cnt & 0x3FF) << 16);
        regs[DMA_CH_DTCTL(channel) / 4] = dtctl;
    }

    /* Transfer complete (CNT reached 0): fire BTC.
     * If repeat mode is active, keep the channel armed for the next
     * trigger.  Otherwise disable the channel.
     *
     * RPT (repeat block) register: bits [15:0] = source repeat size,
     * bits [31:16] = dest repeat size.  When repeat is enabled, the
     * address resets at BTC (not after every block trigger).  This
     * allows multi-block transfers (e.g. USART DMA sending N bytes
     * one-at-a-time) to advance SAR linearly, then reset at completion. */
    if (cnt == 0) {
        /* Reset addresses via RPT before storing final SAR/DAR */
        if (srpten && sinc != 0) {
            uint32_t rpt = regs[DMA_CH_RPT(channel) / 4];
            uint32_t rpt_src = rpt & 0xFFFF;
            if (rpt_src > 0) {
                sar -= rpt_src * unit_bytes;
                regs[DMA_CH_SAR(channel) / 4] = sar;
            }
        }
        if (drpten && dinc != 0) {
            uint32_t rpt = regs[DMA_CH_RPT(channel) / 4];
            uint32_t rpt_dst = (rpt >> 16) & 0xFFFF;
            if (rpt_dst > 0) {
                dar -= rpt_dst * unit_bytes;
                regs[DMA_CH_DAR(channel) / 4] = dar;
            }
        }

        if (!srpten && !drpten) {
            regs[DMA_CHEN / 4] &= ~(1u << channel);
        }
        hc32f460_dma_fire_btc(s, dma_unit, channel);
    }
}

/* ── ADC (2 units) ──────────────────────────────────────────────────
 *
 * HC32F460 12-bit SAR ADC.  The wallbox firmware uses ADC1 for voltage/
 * current channels and ADC2 for auxiliary measurements.  ADC conversions
 * are triggered by TMRA5 via AOS and results transferred by DMA.
 *
 * For emulation: the register store lets the firmware init succeed
 * (config + read-back verification).  The actual sample data is written
 * directly to the DMA destination buffer by the world model, bypassing
 * the ADC data registers entirely.
 *
 * Register layout (key offsets within 1 KB region):
 *   0x00  STR     Start control
 *   0x04  CR0     Control register 0
 *   0x06  CR1     Control register 1
 *   0x08  TRGSR   Trigger source (16-bit: seqA/seqB trigger select)
 *   0x0A  reserved
 *   0x0C  CHSELRA0  Channel select register A0
 *   0x10  CHSELRA1  Channel select register A1
 *   ...
 *   0x50  DR0..DR15  Data registers (16-bit each, 2-byte stride)
 */

typedef struct {
    int index;
    HC32F460State *soc;
} ADCOpaque;

static ADCOpaque adc_opaque[HC32F460_NUM_ADC];

static uint64_t hc32f460_adc_read(void *opaque, hwaddr offset, unsigned size)
{
    ADCOpaque *a = opaque;
    HC32F460State *s = a->soc;
    int idx = a->index;

    if (offset + size <= HC32F460_ADC_REG_SIZE) {
        uint64_t val = 0;
        memcpy(&val, ((uint8_t *)s->adc_regs[idx]) + offset, size);
        return val;
    }
    return 0;
}

static void hc32f460_adc_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    ADCOpaque *a = opaque;
    HC32F460State *s = a->soc;
    int idx = a->index;

    if (offset + size > HC32F460_ADC_REG_SIZE) {
        return;
    }
    memcpy(((uint8_t *)s->adc_regs[idx]) + offset, &value, size);
}

static const MemoryRegionOps hc32f460_adc_ops = {
    .read = hc32f460_adc_read,
    .write = hc32f460_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── World model (external physical environment) ───────────────────
 *
 * Generates sinusoidal mains voltage/current samples at 10 kHz (driven
 * by TMRA5 timer ticks).  Writes raw 12-bit ADC values to the ADC DR
 * registers; the DMA controller then transfers them to SRAM.
 *
 * Initial state: single-phase 230V mains, PE intact, no vehicle, no
 * current (idle scenario).
 */

/* ADC transfer function constants */
#define WORLD_VOLTAGE_SCALE     0.25989163      /* V per ADC count from midpoint */
#define WORLD_CURRENT_SCALE     0.031910617     /* A per ADC count from midpoint */
#define WORLD_DC_SCALE          0.00080566405   /* V per ADC count (DC channels) */
#define WORLD_ADC_MIDPOINT      2048
#define WORLD_SQRT2             1.4142135623730951

/* 3-phase offsets (radians) */
#define WORLD_PHASE_L1          0.0
#define WORLD_PHASE_L2          (-2.0 * M_PI / 3.0)
#define WORLD_PHASE_L3          (-4.0 * M_PI / 3.0)

/* PE loop readback: 2.5V when intact → raw ≈ 3101 */
#define WORLD_PE_VOLTAGE_INTACT 2.5
#define WORLD_PE_RAW_INTACT     ((int)(WORLD_PE_VOLTAGE_INTACT / WORLD_DC_SCALE))

/* ADC DR register offset from ADC base (DR0 at 0x50, 16-bit stride) */
#define ADC_DR_OFFSET           0x50

/* Forward declaration: NTC °C → raw mapping (defined below near
 * world_voltage_raw / world_current_raw alongside the ADC table). */
static uint16_t world_temp_to_adc_raw(double temp_c);

/* Classify a WS2812B LED's (R, G, B, brightness) into one of 8
 * names: off, white, red, yellow, green, cyan, blue, magenta.
 *
 *   1. brightness == 0   OR   max(R,G,B) < 0x20   → "off"
 *   2. (max - min) < max/4  (low saturation)      → "white"
 *   3. otherwise: HSV hue → 6 sectors at 60° centred on the cube
 *      corners (red / yellow / green / cyan / blue / magenta).
 *
 * Integer-only — no float math.  See "WS2812B LED state" in
 * EMULATION.md for the rationale. */
static const char *led_color_name(uint8_t r, uint8_t g, uint8_t b,
                                   uint16_t brightness)
{
    if (brightness == 0) {
        return "off";
    }
    uint8_t mx = r;
    if (g > mx) mx = g;
    if (b > mx) mx = b;
    if (mx < 0x20) {
        return "off";
    }
    uint8_t mn = r;
    if (g < mn) mn = g;
    if (b < mn) mn = b;
    if ((mx - mn) < mx / 4) {
        return "white";
    }
    /* Six 60° hue sectors.  Comparison `(med-mn) < (mx-mn)/2` picks
     * the primary corner (red/green/blue); otherwise the secondary
     * mix (yellow/cyan/magenta).  Boundaries fall consistently
     * because integer division rounds toward zero. */
    if (r == mx) {
        if (g >= b) {
            return ((g - b) < (r - b) / 2) ? "red" : "yellow";
        } else {
            return ((b - g) < (r - g) / 2) ? "red" : "magenta";
        }
    } else if (g == mx) {
        if (r >= b) {
            return ((r - b) < (g - b) / 2) ? "green" : "yellow";
        } else {
            return ((b - r) < (g - r) / 2) ? "green" : "cyan";
        }
    } else {                            /* b == mx */
        if (r >= g) {
            return ((r - g) < (b - g) / 2) ? "blue" : "magenta";
        } else {
            return ((g - r) < (b - r) / 2) ? "blue" : "cyan";
        }
    }
}

/* Timer6 Unit 2 capture clock: PCLK0 / 256 = 156250 Hz (firmware constant).
 * The firmware uses hardcoded 15,625,000 (centihz) = 156,250 Hz as Timer6
 * capture clock in its zero-crossing frequency calculation. */
#define TMR6_ZC_CAPTURE_CLK     156250
/* Timer6 GCMAR register offset */
#define TMR6_GCMAR              0x10

/* Effective ADC sample rate: PCLK1 / (2 × PERAR) for triangle mode.
 * TMRA5: 40.2 MHz / 3998 ≈ 10,055 Hz */
#define WORLD_ADC_RATE_HZ       (HC32F460_PCLK1_FRQ / 3998)

/* Zero-crossing timer delay: 250 µs after detection.
 * Models the asynchronous nature of the analog comparator + Timer6
 * hardware capture relative to the ADC sampling clock. */
#define ZC_TIMER_DELAY_NS       250000

static void hc32f460_zc_timer_cb(void *opaque)
{
    HC32F460State *s = opaque;

    s->tmr6_regs[1][TMR6_GCMAR / 4] = s->world.zc_capture_value;
    s->tmr6_regs[1][TMR6_STFLR / 4] |= TMR6_STFLR_CMAF;
    if (s->tmr6_regs[1][TMR6_ICONR / 4] & TMR6_ICONR_INTENA) {
        hc32f460_intc_fire_source(s, tmr6_src_gcma[1]);
    }
}

static void hc32f460_world_init(WorldModelState *w)
{
    /* Phase increment per ADC sample for 50 Hz mains.
     * ADC rate = PCLK1 / 3998 ≈ 10,055 Hz (TMRA5 triangle mode). */
    w->phase = 0.0;
    w->phase_increment = 2.0 * M_PI * 50.0 / (double)WORLD_ADC_RATE_HZ;

    /* Single-phase 230V idle scenario */
    w->v_rms_l1 = 230.0;
    w->v_rms_l2 = 0.0;
    w->v_rms_l3 = 0.0;
    w->i_rms = 0.0;
    w->pe_intact = true;
    w->cp_voltage = 12.0;  /* State A: no vehicle connected */
    w->temperature_c = 25.0;  /* Room temperature — safely below the
                               * 75 °C error threshold and above -30 °C */

    /* Zero-crossing state */
    w->prev_v_l1_raw = WORLD_ADC_MIDPOINT;
    w->zc_sample_count = 0;
    w->zc_capture_value = 0;

    /* Rotary switches: factory-default standalone single-charger setup.
     * CH2=0 (OFF, no RS485 network), CH3=4 (max charge current),
     * smartmeter address 00, master role (PF2 low). */
    w->rotary_node_id      = 0;
    w->rotary_current_step = 4;
    w->rotary_meter_tens   = 0;
    w->rotary_meter_ones   = 0;
    w->rotary_role_slave   = false;
}

/* ── HMP helpers ─────────────────────────────────────────────────── */

/* Parse a `world rfid` UID argument into a 10-byte buffer.  Accepts
 * either bare ASCII (truncated/padded with NUL to 10 chars) or the
 * `hex:DEADBEEF…` form for raw bytes (1..20 hex chars, even count).
 * Returns 0 on success, -1 on syntactic error. */
static int parse_rfid_uid(const char *text, uint8_t out[10])
{
    memset(out, 0, 10);
    if (!text || !*text) {
        return -1;
    }
    if (strncmp(text, "hex:", 4) == 0) {
        const char *hex = text + 4;
        size_t hex_len = strlen(hex);
        if (hex_len == 0 || hex_len > 20 || (hex_len & 1)) {
            return -1;
        }
        for (size_t i = 0; i < hex_len; i += 2) {
            char buf[3] = { hex[i], hex[i + 1], 0 };
            char *endp;
            long b = strtol(buf, &endp, 16);
            if (*endp != '\0' || b < 0 || b > 0xFF) {
                return -1;
            }
            out[i / 2] = (uint8_t)b;
        }
    } else {
        size_t n = strlen(text);
        if (n > 10) n = 10;
        memcpy(out, text, n);
    }
    return 0;
}

/* Recompute the byte-sum checksum stored at EEPROM offset 0x2F (over
 * bytes 0x00..0x2E) and the same for the redundant mirror copy at
 * 0x5F (over 0x30..0x5E).  Layout per config_save_to_eeprom @
 * 0x1e844: 48-byte block where slot [0x2F] is the byte-sum checksum
 * over [0x00..0x2E].  Called after any direct write to the EEPROM
 * image so the firmware's config_load_from_flash validation accepts
 * the changes. */
static void eeprom_refresh_checksums(AT24C02State *eep)
{
    uint8_t buf[0x60];
    if (at24c02_read_bytes(eep, 0x00, buf, sizeof(buf)) < 0) {
        return;
    }
    uint8_t sum_primary = 0;
    for (int i = 0; i < 0x2F; i++) sum_primary += buf[i];
    uint8_t sum_mirror = 0;
    for (int i = 0x30; i < 0x5F; i++) sum_mirror += buf[i];
    at24c02_write_bytes(eep, 0x2F, &sum_primary, 1);
    at24c02_write_bytes(eep, 0x5F, &sum_mirror, 1);
}

/**
 * hmp_world — HMP command to control the world model at runtime.
 *
 * Usage from QEMU monitor:
 *   world voltage <l1> [<l2>] [<l3>]   — set mains voltage (V RMS)
 *   world current <amps>                — set charging current (A RMS)
 *   world temp [<degC>]                 — set NTC housing temperature
 *                                         (no arg: print current).
 *                                         Drives ADC1 DR6 → firmware's
 *                                         temperature_monitor.  Raises
 *                                         ERROR 1 after 3s when avg
 *                                         exceeds 75 °C or ≤ -30 °C.
 *                                         Only the firmware-monitored
 *                                         NTC is modeled — the second
 *                                         physical NTC is hardware-only.
 *   world pe on|off                     — set PE conductor state
 *   world connect                       — vehicle connects (CP→9V, State B)
 *   world disconnect                    — vehicle disconnects (CP→12V, State A)
 *   world charge [<amps>]               — vehicle requests charge (CP→6V, State C)
 *   world stop                          — stop charging (CP→9V, stay connected)
 *   world fault                         — CP fault condition (CP→0V)
 *   world rfid present <ascii|hex:HEX>  — make a card visible to the
 *                                         emulated MFRC522 reader
 *   world rfid remove                   — take the card off the reader
 *   world rfid enroll <ascii|hex:HEX>   — host-side shortcut: write UID
 *                                         to RAM 0x2000C10C + EEPROM
 *                                         (bypasses firmware enrolment UI)
 *   world rfid status                   — show g_rfid_auth_result, presented
 *                                         card, accepted cards (factory +
 *                                         enrolled), and auth-required flag
 *   world eeprom show                   — pretty-print the AT24C02 image
 *                                         (header, config bytes, enrolled
 *                                         UID, checksum, mirror)
 *   world cover on|off|status           — drive PE2 (cover detect switch 38)
 *   world button press|release|trigger|status
 *                                       — drive PE3 (button 37, update /
 *                                         RFID enrolment).  trigger = brief
 *                                         100 ms press then auto-release.
 *   world select                        — tap PA10 (Button 2, current-select).
 *                                         Cycles g_max_charge_current_A through
 *                                         the role+phase-allowed values and
 *                                         persists the new value to EEPROM.
 *                                         Single-shot: 100 ms press + release.
 *   world estop trigger|press|release|status
 *                                       — drive PB2 (Switch 5, emergency-stop).
 *                                         Hardware-wired in series with the 4P
 *                                         contactor coil supply: while PB2 is
 *                                         LOW the contactor is forced open
 *                                         (PD9 mirror LOW, charging current 0)
 *                                         regardless of PD8.  The firmware
 *                                         reacts via channel-3 short-release
 *                                         event (0x2000C17C == 4) and
 *                                         transitions to appstate_3 (e-stop).
 *   world show                          — display current world state
 *   world reset [hard]                  — reset the wallbox SoC.  Default
 *                                         (no arg) is a soft reset, the
 *                                         NVIC SYSRESETREQ equivalent;
 *                                         RAM and flash persist.  With
 *                                         "hard" wipes SRAM3+SRAM12 and
 *                                         reloads flash from the kernel
 *                                         file (in-session EFM programming
 *                                         reverts) — power-cycle
 *                                         equivalent.  World model state
 *                                         is preserved across both.
 *   world flash show                    — list overlaid flash sectors
 *                                         (requires -flash-overlay).
 *   world flash reset                   — wipe the flash overlay file
 *                                         and reload kernel image into
 *                                         flash MR (factory-reset for
 *                                         EFM-persisted state).
 *   world led [raw]                     — print the firmware's WS2812B
 *                                         LED state (14 LEDs, populated
 *                                         by led_set_rgb_by_appstate).
 *                                         Default: human-readable
 *                                         (colour names + brightness%);
 *                                         `raw`: per-LED RGB hex table.
 *   world wdt                           — decoded Watchdog Timer state
 *                                         (period, remaining, refresh
 *                                         state, sticky trip flag).
 *   world rotary <name> <value>         — set a rotary config switch:
 *      node <0..9>     CH2 RS485 node ID (0=standalone, 1=master, 2-9=slave1-8)
 *      current-max <0..4>  CH3 max-charge-current step
 *      meter <0..99>   CH1 smartmeter RS485 address (tens × 10 + ones)
 *      role master|slave   PF2 hardware role strap
 *   world rotary show                   — show current switch positions
 *   world peek                          — read firmware globals (app_state,
 *                                         RMS, CP, power, charge time, ...)
 *                                         from the binary's RAM
 *   world reimpl                        — sibling of `peek` that reads the
 *                                         C re-implementation in firmware/src/.
 *                                         Discovers all addresses via the
 *                                         `.reimpl_symtab` section the
 *                                         firmware exports at flash 0x76020
 *                                         (magic "PMER" + version + pointer
 *                                         table — see
 *                                         firmware/src/debug/reimpl_symtab.c).
 *                                         Robust across re-impl rebuilds.
 *   world dwinlog on|off                — toggle USART4 DWIN frame decoder
 *                                         (decoded frames printed to stderr)
 *   world error set|clear <N>           — directly inject/clear ERROR N
 *                                         in g_error_flags_active (and
 *                                         the historical register on
 *                                         set), bypassing the firmware's
 *                                         suppress guard.  Distinct from
 *                                         `world fault` (which simulates
 *                                         a CP-pilot fault by driving
 *                                         CP voltage to 0).
 *   world error reset                   — zero both error registers and
 *                                         clear the suppress flag (the
 *                                         firmware's error_flags_reset
 *                                         equivalent)
 *   world error show                    — list active + historical bits
 *                                         with code / mask / description
 */

/* Short descriptions for the firmware's ERROR codes 1..22.  Codes
 * 2/11/12/18 are reserved (no firmware setter exists).  Mirror of the
 * dwin_emulator's table at tools/dwin_emulator.c:57-82 — the two
 * binaries don't share a header so the table is duplicated, kept in
 * lockstep manually.  Source: AGENTS.md "Error flag bitfield". */
static const char *world_error_descriptions[24] = {
    NULL,                                               /*  0: not used  */
    "Housing temperature out of range",                 /*  1            */
    NULL,                                               /*  2 (reserved) */
    "Overcurrent: >10% setpoint (5 s)",                 /*  3            */
    "Overcurrent: >100% setpoint (1.5 s)",              /*  4            */
    "RCD tripped during charging",                      /*  5            */
    "RCD self-test failed",                             /*  6            */
    "Undervoltage",                                     /*  7            */
    "Overvoltage",                                      /*  8            */
    "Relay contact error (welded/stuck)",               /*  9            */
    "Internal relay/component fault",                   /* 10            */
    NULL,                                               /* 11 (reserved) */
    NULL,                                               /* 12 (reserved) */
    "PE loop continuity failed",                        /* 13            */
    "CP voltage incorrect",                             /* 14            */
    "CP/PE short-circuit",                              /* 15            */
    "Phase error / severe imbalance",                   /* 16            */
    "Loss of phase / no mains detected",                /* 17            */
    NULL,                                               /* 18 (reserved) */
    "RS485 master conflict / duplicate",                /* 19            */
    "RS485 slave: lost master",                         /* 20            */
    "RS485 node-ID / address error",                    /* 21            */
    "Voltage / ADC self-check failed",                  /* 22            */
    NULL,                                               /* 23: not used  */
};

/* g_error_flags_* RAM addresses.  Layout per AGENTS.md:798-801. */
#define WALLBOX_ERR_ACTIVE_ADDR     0x1FFF8340
#define WALLBOX_ERR_HISTORICAL_ADDR 0x1FFF8344
#define WALLBOX_ERR_SUPPRESS_ADDR   0x1FFF8348

void hmp_world(Monitor *mon, const QDict *qdict)
{
    HC32F460State *s = g_hc32f460_soc;
    if (!s) {
        monitor_printf(mon, "Error: HC32F460 SoC not initialized\n");
        return;
    }

    const char *cmd = qdict_get_try_str(qdict, "cmd");
    if (!cmd || *cmd == '\0') {
        monitor_printf(mon, "Usage: world voltage|current|pe|"
                       "connect|disconnect|charge|stop|fault|rfid|eeprom|cover|button|select|rotary|error|peek|show|reset\n");
        return;
    }

    WorldModelState *w = &s->world;

    if (strncmp(cmd, "voltage", 7) == 0) {
        const char *args = cmd + 7;
        double l1 = 0, l2 = 0, l3 = 0;
        int n = sscanf(args, "%lf %lf %lf", &l1, &l2, &l3);
        if (n < 1) {
            monitor_printf(mon, "Usage: world voltage <l1> [<l2>] [<l3>]\n");
            return;
        }
        w->v_rms_l1 = l1;
        w->v_rms_l2 = l2;
        w->v_rms_l3 = l3;
        monitor_printf(mon, "Voltage: L1=%.1f V  L2=%.1f V  L3=%.1f V\n",
                       w->v_rms_l1, w->v_rms_l2, w->v_rms_l3);
    } else if (strncmp(cmd, "current", 7) == 0) {
        const char *args = cmd + 7;
        double amps = 0;
        if (sscanf(args, "%lf", &amps) != 1) {
            monitor_printf(mon, "Usage: world current <amps>\n");
            return;
        }
        w->i_rms = amps;
        monitor_printf(mon, "Current: %.1f A\n", w->i_rms);
    } else if (strncmp(cmd, "temp", 4) == 0 &&
               (cmd[4] == '\0' || cmd[4] == ' ')) {
        /* `world temp <degC>` — drive the NTC ADC channel so the
         * firmware's temperature_monitor sees the requested housing
         * temperature.  No second arg: print the current setting.
         *
         * Hardware note: the wallbox PCB has two physical NTCs but
         * the firmware only reads one (ADC1 DR6 → g_temp_adc_raw via
         * the DMA fan-out at adc_dma_transfer_complete).  The other
         * NTC is hardware-only (thermal cutoff in the contactor or
         * PSU primary) and can't be modeled at the MCU level. */
        const char *args = cmd + 4;
        while (*args == ' ') args++;
        if (*args == '\0') {
            uint16_t raw = world_temp_to_adc_raw(w->temperature_c);
            monitor_printf(mon, "Housing temperature: %.1f °C (NTC raw 0x%03x)\n",
                           w->temperature_c, raw);
            return;
        }
        double degc;
        if (sscanf(args, "%lf", &degc) != 1) {
            monitor_printf(mon, "Usage: world temp <degC>\n");
            return;
        }
        if (degc < -50.0 || degc > 150.0) {
            monitor_printf(mon,
                "Refusing °C outside the firmware NTC table's [-30..105] "
                "range with sane margin (got %.1f)\n", degc);
            return;
        }
        w->temperature_c = degc;
        uint16_t raw = world_temp_to_adc_raw(degc);
        monitor_printf(mon, "Housing temperature: %.1f °C (NTC raw 0x%03x)\n",
                       degc, raw);
        monitor_printf(mon, "  Firmware will raise ERROR 1 after 3s "
                       "if average is > 75 °C or ≤ -30 °C.\n");
    } else if (strncmp(cmd, "pe ", 3) == 0 ||
               (strcmp(cmd, "pe") == 0)) {
        const char *args = cmd + 2;
        while (*args == ' ') args++;
        if (strncmp(args, "on", 2) == 0) {
            w->pe_intact = true;
        } else if (strncmp(args, "off", 3) == 0) {
            w->pe_intact = false;
        } else {
            monitor_printf(mon, "Usage: world pe on|off\n");
            return;
        }
        monitor_printf(mon, "PE: %s\n", w->pe_intact ? "intact" : "broken");
    } else if (strncmp(cmd, "connect", 7) == 0) {
        w->cp_voltage = 9.0;
        w->i_rms = 0.0;
        monitor_printf(mon, "Vehicle connected (CP=9V, State B)\n");
    } else if (strncmp(cmd, "disconnect", 10) == 0) {
        w->cp_voltage = 12.0;
        w->i_rms = 0.0;
        monitor_printf(mon, "Vehicle disconnected (CP=12V, State A)\n");
    } else if (strncmp(cmd, "charge", 6) == 0) {
        const char *args = cmd + 6;
        double amps = 16.0;  /* default charging current */
        sscanf(args, "%lf", &amps);
        w->cp_voltage = 6.0;
        w->i_rms = amps;
        monitor_printf(mon, "Charging (CP=6V, State C, %.1f A)\n", w->i_rms);
    } else if (strncmp(cmd, "stop", 4) == 0) {
        w->cp_voltage = 9.0;
        w->i_rms = 0.0;
        monitor_printf(mon, "Charging stopped (CP=9V, State B)\n");
    } else if (strncmp(cmd, "fault", 5) == 0) {
        w->cp_voltage = 0.0;
        w->i_rms = 0.0;
        monitor_printf(mon, "CP fault (CP=0V)\n");
    } else if (strncmp(cmd, "rfid", 4) == 0) {
        /* Drive the emulated MFRC522 attached on the bit-banged I²C
         * bus.  The firmware reads card data through the chip exactly
         * as it would on real hardware; we just make a card visible
         * (or remove it) on demand.  Card content is the 10-byte
         * block-4 the firmware compares against the factory ASCII
         * "0123456789" or the enrolled UID @ 0x2000C10C. */
        if (!i2c_rfid) {
            monitor_printf(mon, "RFID: device not attached\n");
            return;
        }
        const char *args = cmd + 4;
        while (*args == ' ') args++;
        char which[16] = {0};
        char extra[64] = {0};
        sscanf(args, "%15s %63s", which, extra);

        if (strcmp(which, "present") == 0) {
            uint8_t block4[10] = {0};
            if (extra[0] == '\0' ||
                parse_rfid_uid(extra, block4) < 0) {
                monitor_printf(mon, "Usage: world rfid present <ascii> | "
                                    "hex:HEX\n");
                return;
            }
            mfrc522_present_card(i2c_rfid, block4);
            monitor_printf(mon, "RFID: card presented (block-4 = ");
            for (int i = 0; i < 10; i++) {
                monitor_printf(mon, "%02X", block4[i]);
            }
            monitor_printf(mon, ")\n");
        } else if (strcmp(which, "remove") == 0) {
            mfrc522_remove_card(i2c_rfid);
            monitor_printf(mon, "RFID: card removed\n");
        } else if (strcmp(which, "enroll") == 0) {
            /* Host-side shortcut: write a UID directly into the live
             * RAM mirror at 0x2000C10C *and* the EEPROM slot at
             * bytes 0x07..0x10 (+ mirror at 0x37..0x40), then refresh
             * both header checksums.  Bypasses the firmware's
             * enrolment flow (cover-off → button-37 long-press →
             * present card) for fast iteration. */
            uint8_t uid[10] = {0};
            if (extra[0] == '\0' ||
                parse_rfid_uid(extra, uid) < 0) {
                monitor_printf(mon, "Usage: world rfid enroll <ascii> | "
                                    "hex:HEX\n");
                return;
            }
            address_space_write(&address_space_memory, 0x2000C10C,
                                MEMTXATTRS_UNSPECIFIED, uid, 10);
            if (i2c_eeprom) {
                at24c02_write_bytes(i2c_eeprom, 0x07, uid, 10);
                at24c02_write_bytes(i2c_eeprom, 0x37, uid, 10);
                eeprom_refresh_checksums(i2c_eeprom);
            }
            monitor_printf(mon, "RFID: enrolled UID = ");
            for (int i = 0; i < 10; i++) monitor_printf(mon, "%02X", uid[i]);
            monitor_printf(mon, " (also in EEPROM%s)\n",
                           i2c_eeprom ? "" : " — NOT (no EEPROM attached)");
        } else if (strcmp(which, "status") == 0) {
            uint8_t flag = 0;
            address_space_read(&address_space_memory, 0x1FFF83AC,
                               MEMTXATTRS_UNSPECIFIED, &flag, 1);
            const char *meaning = "no swipe pending";
            if (flag == 1) meaning = "approved swipe pending (firmware will consume)";
            else if (flag == 2) meaning = "rejected swipe pending";
            else if (flag != 0) meaning = "unexpected value";
            monitor_printf(mon, "g_rfid_auth_result = %u — %s\n",
                           flag, meaning);
            if (mfrc522_card_present(i2c_rfid)) {
                uint8_t block4[10];
                mfrc522_get_card_block4(i2c_rfid, block4);
                monitor_printf(mon, "Card present, block-4 = ");
                for (int i = 0; i < 10; i++) {
                    monitor_printf(mon, "%02X", block4[i]);
                }
                monitor_printf(mon, " (ASCII '");
                for (int i = 0; i < 10; i++) {
                    char c = (char)block4[i];
                    monitor_printf(mon, "%c",
                                   (c >= 0x20 && c < 0x7F) ? c : '.');
                }
                monitor_printf(mon, "')\n");
            } else {
                monitor_printf(mon, "Card present: no\n");
            }

            /* Two UIDs the firmware accepts when it runs the auth flow. */
            uint8_t enrolled[10] = {0};
            address_space_read(&address_space_memory, 0x2000C10C,
                               MEMTXATTRS_UNSPECIFIED, enrolled, 10);
            monitor_printf(mon,
                "\nAccepted cards (firmware compares block-4 to these):\n"
                "  factory (hard-coded): 30313233343536373839 (ASCII '0123456789')\n"
                "  enrolled (RAM 0x2000C10C from EEPROM 0x07..0x10):\n"
                "    ");
            for (int i = 0; i < 10; i++) monitor_printf(mon, "%02X", enrolled[i]);
            monitor_printf(mon, " (ASCII '");
            for (int i = 0; i < 10; i++) {
                char c = (char)enrolled[i];
                monitor_printf(mon, "%c",
                               (c >= 0x20 && c < 0x7F) ? c : '.');
            }
            monitor_printf(mon, "')\n");

            uint8_t auth_enabled = 0;
            address_space_read(&address_space_memory, 0x1FFF81C4,
                               MEMTXATTRS_UNSPECIFIED, &auth_enabled, 1);
            monitor_printf(mon,
                "\nAuth policy:\n"
                "  g_rfid_auth_enabled @ 0x1FFF81C4 = %u\n"
                "    (only gates resume-after-power-loss path; primary\n"
                "     auth always runs rfid_authenticate when CP=C)\n",
                auth_enabled);
        } else {
            monitor_printf(mon,
                "Usage: world rfid <present|remove|enroll|status> [<id>]\n"
                "  present <ascii|hex:HEX>  — present card to the reader\n"
                "                             (e.g. `world rfid present 0123456789`)\n"
                "  remove                    — take the card off the reader\n"
                "  enroll  <ascii|hex:HEX>  — host-side shortcut: write UID\n"
                "                             directly to RAM 0x2000C10C and\n"
                "                             EEPROM 0x07..0x10 (+ mirror)\n"
                "  status                    — show auth result, presented card,\n"
                "                             accepted cards (factory + enrolled),\n"
                "                             and the g_rfid_auth_enabled flag\n");
        }
    } else if (strncmp(cmd, "cover", 5) == 0) {
        /* Cover detect switch 38 on PE2 (port E, bit 2).
         * Polarity verified empirically against the display emulator:
         *   cover ON  (in place,   firmware in normal app state) → PE2 HIGH
         *   cover OFF (removed,    firmware shows settings menu)  → PE2 LOW
         * (Wallbox DDL/manual: switch 38 in idle = cover present.)
         */
        const char *args = cmd + 5;
        while (*args == ' ') args++;
        if (strcmp(args, "on") == 0) {
            gpio_ports[4].podr |= (1u << 2);
            hc32f460_gpio_update_feedback();
            monitor_printf(mon,
                "Cover ON (PE2 HIGH — cover in place, settings hidden)\n");
        } else if (strcmp(args, "off") == 0) {
            gpio_ports[4].podr &= ~(1u << 2);
            hc32f460_gpio_update_feedback();
            monitor_printf(mon,
                "Cover OFF (PE2 LOW — cover removed, settings active)\n");
        } else if (strcmp(args, "status") == 0) {
            bool in_place = (gpio_ports[4].podr & (1u << 2)) != 0;
            monitor_printf(mon, "Cover: %s (PE2 %s)\n",
                           in_place ? "ON (settings hidden)"
                                    : "OFF (settings active)",
                           in_place ? "HIGH" : "LOW");
        } else {
            monitor_printf(mon, "Usage: world cover on|off|status\n");
        }
    } else if (strncmp(cmd, "button", 6) == 0) {
        /* Button 37 (Update / RFID enrollment) on PE3 (port E, bit 3).
         * Active-low: pressed = LOW, released = HIGH.  The firmware's
         * gpio_events debouncer needs at least ~16 ms (8 × 2 ms) of stable
         * input before reporting an edge — `trigger` holds for 100 ms which
         * is comfortably above that. */
        const char *args = cmd + 6;
        while (*args == ' ') args++;
        if (strcmp(args, "press") == 0) {
            gpio_ports[4].podr &= ~(1u << 3);
            hc32f460_gpio_update_feedback();
            timer_del(button_release_timer);
            monitor_printf(mon, "Button held (PE3 LOW)\n");
        } else if (strcmp(args, "release") == 0) {
            gpio_ports[4].podr |= (1u << 3);
            hc32f460_gpio_update_feedback();
            timer_del(button_release_timer);
            monitor_printf(mon, "Button released (PE3 HIGH)\n");
        } else if (strcmp(args, "trigger") == 0) {
            gpio_ports[4].podr &= ~(1u << 3);
            hc32f460_gpio_update_feedback();
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            timer_mod(button_release_timer, now + 100 * 1000 * 1000LL);
            monitor_printf(mon,
                "Button triggered (PE3 LOW for 100ms then HIGH)\n");
        } else if (strcmp(args, "status") == 0) {
            bool released = (gpio_ports[4].podr & (1u << 3)) != 0;
            bool pending  = timer_pending(button_release_timer);
            monitor_printf(mon, "Button: %s (PE3 %s%s)\n",
                           released ? "released" : "held",
                           released ? "HIGH" : "LOW",
                           pending  ? ", auto-release pending" : "");
        } else {
            monitor_printf(mon,
                "Usage: world button press|release|trigger|status\n");
        }
    } else if (strncmp(cmd, "select", 6) == 0 &&
               (cmd[6] == '\0' || cmd[6] == ' ')) {
        /* Button 2 (current-select) on PA10 (port A, bit 10).  Active-
         * low.  This command always does the press-wait-release cycle
         * (100 ms hold) — mirrors a real user tap on the front panel
         * button that cycles g_max_charge_current_A through the role/
         * phase-allowed values and persists the new value to EEPROM
         * (button_cycle_charge_current_limit @ 0x1BE5C). */
        gpio_ports[0].podr &= ~(1u << 10);
        hc32f460_gpio_update_feedback();
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(select_release_timer, now + 100 * 1000 * 1000LL);
        monitor_printf(mon,
            "Select button triggered (PA10 LOW for 100ms then HIGH)\n");
    } else if (strncmp(cmd, "estop", 5) == 0 &&
               (cmd[5] == '\0' || cmd[5] == ' ')) {
        /*   world estop trigger      — tap PB2 LOW for 100 ms
         *   world estop press        — hold PB2 LOW (use `release` to clear)
         *   world estop release      — drive PB2 HIGH
         *   world estop status       — show PB2 / PD8 / PD9 state
         *
         * Switch 5 (PB2 active-low) is the emergency-stop button.
         * In hardware it is wired in series with the 4P contactor
         * coil's +10VS return path, so pressing it physically opens
         * the main contactor regardless of what PD8 commands.  The
         * MCU observes via PB2 and, on the short-release event
         * (channel-state byte 0x2000C17C == 4), transitions to
         * appstate_emergency_stop_hold (state 3).
         *
         * Hardware effect modelled here while PB2 is LOW:
         *   - PD9 (4P aux-contact mirror) forced LOW (contactor open)
         *   - ADC charging current forced to 0 A
         * Both restore to normal physics (mirror follows PD8) when
         * PB2 returns HIGH.  The firmware-side appstate latch is
         * independent and remains in state 3 until cover-off or a
         * deliberate relay release. */
        const char *args = cmd + 5;
        while (*args == ' ') args++;
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (strcmp(args, "trigger") == 0) {
            gpio_ports[1].podr &= ~(1u << 2);
            hc32f460_gpio_update_feedback();
            timer_mod(estop_release_timer, now + 100 * 1000 * 1000LL);
            monitor_printf(mon,
                "E-stop triggered: PB2 LOW for 100ms (4P contactor "
                "forced open, current=0, mirror PD9 LOW)\n");
        } else if (strcmp(args, "press") == 0) {
            timer_del(estop_release_timer);
            gpio_ports[1].podr &= ~(1u << 2);
            hc32f460_gpio_update_feedback();
            monitor_printf(mon,
                "E-stop held (PB2 LOW; contactor forced open until `release`)\n");
        } else if (strcmp(args, "release") == 0) {
            timer_del(estop_release_timer);
            gpio_ports[1].podr |= (1u << 2);
            hc32f460_gpio_update_feedback();
            monitor_printf(mon,
                "E-stop released (PB2 HIGH; PD9 resumes tracking PD8)\n");
        } else if (strcmp(args, "status") == 0 || *args == '\0') {
            bool pb2_low = !((gpio_ports[1].podr >> 2) & 1);
            bool pd8_low = !((gpio_ports[3].podr >> 8) & 1);
            bool pd9_high = (gpio_ports[3].podr >> 9) & 1;
            bool pending = timer_pending(estop_release_timer);
            monitor_printf(mon, "E-stop button (PB2): %s%s\n",
                           pb2_low ? "PRESSED (LOW)" : "released (HIGH)",
                           pending ? ", auto-release pending" : "");
            monitor_printf(mon, "4P contactor PD8 cmd: %s\n",
                           pd8_low ? "LOW (energise)" : "HIGH (off)");
            monitor_printf(mon, "4P mirror     PD9: %s%s\n",
                           pd9_high ? "HIGH (closed)" : "LOW (open)",
                           (pb2_low && pd8_low) ? "  ← forced by e-stop" : "");
        } else {
            monitor_printf(mon,
                "Usage: world estop trigger|press|release|status\n");
        }
    } else if (strncmp(cmd, "rotary", 6) == 0) {
        const char *args = cmd + 6;
        while (*args == ' ') args++;
        char which[16] = {0};
        char extra[32] = {0};
        int n = sscanf(args, "%15s %31s", which, extra);
        if (n < 1) {
            monitor_printf(mon,
                "Usage: world rotary <node|current-max|meter|role|show> [<value>]\n");
            return;
        }
        int ival = -1;
        if (n >= 2) {
            char *endp = NULL;
            long parsed = strtol(extra, &endp, 0);
            if (endp != extra && *endp == '\0') {
                ival = (int)parsed;
            }
        }
        const char *node_role[] = {
            "OFF / standalone (charger 1)", "MASTER (charger 2)",
            "SLAVE 1 (charger 3)", "SLAVE 2 (charger 4)",
            "SLAVE 3 (charger 5)", "SLAVE 4 (charger 6)",
            "SLAVE 5 (charger 7)", "SLAVE 6 (charger 8)",
            "SLAVE 7 (charger 9)", "SLAVE 8 (charger 10)",
        };
        if (strcmp(which, "node") == 0) {
            if (ival < 0 || ival > 9) {
                monitor_printf(mon, "Usage: world rotary node <0..9>\n");
                return;
            }
            w->rotary_node_id = (uint8_t)ival;
            hc32f460_rotary_update();
            monitor_printf(mon, "CH2 node_id = %d  (%s)\n",
                           ival, node_role[ival]);
        } else if (strcmp(which, "current-max") == 0) {
            if (ival < 0 || ival > 4) {
                monitor_printf(mon,
                    "Usage: world rotary current-max <0..4>\n");
                return;
            }
            w->rotary_current_step = (uint8_t)ival;
            hc32f460_rotary_update();
            monitor_printf(mon, "CH3 current-max = %d\n", ival);
        } else if (strcmp(which, "meter") == 0) {
            if (ival < 0 || ival > 99) {
                monitor_printf(mon, "Usage: world rotary meter <0..99>\n");
                return;
            }
            w->rotary_meter_tens = (uint8_t)(ival / 10);
            w->rotary_meter_ones = (uint8_t)(ival % 10);
            hc32f460_rotary_update();
            monitor_printf(mon, "CH1 smartmeter addr = %02d\n", ival);
        } else if (strcmp(which, "role") == 0) {
            if (strcmp(extra, "master") == 0) {
                w->rotary_role_slave = false;
            } else if (strcmp(extra, "slave") == 0) {
                w->rotary_role_slave = true;
            } else {
                monitor_printf(mon, "Usage: world rotary role master|slave\n");
                return;
            }
            hc32f460_rotary_apply_role();
            hc32f460_rotary_update();
            monitor_printf(mon, "Role strap (PF2) = %s\n",
                           w->rotary_role_slave ? "slave (high)" : "master (low)");
        } else if (strcmp(which, "show") == 0) {
            monitor_printf(mon, "Rotary switches:\n");
            monitor_printf(mon, "  CH2 node_id      = %d  (%s)\n",
                           w->rotary_node_id, node_role[w->rotary_node_id]);
            monitor_printf(mon, "  CH3 current-max  = %d\n",
                           w->rotary_current_step);
            monitor_printf(mon, "  CH1 meter addr   = %d%d\n",
                           w->rotary_meter_tens, w->rotary_meter_ones);
            monitor_printf(mon, "  PF2 role strap   = %s\n",
                           w->rotary_role_slave ? "slave (high)" : "master (low)");
        } else {
            monitor_printf(mon,
                "Usage: world rotary <node|current-max|meter|role|show> [<value>]\n");
        }
    } else if (strncmp(cmd, "error", 5) == 0 &&
               (cmd[5] == '\0' || cmd[5] == ' ')) {
        /* Direct error-flag injection.  Bypasses the firmware's
         * suppress guard so the user can inject errors regardless of
         * whether the firmware has armed the suppressor.  See the
         * help block above and AGENTS.md "Error flag bitfield" for
         * the per-code semantics. */
        const char *args = cmd + 5;
        while (*args == ' ') args++;
        char which[16] = {0};
        char extra[16] = {0};
        int  n = sscanf(args, "%15s %15s", which, extra);

        if (n < 1 || strcmp(which, "show") == 0) {
            uint32_t active = 0, historical = 0;
            uint8_t  suppress = 0;
            address_space_read(&address_space_memory,
                               WALLBOX_ERR_ACTIVE_ADDR,
                               MEMTXATTRS_UNSPECIFIED, &active, 4);
            address_space_read(&address_space_memory,
                               WALLBOX_ERR_HISTORICAL_ADDR,
                               MEMTXATTRS_UNSPECIFIED, &historical, 4);
            address_space_read(&address_space_memory,
                               WALLBOX_ERR_SUPPRESS_ADDR,
                               MEMTXATTRS_UNSPECIFIED, &suppress, 1);
            monitor_printf(mon,
                "Error flags:\n"
                "  Active     0x%08X  @ 0x%08X\n"
                "  Historical 0x%08X  @ 0x%08X\n"
                "  Suppress   %u           @ 0x%08X\n",
                active, WALLBOX_ERR_ACTIVE_ADDR,
                historical, WALLBOX_ERR_HISTORICAL_ADDR,
                suppress, WALLBOX_ERR_SUPPRESS_ADDR);
            uint32_t any = active | historical;
            if (any == 0) {
                monitor_printf(mon, "  (no error bits set)\n");
                return;
            }
            monitor_printf(mon, "  Decoded:\n");
            for (int code = 1; code <= 22; code++) {
                uint32_t mask = 1u << (code - 1);
                if (!(any & mask)) {
                    continue;
                }
                const char *desc =
                    (code < 24 && world_error_descriptions[code])
                        ? world_error_descriptions[code]
                        : "(reserved — no firmware setter)";
                monitor_printf(mon,
                    "    ERROR %2d  mask 0x%06X  %s%s%s\n",
                    code, mask,
                    (active & mask) ? "[A] " : "    ",
                    (historical & mask) ? "[H] " : "    ",
                    desc);
            }
            return;
        }

        if (strcmp(which, "reset") == 0) {
            uint32_t zero32 = 0;
            uint8_t  zero8  = 0;
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_ACTIVE_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &zero32, 4);
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_HISTORICAL_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &zero32, 4);
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_SUPPRESS_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &zero8, 1);
            monitor_printf(mon,
                "Error flags reset (active + historical zeroed, "
                "suppress cleared)\n");
            return;
        }

        if (strcmp(which, "set") != 0 && strcmp(which, "clear") != 0) {
            monitor_printf(mon,
                "Usage: world error set|clear <1..22>\n"
                "       world error reset\n"
                "       world error show\n");
            return;
        }

        if (n < 2) {
            monitor_printf(mon,
                "Usage: world error %s <1..22>\n", which);
            return;
        }
        char *endp = NULL;
        long parsed = strtol(extra, &endp, 0);
        if (endp == extra || *endp != '\0' || parsed < 1 || parsed > 22) {
            monitor_printf(mon,
                "Usage: world error %s <1..22>\n", which);
            return;
        }
        unsigned code = (unsigned)parsed;
        uint32_t mask = 1u << (code - 1);
        const char *desc = world_error_descriptions[code];
        bool reserved = (desc == NULL);

        uint32_t active = 0;
        address_space_read(&address_space_memory,
                           WALLBOX_ERR_ACTIVE_ADDR,
                           MEMTXATTRS_UNSPECIFIED, &active, 4);

        if (strcmp(which, "set") == 0) {
            active |= mask;
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_ACTIVE_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &active, 4);
            uint32_t hist = 0;
            address_space_read(&address_space_memory,
                               WALLBOX_ERR_HISTORICAL_ADDR,
                               MEMTXATTRS_UNSPECIFIED, &hist, 4);
            hist |= mask;
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_HISTORICAL_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &hist, 4);
            monitor_printf(mon,
                "ERROR %u set (mask 0x%06X) — %s%s\n",
                code, mask,
                desc ? desc : "(reserved — no firmware setter)",
                reserved ? "" : "");
        } else { /* clear */
            active &= ~mask;
            address_space_write(&address_space_memory,
                                WALLBOX_ERR_ACTIVE_ADDR,
                                MEMTXATTRS_UNSPECIFIED, &active, 4);
            monitor_printf(mon,
                "ERROR %u cleared (mask 0x%06X) — %s\n"
                "  (historical bit not cleared; use `world error reset` "
                "to wipe both)\n",
                code, mask,
                desc ? desc : "(reserved — no firmware setter)");
        }
    } else if (strncmp(cmd, "dwinlog", 7) == 0) {
        const char *args = cmd + 7;
        while (*args == ' ') args++;
        if (strncmp(args, "on", 2) == 0) {
            dwin_log_enabled = true;
            dwin_log.idx = 0;
            dwin_log.expected = -1;
        } else if (strncmp(args, "off", 3) == 0) {
            dwin_log_enabled = false;
        } else {
            monitor_printf(mon, "Usage: world dwinlog on|off\n");
            return;
        }
        monitor_printf(mon, "DWIN frame logger: %s\n",
                       dwin_log_enabled ? "ON (decoded frames printed to stderr)"
                                        : "OFF");
    } else if (strncmp(cmd, "peek", 4) == 0) {
        /* Read firmware globals from RAM at addresses verified against
         * dumps/flash.bin in Ghidra.  All values reflect the binary's
         * runtime state, not the world model. */
        uint8_t  master_slave_flag = 0, app_state = 0, app_subcode = 0;
        uint8_t  phase_mode = 0, cp_pilot_state = 0, cp_state_valid = 0;
        uint8_t  zc_flag = 0, compute_flag = 0, charge_step = 0, max_current = 0;
        uint8_t  net485_node_id = 0, smartmeter_addr = 0;
        uint8_t  charge_h = 0, charge_m = 0, charge_s = 0;
        uint32_t systick_ms = 0, state_handler = 0;
        float    cp_raw = 0, cp_stable = 0, mains_freq = 0, active_power = 0;
        float    u_l1 = 0, u_l2 = 0, u_l3 = 0;
        float    u_aux1 = 0, u_aux2 = 0, u_aux3 = 0;
        float    i_l1 = 0, i_l2 = 0, i_l3 = 0;
        float    p_l1 = 0, p_l2 = 0, p_l3 = 0;
        float    p_l1_cycle = 0, p_l1_bias = 0;
        float    i_l1_zero_offset = 0;

#define PEEK(addr, var) address_space_read(&address_space_memory, (addr), \
        MEMTXATTRS_UNSPECIFIED, &(var), sizeof(var))
        PEEK(0x1FFF8038, master_slave_flag);
        PEEK(0x1FFF8198, systick_ms);
        PEEK(0x1FFF81BD, max_current);
        PEEK(0x1FFF81C2, charge_step);
        PEEK(0x1FFF81C6, app_state);
        PEEK(0x1FFF81C8, state_handler);
        PEEK(0x1FFF81CC, app_subcode);
        PEEK(0x1FFF81DA, smartmeter_addr);
        PEEK(0x1FFF8204, zc_flag);
        PEEK(0x1FFF820C, active_power);
        PEEK(0x1FFF8218, mains_freq);
        PEEK(0x1FFF8230, u_l1);
        PEEK(0x1FFF8234, u_l2);
        PEEK(0x1FFF8238, u_l3);
        PEEK(0x1FFF8244, u_aux1);
        PEEK(0x1FFF8248, u_aux2);
        PEEK(0x1FFF824C, u_aux3);
        PEEK(0x1FFF8250, i_l1);
        PEEK(0x1FFF8254, i_l2);
        PEEK(0x1FFF8258, i_l3);
        /* Per-phase active power (1 s moving avg of P_inst).  Sent to
         * DWIN reg 0x6000 ("Active Power") — single-phase mode sends
         * g_i_diff_abs_l1 only; 3-phase sends sum of L1+L2+L3. */
        PEEK(0x1FFF825C, p_l1);
        PEEK(0x1FFF8260, p_l2);
        PEEK(0x1FFF8264, p_l3);
        /* Per-cycle P_L1 result (sum/cnt - bias).  Filled by
         * rms_compute_final on every ZC.  Compare against p_l1
         * (50-slot moving avg) and p_l1_bias (set by calibration). */
        PEEK(0x2000C378, p_l1_cycle);
        PEEK(0x2000C364, p_l1_bias);
        /* I_L1 ADC zero offset converged during ADC self-test.
         * Should be ~2048 if calibration ran with i_rms = 0. */
        PEEK(0x2000C1D8, i_l1_zero_offset);
        PEEK(0x1FFF8270, compute_flag);
        PEEK(0x1FFF8274, cp_pilot_state);
        PEEK(0x1FFF827A, cp_state_valid);
        PEEK(0x1FFF828C, cp_stable);
        PEEK(0x1FFF8290, cp_raw);
        PEEK(0x1FFF8384, net485_node_id);
        /* Layout per modbus_send_charge_time @ 0x1e31c:
         *   0x2000C1C6 = seconds, 0x2000C1C8 = minutes, 0x2000C1CA = hours.
         * Earlier code mapped these to the wrong locals and peek printed
         * the trio in ss:hh:mm order. */
        PEEK(0x2000C1C6, charge_s);
        PEEK(0x2000C1C8, charge_m);
        PEEK(0x2000C1CA, charge_h);
        PEEK(0x2000DD44, phase_mode);
#undef PEEK

        const char *cp_label = "?";
        switch (cp_pilot_state) {
        case 12: cp_label = "A (no vehicle)"; break;
        case  9: cp_label = "B (connected)"; break;
        case  6: cp_label = "C (charging)"; break;
        case  0: cp_label = "fault";         break;
        }

        monitor_printf(mon, "Firmware state (read from binary RAM):\n");
        monitor_printf(mon, "  app_state        = %u  (subcode=%u, handler=0x%08X)\n",
                       app_state, app_subcode, state_handler);
        monitor_printf(mon, "  master_slave_flag= %u (%s)\n",
                       master_slave_flag,
                       master_slave_flag ? "slave PCB" : "master PCB");
        monitor_printf(mon, "  phase_mode       = %u (%s)\n",
                       phase_mode,
                       phase_mode == 1 ? "3-phase" : "1-phase or detecting");
        monitor_printf(mon, "  systick_ms       = %u  (0x%08X)\n",
                       systick_ms, systick_ms);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "CP pilot:\n");
        monitor_printf(mon, "  raw=%.2fV  stable=%.2fV  state=%u (%s)  valid=%u\n",
                       cp_raw, cp_stable, cp_pilot_state, cp_label,
                       cp_state_valid);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "RMS measurement:\n");
        monitor_printf(mon, "  freq=%.2fHz  zc_flag=%u  compute_flag=%u\n",
                       mains_freq, zc_flag, compute_flag);
        monitor_printf(mon, "  U_L1/L2/L3       = %6.1f / %6.1f / %6.1f V\n",
                       u_l1, u_l2, u_l3);
        monitor_printf(mon, "  U_aux1/2/3 (L-L) = %6.1f / %6.1f / %6.1f V\n",
                       u_aux1, u_aux2, u_aux3);
        monitor_printf(mon, "  I_L1/L2/L3       = %6.2f / %6.2f / %6.2f A\n",
                       i_l1, i_l2, i_l3);
        monitor_printf(mon, "  P_L1/L2/L3       = %6.1f / %6.1f / %6.1f W"
                       "  (sent to DWIN active-power reg)\n",
                       p_l1, p_l2, p_l3);
        monitor_printf(mon, "  P_L1 cycle/bias  = %.1f / %.1f W"
                       "  (per-cycle and calibration bias)\n",
                       p_l1_cycle, p_l1_bias);
        monitor_printf(mon, "  I_L1 zero offset = %.1f"
                       "  (raw ADC; should be ~2048)\n",
                       i_l1_zero_offset);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "Power & charge session:\n");
        monitor_printf(mon, "  energy (kWh-ish) = %.3f"
                       "  (g_active_power_w — sent to apparent-power"
                       " reg, actually energy)\n", active_power);
        monitor_printf(mon, "  charge_time      = %02u:%02u:%02u (h:m:s)\n",
                       charge_h, charge_m, charge_s);
        monitor_printf(mon, "\n");
        /* Relay drives — read straight from the GPIO PODR shadow.
         * Polarity per PCB trace (project_gpio_pinmap memory):
         *   PD8 (4P contactor): low = energised (HF187F coil pulled to
         *      GND through SOT-89 driver, returns +10VS through e-stop)
         *   PE7 (PE closer):    low = energised (1P NO, connects P1→PE
         *      through 4.7kΩ to inject ~49 mA RCD trip current)
         *   PE14 (PSU inrush bypass): SPDT, selects between NTC inrush
         *      path (high) and nominal 1.6 A fused path (low).  Per
         *      overvoltage_relay_monitor @ 0x142b4: starts HIGH at boot,
         *      flips to LOW after 5 s of V_L1_RMS < 300 V, reverts to
         *      HIGH on V_L1_cycle > 310 V (overvoltage retreat).
         * Status / driver-enable bits co-located:
         *   PA8 = state-machine status bit (HIGH in state 1
         *      vehicle_connected, briefly during relay_enable_charging
         *      transition into state 2, and after 15 min in state 7
         *      slave charging; LOW in idle, auth, charging_active,
         *      first 15 min of charging_slave, e-stop, and disable).
         *      Earlier "CP_CHARGE_EN" naming was wrong — it's LOW
         *      during active charging.  Likely a status LED or
         *      heartbeat to an aux board; PCB schematic to confirm.
         *   PB7 = RCD_SUPPLY_EN — only toggled by relay_enable_charging
         *      (HIGH) and relay_disable_charging (LOW), so HIGH iff a
         *      charging session is active.
         * Aux-contact mirror PD9 (HIGH = main relay energised) is now
         * driven inverted from PD8 by the GPIO feedback model. */
        bool pd8_low  = !((gpio_ports[3].podr >> 8)  & 1);
        bool pe7_low  = !((gpio_ports[4].podr >> 7)  & 1);
        bool pe14_nominal = !((gpio_ports[4].podr >> 14) & 1);
        bool pa8_high  = (gpio_ports[0].podr >> 8)  & 1;
        bool pb7_high  = (gpio_ports[1].podr >> 7)  & 1;
        bool pd9_high  = (gpio_ports[3].podr >> 9)  & 1;
        monitor_printf(mon, "Relays (GPIO PODR shadow):\n");
        monitor_printf(mon, "  4P contactor PD8 = %s  feedback PD9 = %s\n",
                       pd8_low  ? "LOW (energised)" : "HIGH (off)",
                       pd9_high ? "HIGH (closed)"   : "LOW  (open)");
        monitor_printf(mon, "  PE closer    PE7 = %s\n",
                       pe7_low  ? "LOW (energised, RCD trip current flowing)"
                                : "HIGH (off)");
        monitor_printf(mon, "  PSU inrush   PE14= %s\n",
                       pe14_nominal ? "LOW  (nominal 1.6A path)"
                                    : "HIGH (NTC inrush / overvoltage retreat)");
        monitor_printf(mon, "  PA8 status   PA8 = %s"
                       "  (HIGH in state 1/transition; LOW elsewhere — purpose TBD)\n",
                       pa8_high ? "HIGH" : "LOW ");
        monitor_printf(mon, "  RCD_SUPPLY   PB7 = %s\n",
                       pb7_high  ? "HIGH (RCD module powered, charging session active)"
                                 : "LOW  (RCD module off)");
        monitor_printf(mon, "\n");
        monitor_printf(mon, "Switch / config (firmware view):\n");
        monitor_printf(mon, "  net485 node id   = %u\n", net485_node_id);
        monitor_printf(mon, "  charge step sw2  = %u\n", charge_step);
        monitor_printf(mon, "  smartmeter addr  = %u\n", smartmeter_addr);
        monitor_printf(mon, "  max charge A     = %u\n", max_current);
    } else if (strncmp(cmd, "reimpl", 6) == 0) {
        /* `world reimpl` — sibling of `world peek` for the C
         * re-implementation in firmware/src/.  The peek above reads
         * the original firmware's RAM layout (0x1FFF8xxx etc); for
         * our re-impl the linker assigns different addresses, so
         * peek's numbers are bogus zeros there.
         *
         * The re-impl publishes a const symbol table at flash 0x76020
         * (see firmware/src/debug/reimpl_symtab.c + linker section
         * `.reimpl_symtab`) with magic "PMER" + version + pointers to
         * every global we want to inspect.  Read the table once, then
         * dereference each pointer — survives any .bss/.data shuffle
         * across re-impl rebuilds without HMP edits. */
#define REIMPL_SYMTAB_FLASH_ADDR  0x00076020u
#define REIMPL_SYMTAB_MAGIC       0x52454D50u   /* "PMER" little-endian */
        struct __attribute__((packed)) {
            uint32_t magic;
            uint16_t version;
            uint16_t struct_size;
            uint32_t p_app_state_current;
            uint32_t p_app_state_subcode;
            uint32_t p_state_handler_ptr;
            uint32_t p_error_flags_active;
            uint32_t p_error_flags_historical;
            uint32_t p_cover_channel_state;
            uint32_t p_estop_channel_state;
            uint32_t p_state_transition_timer5;
            uint32_t p_state_transition_timer4;       /* v2+ */
            uint32_t p_usb_connection_state;          /* v3+ */
            uint32_t p_sw2_current_ceiling_A;         /* v4+ */
            uint32_t p_cp_iset_from_smartmeter_A;     /* v4+ */
            uint32_t p_net485_assigned_current_A;     /* v4+ */
            uint32_t p_cp_charge_current_setpoint;    /* v4+ */
            uint32_t p_user_current_limit_A;          /* v4+ */
            uint32_t p_cp_pilot_state;
            uint32_t p_phase_mode_detected;
            uint32_t p_rfid_auth_enabled;
            uint32_t p_max_charge_current_A;
            uint32_t p_rfid_last_uid;
            uint32_t p_rfid_enrolled_uid;
            uint32_t p_u_rms_l1;
            uint32_t p_u_rms_l2;
            uint32_t p_u_rms_l3;
            uint32_t p_i_rms_l1;
            uint32_t p_i_rms_l2;
            uint32_t p_i_rms_l3;
            uint32_t p_active_power_w;
            uint32_t p_tick_count;
        } st;

        if (address_space_read(&address_space_memory,
                               REIMPL_SYMTAB_FLASH_ADDR,
                               MEMTXATTRS_UNSPECIFIED,
                               &st, sizeof(st)) != MEMTX_OK ||
            st.magic != REIMPL_SYMTAB_MAGIC) {
            monitor_printf(mon,
                "Re-impl symbol table not found at 0x%08X (magic mismatch).\n"
                "Run `arm-none-eabi-objdump -s -j .reimpl_symtab build-arm/wallbox_fw`\n"
                "to verify the section was linked; rebuild if missing.\n",
                REIMPL_SYMTAB_FLASH_ADDR);
            return;
        }

        /* Subcommand dispatch.  `world reimpl` with no args (or "show")
         * dumps the live state; `world reimpl error set|clear <N>`
         * writes the re-impl's g_error_flags_active to exercise the
         * ERROR_N → CONFIG_MENU (state 11) path that `world error set`
         * can't reach (that HMP targets the original firmware's RAM
         * at 0x1FFF8340, not the re-impl's). */
        const char *args = cmd + 6;
        while (*args == ' ') args++;
        if (strncmp(args, "error", 5) == 0 &&
            (args[5] == ' ' || args[5] == '\0')) {
            const char *eargs = args + 5;
            while (*eargs == ' ') eargs++;
            int n = 0;
            char op[8] = {0};
            if (sscanf(eargs, "%7s %d", op, &n) < 1 ||
                (strcmp(op, "reset") != 0 &&
                 (n < 1 || n > 32))) {
                monitor_printf(mon,
                    "Usage: world reimpl error <set|clear> <1..32>\n"
                    "       world reimpl error reset\n"
                    "ERROR N maps to bit (N-1) in g_error_flags_active.\n");
                return;
            }
            uint32_t flags = 0;
            address_space_read(&address_space_memory, st.p_error_flags_active,
                               MEMTXATTRS_UNSPECIFIED, &flags, sizeof(flags));
            uint32_t before = flags;
            if (strcmp(op, "set") == 0) {
                flags |=  (1u << (n - 1));
            } else if (strcmp(op, "clear") == 0) {
                flags &= ~(1u << (n - 1));
            } else if (strcmp(op, "reset") == 0) {
                flags = 0;
            } else {
                monitor_printf(mon, "Unknown error op: %s\n", op);
                return;
            }
            address_space_write(&address_space_memory, st.p_error_flags_active,
                                MEMTXATTRS_UNSPECIFIED, &flags, sizeof(flags));
            monitor_printf(mon,
                "re-impl error_flags: 0x%08X → 0x%08X (op=%s, ERROR %d)\n",
                before, flags, op, n);
            return;
        }
        if (strncmp(args, "fastforward", 11) == 0 &&
            (args[11] == ' ' || args[11] == '\0')) {
            /* Back-date g_state_transition_timer4 so auth_check's
             * 15-min (900 000 ms) idle-timeout fires immediately,
             * which transitions IDLE → AUTH_CHECK → VEHICLE_CONNECTED
             * (state 1) → relay_enable_charging → CURRENT_CTRL
             * (state 2).  Requires re-impl symtab version >= 2.
             *
             * Default jump = 900 001 ms (one ms past the threshold)
             * so the next auth_check tick takes the branch. */
            if (st.version < 2u || st.struct_size < (offsetof(typeof(st), p_state_transition_timer4) + 4u)) {
                monitor_printf(mon,
                    "Re-impl symtab version %u doesn't expose timer4 "
                    "(need v2+).  Rebuild firmware/.\n", st.version);
                return;
            }
            const char *fargs = args + 11;
            while (*fargs == ' ') fargs++;
            uint32_t back_ms = 900001u;   /* default */
            if (*fargs != '\0') {
                unsigned long parsed;
                if (sscanf(fargs, "%lu", &parsed) != 1) {
                    monitor_printf(mon,
                        "Usage: world reimpl fastforward [<back_ms>]\n"
                        "       (default 900001 ms = 15 min + 1 s)\n");
                    return;
                }
                back_ms = (uint32_t)parsed;
            }
            uint32_t tick = 0, timer4 = 0;
            address_space_read(&address_space_memory, st.p_tick_count,
                               MEMTXATTRS_UNSPECIFIED, &tick, sizeof(tick));
            timer4 = tick - back_ms;
            address_space_write(&address_space_memory,
                                st.p_state_transition_timer4,
                                MEMTXATTRS_UNSPECIFIED,
                                &timer4, sizeof(timer4));
            monitor_printf(mon,
                "fastforward: g_state_transition_timer4 = 0x%08X "
                "(now-%u ms)\n", timer4, back_ms);
            return;
        }
        if (strncmp(args, "usb", 3) == 0 &&
            (args[3] == ' ' || args[3] == '\0')) {
            /* Fake the USB-stick-attached signal for the
             * service_menu → firmware_update_trigger (state 13)
             * branch.  Sets g_usb_connection_state to 0 or 1.
             * Requires re-impl symtab version >= 3. */
            if (st.version < 3u || st.struct_size <
                (offsetof(typeof(st), p_usb_connection_state) + 4u)) {
                monitor_printf(mon,
                    "Re-impl symtab version %u doesn't expose "
                    "usb_connection_state (need v3+).  Rebuild firmware/.\n",
                    st.version);
                return;
            }
            const char *uargs = args + 3;
            while (*uargs == ' ') uargs++;
            uint8_t val;
            if (strcmp(uargs, "on") == 0)        val = 1u;
            else if (strcmp(uargs, "off") == 0)  val = 0u;
            else {
                monitor_printf(mon,
                    "Usage: world reimpl usb <on|off>\n");
                return;
            }
            address_space_write(&address_space_memory,
                                st.p_usb_connection_state,
                                MEMTXATTRS_UNSPECIFIED,
                                &val, sizeof(val));
            monitor_printf(mon,
                "g_usb_connection_state = %u\n", val);
            return;
        }
        /* fall through to state dump for empty / "show" / unknown args */

        /* app_state is uint16_t (volatile g_app_state_current) — reading
         * 4 bytes here picks up adjacent unrelated globals in the high
         * 16 bits and confuses the state-name switch.  Match the real
         * sizes for everything. */
        uint16_t app_state = 0;
        uint8_t  app_subcode = 0;
        uint32_t handler_ptr = 0;
        uint32_t error_active = 0, error_hist = 0, tick_ms = 0;
        uint32_t timer5 = 0;
        uint8_t  cp_pilot_state = 0, phase_mode = 0;
        uint8_t  cover_state = 0, estop_state = 0;
        uint8_t  rfid_auth_enabled = 0, max_current_A = 0;
        uint8_t  rfid_enrolled_uid[10] = {0};
        uint8_t  rfid_last_uid[10]     = {0};
        uint8_t  sw2_ceiling_A = 0, smartmeter_iset_A = 0;
        uint8_t  net485_assigned_A = 0, cp_setpoint_A = 0;
        uint8_t  user_limit_A = 0;
        bool     have_arbitration = (st.version >= 4u &&
                 st.struct_size >= (offsetof(typeof(st), p_user_current_limit_A) + 4u));
        float    u_l1 = 0, u_l2 = 0, u_l3 = 0;
        float    i_l1 = 0, i_l2 = 0, i_l3 = 0;
        float    active_power = 0;

#define R(p, var) address_space_read(&address_space_memory, (p), \
        MEMTXATTRS_UNSPECIFIED, &(var), sizeof(var))
        R(st.p_app_state_current,       app_state);
        R(st.p_app_state_subcode,       app_subcode);
        R(st.p_state_handler_ptr,       handler_ptr);
        R(st.p_error_flags_active,      error_active);
        R(st.p_error_flags_historical,  error_hist);
        R(st.p_tick_count,              tick_ms);
        R(st.p_state_transition_timer5, timer5);
        R(st.p_cp_pilot_state,          cp_pilot_state);
        R(st.p_phase_mode_detected,     phase_mode);
        R(st.p_cover_channel_state,     cover_state);
        R(st.p_estop_channel_state,     estop_state);
        R(st.p_rfid_auth_enabled,       rfid_auth_enabled);
        R(st.p_max_charge_current_A,    max_current_A);
        R(st.p_rfid_last_uid,           rfid_last_uid);
        R(st.p_rfid_enrolled_uid,       rfid_enrolled_uid);
        R(st.p_u_rms_l1,                u_l1);
        R(st.p_u_rms_l2,                u_l2);
        R(st.p_u_rms_l3,                u_l3);
        R(st.p_i_rms_l1,                i_l1);
        R(st.p_i_rms_l2,                i_l2);
        R(st.p_i_rms_l3,                i_l3);
        R(st.p_active_power_w,          active_power);
        if (have_arbitration) {
            R(st.p_sw2_current_ceiling_A,      sw2_ceiling_A);
            R(st.p_cp_iset_from_smartmeter_A,  smartmeter_iset_A);
            R(st.p_net485_assigned_current_A,  net485_assigned_A);
            R(st.p_cp_charge_current_setpoint, cp_setpoint_A);
            R(st.p_user_current_limit_A,       user_limit_A);
        }
#undef R
#undef REIMPL_SYMTAB_FLASH_ADDR
#undef REIMPL_SYMTAB_MAGIC

        const char *state_name = "?";
        switch (app_state) {
        case  0: state_name = "IDLE_RESET";        break;
        case  1: state_name = "VEHICLE_CONN";      break;
        case  2: state_name = "CURRENT_CTRL";      break;
        case  3: state_name = "EMERGENCY_STOP";    break;
        case  4: state_name = "AUTH_CHECK";        break;
        case  5: state_name = "AUTH_SECONDARY";    break;
        case  6: state_name = "CHARGING_ACTIVE";   break;
        case  7: state_name = "CHARGING_SLAVE";    break;
        case  8: state_name = "CHARGE_STOP_PEND";  break;
        case  9: state_name = "SLAVE_STOP";        break;
        case 10: state_name = "CHARGE_COMPLETE";   break;
        case 11: state_name = "CONFIG_MENU";       break;
        case 12: state_name = "SERVICE_MENU";      break;
        case 13: state_name = "FIRMWARE_UPDATE";   break;
        case 14: state_name = "RFID_AUTH_TOGGLE";  break;
        case 15: state_name = "RFID_ENROLL";       break;
        }
        const char *cp_label = "?";
        switch (cp_pilot_state) {
        case 0x0C: cp_label = "A (no vehicle)"; break;
        case 0x09: cp_label = "B (connected)";  break;
        case 0x06: cp_label = "C (charging)";   break;
        case 0xF4: cp_label = "SETTLING";       break;
        case 0xFF: cp_label = "FAULT";          break;
        }
        const char *phase_label = "?";
        switch (phase_mode) {
        case 0: phase_label = "no voltage / detecting"; break;
        case 1: phase_label = "3-phase 400V";           break;
        case 2: phase_label = "1-phase 230V";           break;
        case 3: phase_label = "mixed";                  break;
        case 4: phase_label = "single (L1 only)";       break;
        }

        monitor_printf(mon, "Re-impl firmware state (from build-arm/wallbox_fw symbol addrs):\n");
        monitor_printf(mon, "  app_state         = %u %s (subcode=%u, handler=0x%08X)\n",
                       app_state, state_name, app_subcode, handler_ptr);
        monitor_printf(mon, "  xTickCount        = %u ms (0x%08X)\n",
                       tick_ms, tick_ms);
        monitor_printf(mon, "  transition_timer5 = %u ms (Δ to tick = %d ms)\n",
                       timer5, (int)(tick_ms - timer5));
        monitor_printf(mon, "  error_flags       = active 0x%08X  historical 0x%08X\n",
                       error_active, error_hist);
        monitor_printf(mon, "  cover_state       = %u%s  estop_state = %u%s\n",
                       cover_state, cover_state == 4 ? " (TRIPPED)" : "",
                       estop_state, estop_state == 4 ? " (TRIPPED)" : "");
        monitor_printf(mon, "  phase_mode        = %u (%s)\n",
                       phase_mode, phase_label);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "CP pilot (decoded):\n");
        monitor_printf(mon, "  state = 0x%02X (%s)\n", cp_pilot_state, cp_label);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "RMS measurement:\n");
        monitor_printf(mon, "  U_L1/L2/L3        = %6.1f / %6.1f / %6.1f V\n",
                       u_l1, u_l2, u_l3);
        monitor_printf(mon, "  I_L1/L2/L3        = %6.2f / %6.2f / %6.2f A\n",
                       i_l1, i_l2, i_l3);
        monitor_printf(mon, "  active_power      = %.1f W\n", active_power);
        monitor_printf(mon, "\n");
        if (have_arbitration) {
            /* Identify which of the four inputs is currently binding
             * the setpoint — useful when chasing why a charge is
             * stuck at, say, 9 A when the smart-meter said 20 A.  All
             * four are in amps; the minimum wins (modulo the special
             * 0x20 = 32 A "unlimited" default that means "no opinion"
             * for the smartmeter/net485 inputs). */
            /* Arbitration is an unconditional min of the four inputs
             * (see arbitrate_charge_current in src/app/arbitration.c) —
             * the smallest one is the binding constraint that pins the
             * setpoint.  We flag which input wins so it's obvious why
             * the setpoint is where it is. */
            const char *binding = "—";
            uint8_t min_val = 0xFF;
            struct { const char *name; uint8_t val; } inputs[] = {
                { "sw2_ceiling",      sw2_ceiling_A     },
                { "user_limit",       user_limit_A      },
                { "smartmeter_iset",  smartmeter_iset_A },
                { "net485_assigned",  net485_assigned_A },
            };
            for (size_t i = 0; i < sizeof(inputs)/sizeof(inputs[0]); i++) {
                if (inputs[i].val <= min_val) {
                    min_val = inputs[i].val;
                    binding = inputs[i].name;
                }
            }
            monitor_printf(mon, "Current arbitration (min wins):\n");
            monitor_printf(mon, "  sw2_ceiling       = %u A\n", sw2_ceiling_A);
            monitor_printf(mon, "  user_limit        = %u A\n", user_limit_A);
            monitor_printf(mon, "  smartmeter_iset   = %u A%s\n", smartmeter_iset_A,
                           smartmeter_iset_A == 0x20 ? "  (default — no Gate485 frames yet)" : "");
            monitor_printf(mon, "  net485_assigned   = %u A%s\n", net485_assigned_A,
                           net485_assigned_A == 0x20 ? "  (default — no Net485 master polls yet)" : "");
            monitor_printf(mon, "  → setpoint        = %u A  (binding: %s)\n",
                           cp_setpoint_A, binding);
            monitor_printf(mon, "\n");
        }
        monitor_printf(mon, "Config / RFID:\n");
        monitor_printf(mon, "  max_charge_A      = %u\n", max_current_A);
        monitor_printf(mon, "  rfid_auth_enabled = %u\n", rfid_auth_enabled);
        monitor_printf(mon, "  enrolled UID      = ");
        for (int i = 0; i < 10; i++) monitor_printf(mon, "%02X", rfid_enrolled_uid[i]);
        monitor_printf(mon, "\n");
        monitor_printf(mon, "  last-seen UID     = ");
        for (int i = 0; i < 10; i++) monitor_printf(mon, "%02X", rfid_last_uid[i]);
        monitor_printf(mon, "\n");
    } else if (strncmp(cmd, "eeprom", 6) == 0) {
        /* Decoded dump of the AT24C02 image that backs the firmware's
         * persistent config (96 used bytes of 256, two-copy redundant
         * layout — see config_load_from_flash @ 0x1e64c). */
        if (!i2c_eeprom) {
            monitor_printf(mon, "EEPROM: device not attached\n");
            return;
        }
        const char *args = cmd + 6;
        while (*args == ' ') args++;
        if (*args == '\0' || strcmp(args, "show") == 0) {
            uint8_t eep[0x60];
            if (at24c02_read_bytes(i2c_eeprom, 0x00, eep, sizeof(eep)) < 0) {
                monitor_printf(mon, "EEPROM: read failed\n");
                return;
            }
            uint8_t computed_primary = 0;
            for (int i = 0; i < 0x2F; i++) computed_primary += eep[i];
            uint8_t computed_mirror = 0;
            for (int i = 0x30; i < 0x5F; i++) computed_mirror += eep[i];
            int mirror_diffs = 0;
            for (int i = 0; i < 0x2F; i++) {
                if (eep[i] != eep[0x30 + i]) mirror_diffs++;
            }

            monitor_printf(mon, "AT24C02 EEPROM image (256 B, 96 B in use):\n\n");
            monitor_printf(mon, "Header\n");
            monitor_printf(mon, "  0x00: 0x%02X  (%s)\n", eep[0x00],
                           eep[0x00] == 0xAA ? "valid" : "INVALID — expected 0xAA");
            monitor_printf(mon, "\nConfig\n");
            monitor_printf(mon, "  0x01 max_charge_current_A           = %u\n",  eep[0x01]);
            monitor_printf(mon, "  0x02 charge_step_sw2                = %u\n",  eep[0x02]);
            monitor_printf(mon, "  0x03 smartmeter_addr                = %u\n",  eep[0x03]);
            monitor_printf(mon, "  0x04 net485_node_id_sw1             = %u\n",  eep[0x04]);
            monitor_printf(mon, "  0x05 charge_resume_auth_bypass_latch= %u\n",  eep[0x05]);
            monitor_printf(mon, "  0x06 rfid_auth_enabled              = %u\n",  eep[0x06]);
            monitor_printf(mon, "\nEnrolled RFID UID (0x07..0x10, 10 B):\n  ");
            for (int i = 0; i < 10; i++) monitor_printf(mon, "%02X", eep[0x07 + i]);
            monitor_printf(mon, " (ASCII '");
            for (int i = 0; i < 10; i++) {
                char c = (char)eep[0x07 + i];
                monitor_printf(mon, "%c", (c >= 0x20 && c < 0x7F) ? c : '.');
            }
            monitor_printf(mon, "')\n");
            monitor_printf(mon, "\nReserved (0x11..0x2E, 30 B):\n  ");
            for (int i = 0x11; i <= 0x2E; i++) monitor_printf(mon, "%02X", eep[i]);
            monitor_printf(mon, "\n");
            monitor_printf(mon, "\nChecksum\n");
            monitor_printf(mon, "  0x2F stored=0x%02X computed=0x%02X (sum of [0x00..0x2E]) → %s\n",
                           eep[0x2F], computed_primary,
                           eep[0x2F] == computed_primary ? "OK" : "MISMATCH");
            monitor_printf(mon, "  0x5F stored=0x%02X computed=0x%02X (sum of [0x30..0x5E]) → %s\n",
                           eep[0x5F], computed_mirror,
                           eep[0x5F] == computed_mirror ? "OK" : "MISMATCH");
            monitor_printf(mon, "\nMirror redundancy: ");
            if (mirror_diffs == 0) {
                monitor_printf(mon, "primary [0x00..0x2E] matches mirror [0x30..0x5E]\n");
            } else {
                monitor_printf(mon, "%d byte(s) differ between primary and mirror\n",
                               mirror_diffs);
            }
        } else {
            monitor_printf(mon, "Usage: world eeprom show\n");
        }
    } else if (strncmp(cmd, "reset", 5) == 0 &&
               (cmd[5] == '\0' || cmd[5] == ' ')) {
        /*   world reset         soft reset (default — NVIC SYSRESETREQ
         *                       equivalent; RAM and flash persist)
         *   world reset hard    hard reset (power-cycle equivalent;
         *                       SRAM3+SRAM12 wiped and flash reloaded
         *                       from the kernel file so in-session EFM
         *                       programming reverts)
         * World model state (voltages, RFID, rotary, …) survives both
         * — it represents the physical environment the simulator
         * exposes, not on-chip state. */
        const char *args = cmd + 5;
        while (*args == ' ') args++;
        if (*args == '\0') {
            monitor_printf(mon,
                "Soft-resetting wallbox (SYSRESETREQ-equivalent)...\n");
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        } else if (strcmp(args, "hard") == 0) {
            monitor_printf(mon,
                "Hard-resetting wallbox (RAM wipe + flash reload + reset)...\n");
            uswb11a2_request_hard_reset();
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        } else {
            monitor_printf(mon,
                "Usage: world reset [hard]\n");
        }
    } else if (strncmp(cmd, "flash", 5) == 0 &&
               (cmd[5] == '\0' || cmd[5] == ' ')) {
        /*   world flash show     — list overlaid sectors
         *   world flash reset    — wipe the overlay file and reload
         *                          kernel into the flash MR
         * No-op when no -flash-overlay was given. */
        if (s->flash_overlay_fd < 0) {
            monitor_printf(mon,
                "flash overlay not configured (use -flash-overlay <file>)\n");
            return;
        }
        const char *args = cmd + 5;
        while (*args == ' ') args++;

        if (strcmp(args, "show") == 0) {
            unsigned count = 0;
            monitor_printf(mon, "Flash overlay: %s\n",
                           s->flash_overlay_path);
            monitor_printf(mon, "Bitmap: 0x%016" PRIx64 "\n",
                           s->flash_overlay_bitmap);
            monitor_printf(mon, "Overlaid sectors (8 KB each):\n");
            for (unsigned n = 0; n < FLASH_OVERLAY_NUM_SECTORS; n++) {
                if (s->flash_overlay_bitmap & (1ULL << n)) {
                    monitor_printf(mon,
                        "  sector %2u  flash 0x%05x..0x%05x\n", n,
                        n * EFM_FLASH_SECTOR_SIZE,
                        (n + 1) * EFM_FLASH_SECTOR_SIZE - 1);
                    count++;
                }
            }
            monitor_printf(mon, "Total: %u/%u sector%s\n",
                           count, FLASH_OVERLAY_NUM_SECTORS,
                           count == 1 ? "" : "s");
        } else if (strcmp(args, "reset") == 0) {
            if (ftruncate(s->flash_overlay_fd,
                          FLASH_OVERLAY_HEADER_SIZE) != 0) {
                monitor_printf(mon,
                    "flash overlay reset: ftruncate failed: %s\n",
                    strerror(errno));
                return;
            }
            s->flash_overlay_bitmap = 0;
            if (!flash_overlay_write_header(s)) {
                monitor_printf(mon,
                    "flash overlay reset: header rewrite failed\n");
                return;
            }
            uswb11a2_reload_kernel();
            monitor_printf(mon,
                "Flash overlay wiped; kernel reloaded into flash MR.\n");
        } else if (strncmp(args, "poke", 4) == 0) {
            /* Debug: direct byte write at <addr>.  Overwrites — does
             * NOT model real-flash AND-merge semantics (the real EFM
             * trap path still does, this helper deliberately doesn't).
             * Used to exercise the overlay file without driving a
             * full firmware EFM sequence; if you want byte 0x42 at
             * <addr>, you get 0x42. */
            uint32_t addr = 0;
            uint32_t byte = 0;
            const char *p = args + 4;
            while (*p == ' ') p++;
            if (sscanf(p, "%i %i", &addr, &byte) != 2 ||
                addr >= HC32F460_FLASH_SIZE || byte > 0xFF) {
                monitor_printf(mon,
                    "Usage: world flash poke <addr> <byte> "
                    "(addr < 0x80000, byte 0..0xFF)\n");
                return;
            }
            uint8_t *ram = memory_region_get_ram_ptr(&s->flash);
            uint8_t cur = ram[addr];
            ram[addr] = (uint8_t)byte;
            memory_region_set_dirty(&s->flash, addr, 1);
            unsigned sector_idx = addr / EFM_FLASH_SECTOR_SIZE;
            unsigned byte_off   = addr & (EFM_FLASH_SECTOR_SIZE - 1);
            flash_overlay_record_write(s, sector_idx, byte_off, 1);
            monitor_printf(mon,
                "flash[0x%05x]: 0x%02x -> 0x%02x (sector %u%s)\n",
                addr, cur, (uint8_t)byte, sector_idx,
                (s->flash_overlay_bitmap & (1ULL << sector_idx))
                    ? ", overlaid" : "");
        } else {
            monitor_printf(mon,
                "Usage: world flash <show|reset|poke <addr> <byte>>\n");
        }
    } else if (strncmp(cmd, "led", 3) == 0 &&
               (cmd[3] == '\0' || cmd[3] == ' ')) {
        /* `world led [raw]` — read the firmware's per-LED RGB+brightness
         * buffer at 0x2000DBC0 (14 LEDs × 8 bytes: R, G, B, brightness
         * each as u16 LE).
         *
         *   world led       human-readable: group consecutive LEDs by
         *                   colour name (off / white / red / yellow /
         *                   green / cyan / blue / magenta) and show
         *                   brightness as percent.
         *   world led raw   per-LED R/G/B/brightness hex table (debug).
         *
         * The firmware writes these via led_set_rgb_by_appstate
         * @ flash 0x21168, then DMA-streams a WS2812B-encoded bit
         * pattern out to the LED strip GPIO.  ws2812b_encode_led uses
         * brightness as a percent: out = (channel * brightness) / 100. */
        const char *args = cmd + 3;
        while (*args == ' ') args++;
        bool want_raw = false;
        if (strcmp(args, "raw") == 0) {
            want_raw = true;
        } else if (*args != '\0') {
            monitor_printf(mon, "Usage: world led [raw]\n");
            return;
        }

        enum { LED_COUNT = 14, LED_STRIDE = 8, LED_BUF_BASE = 0x2000DBC0 };
        uint8_t raw[LED_COUNT * LED_STRIDE];
        if (address_space_read(&address_space_memory, LED_BUF_BASE,
                               MEMTXATTRS_UNSPECIFIED, raw,
                               sizeof(raw)) != MEMTX_OK) {
            monitor_printf(mon, "led: address_space_read failed\n");
            return;
        }

        if (want_raw) {
            monitor_printf(mon,
                "WS2812B LED strip (14 LEDs @ 0x%08X):\n", LED_BUF_BASE);
            monitor_printf(mon,
                "  LED   R    G    B    brightness\n");
            for (unsigned n = 0; n < LED_COUNT; n++) {
                unsigned o = n * LED_STRIDE;
                uint16_t r = raw[o] | (raw[o + 1] << 8);
                uint16_t g = raw[o + 2] | (raw[o + 3] << 8);
                uint16_t b = raw[o + 4] | (raw[o + 5] << 8);
                uint16_t br = raw[o + 6] | (raw[o + 7] << 8);
                monitor_printf(mon,
                    "  %2u   0x%02x 0x%02x 0x%02x   %u\n",
                    n, r & 0xFF, g & 0xFF, b & 0xFF, br);
            }
        } else {
            monitor_printf(mon,
                "WS2812B LED strip (14 LEDs):\n");
            const char *names[LED_COUNT];
            uint16_t brightness[LED_COUNT];
            for (unsigned n = 0; n < LED_COUNT; n++) {
                unsigned o = n * LED_STRIDE;
                uint8_t r = raw[o];
                uint8_t g = raw[o + 2];
                uint8_t b = raw[o + 4];
                uint16_t br = raw[o + 6] | (raw[o + 7] << 8);
                names[n] = led_color_name(r, g, b, br);
                brightness[n] = br;
            }
            /* Group consecutive LEDs sharing the same colour name AND
             * brightness (for non-off entries).  "off" groups ignore
             * brightness. */
            unsigned start = 0;
            while (start < LED_COUNT) {
                unsigned end = start;
                bool is_off = (strcmp(names[start], "off") == 0);
                while (end + 1 < LED_COUNT &&
                       strcmp(names[end + 1], names[start]) == 0 &&
                       (is_off || brightness[end + 1] == brightness[start])) {
                    end++;
                }
                if (start == end) {
                    monitor_printf(mon, "  LED  %2u       %-8s",
                                   start, names[start]);
                } else {
                    monitor_printf(mon, "  LEDs %2u..%-2u   %-8s",
                                   start, end, names[start]);
                }
                if (!is_off) {
                    monitor_printf(mon, "  %u%%", brightness[start]);
                }
                monitor_printf(mon, "\n");
                start = end + 1;
            }
        }
    } else if (strncmp(cmd, "wdt", 3) == 0 &&
               (cmd[3] == '\0' || cmd[3] == ' ')) {
        /*   world wdt            — decoded WDT state
         *   world wdt trip       — fast-forward deadline to now (fires
         *                          the timer callback immediately for
         *                          trip-handler testing).  Firmware
         *                          chose CR=0x800101D3 → ~14.9 h period
         *                          with a refresh window in the last
         *                          25 %, so an organic trip is not
         *                          observable in a short test run. */
        const char *args = cmd + 3;
        while (*args == ' ') args++;
        HC32F460State *soc = g_hc32f460_soc;
        if (strcmp(args, "trip") == 0) {
            if (!soc->wdt_started) {
                monitor_printf(mon, "wdt: not started — write CR first\n");
                return;
            }
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            soc->wdt_deadline_ns = now;
            timer_mod(soc->wdt_timer, now);
            monitor_printf(mon, "wdt: deadline forced to now; timer will fire\n");
            return;
        } else if (*args != '\0') {
            monitor_printf(mon, "Usage: world wdt [trip]\n");
            return;
        }
        monitor_printf(mon,
            "Watchdog Timer (HC32F460 WDT @ 0x%08X):\n", HC32F460_WDT_BASE);
        if (!soc->wdt_started) {
            monitor_printf(mon, "  state: not started (firmware hasn't written CR)\n");
            return;
        }
        unsigned cycle_idx = soc->wdt_cr & 0xFu;
        unsigned div_idx   = (soc->wdt_cr >> 4) & 0xFu;
        unsigned win_idx   = (soc->wdt_cr >> 8) & 0xFu;
        /* Per HC32F460 datasheet + hc32_ll_wdt.h:
         *   bit 16 SLPOFF: 0 = count in sleep, 1 = stop in sleep
         *   bit 31 ITS:    0 = exception triggers interrupt, 1 = reset */
        bool slpoff_stop  = (soc->wdt_cr >> 16) & 1;
        bool its_reset    = (soc->wdt_cr >> 31) & 1;
        uint32_t cycle = cycle_idx < ARRAY_SIZE(wdt_count_cycle_table)
                         ? wdt_count_cycle_table[cycle_idx] : 0;
        uint16_t div   = wdt_clock_div_table[div_idx];
        monitor_printf(mon,
            "  CR  = 0x%08x\n", soc->wdt_cr);
        monitor_printf(mon,
            "    count_cycle    = %u (idx %u)\n", cycle, cycle_idx);
        monitor_printf(mon,
            "    clock_div      = %u (idx 0x%x)\n", div, div_idx);
        monitor_printf(mon,
            "    refresh_window = 0x%x\n", win_idx);
        monitor_printf(mon,
            "    sleep_mode     = %s\n",
            slpoff_stop ? "stop counting in sleep"
                        : "continue counting in sleep");
        monitor_printf(mon,
            "    trigger_type   = %s\n",
            its_reset ? "reset" : "interrupt");
        monitor_printf(mon,
            "  period = %.3f s  (LRC %u Hz)\n",
            soc->wdt_period_ns / 1e9, HC32F460_WDT_LRC_HZ);
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        int64_t rem = soc->wdt_deadline_ns - now;
        if (rem < 0) rem = 0;
        monitor_printf(mon,
            "  remaining = %.3f s\n", rem / 1e9);
        monitor_printf(mon,
            "  refresh_state = %s\n",
            soc->wdt_rr_state == 0 ? "idle (awaiting 0x0123)"
                                   : "key1 seen (awaiting 0x3210)");
        monitor_printf(mon,
            "  tripped = %s\n",
            soc->wdt_tripped ? "YES (refresh missed at least once)" : "no");
    } else if (strncmp(cmd, "show", 4) == 0) {
        const char *cp_state;
        if (w->cp_voltage >= 10.5) cp_state = "A (no vehicle)";
        else if (w->cp_voltage >= 7.5) cp_state = "B (connected)";
        else if (w->cp_voltage >= 4.5) cp_state = "C (charging)";
        else cp_state = "Fault";
        monitor_printf(mon, "World model state:\n");
        monitor_printf(mon, "  Voltage: L1=%.1f V  L2=%.1f V  L3=%.1f V\n",
                       w->v_rms_l1, w->v_rms_l2, w->v_rms_l3);
        monitor_printf(mon, "  Current: %.1f A\n", w->i_rms);
        monitor_printf(mon, "  PE: %s\n", w->pe_intact ? "intact" : "broken");
        monitor_printf(mon, "  CP: %.1fV — %s\n", w->cp_voltage, cp_state);
        monitor_printf(mon, "  Temperature: %.1f °C (NTC raw 0x%03x)\n",
                       w->temperature_c,
                       world_temp_to_adc_raw(w->temperature_c));
        monitor_printf(mon, "  Phase: %.3f rad (50 Hz)\n", w->phase);
        monitor_printf(mon, "  Rotary: node=%d current-max=%d meter=%d%d role=%s\n",
                       w->rotary_node_id, w->rotary_current_step,
                       w->rotary_meter_tens, w->rotary_meter_ones,
                       w->rotary_role_slave ? "slave" : "master");
    } else {
        monitor_printf(mon, "Unknown subcommand: %s\n", cmd);
        monitor_printf(mon, "Usage: world voltage|current|temp|pe|"
                       "connect|disconnect|charge|stop|fault|rfid|eeprom|cover|button|select|estop|rotary|error|peek|reimpl|show|reset|flash|led|wdt\n");
    }
}

static inline int world_voltage_raw(double v_rms, double phase, double phase_offset)
{
    if (v_rms == 0.0) {
        return WORLD_ADC_MIDPOINT;
    }
    double v_peak = v_rms * WORLD_SQRT2;
    double v_inst = v_peak * sin(phase + phase_offset);
    return (int)(WORLD_ADC_MIDPOINT + v_inst / WORLD_VOLTAGE_SCALE);
}

static inline int world_current_raw(double i_rms, double phase, double phase_offset)
{
    if (i_rms == 0.0) {
        return WORLD_ADC_MIDPOINT;
    }
    double i_peak = i_rms * WORLD_SQRT2;
    double i_inst = i_peak * sin(phase + phase_offset);
    return (int)(WORLD_ADC_MIDPOINT + i_inst / WORLD_CURRENT_SCALE);
}

/* NTC raw-ADC ↔ °C table — verbatim from firmware flash 0x2663C
 * (raw u16) / 0x2665C (degC float).  Indexed from cold to hot:
 * raw values descend, °C values ascend.  Used by the firmware's
 * adc_ntc_to_temp_degC for forward lookup; we use it for the
 * inverse here so a °C set via `world temp` round-trips cleanly
 * through the firmware's averaging + threshold logic. */
static const struct { uint16_t raw; double degc; } world_ntc_table[] = {
    { 3685, -30.0 }, { 3401, -20.0 }, { 3012, -10.0 }, { 2543,   0.0 },
    { 2045,  10.0 }, { 1575,  20.0 }, { 1176,  30.0 }, {  860,  40.0 },
    {  623,  50.0 }, {  451,  60.0 }, {  327,  70.0 }, {  240,  80.0 },
    {  177,  90.0 }, {  132, 100.0 }, {  115, 105.0 },
};

#define WORLD_NTC_TABLE_SIZE \
    (sizeof(world_ntc_table) / sizeof(world_ntc_table[0]))

/* Map °C → 12-bit raw ADC value via inverse linear interpolation on
 * the firmware's NTC table.  Clamps to the table endpoints. */
static uint16_t world_temp_to_adc_raw(double temp_c)
{
    if (temp_c <= world_ntc_table[0].degc) {
        return world_ntc_table[0].raw;
    }
    for (unsigned i = 1; i < WORLD_NTC_TABLE_SIZE; i++) {
        if (temp_c <= world_ntc_table[i].degc) {
            const double t0 = world_ntc_table[i - 1].degc;
            const double t1 = world_ntc_table[i].degc;
            const double r0 = world_ntc_table[i - 1].raw;
            const double r1 = world_ntc_table[i].raw;
            double frac = (temp_c - t0) / (t1 - t0);
            double raw  = r0 + frac * (r1 - r0);
            if (raw < 0)     raw = 0;
            if (raw > 65535) raw = 65535;
            return (uint16_t)raw;
        }
    }
    return world_ntc_table[WORLD_NTC_TABLE_SIZE - 1].raw;
}

/**
 * hc32f460_world_generate_sample - Generate one ADC sample and write to
 * ADC DR registers, then trigger DMA transfers.
 *
 * Called from the TMRA5 (index 4) tick callback at 10 kHz.
 *
 * ADC1 DR mapping (offset 0x50, 16 DRs):
 *   DR2  = PE loop ch1       DR3  = PE loop ch2
 *   DR4  = Current L2        DR5  = Current L1
 *   DR6  = Temperature       DR7  = DC channel 0
 *   DR8  = Voltage L2        DR9  = Voltage L1
 *   DR14 = Current L3        DR15 = Voltage L3
 *
 * ADC2 DR6 (offset 0x5C): auxiliary DC measurement (0 in idle)
 */
static void hc32f460_world_generate_sample(HC32F460State *s)
{
    WorldModelState *w = &s->world;
    uint8_t *adc1 = (uint8_t *)s->adc_regs[0];
    uint8_t *adc2 = (uint8_t *)s->adc_regs[1];

    /* Generate raw ADC values for the three phase-to-neutral voltage
     * inputs.  The firmware derives line-to-line RMS values
     * (g_u_l1_l2_rms, g_u_l2_l3_rms, g_u_l3_l1_rms) in software from
     * the L-N instantaneous samples — they are NOT separate ADC
     * channels, so the world model does not need to write them. */
    uint16_t v_l1 = (uint16_t)world_voltage_raw(w->v_rms_l1, w->phase, WORLD_PHASE_L1);
    uint16_t v_l2 = (uint16_t)world_voltage_raw(w->v_rms_l2, w->phase, WORLD_PHASE_L2);
    uint16_t v_l3 = (uint16_t)world_voltage_raw(w->v_rms_l3, w->phase, WORLD_PHASE_L3);

    /* Current: ANDed with the 4P contactor state.  PD8 LOW = main
     * contactor energised (closed); PD8 HIGH = open.  When the contactor
     * is open the supply path is physically broken, so no current flows
     * regardless of what the EV or the world model wishes for.  This
     * mirrors real hardware and prevents the firmware from seeing
     * phantom current immediately after a relay drop / before
     * `relay_enable_charging` actually closes the contacts.
     *
     * Same AND with the e-stop button (PB2 active-low): pressing it
     * physically interrupts the +10VS return for the coil regardless
     * of PD8, so the contactor opens and current stops. */
    bool pd8_low = !((gpio_ports[3].podr >> 8) & 1);
    bool pb2_low = !((gpio_ports[1].podr >> 2) & 1);
    bool relay_closed = pd8_low && !pb2_low;
    double i_eff = relay_closed ? w->i_rms : 0.0;
    uint16_t i_l1 = (uint16_t)world_current_raw(i_eff, w->phase, WORLD_PHASE_L1);
    uint16_t i_l2 = (uint16_t)world_current_raw(i_eff, w->phase, WORLD_PHASE_L2);
    uint16_t i_l3 = (uint16_t)world_current_raw(i_eff, w->phase, WORLD_PHASE_L3);

    uint16_t pe_raw = w->pe_intact ? WORLD_PE_RAW_INTACT : 0;
    uint16_t temp = world_temp_to_adc_raw(w->temperature_c);
    uint16_t dc0 = 0;

    /* CP pilot voltage → ADC2 DR6.
     * Firmware calibration: output_mV = raw * 7.14 - 15000.
     * Inverse: raw = (cp_mV + 15000) / 7.14
     *
     * Real CP signal is a 1 kHz ±12 V square wave — modulated to ±9 V
     * (state B) or ±6 V (state C) on the positive half, but always
     * −12 V on the negative half.  The firmware's ADC2 EOC ISR
     * (0x13270) routes alternate samples to two RAM slots based on
     * toggle 0x1FFF80CC, set by the Timer6-PWM rising/falling
     * callbacks: slot 0 (g_adc2_raw) is read by the cp_task_handler
     * short-detector and expects ≈ −12 V; slot 1 (_DAT_1fff8296) is
     * read by the state decoder and expects +V_cp.
     *
     * If we feed both slots the same DC value (the world's cp_voltage)
     * the state decoder works but the short-detector accumulates 300
     * "wrong polarity" samples and trips ERROR 15.  Read the toggle
     * and produce the matching half-wave so both slots see correct
     * values. */
    uint8_t cp_pwm_phase = 0;
    address_space_read(&address_space_memory, 0x1FFF80CC,
                       MEMTXATTRS_UNSPECIFIED, &cp_pwm_phase, 1);
    double cp_v = (cp_pwm_phase == 0) ? -12.0 : w->cp_voltage;
    uint16_t cp_raw = (uint16_t)((cp_v * 1000.0 + 15000.0) / 7.14);

    /* Write to ADC1 DR registers (16-bit, little-endian at offset 0x50) */
    memcpy(&adc1[ADC_DR_OFFSET + 0 * 2], &dc0, 2);      /* DR0: unused */
    memcpy(&adc1[ADC_DR_OFFSET + 2 * 2], &pe_raw, 2);   /* DR2: PE ch1 */
    memcpy(&adc1[ADC_DR_OFFSET + 3 * 2], &pe_raw, 2);   /* DR3: PE ch2 */
    memcpy(&adc1[ADC_DR_OFFSET + 4 * 2], &i_l2, 2);     /* DR4: I_L2 */
    memcpy(&adc1[ADC_DR_OFFSET + 5 * 2], &i_l1, 2);     /* DR5: I_L1 */
    memcpy(&adc1[ADC_DR_OFFSET + 6 * 2], &temp, 2);     /* DR6: Temperature */
    memcpy(&adc1[ADC_DR_OFFSET + 7 * 2], &dc0, 2);      /* DR7: DC0 */
    memcpy(&adc1[ADC_DR_OFFSET + 8 * 2], &v_l2, 2);     /* DR8: V_L2 */
    memcpy(&adc1[ADC_DR_OFFSET + 9 * 2], &v_l1, 2);     /* DR9: V_L1 */
    memcpy(&adc1[ADC_DR_OFFSET + 14 * 2], &i_l3, 2);    /* DR14: I_L3 */
    memcpy(&adc1[ADC_DR_OFFSET + 15 * 2], &v_l3, 2);    /* DR15: V_L3 */

    /* ADC2 DR6: CP pilot voltage measurement */
    memcpy(&adc2[ADC_DR_OFFSET + 6 * 2], &cp_raw, 2);

    /* ADC scan complete — notify through AOS so the firmware's configured
     * DMA channel mapping determines which transfers happen. */
    hc32f460_aos_notify(s, EVT_SRC_ADC1_EOCA);
    hc32f460_aos_notify(s, EVT_SRC_ADC2_EOCA);

    /* Zero-crossing detection on L1 voltage (negative → positive).
     * On real hardware, Timer6 captures on the analog comparator output
     * which is asynchronous to ADC sampling.  We model this by scheduling
     * the capture interrupt from a separate QEMUTimer, decoupled from the
     * TMRA5 callback. */
    w->zc_sample_count++;
    if (w->prev_v_l1_raw < WORLD_ADC_MIDPOINT && v_l1 >= WORLD_ADC_MIDPOINT) {
        w->zc_capture_value = (uint32_t)(w->zc_sample_count * TMR6_ZC_CAPTURE_CLK
                                         / WORLD_ADC_RATE_HZ);
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->zc_timer, now + ZC_TIMER_DELAY_NS);
        w->zc_sample_count = 0;
    }
    w->prev_v_l1_raw = v_l1;

    /* Advance phase accumulator */
    w->phase += w->phase_increment;
    if (w->phase >= 2.0 * M_PI) {
        w->phase -= 2.0 * M_PI;
    }
}

/* ── TimerA (6 units) ──────────────────────────────────────────────
 *
 * HC32F460 TimerA — 16-bit general-purpose timer with compare/capture,
 * PWM output, and hardware event triggering.
 *
 * The wallbox firmware uses TimerA Unit 5 (0x40016000) as the 10 kHz
 * ADC trigger source.  TMRA5 overflow is routed through AOS (Advanced
 * Operating System event controller) to start ADC1 sequence A
 * conversions.
 *
 * Register layout (from CM_TMRA_TypeDef):
 *   0x00  CNTER    Counter value (16-bit)
 *   0x04  PERAR    Period register (16-bit)
 *   0x40  CMPAR1-8 Compare registers (8 channels, 16-bit each, 4-byte stride)
 *   0x80  BCSTRL   Basic control low (START, MODE, DIR, SYNST, CKDIV[7:4])
 *   0x81  BCSTRH   Basic control high (ITENOVF[6], ITENUDFF[5], OVFF[6], UDFF[7])
 *   0x84  HCONR    Hardware count control (16-bit)
 *   0x88  HCUPR    Hardware count-up triggers
 *   0x8C  HCDOR    Hardware count-down triggers
 *   0x90  ICONR    Interrupt control (16-bit)
 *   0x94  ECONR    Event control
 *   0x98  FCONR    Filter control
 *   0x9C  STFLR    Status flags (16-bit)
 */

/* Register offsets */
#define TMRA_CNTER    0x00
#define TMRA_PERAR    0x04
#define TMRA_CMPAR1   0x40
#define TMRA_BCSTRL   0x80
#define TMRA_BCSTRH   0x81
#define TMRA_ICONR    0x90
#define TMRA_STFLR    0x9C

/* BCSTRL bits */
#define TMRA_BCSTRL_START     (1u << 0)
#define TMRA_BCSTRL_MODE      (1u << 1)   /* 0=sawtooth, 1=triangle */
#define TMRA_BCSTRL_DIR       (1u << 2)   /* 0=count down, 1=count up */
#define TMRA_BCSTRL_CKDIV_POS 4
#define TMRA_BCSTRL_CKDIV_MSK (0xFu << TMRA_BCSTRL_CKDIV_POS)

/* BCSTRH bits (offset 0x81) */
#define TMRA_BCSTRH_ITENOVF   (1u << 6)   /* Overflow interrupt enable */
#define TMRA_BCSTRH_ITENUDF   (1u << 5)   /* Underflow interrupt enable */
#define TMRA_BCSTRH_OVFF      (1u << 6)   /* Overflow flag */
#define TMRA_BCSTRH_UDFF      (1u << 7)   /* Underflow flag */

/* Clock divider LUT: CKDIV field value → divisor */
static const uint32_t tmra_ckdiv_table[] = {
    1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024
};

/* INTC interrupt source IDs for TimerA overflow (per unit) */
static const int tmra_src_ovf[HC32F460_NUM_TMRA] = {
    256, 257, 258, 259, 260, 261
};

typedef struct {
    int index;
    HC32F460State *soc;
} TMRAOpaque;

static TMRAOpaque tmra_opaque[HC32F460_NUM_TMRA];

static void hc32f460_tmra_tick(void *opaque)
{
    TMRAOpaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;
    uint8_t *regs = s->tmra_regs[idx];
    uint8_t bcstrl = regs[TMRA_BCSTRL];

    /* TMRA5 (idx 4): 10 kHz ADC trigger — generate world sample.
     * Only generate samples if the ADC/DMA pipeline is actually configured
     * (AOS has ADC1_EOCA routed to a DMA channel).  Before DMA init, the
     * world model + AOS scan is wasted work. */
    if (idx == 4) {
        uint32_t trgsel;
        memcpy(&trgsel, &s->aos_regs[AOS_DMA1_TRGSEL0], 4);
        if ((trgsel & 0x1FF) == EVT_SRC_ADC1_EOCA) {
            hc32f460_world_generate_sample(s);
        }
    }

    /* Set overflow flag in BCSTRH */
    regs[TMRA_BCSTRH] |= TMRA_BCSTRH_OVFF;

    /* Fire INTC source if overflow interrupt enabled */
    if (regs[TMRA_BCSTRH] & TMRA_BCSTRH_ITENOVF) {
        hc32f460_intc_fire_source(s, tmra_src_ovf[idx]);
    }

    /* Reschedule if still running */
    if (!(bcstrl & TMRA_BCSTRL_START)) {
        return;
    }

    uint32_t ckdiv_field = (bcstrl & TMRA_BCSTRL_CKDIV_MSK)
                           >> TMRA_BCSTRL_CKDIV_POS;
    uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmra_ckdiv_table))
                     ? tmra_ckdiv_table[ckdiv_field] : 1;
    uint16_t perar;
    memcpy(&perar, &regs[TMRA_PERAR], sizeof(perar));

    /* Triangle mode (MODE=1): period = 2×PERAR PCLK1 cycles.
     * Sawtooth mode (MODE=0): period = (PERAR+1) PCLK1 cycles.
     * Use PCLK1 frequency (post-PLL) for correct timer rate. */
    int64_t period_ticks;
    if (bcstrl & TMRA_BCSTRL_MODE) {
        period_ticks = (int64_t)perar * 2;
    } else {
        period_ticks = (int64_t)(perar + 1);
    }

    int64_t period_ns = (period_ticks * ckdiv * 1000000000LL)
                        / HC32F460_PCLK1_FRQ;
    if (period_ns < 1000) {
        period_ns = 1000;  /* floor at 1 µs */
    }

    timer_mod(s->tmra_timer[idx],
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
}

static void hc32f460_tmra_update_timer(HC32F460State *s, int idx)
{
    uint8_t *regs = s->tmra_regs[idx];
    uint8_t bcstrl = regs[TMRA_BCSTRL];

    if (bcstrl & TMRA_BCSTRL_START) {
        uint32_t ckdiv_field = (bcstrl & TMRA_BCSTRL_CKDIV_MSK)
                               >> TMRA_BCSTRL_CKDIV_POS;
        uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmra_ckdiv_table))
                         ? tmra_ckdiv_table[ckdiv_field] : 1;
        uint16_t perar;
        memcpy(&perar, &regs[TMRA_PERAR], sizeof(perar));

        int64_t period_ticks;
        if (bcstrl & TMRA_BCSTRL_MODE) {
            period_ticks = (int64_t)perar * 2;
        } else {
            period_ticks = (int64_t)(perar + 1);
        }

        int64_t period_ns = (period_ticks * ckdiv * 1000000000LL)
                            / HC32F460_PCLK1_FRQ;
        if (period_ns < 1000) {
            period_ns = 1000;
        }

        timer_mod(s->tmra_timer[idx],
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
    } else {
        timer_del(s->tmra_timer[idx]);
    }
}

static uint64_t hc32f460_tmra_read(void *opaque, hwaddr offset, unsigned size)
{
    TMRAOpaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;

    if (offset + size <= HC32F460_TMRA_REG_SIZE) {
        uint64_t val = 0;
        memcpy(&val, &s->tmra_regs[idx][offset], size);
        return val;
    }
    return 0;
}

static void hc32f460_tmra_write(void *opaque, hwaddr offset,
                                 uint64_t value, unsigned size)
{
    TMRAOpaque *t = opaque;
    HC32F460State *s = t->soc;
    int idx = t->index;

    if (offset + size > HC32F460_TMRA_REG_SIZE) {
        return;
    }

    uint8_t old_bcstrl = s->tmra_regs[idx][TMRA_BCSTRL];

    /* Store the value */
    memcpy(&s->tmra_regs[idx][offset], &value, size);

    /* Check if START bit changed (BCSTRL is at offset 0x80) */
    if (offset <= TMRA_BCSTRL && offset + size > TMRA_BCSTRL) {
        uint8_t new_bcstrl = s->tmra_regs[idx][TMRA_BCSTRL];
        if ((new_bcstrl ^ old_bcstrl) & TMRA_BCSTRL_START) {
            hc32f460_tmra_update_timer(s, idx);
        }
    }

    /* Period changed while running */
    if (offset <= TMRA_PERAR && offset + size > TMRA_PERAR) {
        if (s->tmra_regs[idx][TMRA_BCSTRL] & TMRA_BCSTRL_START) {
            hc32f460_tmra_update_timer(s, idx);
        }
    }
}

static const MemoryRegionOps hc32f460_tmra_ops = {
    .read = hc32f460_tmra_read,
    .write = hc32f460_tmra_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── I2C (3 units) ──────────────────────────────────────────────────
 *
 * HC32F460 I2C controller.  The wallbox firmware uses I2C for:
 *   - AT24C02 EEPROM (configuration storage)
 *   - MFRC522 RFID reader (at I2C address 0x50)
 *
 * Register layout (from CM_I2C_TypeDef):
 *   0x00  CR1    Control register 1
 *   0x04  CR2    Control register 2
 *   0x08  CR3    Control register 3 (slave address, 10-bit mode)
 *   0x0C  CR4    Control register 4
 *   0x10  SLR0   Slave address register 0
 *   0x14  SLR1   Slave address register 1
 *   0x18  SLTR   SCL timing register
 *   0x1C  SR     Status register (read-only)
 *   0x20  CLR    Status clear (write-only)
 *   0x24  DTR    Data transmit register (8-bit, write-only)
 *   0x28  DRR    Data receive register (8-bit, read-only)
 *   0x2C  CCR    Clock control register
 *   0x30  FLTR   Filter register
 *
 * For emulation: SR reports bus-free + TX-empty to prevent firmware
 * from blocking.  Read/write store for configuration registers.
 */

/* I2C register offsets */
#define I2C_CR1   0x00
#define I2C_CR2   0x04
#define I2C_CR3   0x08
#define I2C_CR4   0x0C
#define I2C_SLR0  0x10
#define I2C_SLR1  0x14
#define I2C_SLTR  0x18
#define I2C_SR    0x1C
#define I2C_CLR   0x20
#define I2C_DTR   0x24
#define I2C_DRR   0x28
#define I2C_CCR   0x2C
#define I2C_FLTR  0x30

/* CR1 bits */
#define I2C_CR1_PE       (1u << 0)   /* Peripheral enable */
#define I2C_CR1_RESTART  (1u << 7)   /* Repeated START enable */
#define I2C_CR1_START    (1u << 8)   /* Generate START condition */
#define I2C_CR1_STOP     (1u << 9)   /* Generate STOP condition */
#define I2C_CR1_ACK      (1u << 10)  /* ACK config: 0=ACK, 1=NACK */

/* SR flags */
#define I2C_SR_STARTF   (1u << 0)   /* START condition generated */
#define I2C_SR_TENDF    (1u << 3)   /* Transfer end (byte TX complete) */
#define I2C_SR_STOPF    (1u << 4)   /* STOP condition generated */
#define I2C_SR_RFULLF   (1u << 6)   /* RX buffer full */
#define I2C_SR_TEMPTYF  (1u << 7)   /* TX buffer empty */
#define I2C_SR_ARLOF    (1u << 9)   /* Arbitration lost */
#define I2C_SR_ACKRF    (1u << 10)  /* ACK received (0=ACK from slave, 1=NACK) */
#define I2C_SR_NACKF    (1u << 12)  /* NACK detected */
#define I2C_SR_MSL      (1u << 16)  /* Master mode */
#define I2C_SR_BUSY     (1u << 17)  /* Bus busy */
#define I2C_SR_TRA      (1u << 18)  /* Transmitter mode */

typedef struct {
    int index;
    HC32F460State *soc;
} I2COpaque;

static I2COpaque i2c_opaque[HC32F460_NUM_I2C];

/* ── I2C bus signal-level operations ─────────────────────────────
 *
 * The controller drives SCL/SDA to attached slaves.  Currently one
 * EEPROM slave is supported; set via hc32f460_i2c_attach_eeprom().
 */

void hc32f460_i2c_attach_eeprom(AT24C02State *eeprom);
void hc32f460_i2c_attach_eeprom(AT24C02State *eeprom)
{
    i2c_eeprom = eeprom;
}

/* Drive START: SDA falls while SCL high */
static void i2c_bus_start(void)
{
    if (i2c_eeprom) {
        at24c02_set_sda(i2c_eeprom, true);
        at24c02_set_scl(i2c_eeprom, true);
        at24c02_set_sda(i2c_eeprom, false);  /* START */
        at24c02_set_scl(i2c_eeprom, false);
    }
}

/* Drive STOP: SDA rises while SCL high */
static void i2c_bus_stop(void)
{
    if (i2c_eeprom) {
        at24c02_set_sda(i2c_eeprom, false);
        at24c02_set_scl(i2c_eeprom, true);
        at24c02_set_sda(i2c_eeprom, true);   /* STOP */
    }
}

/* Transmit byte, return true if slave ACK'd */
static bool i2c_bus_tx_byte(uint8_t data)
{
    if (!i2c_eeprom) {
        return false;
    }

    for (int i = 7; i >= 0; i--) {
        at24c02_set_sda(i2c_eeprom, (data >> i) & 1);
        at24c02_set_scl(i2c_eeprom, true);   /* Rising: slave samples */
        at24c02_set_scl(i2c_eeprom, false);  /* Falling: slave updates */
    }

    /* 9th clock: read ACK */
    at24c02_set_sda(i2c_eeprom, true);       /* Release SDA */
    at24c02_set_scl(i2c_eeprom, true);
    bool ack = !at24c02_get_sda(i2c_eeprom); /* ACK = SDA low */
    at24c02_set_scl(i2c_eeprom, false);

    return ack;
}

/* Receive byte, master sends ACK or NACK */
static uint8_t i2c_bus_rx_byte(bool send_ack)
{
    uint8_t data = 0;

    if (!i2c_eeprom) {
        return 0xFF;
    }

    at24c02_set_sda(i2c_eeprom, true);  /* Release for slave to drive */
    for (int i = 7; i >= 0; i--) {
        at24c02_set_scl(i2c_eeprom, true);
        if (at24c02_get_sda(i2c_eeprom)) {
            data |= (1 << i);
        }
        at24c02_set_scl(i2c_eeprom, false);
    }

    /* 9th clock: master ACK/NACK */
    at24c02_set_sda(i2c_eeprom, !send_ack);
    at24c02_set_scl(i2c_eeprom, true);
    at24c02_set_scl(i2c_eeprom, false);
    at24c02_set_sda(i2c_eeprom, true);

    return data;
}

/* ── I2C controller register model ──────────────────────────────── */

static uint32_t i2c_get_sr(HC32F460State *s, int idx)
{
    uint32_t sr;
    memcpy(&sr, &s->i2c_regs[idx][I2C_SR], sizeof(sr));
    return sr;
}

static void i2c_set_sr(HC32F460State *s, int idx, uint32_t sr)
{
    memcpy(&s->i2c_regs[idx][I2C_SR], &sr, sizeof(sr));
}

static uint32_t i2c_get_cr1(HC32F460State *s, int idx)
{
    uint32_t cr1;
    memcpy(&cr1, &s->i2c_regs[idx][I2C_CR1], sizeof(cr1));
    return cr1;
}

static void i2c_set_cr1(HC32F460State *s, int idx, uint32_t cr1)
{
    memcpy(&s->i2c_regs[idx][I2C_CR1], &cr1, sizeof(cr1));
}

static bool i2c_in_read[HC32F460_NUM_I2C];

static uint64_t hc32f460_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    I2COpaque *c = opaque;
    HC32F460State *s = c->soc;
    int idx = c->index;

    switch (offset) {
    case I2C_SR: {
        uint32_t sr = i2c_get_sr(s, idx);
        sr |= I2C_SR_TEMPTYF;  /* Always ready to transmit */
        return sr;
    }
    case I2C_DRR: {
        uint32_t sr = i2c_get_sr(s, idx);
        uint8_t drr = s->i2c_regs[idx][I2C_DRR];
        sr &= ~I2C_SR_RFULLF;
        i2c_set_sr(s, idx, sr);

        /* If in read mode, pre-fetch next byte from slave */
        if (i2c_in_read[idx]) {
            uint32_t cr1 = i2c_get_cr1(s, idx);
            bool send_ack = !(cr1 & I2C_CR1_ACK);
            uint8_t rx = i2c_bus_rx_byte(send_ack);
            s->i2c_regs[idx][I2C_DRR] = rx;
            sr = i2c_get_sr(s, idx);
            sr |= I2C_SR_RFULLF;
            i2c_set_sr(s, idx, sr);
        }
        return drr;
    }
    default:
        if (offset + size <= HC32F460_I2C_SIZE) {
            uint32_t val = 0;
            memcpy(&val, &s->i2c_regs[idx][offset], size);
            return val;
        }
        return 0;
    }
}

static void hc32f460_i2c_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
    I2COpaque *c = opaque;
    HC32F460State *s = c->soc;
    int idx = c->index;

    switch (offset) {
    case I2C_CR1: {
        uint32_t old_cr1 = i2c_get_cr1(s, idx);
        uint32_t new_cr1 = (uint32_t)value;
        uint32_t sr = i2c_get_sr(s, idx);

        memcpy(&s->i2c_regs[idx][I2C_CR1], &value, size);

        /* START requested */
        if ((new_cr1 & I2C_CR1_START) && !(old_cr1 & I2C_CR1_START)) {
            i2c_bus_start();
            sr |= I2C_SR_STARTF | I2C_SR_MSL | I2C_SR_BUSY;
            i2c_in_read[idx] = false;
            new_cr1 &= ~I2C_CR1_START;
            i2c_set_cr1(s, idx, new_cr1);
        }

        /* STOP requested */
        if ((new_cr1 & I2C_CR1_STOP) && !(old_cr1 & I2C_CR1_STOP)) {
            i2c_bus_stop();
            sr |= I2C_SR_STOPF;
            sr &= ~(I2C_SR_MSL | I2C_SR_BUSY | I2C_SR_TRA);
            i2c_in_read[idx] = false;
            new_cr1 &= ~I2C_CR1_STOP;
            i2c_set_cr1(s, idx, new_cr1);
        }

        i2c_set_sr(s, idx, sr);
        break;
    }

    case I2C_CLR: {
        uint32_t sr = i2c_get_sr(s, idx);
        sr &= ~((uint32_t)value);
        i2c_set_sr(s, idx, sr);
        break;
    }

    case I2C_DTR: {
        uint8_t byte = (uint8_t)value;
        bool ack = i2c_bus_tx_byte(byte);
        uint32_t sr = i2c_get_sr(s, idx);

        sr |= I2C_SR_TENDF | I2C_SR_TRA;
        if (ack) {
            sr &= ~(I2C_SR_ACKRF | I2C_SR_NACKF);
        } else {
            sr |= I2C_SR_ACKRF | I2C_SR_NACKF;
        }

        /* Address byte with R bit → switch to receiver mode */
        if (ack && (byte & 1)) {
            i2c_in_read[idx] = true;
            uint32_t cr1 = i2c_get_cr1(s, idx);
            bool send_ack = !(cr1 & I2C_CR1_ACK);
            uint8_t rx = i2c_bus_rx_byte(send_ack);
            s->i2c_regs[idx][I2C_DRR] = rx;
            sr |= I2C_SR_RFULLF;
            sr &= ~I2C_SR_TRA;
        }

        i2c_set_sr(s, idx, sr);
        break;
    }

    case I2C_SR:
    case I2C_DRR:
        /* Read-only registers */
        break;

    default:
        if (offset + size <= HC32F460_I2C_SIZE) {
            memcpy(&s->i2c_regs[idx][offset], &value, size);
        }
        break;
    }
}

static const MemoryRegionOps hc32f460_i2c_ops = {
    .read = hc32f460_i2c_read,
    .write = hc32f460_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ── SoC initialization ─────────────────────────────────────────── */

static const uint32_t usart_bases[HC32F460_NUM_USART] = {
    HC32F460_USART1_BASE,
    HC32F460_USART2_BASE,
    HC32F460_USART3_BASE,
    HC32F460_USART4_BASE,
};

static const char *usart_names[HC32F460_NUM_USART] = {
    "hc32f460.usart1",
    "hc32f460.usart2",
    "hc32f460.usart3",
    "hc32f460.usart4",
};

static const uint32_t tmr6_bases[HC32F460_NUM_TMR6] = {
    HC32F460_TMR6_1_BASE,
    HC32F460_TMR6_2_BASE,
    HC32F460_TMR6_3_BASE,
};

static const char *tmr6_names[HC32F460_NUM_TMR6] = {
    "hc32f460.tmr6_1",
    "hc32f460.tmr6_2",
    "hc32f460.tmr6_3",
};

static const uint32_t tmra_bases[HC32F460_NUM_TMRA] = {
    HC32F460_TMRA_1_BASE,
    HC32F460_TMRA_2_BASE,
    HC32F460_TMRA_3_BASE,
    HC32F460_TMRA_4_BASE,
    HC32F460_TMRA_5_BASE,
    HC32F460_TMRA_6_BASE,
};

static const char *tmra_names[HC32F460_NUM_TMRA] = {
    "hc32f460.tmra_1",
    "hc32f460.tmra_2",
    "hc32f460.tmra_3",
    "hc32f460.tmra_4",
    "hc32f460.tmra_5",
    "hc32f460.tmra_6",
};

/* Default values for static GPIO state — kept here so both instance_init
 * and the cold-reset handler restore the same baseline. */
static const struct {
    uint16_t podr;
    uint16_t poer;
} gpio_port_defaults[GPIO_NUM_PORTS] = {
    { 0xFFFF, 0 },  /* Port A */
    { 0xFFFF, 0 },  /* Port B */
    { 0xDFFF, 0 },  /* Port C */
    { 0xF9FF, 0 },  /* Port D */
    { 0xFFBF, 0 },  /* Port E */
    { 0xFFFF, 0 },  /* Port F */
};

static void hc32f460_soc_init(Object *obj)
{
    HC32F460State *s = HC32F460_SOC(obj);

    object_initialize_child(obj, "armv7m", &s->armv7m, TYPE_ARMV7M);

    /* USBFS host controller — Synopsys DWC2 OTG core.  Wired up below
     * in soc_realize.  The DMA bus is the system memory (the controller
     * sees the same address space as the CPU).  USBFS on the HC32F460
     * is FS-only (12 Mbps); we set usb_version=1 so the port advertises
     * only LOW+FULL speed masks.  Otherwise QEMU's usb-storage attaches
     * at HS, the bus runs at HS, and the FS-mode firmware can't talk
     * to it (every SETUP STALLs). */
    object_initialize_child(obj, "usbfs", &s->usbfs, TYPE_DWC2_USB);
    qdev_prop_set_uint32(DEVICE(&s->usbfs), "usb_version", 1);
    object_property_add_const_link(OBJECT(&s->usbfs), "dma-mr",
                                   OBJECT(get_system_memory()));

    s->sysclk = qdev_init_clock_in(DEVICE(obj), "sysclk", NULL, NULL, 0);
    s->refclk = qdev_init_clock_in(DEVICE(obj), "refclk", NULL, NULL, 0);

    /* INTC SEL registers default to 0x1FF (unassigned) */
    for (int i = 0; i < 128; i++) {
        s->intc_sel[i] = 0x1FF;
    }

    /* CMU backing store: all 0xFF so status bits read as "ready" */
    memset(s->cmu_regs, 0xFF, sizeof(s->cmu_regs));

    /* World model: idle scenario (1-phase 230V, PE intact, no vehicle) */
    hc32f460_world_init(&s->world);

    /* Flash overlay disabled by default; attached later by the board
     * model (uswb11a2.c) after `load_image_targphys` if -flash-overlay
     * was given on the command line. */
    s->flash_overlay_fd = -1;
    s->flash_overlay_bitmap = 0;
    s->flash_overlay_path = NULL;
}

/* Cold reset handler — fired by qemu_system_reset_request() (used by
 * `world reset`).  Re-initializes peripheral backing stores and the
 * world's transient sample-pipeline state so the firmware reboots into
 * a clean GPIO/PCR/timing baseline.
 *
 * User-configurable world fields (v_rms_*, i_rms, cp_voltage, pe_intact,
 * RFID, rotary positions) are preserved deliberately — the operator
 * wants their simulated environment to survive across resets, just like
 * the physical world does for a real wallbox.
 *
 * Without this, after a reset the gpio_ports[] / gpio_cfg_regs[] static
 * state retains pre-reset values (e.g. PD8 still LOW from a charging
 * session, PCR still flagging PE0 as output), and the world's phase
 * accumulator keeps advancing across the reboot.  The first effects
 * the firmware sees are stale relay-feedback mirrors and an off-cycle
 * ZC, which manifest as ERROR 14 (CP voltage incorrect) and ERROR 17
 * (loss of phase) during the early `phase_detect_and_init` window. */
static void hc32f460_soc_reset(DeviceState *dev)
{
    HC32F460State *s = HC32F460_SOC(dev);

    /* Module-scope GPIO state — outputs back to pull-up/external
     * defaults, output-enable cleared. */
    for (int i = 0; i < GPIO_NUM_PORTS; i++) {
        gpio_ports[i].podr = gpio_port_defaults[i].podr;
        gpio_ports[i].poer = gpio_port_defaults[i].poer;
    }

    /* Per-pin PCR backing store — all bits cleared so every pin
     * starts as input (matches HC32F460 reset defaults).  The firmware
     * configures each pin via gpio_configure_pin @ 0x16bac before
     * driving it. */
    memset(s->gpio_cfg_regs, 0, sizeof(s->gpio_cfg_regs));

    /* INTC SEL — back to "unassigned" (no IRQ source mapped). */
    for (int i = 0; i < 128; i++) {
        s->intc_sel[i] = 0x1FF;
    }
    /* Drop any latched per-source level so a re-routed slot starts in
     * the "no IRQ pending" state.  Cheaper than the equivalent per-slot
     * de-assert sweep, since unassigned (0x1FF) sources naturally
     * resolve to level 0 from this zeroed table. */
    memset(intc_source_level, 0, sizeof(intc_source_level));

    /* CMU "ready" status bits stay set after reset. */
    memset(s->cmu_regs, 0xFF, sizeof(s->cmu_regs));

    /* EFM back to locked, no op armed.  Flash content survives the soft
     * reset (RAM-preserved across NVIC SYSRESETREQ on real silicon too). */
    s->efm_unlocked = false;
    s->efm_frmc = 0;
    s->efm_fwmc = 0;

    /* WDT: real silicon resets the watchdog state on every reset.
     * Cancel any pending fire and clear the latched config so the
     * firmware's WDT_Init runs again from scratch. */
    if (s->wdt_timer) {
        timer_del(s->wdt_timer);
    }
    s->wdt_cr          = 0;
    s->wdt_deadline_ns = 0;
    s->wdt_period_ns   = 0;
    s->wdt_rr_state    = 0;
    s->wdt_started     = false;
    s->wdt_tripped     = false;

    /* Reapply the role strap (PF2) from the world's rotary setting,
     * since we just clobbered Port F's PODR. */
    hc32f460_rotary_apply_role();
    hc32f460_rotary_update();

    /* World pipeline state — phase accumulator and ZC tracker reset to
     * boot-clean values so the firmware sees a fresh first cycle.
     * User-set v/i/cp/rfid/rotary fields are intentionally untouched. */
    s->world.phase            = 0.0;
    s->world.prev_v_l1_raw    = WORLD_ADC_MIDPOINT;
    s->world.zc_sample_count  = 0;
    s->world.zc_capture_value = 0;

    /* Real-silicon NVIC SYSRESETREQ resets all peripherals (RAM is
     * preserved but peripheral state isn't).  Without this, an
     * APP-configured ADC→DMA pipeline (CH0 DAR=&s_adc_dma_buf) keeps
     * firing after the soft reset and writes ADC samples into RAM
     * that the bootloader now owns — corrupting FATFS fs->win when
     * it happens to land at the same address.  Reset DMA, AOS, and
     * stop any running TMRA timers. */
    memset(s->dma_regs, 0, sizeof(s->dma_regs));
    memset(s->aos_regs, 0, sizeof(s->aos_regs));
    memset(s->tmra_regs, 0, sizeof(s->tmra_regs));
    for (int i = 0; i < HC32F460_NUM_TMRA; i++) {
        if (s->tmra_timer[i]) {
            timer_del(s->tmra_timer[i]);
        }
    }
    memset(s->tmr6_regs, 0, sizeof(s->tmr6_regs));
    for (int i = 0; i < HC32F460_NUM_TMR6; i++) {
        if (s->tmr6_timer[i]) {
            timer_del(s->tmr6_timer[i]);
        }
    }

    /* USBFS (DWC2 host).  The DWC2 model implements proper
     * resettable phases (dwc2_reset_enter/hold/exit), but our SOC
     * uses legacy reset, which does NOT propagate to child
     * Resettable devices — so HPRT0.PrtPwr and the channel/FIFO
     * state survive `world reset` unless we explicitly drive the
     * child's reset.  Trigger it now so the firmware's USB host
     * stack sees a cold-boot-equivalent controller after every
     * soft reset.  Found via tools/world_reset_canary.py. */
    device_cold_reset(DEVICE(&s->usbfs));
}

static void hc32f460_soc_realize(DeviceState *dev, Error **errp)
{
    HC32F460State *s = HC32F460_SOC(dev);
    MemoryRegion *sys_mem = get_system_memory();
    DeviceState *armv7m;

    /* Expose SoC instance for HMP world commands */
    g_hc32f460_soc = s;

    /* Apply PF2 role strap and initial BCD MUX data pins from world state */
    hc32f460_rotary_apply_role();
    hc32f460_rotary_update();

    /* Auto-release timer for `world button trigger` (PE3 brief press) */
    button_release_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                        button_release_cb, NULL);

    /* Auto-release timer for `world select` (PA10 brief press) */
    select_release_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                        select_release_cb, NULL);

    /* Auto-release timer for `world estop trigger` (PB2 brief press) */
    estop_release_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                       estop_release_cb, NULL);

    /* ── RAM ─────────────────────────────────────────────────── */
    memory_region_init_ram(&s->sram3, OBJECT(dev), "hc32f460.sram3",
                           HC32F460_SRAM3_SIZE, errp);
    if (*errp) return;
    memory_region_add_subregion(sys_mem, HC32F460_SRAM3_BASE, &s->sram3);

    memory_region_init_ram(&s->sram12, OBJECT(dev), "hc32f460.sram12",
                           HC32F460_SRAM12_SIZE, errp);
    if (*errp) return;
    memory_region_add_subregion(sys_mem, HC32F460_SRAM12_BASE, &s->sram12);

    /* ── Flash (rom_device — reads served from host RAM backing,
     *           writes trapped by hc32f460_flash_ops to enforce EFM
     *           erase/program semantics).  uswb11a2.c still memcpy's
     *           the kernel image into the backing via ram_ptr, so the
     *           load path is unchanged. */
    memory_region_init_rom_device(&s->flash, OBJECT(dev),
                                  &hc32f460_flash_ops, s,
                                  "hc32f460.flash",
                                  HC32F460_FLASH_SIZE, errp);
    if (*errp) return;
    memory_region_add_subregion(sys_mem, HC32F460_FLASH_BASE, &s->flash);

    /* ── ARMv7M CPU ──────────────────────────────────────────── */
    armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(armv7m, "num-irq", HC32F460_NUM_IRQ);
    qdev_prop_set_string(armv7m, "cpu-type",
                         ARM_CPU_TYPE_NAME("cortex-m4"));
    qdev_prop_set_bit(armv7m, "vfp", true);
    qdev_prop_set_bit(armv7m, "dsp", true);
    qdev_prop_set_bit(armv7m, "enable-bitband", true);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);
    qdev_connect_clock_in(armv7m, "cpuclk", s->sysclk);
    qdev_connect_clock_in(armv7m, "refclk", s->refclk);
    object_property_set_link(OBJECT(&s->armv7m), "memory",
                             OBJECT(sys_mem), &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), errp);
    if (*errp) return;

    /* ── EFM (0x40010400, 0x400) ────────────────────────────────── */
    memory_region_init_io(&s->efm, OBJECT(dev), &hc32f460_efm_ops,
                          s, "hc32f460.efm", HC32F460_EFM_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_EFM_BASE, &s->efm);

    /* ── AOS (0x40010800, 0x400) ────────────────────────────────── */
    memory_region_init_io(&s->aos, OBJECT(dev), &hc32f460_aos_ops,
                          s, "hc32f460.aos", HC32F460_AOS_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_AOS_BASE, &s->aos);

    /* ── SRAMC ──────────────────────────────────────────────── */
    memory_region_init_io(&s->sramc, OBJECT(dev), &hc32f460_sramc_ops,
                          s, "hc32f460.sramc", HC32F460_SRAMC_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_SRAMC_BASE, &s->sramc);

    /* ── PWC (FCG clock gates) ────────────────────────────────── */
    memory_region_init_io(&s->pwc, OBJECT(dev), &hc32f460_pwc_ops,
                          s, "hc32f460.pwc", HC32F460_PWC_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_PWC_BASE, &s->pwc);

    /* ── WDT (Watchdog Timer) ─────────────────────────────────── */
    memory_region_init_io(&s->wdt, OBJECT(dev), &hc32f460_wdt_ops,
                          s, "hc32f460.wdt", HC32F460_WDT_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_WDT_BASE, &s->wdt);
    s->wdt_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                hc32f460_wdt_timer_cb, s);

    /* DWT cycle counter is modelled inside armv7m.c (architecture
     * feature, not an HC32F460 peripheral).  See dwt-cyccnt block
     * in hw/arm/armv7m.c. */

    /* ── INTC ────────────────────────────────────────────────── */
    memory_region_init_io(&s->intc, OBJECT(dev), &hc32f460_intc_ops,
                          s, "hc32f460.intc", HC32F460_INTC_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_INTC_BASE, &s->intc);

    /* ── GPIO (port data registers) ──────────────────────────── */
    memory_region_init_io(&s->gpio, OBJECT(dev), &hc32f460_gpio_ops,
                          s, "hc32f460.gpio", HC32F460_GPIO_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_GPIO_BASE, &s->gpio);

    /* ── GPIO config (PSPCR + PCR/PFSR) ──────────────────────── */
    memory_region_init_io(&s->gpio_cfg, OBJECT(dev), &hc32f460_gpio_cfg_ops,
                          s, "hc32f460.gpio_cfg", HC32F460_GPIO_CFG_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_GPIO_CFG_BASE, &s->gpio_cfg);

    /* ── PWC upper (FPRC + PWRC) ─────────────────────────────── */
    memory_region_init_io(&s->pwc_ctrl, OBJECT(dev), &hc32f460_pwc_ctrl_ops,
                          s, "hc32f460.pwc_ctrl", HC32F460_PWC_CTRL_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_PWC_CTRL_BASE, &s->pwc_ctrl);

    /* ── CMU ─────────────────────────────────────────────────── */
    memory_region_init_io(&s->cmu, OBJECT(dev), &hc32f460_cmu_ops,
                          s, "hc32f460.cmu", HC32F460_CMU_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_CMU_BASE, &s->cmu);

    /* ── USART (4 instances) ─────────────────────────────────── */
    for (int i = 0; i < HC32F460_NUM_USART; i++) {
        usart_opaque[i].index = i;
        usart_opaque[i].soc = s;
        memory_region_init_io(&s->usart[i], OBJECT(dev), &hc32f460_usart_ops,
                              &usart_opaque[i], usart_names[i],
                              HC32F460_USART_SIZE);
        memory_region_add_subregion(sys_mem, usart_bases[i], &s->usart[i]);
    }

    /* Connect USART4 to first serial chardev (DWIN display PTY) */
    {
        Chardev *chr = serial_hd(0);
        if (chr) {
            qemu_chr_fe_init(&s->usart4_chr, chr, &error_abort);
        }
    }

    /* Connect USART1 to the named "meter" chardev (Gate485 smart-meter
     * bus).  Attach with `-chardev pty,id=meter` or any other QEMU
     * chardev — see tools/gate485_emitter.py for a host-side frame
     * pump.  Keeping it separate from `-serial` (which is the DWIN
     * display path on USART4) means the two backends can't be mixed
     * up by command-line position. */
    {
        Chardev *chr = qemu_chr_find("meter");
        if (chr) {
            qemu_chr_fe_init(&s->usart1_chr, chr, &error_abort);
            qemu_chr_fe_set_handlers(&s->usart1_chr,
                                     hc32f460_usart1_chr_can_receive,
                                     hc32f460_usart1_chr_receive,
                                     NULL, NULL,
                                     s, NULL, true);
        }
    }

    /* Connect USART2 to the named "net485" chardev (Net485 master/
     * slave bus, bidirectional).  Attach with `-net485 <dev>` (PTY,
     * Unix socket connecting to a hub, TCP socket, …).  RX bytes
     * pulse EVT_SRC_USART2_RI; firmware TX bytes are forwarded
     * through the TDR write hook in hc32f460_usart_write.  See
     * tools/net485_emitter.py. */
    {
        Chardev *chr = qemu_chr_find("net485");
        if (chr) {
            qemu_chr_fe_init(&s->usart2_chr, chr, &error_abort);
            qemu_chr_fe_set_handlers(&s->usart2_chr,
                                     hc32f460_usart2_chr_can_receive,
                                     hc32f460_usart2_chr_receive,
                                     NULL, NULL,
                                     s, NULL, true);
        }
    }

    /* Connect USART3 to the named "debug" chardev (Modbus RTU debug
     * bus, bidirectional).  Attach with `-debug <dev>`.  RX bytes
     * pulse EVT_SRC_USART3_RI so `isr_debug_usart3_rxne` runs and
     * feeds bytes into the firmware's Modbus framer; firmware TX
     * (DMA-driven by `modbus_send_response_dma`) is forwarded back
     * through the TDR write hook.  Lets host scripts issue FC03
     * register reads / FC10 writes against the firmware. */
    {
        Chardev *chr = qemu_chr_find("debug");
        if (chr) {
            qemu_chr_fe_init(&s->usart3_chr, chr, &error_abort);
            qemu_chr_fe_set_handlers(&s->usart3_chr,
                                     hc32f460_usart3_chr_can_receive,
                                     hc32f460_usart3_chr_receive,
                                     NULL, NULL,
                                     s, NULL, true);
        }
    }

    /* USART4 TX-complete timer (models byte-on-wire time) */
    s->usart4_tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                      hc32f460_usart4_tx_complete, s);

    /* USART2 TX-complete timer (Net485 — fires TI to clock the next byte) */
    s->usart2_tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                      hc32f460_usart2_tx_complete, s);

    /* USART3 TX-complete timer (Modbus debug — fires TI via AOS for DMA) */
    s->usart3_tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                      hc32f460_usart3_tx_complete, s);

    /* Zero-crossing timer (async to ADC sampling, models Timer6 capture) */
    s->zc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                               hc32f460_zc_timer_cb, s);

    /* ── Cache NVIC IRQ lines for peripheral→NVIC signaling ──── */
    for (int i = 0; i < HC32F460_NUM_IRQ; i++) {
        s->nvic_irq[i] = qdev_get_gpio_in(armv7m, i);
    }

    /* ── Timer6 (3 units) ───────────────────────────────────── */
    for (int i = 0; i < HC32F460_NUM_TMR6; i++) {
        tmr6_opaque[i].index = i;
        tmr6_opaque[i].soc = s;
        memory_region_init_io(&s->tmr6[i], OBJECT(dev), &hc32f460_tmr6_ops,
                              &tmr6_opaque[i], tmr6_names[i],
                              HC32F460_TMR6_SPACING);
        memory_region_add_subregion(sys_mem, tmr6_bases[i], &s->tmr6[i]);

        s->tmr6_timer[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                         hc32f460_tmr6_tick,
                                         &tmr6_opaque[i]);
    }

    /* ── TimerA (6 units) ──────────────────────────────────── */
    for (int i = 0; i < HC32F460_NUM_TMRA; i++) {
        tmra_opaque[i].index = i;
        tmra_opaque[i].soc = s;
        memory_region_init_io(&s->tmra[i], OBJECT(dev), &hc32f460_tmra_ops,
                              &tmra_opaque[i], tmra_names[i],
                              HC32F460_TMRA_SPACING);
        memory_region_add_subregion(sys_mem, tmra_bases[i], &s->tmra[i]);

        s->tmra_timer[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                         hc32f460_tmra_tick,
                                         &tmra_opaque[i]);
    }

    /* ── DMA (2 units) ─────────────────────────────────────── */
    {
        static const uint32_t dma_bases[HC32F460_NUM_DMA] = {
            HC32F460_DMA1_BASE, HC32F460_DMA2_BASE,
        };
        static const char *dma_names[HC32F460_NUM_DMA] = {
            "hc32f460.dma1", "hc32f460.dma2",
        };
        for (int i = 0; i < HC32F460_NUM_DMA; i++) {
            dma_opaque[i].index = i;
            dma_opaque[i].soc = s;
            memory_region_init_io(&s->dma[i], OBJECT(dev), &hc32f460_dma_ops,
                                  &dma_opaque[i], dma_names[i],
                                  HC32F460_DMA_SIZE);
            memory_region_add_subregion(sys_mem, dma_bases[i], &s->dma[i]);
        }
    }

    /* ── ADC (2 units) ─────────────────────────────────────── */
    {
        static const uint32_t adc_bases[HC32F460_NUM_ADC] = {
            HC32F460_ADC1_BASE, HC32F460_ADC2_BASE,
        };
        static const char *adc_names[HC32F460_NUM_ADC] = {
            "hc32f460.adc1", "hc32f460.adc2",
        };
        for (int i = 0; i < HC32F460_NUM_ADC; i++) {
            adc_opaque[i].index = i;
            adc_opaque[i].soc = s;
            memory_region_init_io(&s->adc[i], OBJECT(dev), &hc32f460_adc_ops,
                                  &adc_opaque[i], adc_names[i],
                                  HC32F460_ADC_SIZE);
            memory_region_add_subregion(sys_mem, adc_bases[i], &s->adc[i]);
        }
    }

    /* ── I2C (3 units) ─────────────────────────────────────── */
    {
        static const uint32_t i2c_bases[HC32F460_NUM_I2C] = {
            HC32F460_I2C1_BASE, HC32F460_I2C2_BASE, HC32F460_I2C3_BASE,
        };
        static const char *i2c_names[HC32F460_NUM_I2C] = {
            "hc32f460.i2c1", "hc32f460.i2c2", "hc32f460.i2c3",
        };
        for (int i = 0; i < HC32F460_NUM_I2C; i++) {
            i2c_opaque[i].index = i;
            i2c_opaque[i].soc = s;
            memory_region_init_io(&s->i2c[i], OBJECT(dev), &hc32f460_i2c_ops,
                                  &i2c_opaque[i], i2c_names[i],
                                  HC32F460_I2C_SIZE);
            memory_region_add_subregion(sys_mem, i2c_bases[i], &s->i2c[i]);
        }
    }

    /* ── USBFS (Synopsys DWC2 OTG host) ──────────────────────────
     *
     * HC32F460 USBFS is register-compatible with DWC2; QEMU's stock
     * hcd-dwc2.c handles the controller end and exposes a USB bus
     * "usbfs.0" that stock devices like usb-storage can attach to.
     *
     * Without this device the firmware's bootloader_task_handler
     * polls the unmodeled USBFS MMIO every 5 ms and ends up writing a
     * non-zero garbage value (observed: 0xC0) to _g_usb_connection_state.
     * That mis-routes button-37 short-press in service mode into
     * appstate_firmware_update_trigger (state 0xD), whose
     * nvic_reset_with_magic_erase has an infinite no-yield loop that
     * starves all lower-priority tasks (including DWIN's broadcast
     * task — symptom: USART4 frame counter freezes).  With DWC2
     * properly modeling "no device" (HPRT bit 0 = 0), the USB state
     * machine reports 0 and the service path correctly reaches
     * appstate_rfid_auth_toggle.  Attach a usb-storage stick via
     * `-drive file=stick.img,if=none,id=stick -device
     * usb-storage,bus=usb-bus.0,drive=stick` to drive the actual
     * firmware-update path.
     */
    sysbus_realize(SYS_BUS_DEVICE(&s->usbfs), &error_fatal);
    memory_region_add_subregion(sys_mem, HC32F460_USBFS_BASE,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->usbfs), 0));
    /* Route DWC2's level-triggered IRQ through the INTC mux instead of
     * a hardcoded NVIC slot.  The firmware's `usbh_isr_handler` programs
     * INTC SEL[29] = INT_SRC_USBFS_GLB (event 275) — the slot binding
     * isn't fixed in silicon, the firmware can pick any free NVIC slot.
     * Allocating an irq input that calls the level-mode router lets the
     * INTC SEL register decide which NVIC line actually fires. */
    qemu_irq usbfs_irq = qemu_allocate_irq(hc32f460_intc_usbfs_handler, s, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->usbfs), 0, usbfs_irq);

    /* USBFS system-control register block (0x40055400 + 0x400) — only
     * carries the host/device mode select and a few PHY trim bits.
     * The firmware always picks host mode; reuse the EFM-style read-0
     * / write-noop ops for a quiet stub that doesn't spam LOG_UNIMP. */
    memory_region_init_io(&s->usbfs_sys, OBJECT(dev), &hc32f460_efm_ops,
                          s, "hc32f460.usbfs_sys",
                          HC32F460_USBFS_SYS_SIZE);
    memory_region_add_subregion(sys_mem, HC32F460_USBFS_SYS_BASE,
                                &s->usbfs_sys);

    /* ── Catch-all for unmodeled peripheral space ────────────── */
    create_unimplemented_device("hc32f460.periph",
                                0x40000000, 0x20000000);
}

/* ── VMState (snapshot save/restore) ────────────────────────────────
 *
 * Captured by this VMSD: every peripheral backing-store, the world
 * model, EFM lock state, USART RX FIFOs, INTC routing, peripheral
 * register scratch.
 *
 * Captured automatically by QEMU's standard migration framework
 * (NOT in this VMSD, but worth knowing):
 *   - Flash MR contents — `memory_region_init_rom_device` registers
 *     a RAMBlock that lives on the migration RAM list.  An EFM
 *     write made just before save survives restore exactly.
 *     Verified empirically: poke 0x10000 to 0x55, save, delete the
 *     overlay file, restore → byte is still 0x55 (came from the
 *     snapshot, not the kernel reload or overlay replay).
 *   - SRAM3 + SRAM12 — same mechanism.
 *   - ARMv7M CPU + NVIC + SysTick — their own device VMSDs.
 *
 * NOT captured (deliberately, v1):
 *   - CharFrontends for `-meter` / `-net485` / `-debug` / `-serial`:
 *     QEMU keeps the chardev backend alive across savevm/loadvm; the
 *     external peer (emitter / hub / DWIN reader) may need to
 *     reconnect.  The firmware-side RX FIFOs are saved so any bytes
 *     already buffered survive.
 *   - QEMUTimer pointers (usart{2,3,4}_tx_timer, zc_timer, tmr6/tmra
 *     timers): the post_load hook below re-arms Timer6 + TimerA
 *     from their saved GCONR/BCSTRL registers; USART TX timers and
 *     zc_timer self-re-arm on the next TDR write / ADC sample.
 *   - Flash overlay FILE: lives independently on disk, but the
 *     post_load hook below resyncs it against the snapshot-restored
 *     flash MR.  Every 8 KB sector that differs from the on-disk
 *     kernel is written into the overlay; matching sectors have
 *     their bitmap bit cleared.  A future fresh boot WITHOUT
 *     `-incoming` but WITH the same `-flash-overlay` then produces
 *     a flash MR identical to the one we just restored.
 */
/* The WorldModelState struct mixes doubles, bools, and uints.  Our
 * QEMU build doesn't expose a VMSTATE_DOUBLE/FLOAT64 macro, so we
 * serialise the whole struct as raw bytes.  Safe for the single-host
 * development setup (the layout is determined by our QEMU build, not
 * the firmware ABI); cross-architecture migration is out of scope. */

/* Re-sync the flash overlay file (if one is attached) against the
 * snapshot-restored flash MR.  Without this, the overlay would be
 * stale: it reflects writes made BEFORE save, but the restored flash
 * MR holds the writes that were live at save time.  After this sync
 * the file lists exactly the sectors that differ from the on-disk
 * kernel image — i.e. a fresh boot WITHOUT `-incoming` but WITH the
 * same `-flash-overlay` produces a flash MR identical to the one we
 * just restored.
 *
 * Algorithm: read the kernel image into a temp buffer, walk all 64
 * sectors, and for each one either mark it overlaid + write the
 * sector data, or clear its bit (matches the kernel, no overlay
 * needed).  Then rewrite the 256-byte header so the bitmap reflects
 * the new state. */
static void flash_overlay_resync_after_snapshot(HC32F460State *s)
{
    if (s->flash_overlay_fd < 0) {
        return;
    }
    uint8_t *kernel = g_malloc(HC32F460_FLASH_SIZE);
    if (uswb11a2_read_kernel_bytes(kernel, HC32F460_FLASH_SIZE) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "flash-overlay: cannot re-read kernel for resync; "
                      "the overlay file may now be inconsistent with the "
                      "restored flash MR\n");
        g_free(kernel);
        return;
    }
    uint8_t *flash = memory_region_get_ram_ptr(&s->flash);
    uint64_t new_bitmap = 0;
    unsigned written = 0;
    for (unsigned n = 0; n < FLASH_OVERLAY_NUM_SECTORS; n++) {
        size_t off = n * EFM_FLASH_SECTOR_SIZE;
        if (memcmp(flash + off, kernel + off, EFM_FLASH_SECTOR_SIZE) == 0) {
            continue;   /* matches kernel — no overlay entry needed */
        }
        new_bitmap |= (1ULL << n);
        if (pwrite(s->flash_overlay_fd, flash + off, EFM_FLASH_SECTOR_SIZE,
                   FLASH_OVERLAY_SECTOR_OFFSET(n)) != EFM_FLASH_SECTOR_SIZE) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "flash-overlay: sector %u pwrite during resync "
                          "failed: %s\n", n, strerror(errno));
            continue;
        }
        written++;
    }
    s->flash_overlay_bitmap = new_bitmap;
    flash_overlay_write_header(s);
    qemu_log("flash-overlay: resync after snapshot — %u/%u sector%s "
             "differ from kernel and were written to '%s'\n",
             written, FLASH_OVERLAY_NUM_SECTORS,
             written == 1 ? "" : "s", s->flash_overlay_path);
    g_free(kernel);
}

/* Re-arm Timer6 + TimerA QEMUTimers from their saved register state.
 * VMSTATE captures the register backing stores but the timer-list
 * deadlines themselves are not migrated — without this hook, the
 * firmware sits frozen after loadvm because the 1 ms app tick and
 * 10 kHz ADC trigger never fire.  Each unit's `update_timer` helper
 * reads GCONR (or the TimerA equivalent), decides whether the unit
 * was supposed to be running, and re-schedules accordingly.  Also
 * resyncs the flash overlay file (if any) so it agrees with the
 * just-restored flash MR. */
static int hc32f460_soc_post_load(void *opaque, int version_id)
{
    HC32F460State *s = opaque;
    for (int i = 0; i < HC32F460_NUM_TMR6; i++) {
        hc32f460_tmr6_update_timer(s, i);
    }
    for (int i = 0; i < HC32F460_NUM_TMRA; i++) {
        hc32f460_tmra_update_timer(s, i);
    }
    flash_overlay_resync_after_snapshot(s);
    /* WDT: re-arm to the restored deadline (timers aren't migrated). */
    if (s->wdt_started) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (s->wdt_deadline_ns > now) {
            timer_mod(s->wdt_timer, s->wdt_deadline_ns);
        } else {
            timer_mod(s->wdt_timer, now);   /* fire immediately */
        }
    }
    return 0;
}

static const VMStateDescription vmstate_hc32f460_soc = {
    .name = TYPE_HC32F460_SOC,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hc32f460_soc_post_load,
    .fields = (const VMStateField[]) {
        /* INTC routing + per-source level state */
        VMSTATE_UINT32_ARRAY(intc_sel, HC32F460State, 128),

        /* Peripheral backing stores (raw register state) */
        VMSTATE_UINT8_ARRAY(aos_regs,      HC32F460State, HC32F460_AOS_SIZE),
        VMSTATE_UINT8_ARRAY(cmu_regs,      HC32F460State, HC32F460_CMU_SIZE),
        VMSTATE_UINT8_ARRAY(gpio_cfg_regs, HC32F460State, HC32F460_GPIO_CFG_SIZE),
        VMSTATE_UINT8_ARRAY(pwc_regs,      HC32F460State, HC32F460_PWC_SIZE),
        VMSTATE_UINT8_ARRAY(pwc_ctrl_regs, HC32F460State, HC32F460_PWC_CTRL_SIZE),

        /* EFM lock + mode + overlay bitmap (overlay file is on-disk,
         * not in the snapshot — fd/path re-resolve on load). */
        VMSTATE_BOOL(efm_unlocked, HC32F460State),
        VMSTATE_UINT32(efm_frmc, HC32F460State),
        VMSTATE_UINT32(efm_fwmc, HC32F460State),
        VMSTATE_UINT64(flash_overlay_bitmap, HC32F460State),

        /* WDT (CR, deadline, period, refresh state, sticky flags).
         * The QEMUTimer itself isn't migrated — post_load re-arms
         * from wdt_deadline_ns. */
        VMSTATE_UINT32(wdt_cr, HC32F460State),
        VMSTATE_INT64(wdt_deadline_ns, HC32F460State),
        VMSTATE_INT64(wdt_period_ns, HC32F460State),
        VMSTATE_UINT8(wdt_rr_state, HC32F460State),
        VMSTATE_BOOL(wdt_started, HC32F460State),
        VMSTATE_BOOL(wdt_tripped, HC32F460State),

        /* USART register backing stores + RX FIFOs */
        VMSTATE_UINT32_ARRAY(usart_brr, HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT32_ARRAY(usart_cr1, HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT32_ARRAY(usart_cr2, HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT32_ARRAY(usart_cr3, HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT32_ARRAY(usart_pr,  HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT8_2DARRAY(usart_rx_buf, HC32F460State, HC32F460_NUM_USART, 32),
        VMSTATE_UINT8_ARRAY(usart_rx_head, HC32F460State, HC32F460_NUM_USART),
        VMSTATE_UINT8_ARRAY(usart_rx_tail, HC32F460State, HC32F460_NUM_USART),

        /* I²C + Timer6 + TimerA + DMA + ADC scratch */
        VMSTATE_UINT8_2DARRAY(i2c_regs,  HC32F460State,
                              HC32F460_NUM_I2C, HC32F460_I2C_SIZE),
        VMSTATE_UINT32_2DARRAY(tmr6_regs, HC32F460State,
                               HC32F460_NUM_TMR6, HC32F460_TMR6_REG_SIZE / 4),
        VMSTATE_UINT8_2DARRAY(tmra_regs,  HC32F460State,
                              HC32F460_NUM_TMRA, HC32F460_TMRA_REG_SIZE),
        VMSTATE_UINT32_2DARRAY(dma_regs,  HC32F460State,
                               HC32F460_NUM_DMA, HC32F460_DMA_REG_SIZE / 4),
        VMSTATE_UINT32_2DARRAY(adc_regs,  HC32F460State,
                               HC32F460_NUM_ADC, HC32F460_ADC_REG_SIZE / 4),

        /* World model (external physical environment) — raw bytes */
        VMSTATE_BUFFER_UNSAFE(world, HC32F460State, 0,
                              sizeof(WorldModelState)),

        VMSTATE_END_OF_LIST()
    },
};

static void hc32f460_soc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    dc->realize = hc32f460_soc_realize;
    device_class_set_legacy_reset(dc, hc32f460_soc_reset);
    dc->vmsd = &vmstate_hc32f460_soc;
}

static const TypeInfo hc32f460_soc_info = {
    .name          = TYPE_HC32F460_SOC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HC32F460State),
    .instance_init = hc32f460_soc_init,
    .class_init    = hc32f460_soc_class_init,
};

static void hc32f460_soc_register_types(void)
{
    type_register_static(&hc32f460_soc_info);
}

type_init(hc32f460_soc_register_types)
