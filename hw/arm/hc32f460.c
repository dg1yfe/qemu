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
#include "qapi/error.h"
#include "hw/arm/hc32f460.h"
#include "hw/core/irq.h"
#include "hw/arm/boot.h"
#include "hw/misc/unimp.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "system/address-spaces.h"
#include "system/system.h"

/* ── EFM (Embedded Flash Memory controller) ─────────────────────
 *
 * The firmware checks EFM status before and after flash operations.
 * We return 0xFFFFFFFF for all reads (everything ready/unlocked).
 */

static uint64_t hc32f460_efm_read(void *opaque, hwaddr offset, unsigned size)
{
    return 0xFFFFFFFF;
}

static void hc32f460_efm_write(void *opaque, hwaddr offset,
                                uint64_t value, unsigned size)
{
}

static const MemoryRegionOps hc32f460_efm_ops = {
    .read = hc32f460_efm_read,
    .write = hc32f460_efm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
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
 * For emulation: read/write store lets firmware configure routing.
 * The actual event dispatch is handled by timer/ADC callbacks directly.
 */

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
 */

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

static struct {
    uint16_t podr;
    uint16_t poer;
} gpio_ports[GPIO_NUM_PORTS];

static uint64_t hc32f460_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    int port = offset / GPIO_PORT_SIZE;
    int reg  = offset % GPIO_PORT_SIZE;

    if (port >= GPIO_NUM_PORTS) {
        return 0;
    }

    switch (reg) {
    case 0x00: /* PIDR — loopback from PODR */
        return gpio_ports[port].podr;
    case 0x04: /* PODR */
        return gpio_ports[port].podr;
    case 0x06: /* POER */
        return gpio_ports[port].poer;
    default:
        return 0;
    }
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
    case 0x08: /* POSR — set bits */
        gpio_ports[port].podr |= (uint16_t)value;
        break;
    case 0x0A: /* PORR — reset bits */
        gpio_ports[port].podr &= ~(uint16_t)value;
        break;
    case 0x0C: /* POTR — toggle bits */
        gpio_ports[port].podr ^= (uint16_t)value;
        break;
    default:
        break;
    }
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
 * SR always returns TXE | TC (transmit buffer empty + complete).
 * Writes to TDR are logged as hex output per USART instance.
 */

typedef struct {
    int index;          /* USART instance number (0-3) */
    HC32F460State *soc;
} USARTOpaque;

static USARTOpaque usart_opaque[HC32F460_NUM_USART];

static uint64_t hc32f460_usart_read(void *opaque, hwaddr offset, unsigned size)
{
    USARTOpaque *u = opaque;
    HC32F460State *s = u->soc;
    int idx = u->index;

    switch (offset) {
    case USART_SR:
        return USART_SR_TXE | USART_SR_TC;
    case USART_TDR:
        return 0;
    case USART_RDR:
        return 0;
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
    case USART_TDR:
        /* Log transmitted byte */
        qemu_log_mask(LOG_GUEST_ERROR,
                      "USART%d TX: 0x%02X '%c'\n",
                      idx + 1, (uint8_t)value,
                      ((uint8_t)value >= 0x20 && (uint8_t)value < 0x7F)
                          ? (char)value : '.');
        break;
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

/* GCONR bits */
#define TMR6_GCONR_START    (1u << 0)
#define TMR6_GCONR_CKDIV_POS 4
#define TMR6_GCONR_CKDIV_MSK (0xFu << TMR6_GCONR_CKDIV_POS)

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
    int64_t clk_hz = clock_get_hz(s->sysclk);
    if (clk_hz == 0) {
        clk_hz = HC32F460_SYSCLK_FRQ;
    }

    int64_t period_ns = ((int64_t)(perar + 1) * ckdiv * 1000000000LL) / clk_hz;
    if (period_ns < 100000) {
        period_ns = 1000000;  /* floor at 1 ms */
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
        uint32_t ckdiv_field = (gconr & TMR6_GCONR_CKDIV_MSK)
                               >> TMR6_GCONR_CKDIV_POS;
        uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmr6_ckdiv_table))
                         ? tmr6_ckdiv_table[ckdiv_field] : 1;
        int64_t clk_hz = clock_get_hz(s->sysclk);
        if (clk_hz == 0) {
            clk_hz = HC32F460_SYSCLK_FRQ;
        }

        int64_t period_ns = ((int64_t)(perar + 1) * ckdiv * 1000000000LL)
                            / clk_hz;
        if (period_ns < 100000) {
            period_ns = 1000000;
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
    { 40, 41, 42, 43 },    /* DMA1 channels 0-3 */
    { 48, 49, 50, 51 },    /* DMA2 channels 0-3 */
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
    /* Fire INTC source */
    hc32f460_intc_fire_source(s, dma_src_btc[dma_unit][channel]);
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

    /* Perform the block copy through the system address space */
    MemoryRegion *sys_mem = get_system_memory();
    AddressSpace *as = NULL;

    /* Use the CPU's address space for proper memory region routing */
    as = &address_space_memory;

    for (uint32_t i = 0; i < blksize; i++) {
        uint8_t buf[4];
        address_space_read(as, sar, MEMTXATTRS_UNSPECIFIED,
                           buf, unit_bytes);
        address_space_write(as, dar, MEMTXATTRS_UNSPECIFIED,
                            buf, unit_bytes);
        sar += src_step;
        dar += dst_step;
    }

    (void)sys_mem;  /* suppress unused warning */

    /* Signal Block Transfer Complete */
    hc32f460_dma_fire_btc(s, dma_unit, channel);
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
 *   0x40  DR0..DR15  Data registers (16-bit each, 2-byte stride)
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

    int64_t clk_hz = clock_get_hz(s->sysclk);
    if (clk_hz == 0) {
        clk_hz = HC32F460_SYSCLK_FRQ;
    }

    int64_t period_ns = ((int64_t)(perar + 1) * ckdiv * 1000000000LL) / clk_hz;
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

    /* TODO: Timer disabled pending ADC/DMA model integration.
     * The 10 kHz TMRA5 timer currently has no useful work to do (no ADC
     * to trigger), and may cause init-sequence timing issues.  Re-enable
     * when the ADC/DMA pipeline is implemented.
     */
    (void)bcstrl;
    return;

    if (bcstrl & TMRA_BCSTRL_START) {
        uint32_t ckdiv_field = (bcstrl & TMRA_BCSTRL_CKDIV_MSK)
                               >> TMRA_BCSTRL_CKDIV_POS;
        uint32_t ckdiv = (ckdiv_field < ARRAY_SIZE(tmra_ckdiv_table))
                         ? tmra_ckdiv_table[ckdiv_field] : 1;
        uint16_t perar;
        memcpy(&perar, &regs[TMRA_PERAR], sizeof(perar));

        int64_t clk_hz = clock_get_hz(s->sysclk);
        if (clk_hz == 0) {
            clk_hz = HC32F460_SYSCLK_FRQ;
        }

        int64_t period_ns = ((int64_t)(perar + 1) * ckdiv * 1000000000LL)
                            / clk_hz;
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

#include "hw/arm/at24c02.h"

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

static AT24C02State *i2c_eeprom = NULL;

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

static void hc32f460_soc_init(Object *obj)
{
    HC32F460State *s = HC32F460_SOC(obj);

    object_initialize_child(obj, "armv7m", &s->armv7m, TYPE_ARMV7M);

    s->sysclk = qdev_init_clock_in(DEVICE(obj), "sysclk", NULL, NULL, 0);
    s->refclk = qdev_init_clock_in(DEVICE(obj), "refclk", NULL, NULL, 0);

    /* INTC SEL registers default to 0x1FF (unassigned) */
    for (int i = 0; i < 128; i++) {
        s->intc_sel[i] = 0x1FF;
    }

    /* CMU backing store: all 0xFF so status bits read as "ready" */
    memset(s->cmu_regs, 0xFF, sizeof(s->cmu_regs));
}

static void hc32f460_soc_realize(DeviceState *dev, Error **errp)
{
    HC32F460State *s = HC32F460_SOC(dev);
    MemoryRegion *sys_mem = get_system_memory();
    DeviceState *armv7m;

    /* ── RAM ─────────────────────────────────────────────────── */
    memory_region_init_ram(&s->sram3, OBJECT(dev), "hc32f460.sram3",
                           HC32F460_SRAM3_SIZE, errp);
    if (*errp) return;
    memory_region_add_subregion(sys_mem, HC32F460_SRAM3_BASE, &s->sram3);

    memory_region_init_ram(&s->sram12, OBJECT(dev), "hc32f460.sram12",
                           HC32F460_SRAM12_SIZE, errp);
    if (*errp) return;
    memory_region_add_subregion(sys_mem, HC32F460_SRAM12_BASE, &s->sram12);

    /* ── Flash (RAM to allow runtime patching of stubs) ────────── */
    memory_region_init_ram(&s->flash, OBJECT(dev), "hc32f460.flash",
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

    /* ── Catch-all for unmodeled peripheral space ────────────── */
    create_unimplemented_device("hc32f460.periph",
                                0x40000000, 0x20000000);
}

static void hc32f460_soc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    dc->realize = hc32f460_soc_realize;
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
