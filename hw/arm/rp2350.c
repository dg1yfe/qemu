/*
 * RP2350 SoC (Raspberry Pi Pico 2) - minimal model for the mcpico machine
 *
 * Scope: exactly what the mcpico radio firmware needs to run (pico-sdk 2.3
 * runtime + FreeRTOS RP2350_ARM_NTZ port, single core, Secure-only image).
 * Structure follows the wallbox HC32F460 model: one SoC file, MMIO handler
 * blocks, a world model driven from the HMP `world` command.
 *
 * Key design points (see mcpico doc/emulation-plan.md):
 *  - Fake bootrom: the only load-bearing content is the halfword at 0x16
 *    (pointer to rom_table_lookup) plus stubs for the 8 ROM API entries the
 *    firmware calls. Flash erase/program stubs write to a 4-register
 *    "flashctl" doorbell which the machine executes host-side.
 *  - The CPU runs Secure forever (rp2350-arm-s NTZ image); SAU disabled,
 *    no IDAU - faithful to the real chip's single-state operation.
 *  - RP2350 atomic register aliases (addr bits [13:12] = normal/XOR/SET/
 *    CLR) are decoded by one generic APB dispatcher for all blocks.
 *  - TIMER0 follows QEMU_CLOCK_VIRTUAL (1 MHz); with -icount (injected
 *    automatically for this machine) timing is deterministic.
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "hw/arm/rp2350.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "monitor/hmp.h"
#include "monitor/monitor.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "target/arm/cpu.h"

/* Global SoC instance pointer for HMP world commands */
static RP2350State *g_rp2350_soc;

/* ------------------------------------------------------------------ */
/* mcpico pin map (mirror of src/hal/pinmap.h in the firmware)         */

#define PIN_SCI_TX        8
#define PIN_SCI_RX        7
#define PIN_SBUS_DATA     5
#define PIN_SBUS_CLK      22
#define PIN_SR_LATCH      20
#define PIN_PLL_LATCH     19
#define PIN_EEP_DISABLE   21
#define PIN_PTT           11
#define PIN_DPTT          1
#define PIN_SWB           12
#define PIN_SQL_DET       14
#define PIN_PLL_LOCK      15
#define PIN_CP_RESET      18
#define PIN_CSQ           16
#define PIN_SIGIN_DIG     4
#define PIN_CALL_LED      6
#define PIN_CALL_SW       17
#define PIN_EMERGENCY     0
#define PIN_F1_SENSE      9
#define PIN_TEST          3
#define PIN_HUB           13

/* ------------------------------------------------------------------ */
/* Fake bootrom image                                                  */

/* our private {code, value} lookup table format; only the lookup stub
 * below ever parses it */
#define ROM_TABLE_OFFSET   0x020
#define ROM_FD_PTR_OFFSET  0x0f0
#define ROM_FD_VAL_OFFSET  0x0f4
#define ROM_LOOKUP_OFFSET  0x100
#define ROM_NOP_OFFSET     0x140
#define ROM_ERASE_OFFSET   0x150
#define ROM_PROG_OFFSET    0x170

#define ROM_CODE(c1, c2)   ((uint32_t)(uint8_t)(c1) | ((uint32_t)(uint8_t)(c2) << 8))

static void rp2350_build_rom(uint8_t *rom)
{
    memset(rom, 0, RP2350_ROM_SIZE);

    /* magic + version, cosmetic only (nothing in the firmware reads it) */
    rom[0x10] = 'M';
    rom[0x11] = 'u';
    rom[0x12] = 0x02;
    rom[0x13] = 0x02;
    /* BOOTROM_FUNC_TABLE_OFFSET (unused on the ARM lookup path) */
    stw_le_p(&rom[0x14], ROM_TABLE_OFFSET);
    /* BOOTROM_TABLE_LOOKUP_OFFSET: THE load-bearing halfword -
     * rom_func_lookup() calls through it (Thumb bit set) */
    stw_le_p(&rom[0x16], ROM_LOOKUP_OFFSET | 1);

    /* lookup table: {u32 code, u32 value}, zero-terminated */
    struct { uint32_t code, val; } table[] = {
        { ROM_CODE('S', 'R'), ROM_NOP_OFFSET | 1 },   /* bootrom_state_reset  */
        { ROM_CODE('I', 'F'), ROM_NOP_OFFSET | 1 },   /* connect_internal_flash */
        { ROM_CODE('E', 'X'), ROM_NOP_OFFSET | 1 },   /* flash_exit_xip       */
        { ROM_CODE('F', 'C'), ROM_NOP_OFFSET | 1 },   /* flash_flush_cache    */
        { ROM_CODE('C', 'X'), ROM_NOP_OFFSET | 1 },   /* flash_enter_cmd_xip  */
        { ROM_CODE('R', 'E'), ROM_ERASE_OFFSET | 1 }, /* flash_range_erase    */
        { ROM_CODE('R', 'P'), ROM_PROG_OFFSET | 1 },  /* flash_range_program  */
        { ROM_CODE('F', 'D'), ROM_FD_PTR_OFFSET },    /* flash_devinfo16 (data) */
        { 0, 0 },
    };
    uint32_t off = ROM_TABLE_OFFSET;
    for (unsigned i = 0; i < ARRAY_SIZE(table); i++) {
        stl_le_p(&rom[off], table[i].code);
        stl_le_p(&rom[off + 4], table[i].val);
        off += 8;
    }

    /* FLASH_DEVINFO double indirection: table -> P1 -> u16 devinfo.
     * 0x0000 = FLASH_DEVINFO_SIZE_NONE for CS1 -> benign QMI-restore
     * path in pico-sdk hardware_flash. */
    stl_le_p(&rom[ROM_FD_PTR_OFFSET], ROM_FD_VAL_OFFSET);
    stw_le_p(&rom[ROM_FD_VAL_OFFSET], 0x0000);

    /* rom_table_lookup(r0=code, r1=mask) - mask deliberately ignored:
     *   movs r2, #ROM_TABLE_OFFSET
     * loop:
     *   ldr  r3, [r2]        ; code
     *   cmp  r3, #0
     *   beq  notfound
     *   cmp  r3, r0
     *   beq  found
     *   adds r2, #8
     *   b    loop
     * found:
     *   ldr  r0, [r2, #4]    ; value
     *   bx   lr
     * notfound:
     *   movs r0, #0
     *   bx   lr
     */
    static const uint16_t lookup_code[] = {
        0x2220,             /* movs r2, #0x20      */
        0x6813,             /* ldr  r3, [r2]       */
        0x2b00,             /* cmp  r3, #0         */
        0xd005,             /* beq  notfound       */
        0x4283,             /* cmp  r3, r0         */
        0xd001,             /* beq  found          */
        0x3208,             /* adds r2, #8         */
        0xe7f8,             /* b    loop           */
        0x6850,             /* ldr  r0, [r2, #4]   */
        0x4770,             /* bx   lr             */
        0x2000,             /* movs r0, #0         */
        0x4770,             /* bx   lr             */
    };
    QEMU_BUILD_BUG_ON(ROM_TABLE_OFFSET != 0x20); /* movs r2 immediate above */
    for (unsigned i = 0; i < ARRAY_SIZE(lookup_code); i++) {
        stw_le_p(&rom[ROM_LOOKUP_OFFSET + 2 * i], lookup_code[i]);
    }

    /* generic success stub: movs r0, #0 ; bx lr */
    stw_le_p(&rom[ROM_NOP_OFFSET], 0x2000);
    stw_le_p(&rom[ROM_NOP_OFFSET + 2], 0x4770);

    /* flash_range_erase(r0=addr, r1=count, ...):
     *   ldr r3, =FLASHCTL ; str r0,[r3,#0] ; str r1,[r3,#4]
     *   movs r0,#1 ; str r0,[r3,#12] ; movs r0,#0 ; bx lr
     * literal pool at stub+16 */
    static const uint16_t erase_code[] = {
        0x4b03,             /* ldr  r3, [pc, #12]  */
        0x6018,             /* str  r0, [r3, #0]   ; ADDR */
        0x6059,             /* str  r1, [r3, #4]   ; SIZE */
        0x2101,             /* movs r1, #1         */
        0x60d9,             /* str  r1, [r3, #12]  ; CTRL = erase */
        0x2000,             /* movs r0, #0         */
        0x4770,             /* bx   lr             */
        0xbf00,             /* nop (align literal) */
    };
    for (unsigned i = 0; i < ARRAY_SIZE(erase_code); i++) {
        stw_le_p(&rom[ROM_ERASE_OFFSET + 2 * i], erase_code[i]);
    }
    stl_le_p(&rom[ROM_ERASE_OFFSET + 16], RP2350_FLASHCTL_BASE);

    /* flash_range_program(r0=addr, r1=data, r2=count):
     *   ldr r3, =FLASHCTL ; str r0,[r3,#0] ; str r1,[r3,#8] ; str r2,[r3,#4]
     *   movs r0,#2 ; str r0,[r3,#12] ; movs r0,#0 ; bx lr */
    static const uint16_t prog_code[] = {
        0x4b03,             /* ldr  r3, [pc, #12]  */
        0x6018,             /* str  r0, [r3, #0]   ; ADDR */
        0x6099,             /* str  r1, [r3, #8]   ; SRC  */
        0x605a,             /* str  r2, [r3, #4]   ; SIZE */
        0x2202,             /* movs r2, #2         */
        0x60da,             /* str  r2, [r3, #12]  ; CTRL = program */
        0x2000,             /* movs r0, #0         */
        0x4770,             /* bx   lr             */
    };
    for (unsigned i = 0; i < ARRAY_SIZE(prog_code); i++) {
        stw_le_p(&rom[ROM_PROG_OFFSET + 2 * i], prog_code[i]);
    }
    stl_le_p(&rom[ROM_PROG_OFFSET + 16], RP2350_FLASHCTL_BASE);
}

/* ------------------------------------------------------------------ */
/* control head model (far end of UART1, 1200 Bd 7O1)                  */

/* 10 bits on the wire at 1200 Bd */
#define HEAD_CHAR_TIME_NS  (10 * NANOSECONDS_PER_SECOND / 1200)

static void head_arm_timer(RP2350State *s)
{
    timer_mod(s->world.head.echo_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + HEAD_CHAR_TIME_NS);
}

static void head_queue_tx_to_fw(RP2350State *s, uint8_t byte)
{
    McpicoHeadState *h = &s->world.head;

    if (h->echo_len < sizeof(h->echo_q)) {
        h->echo_q[h->echo_len++] = byte;
    }
    if (!timer_pending(h->echo_timer)) {
        head_arm_timer(s);
    }
}

/* deliver one queued byte into the UART RX holding register */
static void head_echo_timer_cb(void *opaque)
{
    RP2350State *s = opaque;
    McpicoHeadState *h = &s->world.head;

    if (h->echo_len == 0) {
        return;
    }
    if (s->uart_rx_valid) {
        /* firmware hasn't consumed the previous byte yet - retry soon
         * (it polls every control-loop millisecond) */
        timer_mod(h->echo_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NANOSECONDS_PER_SECOND / 1000);
        return;
    }
    s->uart_rx_byte = h->echo_q[0];
    s->uart_rx_valid = true;
    memmove(h->echo_q, h->echo_q + 1, --h->echo_len);
    if (h->echo_len) {
        head_arm_timer(s);
    }
}

/* start transmission of the next queued key, if idle */
static void head_try_send_key(RP2350State *s)
{
    McpicoHeadState *h = &s->world.head;

    if (h->key_await || h->key_q_len == 0) {
        return;
    }
    h->key_await = h->key_q[0];
    memmove(h->key_q, h->key_q + 1, --h->key_q_len);
    head_queue_tx_to_fw(s, h->key_await);
}

/* Between keys, wait for the display traffic to settle (like a human
 * watching the display): the firmware's key queue is one deep and keys
 * arriving while the UI task is still redrawing are acked but DROPPED. */
#define HEAD_LINE_QUIET_NS  (100 * 1000 * 1000)

static void head_key_timer_cb(void *opaque)
{
    RP2350State *s = opaque;
    McpicoHeadState *h = &s->world.head;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (now - h->last_fw_tx_ns < HEAD_LINE_QUIET_NS) {
        timer_mod(h->key_timer, now + 50 * 1000 * 1000);
        return;
    }
    head_try_send_key(s);
}

/* firmware transmitted a byte to the head.
 *
 * Protocol semantics per the validated MC70 head shim
 * (~/projects/mc70/work, head_shim.py - tested against the original
 * firmware via sim6303):
 *   0x00          reset ping - respond 0x7e (lcd reset handshake)
 *   0x7e, 0x7f    radio-side ack / key-error - NO response
 *   <key we sent> firmware's ack of a keypress - swallow
 *   anything else apply to the display state and echo (per-byte ack)
 *
 * These rules apply to COMMAND bytes only. The payload byte of a
 * two-byte extended char is consumed as data and echo-acked verbatim:
 * the firmware sends 0x4e 0x00 (segment bank B, all off) for every
 * '.' and expects the 0x00 echoed like any other data byte - a
 * stateless 0x00 -> 0x7e response deadlocks its ack retry loop.
 */
static void head_rx_from_fw(RP2350State *s, uint8_t byte)
{
    McpicoHeadState *h = &s->world.head;

    h->last_fw_tx_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (h->tx_log_len < sizeof(h->tx_log)) {
        h->tx_log[h->tx_log_len++] = byte;
    }

    if (h->pending_prefix >= 0) {
        mcpico_head_apply_display(h, byte);
        head_queue_tx_to_fw(s, byte);
        return;
    }

    if (h->key_await && byte == h->key_await) {
        h->key_await = 0;
        /* inter-key time before the next queued key (up to ~5 keys/s;
         * the line-quiet gate still throttles during display redraws) */
        if (h->key_q_len) {
            timer_mod(h->key_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      100 * 1000 * 1000);
        }
        return;
    }

    switch (byte) {
    case 0x00:
        head_queue_tx_to_fw(s, 0x7e);
        break;
    case 0x7e:
    case 0x7f:
        break;
    default:
        mcpico_head_apply_display(h, byte);
        head_queue_tx_to_fw(s, byte);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* UART1 (PL011 register layout subset; FIFOs disabled by firmware)    */

#define UARTFR_TXFE  (1u << 7)
#define UARTFR_RXFE  (1u << 4)

static uint32_t uart1_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    switch (off) {
    case 0x00:  /* DR */
    {
        uint32_t v = s->uart_rx_byte;

        if (s->uart_rx_valid) {
            McpicoHeadState *h = &s->world.head;

            if (h->rx_log_len < sizeof(h->rx_log)) {
                h->rx_log[h->rx_log_len++] = v;
            }
        }
        s->uart_rx_valid = false;
        return v;
    }
    case 0x18:  /* FR */
        return UARTFR_TXFE | (s->uart_rx_valid ? 0 : UARTFR_RXFE);
    default:
        if (off < sizeof(s->uart_regs)) {
            return s->uart_regs[off >> 2];
        }
        return 0;
    }
}

static void uart1_write(RP2350State *s, RP2350ApbBlock *b,
                        uint32_t off, uint32_t val)
{
    switch (off) {
    case 0x00:  /* DR */
        head_rx_from_fw(s, val & 0x7f);
        break;
    default:
        if (off < sizeof(s->uart_regs)) {
            s->uart_regs[off >> 2] = val;
        }
        break;
    }
}

/* ------------------------------------------------------------------ */
/* per-block handlers                                                  */

static uint32_t block_read_echo(RP2350State *s, RP2350ApbBlock *b,
                                uint32_t off)
{
    return b->regs[off >> 2];
}

static void block_write_echo(RP2350State *s, RP2350ApbBlock *b,
                             uint32_t off, uint32_t val)
{
    b->regs[off >> 2] = val;
}

static uint32_t resets_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    if (off == 0x8) {                        /* RESET_DONE */
        return ~b->regs[0] & 0x1fffffffu;
    }
    return b->regs[off >> 2];
}

static uint32_t xosc_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    if (off == 0x4) {                        /* STATUS: STABLE always */
        return 0x80000000u | (b->regs[1] & 0x1000u);
    }
    return b->regs[off >> 2];
}

static uint32_t pll_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    if (off == 0x0) {                        /* CS: LOCK always */
        return b->regs[0] | 0x80000000u;
    }
    return b->regs[off >> 2];
}

static uint32_t clocks_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    /* generators are CTRL/DIV/SELECTED triplets, 0x0c stride from 0x00;
     * only clk_ref (0x30) and clk_sys (0x3c) have a glitchless mux whose
     * SELECTED (+0x8) is polled: report 1 << (CTRL.SRC) */
    if (off == 0x38 || off == 0x44) {
        uint32_t ctrl = b->regs[(off - 8) >> 2];
        return 1u << (ctrl & 0x3u);
    }
    /* aux-only generators: SELECTED always reads 1 */
    if (off < 0xd8 && (off % 0x0c) == 0x8) {
        return 1u;
    }
    return b->regs[off >> 2];
}

static uint32_t sysinfo_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    if (off == 0x0) {                        /* CHIP_ID: RP2350 A2 */
        return 0x20004927u;
    }
    return b->regs[off >> 2];
}

/* ------------------------------------------------------------------ */
/* PWM: register file + 50 kHz wrap IRQ (the firmware's DDS timebase)  */
/* Slice 6 (GP28, chan A) carries the PL tone and the wrap IRQ;        */
/* slice 5 chan B (GP27) carries the SEL tone.                         */

#define PWM_SLICE_PL   6
#define PWM_SLICE_SEL  5
#define PWM_REG_EN     0xf0
#define PWM_REG_INTR   0xf4
#define PWM_REG_INTE0  0xf8
#define PWM_REG_INTF0  0xfc
#define PWM_REG_INTS0  0x100
#define PWM_CC(slice)  ((slice) * 0x14 + 0x0c)
#define PWM_TOP(slice) ((slice) * 0x14 + 0x10)

static RP2350ApbBlock *rp2350_block(RP2350State *s, const char *name);

static void pwm_update_irq(RP2350State *s)
{
    RP2350ApbBlock *b = rp2350_block(s, "pwm");
    uint32_t inte = b->regs[PWM_REG_INTE0 >> 2];
    uint32_t intf = b->regs[PWM_REG_INTF0 >> 2];

    qemu_set_irq(s->irq_pwm, ((s->pwm_intr_raw | intf) & inte) != 0);
}

static void pwm_wrap_rearm(RP2350State *s)
{
    RP2350ApbBlock *b = rp2350_block(s, "pwm");
    uint32_t top = b->regs[PWM_TOP(PWM_SLICE_PL) >> 2] & 0xffffu;
    /* 150 MHz PWM clock (DIV=1 as programmed by the firmware) */
    int64_t period_ns = (int64_t)(top + 1) * 1000 / 150;

    if (period_ns < 1000) {
        period_ns = 1000;                    /* safety floor */
    }
    timer_mod(s->pwm_wrap_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
}

static bool pwm_wrap_active(RP2350State *s)
{
    RP2350ApbBlock *b = rp2350_block(s, "pwm");

    return (b->regs[PWM_REG_EN >> 2] & (1u << PWM_SLICE_PL)) &&
           (b->regs[PWM_REG_INTE0 >> 2] & (1u << PWM_SLICE_PL));
}

static void pwm_wrap_timer_cb(void *opaque)
{
    RP2350State *s = opaque;
    RP2350ApbBlock *b = rp2350_block(s, "pwm");
    McpicoWorldState *w = &s->world;

    if (!pwm_wrap_active(s)) {
        return;
    }

    /* capture both tone outputs (duty values written by the DDS) */
    w->pl_ring[w->ring_widx] =
        b->regs[PWM_CC(PWM_SLICE_PL) >> 2] & 0xffffu;         /* chan A */
    w->sel_ring[w->ring_widx] =
        (b->regs[PWM_CC(PWM_SLICE_SEL) >> 2] >> 16) & 0xffffu; /* chan B */
    w->ring_widx = (w->ring_widx + 1) % ARRAY_SIZE(w->pl_ring);
    if (w->ring_count < ARRAY_SIZE(w->pl_ring)) {
        w->ring_count++;
    }

    s->pwm_intr_raw |= 1u << PWM_SLICE_PL;
    pwm_update_irq(s);
    pwm_wrap_rearm(s);
}

static uint32_t pwm_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    switch (off) {
    case PWM_REG_INTR:
        return s->pwm_intr_raw;
    case PWM_REG_INTS0:
        return (s->pwm_intr_raw | b->regs[PWM_REG_INTF0 >> 2]) &
               b->regs[PWM_REG_INTE0 >> 2];
    default:
        return b->regs[off >> 2];
    }
}

static void pwm_write(RP2350State *s, RP2350ApbBlock *b,
                      uint32_t off, uint32_t val)
{
    bool was_active = pwm_wrap_active(s);

    switch (off) {
    case PWM_REG_INTR:                       /* write-1-clear */
        s->pwm_intr_raw &= ~val;
        pwm_update_irq(s);
        return;
    case PWM_REG_INTE0:
    case PWM_REG_INTF0:
    case PWM_REG_EN:
        b->regs[off >> 2] = val;
        pwm_update_irq(s);
        if (!was_active && pwm_wrap_active(s)) {
            s->world.ring_count = 0;
            s->world.ring_widx = 0;
            pwm_wrap_rearm(s);
        }
        return;
    default:
        b->regs[off >> 2] = val;
        return;
    }
}

/* ------------------------------------------------------------------ */
/* ADC + autonomous sample pipeline (wallbox pattern): while the ADC   */
/* free-runs and a DMA channel waits on DREQ_ADC, a 10 ms timer        */
/* synthesizes the block from the world audio source and completes the */
/* transfer wholesale.                                                 */

#define ADC_CS_EN         (1u << 0)
#define ADC_CS_START_MANY (1u << 3)
#define ADC_CS_READY      (1u << 8)
#define ADC_FCS_EMPTY     (1u << 8)
#define DREQ_ADC          48u
#define ADC_BLOCK_NS      (10 * 1000 * 1000)

static void adc_timer_rearm(RP2350State *s)
{
    timer_mod(s->adc_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ADC_BLOCK_NS);
}

static uint32_t adc_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    switch (off) {
    case 0x0:                                /* CS */
        return b->regs[0] | ADC_CS_READY;
    case 0x8:                                /* FCS: FIFO always empty */
        return (b->regs[2] & ~0x0f000000u) | ADC_FCS_EMPTY;
    case 0xc:                                /* FIFO */
        return 0;
    default:
        return b->regs[off >> 2];
    }
}

static void adc_write(RP2350State *s, RP2350ApbBlock *b,
                      uint32_t off, uint32_t val)
{
    if (off == 0x0) {
        bool was_running = b->regs[0] & ADC_CS_START_MANY;

        b->regs[0] = val;
        if (!was_running && (val & ADC_CS_START_MANY)) {
            adc_timer_rearm(s);
        }
        return;
    }
    b->regs[off >> 2] = val;
}

/* TIMER0: TIMERAWL/H free-running microseconds from the virtual clock;
 * TIMELR/HR latched pair */
static uint32_t timer0_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    uint64_t us = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->timer_base_ns)
                  / 1000;

    switch (off) {
    case 0x0c:                               /* TIMELR: latch high, return low */
        b->regs[0x08 >> 2] = (uint32_t)(us >> 32);
        return (uint32_t)us;
    case 0x08:                               /* TIMEHR: latched high */
        return b->regs[0x08 >> 2];
    case 0x28:                               /* TIMERAWL */
        return (uint32_t)us;
    case 0x24:                               /* TIMERAWH */
        return (uint32_t)(us >> 32);
    default:
        return b->regs[off >> 2];
    }
}

/* BOOTRAM: 1 KB RAM (seeded with `bx lr` so the boot2 copyout is callable)
 * + boot locks at 0x80c..0x828 that always grant */
static uint32_t bootram_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    if (off >= 0x80c && off < 0x82c) {       /* BOOTLOCK0..7 */
        return 1;
    }
    return b->regs[off >> 2];
}

/* ------------------------------------------------------------------ */
/* flash overlay: persist guest flash writes across QEMU runs.         */
/* File layout: 256-byte header ("MCPIFLSH", version, sector size,     */
/* dirty bitmap for 1024 x 4 KB sectors) + sector slots at             */
/* 0x100 + sector_index * 4096.                                        */

#define OVERLAY_MAGIC        "MCPIFLSH"
#define OVERLAY_HDR_SIZE     256
#define OVERLAY_SECTOR_SIZE  4096u
#define OVERLAY_NSECTORS     (RP2350_FLASH_SIZE / OVERLAY_SECTOR_SIZE)
#define OVERLAY_BITMAP_OFF   32

static void rp2350_overlay_write_header(RP2350State *s)
{
    uint8_t hdr[OVERLAY_HDR_SIZE] = { 0 };

    memcpy(hdr, OVERLAY_MAGIC, 8);
    stl_le_p(&hdr[8], 1);                    /* version */
    stl_le_p(&hdr[12], OVERLAY_SECTOR_SIZE);
    stl_le_p(&hdr[16], OVERLAY_NSECTORS);
    memcpy(&hdr[OVERLAY_BITMAP_OFF], s->overlay_bitmap,
           sizeof(s->overlay_bitmap));
    if (pwrite(s->overlay_fd, hdr, sizeof(hdr), 0) != sizeof(hdr)) {
        warn_report("mcpico: flash-overlay header write failed");
    }
}

int rp2350_flash_overlay_init(RP2350State *s, const char *path)
{
    uint8_t hdr[OVERLAY_HDR_SIZE];
    uint8_t *flash = memory_region_get_ram_ptr(&s->flash);

    s->overlay_fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (s->overlay_fd < 0) {
        error_report("mcpico: cannot open flash overlay '%s': %s",
                     path, strerror(errno));
        return -1;
    }

    if (pread(s->overlay_fd, hdr, sizeof(hdr), 0) == sizeof(hdr) &&
        memcmp(hdr, OVERLAY_MAGIC, 8) == 0) {
        /* existing overlay: apply dirty sectors over the loaded image */
        memcpy(s->overlay_bitmap, &hdr[OVERLAY_BITMAP_OFF],
               sizeof(s->overlay_bitmap));
        for (unsigned sec = 0; sec < OVERLAY_NSECTORS; sec++) {
            if (s->overlay_bitmap[sec / 8] & (1u << (sec % 8))) {
                if (pread(s->overlay_fd, flash + sec * OVERLAY_SECTOR_SIZE,
                          OVERLAY_SECTOR_SIZE,
                          OVERLAY_HDR_SIZE +
                          (off_t)sec * OVERLAY_SECTOR_SIZE) !=
                    OVERLAY_SECTOR_SIZE) {
                    error_report("mcpico: flash overlay '%s': short read "
                                 "of sector %u", path, sec);
                    return -1;
                }
            }
        }
    } else {
        /* fresh overlay file */
        memset(s->overlay_bitmap, 0, sizeof(s->overlay_bitmap));
        rp2350_overlay_write_header(s);
    }
    return 0;
}

/* record all sectors touched by a completed flash op */
static void rp2350_overlay_record(RP2350State *s, uint32_t addr,
                                  uint32_t size)
{
    const uint8_t *flash = memory_region_get_ram_ptr(&s->flash);
    unsigned first = addr / OVERLAY_SECTOR_SIZE;
    unsigned last = (addr + size - 1) / OVERLAY_SECTOR_SIZE;

    if (s->overlay_fd < 0) {
        return;
    }
    for (unsigned sec = first; sec <= last && sec < OVERLAY_NSECTORS;
         sec++) {
        if (pwrite(s->overlay_fd, flash + sec * OVERLAY_SECTOR_SIZE,
                   OVERLAY_SECTOR_SIZE,
                   OVERLAY_HDR_SIZE + (off_t)sec * OVERLAY_SECTOR_SIZE) !=
            OVERLAY_SECTOR_SIZE) {
            warn_report("mcpico: flash-overlay sector %u write failed", sec);
            continue;
        }
        s->overlay_bitmap[sec / 8] |= 1u << (sec % 8);
    }
    rp2350_overlay_write_header(s);
}

/* fake-bootrom flash doorbell */
static void flashctl_execute(RP2350State *s, uint32_t op)
{
    uint32_t addr = s->flashctl[0];          /* flash offset          */
    uint32_t size = s->flashctl[1];
    uint32_t src  = s->flashctl[2];          /* guest RAM pointer     */
    uint8_t *buf;

    if (addr >= RP2350_FLASH_SIZE || size > RP2350_FLASH_SIZE - addr) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rp2350: flashctl op %u out of range "
                      "(addr 0x%08x size 0x%x)\n", op, addr, size);
        return;
    }

    /* Flash is executable (XIP): go through cpu_physical_memory_write so
     * stale translation blocks over the modified range are invalidated. */
    buf = g_malloc(size);
    switch (op) {
    case 1:                                  /* erase: NOR -> 0xFF */
        memset(buf, 0xff, size);
        break;
    case 2:                                  /* program: NOR AND-merge */
    {
        uint8_t *cur = g_malloc(size);
        cpu_physical_memory_read(RP2350_FLASH_BASE + addr, cur, size);
        cpu_physical_memory_read(src, buf, size);
        for (uint32_t i = 0; i < size; i++) {
            buf[i] &= cur[i];
        }
        g_free(cur);
        break;
    }
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rp2350: flashctl unknown op %u\n", op);
        g_free(buf);
        return;
    }
    cpu_physical_memory_write(RP2350_FLASH_BASE + addr, buf, size);
    g_free(buf);
    rp2350_overlay_record(s, addr, size);
}

static uint32_t flashctl_read(RP2350State *s, RP2350ApbBlock *b, uint32_t off)
{
    return (off < sizeof(s->flashctl)) ? s->flashctl[off >> 2] : 0;
}

static void flashctl_write(RP2350State *s, RP2350ApbBlock *b,
                           uint32_t off, uint32_t val)
{
    if (off < sizeof(s->flashctl)) {
        s->flashctl[off >> 2] = val;
        if (off == 0xc) {                    /* CTRL: execute */
            flashctl_execute(s, val);
        }
    }
}

/* ------------------------------------------------------------------ */
/* generic APB dispatcher: decodes the RP2350 atomic aliases           */

static uint64_t apb_read(void *opaque, hwaddr addr, unsigned size)
{
    RP2350ApbBlock *b = opaque;
    uint32_t off = addr & 0x0fffu;

    /* reads on alias addresses return the normal value */
    return b->read(b->soc, b, off);
}

static void apb_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    RP2350ApbBlock *b = opaque;
    uint32_t off = addr & 0x0fffu;
    uint32_t op = (addr >> 12) & 0x3u;
    uint32_t val = value;

    if (op != 0) {
        uint32_t old = b->read(b->soc, b, off);
        switch (op) {
        case 1: val = old ^ val; break;      /* XOR */
        case 2: val = old | val; break;      /* SET */
        case 3: val = old & ~val; break;     /* CLR */
        }
    }
    b->write(b->soc, b, off, val);
}

static const MemoryRegionOps apb_ops = {
    .read = apb_read,
    .write = apb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* block table */
typedef struct {
    const char *name;
    hwaddr base;
    uint32_t (*read)(RP2350State *, RP2350ApbBlock *, uint32_t);
    void (*write)(RP2350State *, RP2350ApbBlock *, uint32_t, uint32_t);
} RP2350BlockDef;

static const RP2350BlockDef block_defs[] = {
    { "sysinfo",    0x40000000, sysinfo_read,    block_write_echo },
    { "clocks",     0x40010000, clocks_read,     block_write_echo },
    { "resets",     0x40020000, resets_read,     block_write_echo },
    { "io_bank0",   0x40028000, block_read_echo, block_write_echo },
    { "pads_bank0", 0x40038000, block_read_echo, block_write_echo },
    { "pads_qspi",  0x40040000, block_read_echo, block_write_echo },
    { "xosc",       0x40048000, xosc_read,       block_write_echo },
    { "pll_sys",    0x40050000, pll_read,        block_write_echo },
    { "pll_usb",    0x40058000, pll_read,        block_write_echo },
    { "uart1",      0x40078000, uart1_read,      uart1_write      },
    { "adc",        0x400a0000, adc_read,        adc_write        },
    { "pwm",        0x400a8000, pwm_read,        pwm_write        },
    { "timer0",     0x400b0000, timer0_read,     block_write_echo },
    { "qmi",        0x400d0000, block_read_echo, block_write_echo },
    { "watchdog",   0x400d8000, block_read_echo, block_write_echo },
    { "bootram",    0x400e0000, bootram_read,    block_write_echo },
    { "ticks",      0x40108000, block_read_echo, block_write_echo },
    { "flashctl",   RP2350_FLASHCTL_BASE, flashctl_read, flashctl_write },
};

static RP2350ApbBlock *rp2350_block(RP2350State *s, const char *name)
{
    for (unsigned i = 0; i < s->num_blocks; i++) {
        if (g_str_equal(s->blocks[i].name, name)) {
            return &s->blocks[i];
        }
    }
    g_assert_not_reached();
}

/* ------------------------------------------------------------------ */
/* SIO (not alias-decoded; SET/CLR/XOR are explicit registers)         */

static uint32_t sio_gpio_in(RP2350State *s)
{
    McpicoWorldState *w = &s->world;
    uint32_t in = 0;

    /* world-driven inputs */
    in |= (uint32_t)w->emerg_idle   << PIN_EMERGENCY;
    in |= (uint32_t)w->test_idle    << PIN_TEST;
    in |= (uint32_t)w->ptt          << PIN_PTT;
    in |= (uint32_t)w->swb_off      << PIN_SWB;
    in |= (uint32_t)w->hub_idle     << PIN_HUB;
    in |= (uint32_t)w->sql          << PIN_SQL_DET;
    in |= (uint32_t)w->pll_lock     << PIN_PLL_LOCK;
    in |= (uint32_t)w->csq          << PIN_CSQ;
    in |= (uint32_t)w->call_sw_idle << PIN_CALL_SW;
    in |= (uint32_t)w->f1_sense     << PIN_F1_SENSE;
    /* SBUS data: open-drain with external pull-up; nothing pulls low in
     * E1 (EEPROM model arrives in E2) */
    in |= 1u << PIN_SBUS_DATA;

    /* driven outputs read back */
    in = (in & ~s->gpio_oe) | (s->gpio_out & s->gpio_oe);
    return in;
}

/* PLL re-lock delay after a divider change (real synthesizer settle) */
#define PLL_SETTLE_NS (2 * 1000 * 1000)

static void pll_lock_timer_cb(void *opaque)
{
    RP2350State *s = opaque;

    s->world.pll_lock = true;
}

/* resolved level of the open-drain SBUS data line (external pull-up;
 * the EEPROM model can pull it low once it exists - milestone E3) */
static bool sbus_data_level(uint32_t out, uint32_t oe)
{
    if (oe & (1u << PIN_SBUS_DATA)) {
        return (out >> PIN_SBUS_DATA) & 1u;
    }
    return true;
}

static void sio_gpio_changed(RP2350State *s, uint32_t old_out,
                             uint32_t old_oe)
{
    McpicoWorldState *w = &s->world;
    bool clk_old = (old_out >> PIN_SBUS_CLK) & 1u;
    bool clk_new = (s->gpio_out >> PIN_SBUS_CLK) & 1u;

    /* external-watchdog service monitor: the firmware toggles the data
     * line direction (~2 ms cadence, subs.c watchdog_toggle_ms) */
    if ((old_oe ^ s->gpio_oe) & (1u << PIN_SBUS_DATA)) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        if (w->wd_last_ns) {
            w->wd_prev_gap_ns = now - w->wd_last_ns;
            if (w->wd_prev_gap_ns > w->wd_max_gap_ns) {
                w->wd_max_gap_ns = w->wd_prev_gap_ns;
            }
        }
        w->wd_last_ns = now;
    }

    /* every device's internal shift register samples the data line on
     * every clock rising edge; older bits fall out the far end */
    if (!clk_old && clk_new) {
        bool data = sbus_data_level(s->gpio_out, s->gpio_oe);

        w->sr_shift = (uint8_t)((w->sr_shift << 1) | data);
        w->pll_shift = ((w->pll_shift << 1) | data) & 0x3ffffu;
    }

    /* 8-bit output shift register: strobe transfers stage -> outputs */
    if (!((old_out >> PIN_SR_LATCH) & 1u) &&
        ((s->gpio_out >> PIN_SR_LATCH) & 1u)) {
        w->sr_outputs = w->sr_shift;
    }

    /* PLL synthesizer: the latch routes its internal register to the
     * R or N/A divider latch, steered by the control bit (= last bit
     * clocked): 1 -> R (14 bits), 0 -> N (10) + A (7). A divider
     * change drops lock until the settle timer expires. */
    if (!((old_out >> PIN_PLL_LATCH) & 1u) &&
        ((s->gpio_out >> PIN_PLL_LATCH) & 1u)) {
        if (w->pll_shift & 1u) {
            w->pll_r = (w->pll_shift >> 1) & 0x3fffu;
        } else {
            w->pll_n = (w->pll_shift >> 8) & 0x3ffu;
            w->pll_a = (w->pll_shift >> 1) & 0x7fu;
            w->pll_lock = false;
            timer_mod(w->pll_lock_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PLL_SETTLE_NS);
        }
    }
}

static uint64_t sio_read(void *opaque, hwaddr addr, unsigned size)
{
    RP2350State *s = opaque;

    switch (addr) {
    case 0x000:                              /* CPUID: core 0 */
        return 0;
    case 0x004:                              /* GPIO_IN */
        return sio_gpio_in(s);
    case 0x010:                              /* GPIO_OUT */
        return s->gpio_out;
    case 0x030:                              /* GPIO_OE */
        return s->gpio_oe;
    case 0x050:                              /* FIFO_ST: RDY, not VLD */
        return 0x2;
    case 0x05c:                              /* SPINLOCK_ST */
        return 0;
    default:
        if (addr >= 0x100 && addr < 0x180) { /* SPINLOCK0..31: always grant */
            return 1;
        }
        return 0;
    }
}

static void sio_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    RP2350State *s = opaque;
    uint32_t old_out = s->gpio_out;
    uint32_t old_oe = s->gpio_oe;
    uint32_t val = value;

    switch (addr) {
    case 0x010: s->gpio_out = val;           break;
    case 0x018: s->gpio_out |= val;          break;
    case 0x020: s->gpio_out &= ~val;         break;
    case 0x028: s->gpio_out ^= val;          break;
    case 0x030: s->gpio_oe = val;            break;
    case 0x038: s->gpio_oe |= val;           break;
    case 0x040: s->gpio_oe &= ~val;          break;
    case 0x048: s->gpio_oe ^= val;           break;
    default:
        /* FIFO_WR, spinlock releases, etc.: ignored */
        return;
    }
    if (s->gpio_out != old_out || s->gpio_oe != old_oe) {
        sio_gpio_changed(s, old_out, old_oe);
    }
}

static const MemoryRegionOps sio_ops = {
    .read = sio_read,
    .write = sio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ------------------------------------------------------------------ */
/* DMA: the register subset + semantics the firmware's ADC ping-pong   */
/* uses (write_addr/trans_count/ctrl incl. CHAIN_TO+TREQ_SEL+BUSY,     */
/* multi-channel trigger, abort, INTE0/INTS0 -> IRQ 10)                */

#define DMA_CTRL_EN        (1u << 0)
#define DMA_CTRL_BUSY      (1u << 26)
#define DMA_CTRL_CHAIN_LSB 13
#define DMA_CTRL_CHAIN_MSK 0xfu
#define DMA_CTRL_TREQ_LSB  17
#define DMA_CTRL_TREQ_MSK  0x3fu
#define DMA_REG_INTR       0x400
#define DMA_REG_INTE0      0x404
#define DMA_REG_INTS0      0x40c
#define DMA_REG_MULTI_TRIG 0x450
#define DMA_REG_CHAN_ABORT 0x464

static inline uint32_t *dma_ch_reg(RP2350State *s, unsigned ch,
                                   unsigned reg_off)
{
    return &s->dma_regs[(ch * 0x40 + reg_off) >> 2];
}

static void dma_update_irq(RP2350State *s)
{
    uint32_t inte0 = s->dma_regs[DMA_REG_INTE0 >> 2];

    qemu_set_irq(s->irq_dma, (s->dma_intr_raw & inte0) != 0);
}

static uint64_t dma_read(void *opaque, hwaddr addr, unsigned size)
{
    RP2350State *s = opaque;
    uint32_t off = addr & 0x0fffu;

    if (off < RP2350_NUM_DMA_CH * 0x40) {
        uint32_t ch_off = off & 0x3f;
        uint32_t ch = off >> 6;

        if (ch_off == 0x10) {                /* AL1_CTRL aliases CTRL */
            ch_off = 0x0c;
        }
        if (ch_off == 0x0c) {
            return *dma_ch_reg(s, ch, 0x0c) |
                   ((s->dma_busy >> ch) & 1u ? DMA_CTRL_BUSY : 0);
        }
        return *dma_ch_reg(s, ch, ch_off);
    }
    switch (off) {
    case DMA_REG_INTR:
        return s->dma_intr_raw;
    case DMA_REG_INTS0:
        return s->dma_intr_raw & s->dma_regs[DMA_REG_INTE0 >> 2];
    case DMA_REG_CHAN_ABORT:                 /* aborts complete instantly */
        return 0;
    default:
        return s->dma_regs[off >> 2];
    }
}

static void dma_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    RP2350State *s = opaque;
    uint32_t off = addr & 0x0fffu;
    uint32_t op = (addr >> 12) & 0x3u;
    uint32_t val = value;

    if (op != 0) {
        uint32_t old = dma_read(opaque, off, size);
        switch (op) {
        case 1: val = old ^ val; break;
        case 2: val = old | val; break;
        case 3: val = old & ~val; break;
        }
    }

    if (off < RP2350_NUM_DMA_CH * 0x40) {
        uint32_t ch_off = off & 0x3f;
        uint32_t ch = off >> 6;

        if (ch_off == 0x10) {                /* AL1_CTRL -> CTRL */
            ch_off = 0x0c;
        }
        if (ch_off == 0x0c) {
            val &= ~DMA_CTRL_BUSY;           /* BUSY is not writable */
        }
        *dma_ch_reg(s, ch, ch_off) = val;
        return;
    }
    switch (off) {
    case DMA_REG_INTR:
    case DMA_REG_INTS0:                      /* write-1-clear */
        s->dma_intr_raw &= ~val;
        dma_update_irq(s);
        break;
    case DMA_REG_INTE0:
        s->dma_regs[off >> 2] = val;
        dma_update_irq(s);
        break;
    case DMA_REG_MULTI_TRIG:
        for (unsigned ch = 0; ch < RP2350_NUM_DMA_CH; ch++) {
            if ((val & (1u << ch)) &&
                (*dma_ch_reg(s, ch, 0x0c) & DMA_CTRL_EN)) {
                s->dma_busy |= 1u << ch;
            }
        }
        break;
    case DMA_REG_CHAN_ABORT:
        s->dma_busy &= ~val;
        break;
    default:
        s->dma_regs[off >> 2] = val;
        break;
    }
}

/* the 10 ms block source: fill the DREQ_ADC-paced busy channel from
 * the world audio generator and complete the transfer */
static void adc_block_timer_cb(void *opaque)
{
    RP2350State *s = opaque;
    RP2350ApbBlock *adc = rp2350_block(s, "adc");
    McpicoWorldState *w = &s->world;
    int ch = -1;

    if (!(adc->regs[0] & ADC_CS_START_MANY)) {
        return;                              /* ADC stopped */
    }

    for (unsigned c = 0; c < RP2350_NUM_DMA_CH; c++) {
        uint32_t ctrl = *dma_ch_reg(s, c, 0x0c);

        if ((s->dma_busy & (1u << c)) &&
            ((ctrl >> DMA_CTRL_TREQ_LSB) & DMA_CTRL_TREQ_MSK) == DREQ_ADC) {
            ch = c;
            break;
        }
    }

    if (ch >= 0) {
        uint32_t count = *dma_ch_reg(s, ch, 0x08);
        uint32_t waddr = *dma_ch_reg(s, ch, 0x04);
        uint32_t ctrl = *dma_ch_reg(s, ch, 0x0c);
        uint32_t chain = (ctrl >> DMA_CTRL_CHAIN_LSB) & DMA_CTRL_CHAIN_MSK;

        if (count > 0 && count <= 4096) {
            uint16_t *buf = g_new(uint16_t, count);

            for (uint32_t i = 0; i < count; i++) {
                double v = 2048.0;

                if (w->tone_ampl > 0.0 && w->tone_hz > 0.0) {
                    v += w->tone_ampl * sin(w->tone_phase);
                    w->tone_phase += 2.0 * M_PI * w->tone_hz / 50000.0;
                    if (w->tone_phase > 2.0 * M_PI) {
                        w->tone_phase -= 2.0 * M_PI;
                    }
                }
                buf[i] = (uint16_t)v & 0xfffu;
            }
            cpu_physical_memory_write(waddr, buf, count * 2);
            g_free(buf);

            *dma_ch_reg(s, ch, 0x04) = waddr + count * 2;
            *dma_ch_reg(s, ch, 0x08) = 0;
        }

        /* complete: clear BUSY, raise the channel's IRQ0 flag, chain */
        s->dma_busy &= ~(1u << ch);
        s->dma_intr_raw |= 1u << ch;
        dma_update_irq(s);
        if (chain != (uint32_t)ch &&
            (*dma_ch_reg(s, chain, 0x0c) & DMA_CTRL_EN)) {
            s->dma_busy |= 1u << chain;
        }
    }

    adc_timer_rearm(s);
}

static const MemoryRegionOps dma_ops = {
    .read = dma_read,
    .write = dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ------------------------------------------------------------------ */
/* background RAZ/WI for unmodeled peripheral space                    */

static uint64_t razwi_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void razwi_write(void *opaque, hwaddr addr, uint64_t value,
                        unsigned size)
{
}

static const MemoryRegionOps razwi_ops = {
    .read = razwi_read,
    .write = razwi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ------------------------------------------------------------------ */
/* SoC                                                                 */

void rp2350_load_firmware(RP2350State *s, const char *filename)
{
    gsize len;
    gchar *data;
    GError *gerr = NULL;

    if (!g_file_get_contents(filename, &data, &len, &gerr)) {
        error_report("mcpico: cannot load firmware '%s': %s",
                     filename, gerr->message);
        exit(1);
    }
    if (len > RP2350_FLASH_SIZE) {
        error_report("mcpico: firmware '%s' larger than flash (%zu bytes)",
                     filename, (size_t)len);
        exit(1);
    }
    memcpy(memory_region_get_ram_ptr(&s->flash), data, len);
    g_free(data);
}

static void rp2350_soc_init(Object *obj)
{
    RP2350State *s = RP2350_SOC(obj);

    object_initialize_child(obj, "armv7m", &s->armv7m, TYPE_ARMV7M);

    s->sysclk = qdev_init_clock_in(DEVICE(obj), "sysclk", NULL, NULL, 0);
    s->refclk = qdev_init_clock_in(DEVICE(obj), "refclk", NULL, NULL, 0);
}

static void rp2350_soc_realize(DeviceState *dev, Error **errp)
{
    RP2350State *s = RP2350_SOC(dev);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *armv7m;
    uint8_t *rom;

    /* memories */
    memory_region_init_rom(&s->rom, OBJECT(s), "rp2350.rom",
                           RP2350_ROM_SIZE, &error_fatal);
    rom = memory_region_get_ram_ptr(&s->rom);
    rp2350_build_rom(rom);
    memory_region_add_subregion(sysmem, RP2350_ROM_BASE, &s->rom);

    /* flash as RAM: written by the flashctl doorbell, contents survive
     * system reset (persistence semantics of real NOR flash) */
    memory_region_init_ram(&s->flash, OBJECT(s), "rp2350.xip-flash",
                           RP2350_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, RP2350_FLASH_BASE, &s->flash);

    memory_region_init_ram(&s->xip_sram, OBJECT(s), "rp2350.xip-sram",
                           RP2350_XIP_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, RP2350_XIP_SRAM_BASE, &s->xip_sram);

    memory_region_init_io(&s->xip_maint, OBJECT(s), &razwi_ops, s,
                          "rp2350.xip-maintenance", RP2350_XIP_MAINT_SIZE);
    memory_region_add_subregion(sysmem, RP2350_XIP_MAINT_BASE, &s->xip_maint);

    memory_region_init_ram(&s->sram, OBJECT(s), "rp2350.sram",
                           RP2350_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, RP2350_SRAM_BASE, &s->sram);

    /* background RAZ/WI across the peripheral space (USB probe etc.) */
    memory_region_init_io(&s->apb_background, OBJECT(s), &razwi_ops, s,
                          "rp2350.periph-background", 0x20000000);
    memory_region_add_subregion_overlap(sysmem, 0x40000000,
                                        &s->apb_background, -1);

    /* CPU: Cortex-M33, Secure-only (rp2350-arm-s image), core 0 only */
    armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(armv7m, "num-irq", RP2350_NUM_IRQ);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
    qdev_prop_set_bit(armv7m, "vfp", true);
    qdev_prop_set_bit(armv7m, "dsp", true);
    qdev_prop_set_bit(armv7m, "enable-bitband", false);
    /* vector table at flash start: reset loads SP/PC from there, exactly
     * like the real bootrom launching the image */
    qdev_prop_set_uint32(armv7m, "init-svtor", RP2350_FLASH_BASE);
    qdev_connect_clock_in(armv7m, "cpuclk", s->sysclk);
    qdev_connect_clock_in(armv7m, "refclk", s->refclk);
    object_property_set_link(OBJECT(&s->armv7m), "memory",
                             OBJECT(sysmem), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), errp)) {
        return;
    }

    /* APB blocks */
    s->num_blocks = ARRAY_SIZE(block_defs);
    s->blocks = g_new0(RP2350ApbBlock, s->num_blocks);
    for (unsigned i = 0; i < s->num_blocks; i++) {
        RP2350ApbBlock *b = &s->blocks[i];

        b->soc = s;
        b->name = block_defs[i].name;
        b->read = block_defs[i].read;
        b->write = block_defs[i].write;
        b->regs = g_new0(uint32_t, 0x1000 / 4);
        memory_region_init_io(&b->mr, OBJECT(s), &apb_ops, b,
                              b->name, 0x4000);
        memory_region_add_subregion(sysmem, block_defs[i].base, &b->mr);

        if (block_defs[i].read == bootram_read) {
            /* seed the boot2 copyout area with `bx lr` so
             * flash_enable_xip_via_boot2() can call it */
            for (unsigned w = 0; w < 64; w++) {
                b->regs[w] = 0x47704770u;
            }
        }
    }

    /* SIO + DMA */
    memory_region_init_io(&s->sio_mr, OBJECT(s), &sio_ops, s,
                          "rp2350.sio", 0x10000);
    memory_region_add_subregion(sysmem, 0xd0000000, &s->sio_mr);

    memory_region_init_io(&s->dma_mr, OBJECT(s), &dma_ops, s,
                          "rp2350.dma", 0x4000);
    memory_region_add_subregion(sysmem, 0x50000000, &s->dma_mr);

    /* world defaults: radio switched on, PLL reports lock, all
     * pull-up-idle inputs released */
    s->world.swb_off = false;
    s->world.pll_lock = true;
    s->world.call_sw_idle = true;
    s->world.emerg_idle = true;
    s->world.hub_idle = true;
    s->world.test_idle = true;

    s->world.head.echo_timer =
        timer_new_ns(QEMU_CLOCK_VIRTUAL, head_echo_timer_cb, s);
    mcpico_head_reset_display(&s->world.head);
    s->world.pll_lock_timer =
        timer_new_ns(QEMU_CLOCK_VIRTUAL, pll_lock_timer_cb, s);
    s->world.head.key_timer =
        timer_new_ns(QEMU_CLOCK_VIRTUAL, head_key_timer_cb, s);
    s->pwm_wrap_timer =
        timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_wrap_timer_cb, s);
    s->adc_timer =
        timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_block_timer_cb, s);

    s->irq_pwm = qdev_get_gpio_in(armv7m, RP2350_IRQ_PWM_WRAP_0);
    s->irq_dma = qdev_get_gpio_in(armv7m, RP2350_IRQ_DMA_0);

    s->overlay_fd = -1;

    s->timer_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    g_rp2350_soc = s;
}

static void rp2350_soc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rp2350_soc_realize;
    dc->user_creatable = false;
}

static const TypeInfo rp2350_soc_info = {
    .name = TYPE_RP2350_SOC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RP2350State),
    .instance_init = rp2350_soc_init,
    .class_init = rp2350_soc_class_init,
};

static void rp2350_register_types(void)
{
    type_register_static(&rp2350_soc_info);
}

type_init(rp2350_register_types)

/* ------------------------------------------------------------------ */
/* HMP `world` command (minimal E1 verb set)                           */

static void hmp_world_show(Monitor *mon, RP2350State *s)
{
    McpicoWorldState *w = &s->world;

    monitor_printf(mon, "world:\n");
    monitor_printf(mon, "  swb=%s ptt=%s sql=%s csq=%s pll_lock=%s\n",
                   w->swb_off ? "off" : "on",
                   w->ptt ? "keyed" : "released",
                   w->sql ? "on" : "off",
                   w->csq ? "on" : "off",
                   w->pll_lock ? "yes" : "no");
    monitor_printf(mon, "  gpio_out=0x%08x gpio_oe=0x%08x gpio_in=0x%08x\n",
                   s->gpio_out, s->gpio_oe, sio_gpio_in(s));
    monitor_printf(mon, "  dptt=%s call_led=%s\n",
                   (s->gpio_out & (1u << PIN_DPTT)) ? "inactive" : "ACTIVE",
                   (s->gpio_out & (1u << PIN_CALL_LED)) ? "on" : "off");
    monitor_printf(mon, "  head: %u bytes logged, %u queued for echo\n",
                   s->world.head.tx_log_len, s->world.head.echo_len);
    monitor_printf(mon, "  vtime=%" PRId64 " ms\n",
                   (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->timer_base_ns)
                   / 1000000);
}

static void hmp_world_head_log(Monitor *mon, RP2350State *s, bool clear)
{
    McpicoHeadState *h = &s->world.head;

    monitor_printf(mon, "head tx log (%u bytes):", h->tx_log_len);
    for (unsigned i = 0; i < h->tx_log_len; i++) {
        monitor_printf(mon, "%s%02x", (i % 16) ? " " : "\n  ", h->tx_log[i]);
    }
    monitor_printf(mon, "\nhead rx log (%u bytes):", h->rx_log_len);
    for (unsigned i = 0; i < h->rx_log_len; i++) {
        monitor_printf(mon, "%s%02x", (i % 16) ? " " : "\n  ", h->rx_log[i]);
    }
    monitor_printf(mon, "\n");
    if (clear) {
        h->tx_log_len = 0;
        h->rx_log_len = 0;
    }
}

static const char *led_state_str(uint8_t v)
{
    return v == 2 ? "BLNK" : (v == 1 ? "ON" : "-");
}

/* Render the control head 3 faceplate (see doc/control-head3.jpg):
 * volume knob and D1/D2 left of the 8-char LCD, LED column beside the
 * display, D3-D8 soft buttons underneath, 3x4 numeric pad on the right.
 * The trailing text=[...] line is the stable machine-parsable form used
 * by the test suite. */
static void hmp_world_display(Monitor *mon, RP2350State *s)
{
    McpicoHeadState *h = &s->world.head;
    char text[9], blink[9], arrows[9];

    for (int i = 0; i < 8; i++) {
        text[i] = h->disp[i];
        blink[i] = h->disp_blink[i] ? '*' : ' ';
        arrows[i] = h->arrows[i] == 2 ? 'B' : (h->arrows[i] == 1 ? '^' : ' ');
    }
    text[8] = blink[8] = arrows[8] = 0;

    monitor_printf(mon,
        "  MOTOROLA MC micro\n"
        "          .----------.\n"
        " ( )  [D1]| %s |o R %-4s  [1] [2] [3]\n"
        "      [D2]| %s |o Y %-4s  [4] [5] [6]\n"
        "          '----------'o G %-4s  [7] [8] [9]\n"
        "  [D3][D4][D5][D6][D7][D8]      [*] [0] [#]\n",
        text, led_state_str(h->led_red),
        arrows, led_state_str(h->led_yellow),
        led_state_str(h->led_green));
    monitor_printf(mon, "text=[%s] arrows=[%s] blink=[%s] cursor=%u "
                   "leds=R:%s,Y:%s,G:%s\n",
                   text, arrows, blink, h->cursor,
                   led_state_str(h->led_red),
                   led_state_str(h->led_yellow),
                   led_state_str(h->led_green));
}

static bool world_parse_onoff(Monitor *mon, const char *arg, bool *out)
{
    if (g_str_equal(arg, "on")) {
        *out = true;
        return true;
    }
    if (g_str_equal(arg, "off")) {
        *out = false;
        return true;
    }
    monitor_printf(mon, "world: expected on|off, got '%s'\n", arg);
    return false;
}

void hmp_world(Monitor *mon, const QDict *qdict)
{
    RP2350State *s = g_rp2350_soc;
    const char *cmd = qdict_get_try_str(qdict, "cmd");
    McpicoWorldState *w;
    bool v;

    if (!s) {
        monitor_printf(mon, "world: no mcpico machine present\n");
        return;
    }
    w = &s->world;

    if (!cmd || g_str_equal(cmd, "show")) {
        hmp_world_show(mon, s);
        return;
    }
    if (g_str_equal(cmd, "display")) {
        hmp_world_display(mon, s);
        return;
    }
    if (g_str_equal(cmd, "head log")) {
        hmp_world_head_log(mon, s, false);
        return;
    }
    if (g_str_equal(cmd, "head log clear")) {
        hmp_world_head_log(mon, s, true);
        return;
    }
    if (g_str_has_prefix(cmd, "key ")) {
        /* one or more keys, e.g. "world key 1 4 5 6 2 5 #" */
        gchar **names = g_strsplit(cmd + 4, " ", -1);

        for (unsigned i = 0; names[i]; i++) {
            int code;

            if (names[i][0] == '\0') {
                continue;
            }
            code = mcpico_head_key_code(names[i]);
            if (code < 0) {
                monitor_printf(mon, "world: unknown key '%s' "
                               "(0-9,*,#,d1-d8,enter,exit,0xNN)\n", names[i]);
                break;
            }
            if (w->head.key_q_len >= ARRAY_SIZE(w->head.key_q)) {
                monitor_printf(mon, "world: key queue full, '%s' and "
                               "following dropped\n", names[i]);
                break;
            }
            w->head.key_q[w->head.key_q_len++] = code;
        }
        g_strfreev(names);
        /* go through the pacing timer so the first key also waits for
         * a quiet line */
        if (!timer_pending(w->head.key_timer)) {
            timer_mod(w->head.key_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
        return;
    }
    if (g_str_equal(cmd, "keyq")) {
        /* injection progress, for host-side synchronization */
        if (w->head.key_await) {
            monitor_printf(mon, "keyq: queued=%u await=0x%02x\n",
                           w->head.key_q_len, w->head.key_await);
        } else {
            monitor_printf(mon, "keyq: queued=%u await=none\n",
                           w->head.key_q_len);
        }
        return;
    }
    if (g_str_has_prefix(cmd, "ptt ")) {
        if (world_parse_onoff(mon, cmd + 4, &v)) {
            w->ptt = v;
        }
        return;
    }
    if (g_str_has_prefix(cmd, "sql ")) {
        if (world_parse_onoff(mon, cmd + 4, &v)) {
            w->sql = v;
        }
        return;
    }
    if (g_str_has_prefix(cmd, "csq ")) {
        if (world_parse_onoff(mon, cmd + 4, &v)) {
            w->csq = v;
        }
        return;
    }
    if (g_str_has_prefix(cmd, "swb ")) {
        if (world_parse_onoff(mon, cmd + 4, &v)) {
            w->swb_off = !v;   /* swb on = radio powered = pin low */
        }
        return;
    }
    if (g_str_has_prefix(cmd, "lock ")) {
        if (world_parse_onoff(mon, cmd + 5, &v)) {
            w->pll_lock = v;
        }
        return;
    }
    if (g_str_equal(cmd, "pll")) {
        /* f_step is implied by the R divider (f_ref = 14.4 MHz);
         * channel = N * prescaler + A (prescaler 40 on 2m, 127 on
         * 70cm - report both interpretations, the test knows its
         * band) */
        uint32_t fstep = w->pll_r ? 14400000u / w->pll_r : 0;

        monitor_printf(mon, "pll: N=%u A=%u R=%u lock=%s\n",
                       w->pll_n, w->pll_a, w->pll_r,
                       w->pll_lock ? "yes" : "no");
        if (fstep) {
            uint32_t ch40 = (uint32_t)w->pll_n * 40 + w->pll_a;
            uint32_t ch127 = (uint32_t)w->pll_n * 127 + w->pll_a;

            monitor_printf(mon, "  f_step=%u Hz\n", fstep);
            monitor_printf(mon, "  2m  (P=40):  ch=%u f_vco=%u Hz\n",
                           ch40, ch40 * fstep);
            monitor_printf(mon, "  70cm(P=127): ch=%u f_vco=%u Hz\n",
                           ch127, ch127 * fstep);
        }
        return;
    }
    if (g_str_equal(cmd, "sr")) {
        uint8_t o = w->sr_outputs;

        monitor_printf(mon, "shift register: 0x%02x\n", o);
        monitor_printf(mon,
            "  audio_pa=%d 9v6=%d txvco=%d pwr_lo=%d ext_alarm=%d "
            "sel_att=%d mic=%d rx_audio=%d\n",
            !!(o & 0x01), !!(o & 0x02), !!(o & 0x04), !!(o & 0x08),
            !!(o & 0x10), !!(o & 0x20), !!(o & 0x40), !!(o & 0x80));
        return;
    }
    if (g_str_has_prefix(cmd, "tone ")) {
        /* "tone <hz> <ampl>" or "tone off"; ampl in ADC counts */
        double hz = 0, ampl = 0;

        if (!g_str_equal(cmd + 5, "off") &&
            sscanf(cmd + 5, "%lf %lf", &hz, &ampl) != 2) {
            monitor_printf(mon, "world: usage: tone <hz> <ampl> | tone off\n");
            return;
        }
        w->tone_hz = hz;
        w->tone_ampl = ampl;
        monitor_printf(mon, "adc source: %.1f Hz, ampl %.0f counts\n",
                       w->tone_hz, w->tone_ampl);
        return;
    }
    if (g_str_equal(cmd, "txtone")) {
        double pl_ampl, sel_ampl;
        double pl_hz = mcpico_estimate_tone_hz(w->pl_ring, w->ring_count,
                                               w->ring_widx,
                                               ARRAY_SIZE(w->pl_ring),
                                               50000.0, &pl_ampl);
        double sel_hz = mcpico_estimate_tone_hz(w->sel_ring, w->ring_count,
                                                w->ring_widx,
                                                ARRAY_SIZE(w->sel_ring),
                                                50000.0, &sel_ampl);

        monitor_printf(mon, "txtone: samples=%u pl=%.2f Hz (ampl %.0f) "
                       "sel=%.2f Hz (ampl %.0f)\n",
                       w->ring_count, pl_hz, pl_ampl, sel_hz, sel_ampl);
        return;
    }
    if (g_str_equal(cmd, "dtmf")) {
        /* the two strongest spectral peaks on the SEL output, low
         * frequency first (a DTMF digit is two sin_tab sines summed
         * at half scale each) */
        double f[2], a[2];
        unsigned nt = mcpico_estimate_tones(w->sel_ring, w->ring_count,
                                            w->ring_widx,
                                            ARRAY_SIZE(w->sel_ring),
                                            50000.0, 2, f, a);

        monitor_printf(mon, "dtmf: tones=%u", nt);
        for (unsigned t = 0; t < nt; t++) {
            monitor_printf(mon, " f%u=%.2f Hz (ampl %.0f)",
                           t + 1, f[t], a[t]);
        }
        monitor_printf(mon, "\n");
        return;
    }
    if (g_str_equal(cmd, "wd")) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        monitor_printf(mon, "watchdog: last_service=%.1f ms ago, "
                       "prev_gap=%.1f ms, max_gap=%.1f ms\n",
                       w->wd_last_ns ? (now - w->wd_last_ns) / 1e6 : -1.0,
                       w->wd_prev_gap_ns / 1e6, w->wd_max_gap_ns / 1e6);
        return;
    }
    if (g_str_equal(cmd, "flash show")) {
        unsigned dirty = 0;

        monitor_printf(mon, "flash overlay: %s\n",
                       s->overlay_fd >= 0 ? "attached" : "none");
        for (unsigned sec = 0; sec < OVERLAY_NSECTORS; sec++) {
            if (s->overlay_bitmap[sec / 8] & (1u << (sec % 8))) {
                monitor_printf(mon, "  sector %4u @ flash 0x%06x dirty\n",
                               sec, sec * OVERLAY_SECTOR_SIZE);
                dirty++;
            }
        }
        monitor_printf(mon, "  %u dirty sector(s)\n", dirty);
        return;
    }
    monitor_printf(mon, "world: unknown subcommand '%s'\n"
                   "  available: show | display | head log [clear] | "
                   "key <k...> | keyq | pll | sr | tone <hz> <ampl> | txtone | "
                   "dtmf | wd | flash show | ptt on|off | sql on|off | "
                   "csq on|off | swb on|off | lock on|off\n", cmd);
}
