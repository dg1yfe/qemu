/*
 * RP2350 SoC (Raspberry Pi Pico 2) - minimal model for the mcpico machine
 *
 * Emulates what the mcpico radio firmware (pico-sdk 2.3 + FreeRTOS) needs:
 * Cortex-M33 core 0 (Secure-only), fake bootrom with the runtime ROM API,
 * XIP flash as RAM, clocks/resets echo blocks, TIMER0, SIO GPIO, UART1
 * with a built-in control-head model, PWM/ADC/DMA, and a "world" model
 * of the radio around the chip (controlled via the HMP `world` command).
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_RP2350_H
#define HW_ARM_RP2350_H

#include "hw/core/sysbus.h"
#include "hw/arm/armv7m.h"
#include "hw/core/clock.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RP2350_SOC "rp2350-soc"
OBJECT_DECLARE_SIMPLE_TYPE(RP2350State, RP2350_SOC)

/* memory map */
#define RP2350_ROM_BASE        0x00000000u
#define RP2350_ROM_SIZE        0x00001000u
#define RP2350_FLASH_BASE      0x10000000u
#define RP2350_FLASH_SIZE      0x00400000u   /* 4 MB (Pico 2 W25Q32) */
#define RP2350_XIP_SRAM_BASE   0x13ffc000u
#define RP2350_XIP_SRAM_SIZE   0x00004000u
#define RP2350_XIP_MAINT_BASE  0x18000000u
#define RP2350_XIP_MAINT_SIZE  0x04000000u
#define RP2350_SRAM_BASE       0x20000000u
#define RP2350_SRAM_SIZE       0x00082000u   /* 520 KB */

#define RP2350_FLASHCTL_BASE   0x40170000u   /* fake-bootrom doorbell */

#define RP2350_NUM_IRQ         52
#define RP2350_IRQ_PWM_WRAP_0  8
#define RP2350_IRQ_DMA_0       10
#define RP2350_IRQ_UART1       34

#define RP2350_NUM_DMA_CH      16

/* generic APB register block (4 KB register window + the RP2350 atomic
 * aliases at +0x1000 XOR / +0x2000 SET / +0x3000 CLR, decoded centrally) */
typedef struct RP2350ApbBlock {
    struct RP2350State *soc;
    const char *name;
    MemoryRegion mr;
    uint32_t *regs;                            /* 0x1000 bytes backing   */
    uint32_t (*read)(struct RP2350State *s, struct RP2350ApbBlock *b,
                     uint32_t off);
    void (*write)(struct RP2350State *s, struct RP2350ApbBlock *b,
                  uint32_t off, uint32_t val);
} RP2350ApbBlock;

/* control head (far end of UART1): protocol-faithful echo/ack model plus
 * display/LED/arrow state tracking and key injection (decode tables and
 * semantics ported from the validated MC70 head shim) */
typedef struct McpicoHeadState {
    /* echo path back to the firmware, paced at 1200 Bd 7O1 */
    uint8_t  echo_q[64];
    unsigned echo_len;
    QEMUTimer *echo_timer;
    /* raw logs of both directions, for `world head log` */
    uint8_t  tx_log[512];        /* firmware -> head */
    unsigned tx_log_len;
    uint8_t  rx_log[512];        /* head -> firmware (as consumed)      */
    unsigned rx_log_len;
    /* rendered display state */
    char     disp[8];            /* decoded ASCII, ' ' when blank      */
    uint8_t  disp_blink[8];      /* per-position blink flag            */
    uint8_t  arrows[8];          /* 0 off / 1 on / 2 blink             */
    uint8_t  led_yellow;         /* 0 off / 1 on / 2 blink             */
    uint8_t  led_green;
    uint8_t  led_red;
    uint8_t  cursor;
    int      pending_prefix;     /* 0x4D/4E/4F/5D/5E/5F, -1 = none     */
    /* key injection: scan codes queued host-side, sent one at a time,
     * each waiting for the firmware's ack echo, then the real head's
     * inter-key time (~158 ms) before the next one - the firmware's
     * key queue is one deep and acks even when full */
    uint8_t  key_q[16];
    unsigned key_q_len;
    uint8_t  key_await;          /* scan code awaiting firmware ack    */
    QEMUTimer *key_timer;        /* inter-key pacing                   */
    int64_t  last_fw_tx_ns;      /* for line-quiet detection: the fw's
                                    1-deep key queue drops keys while
                                    the UI task is busy redrawing       */
} McpicoHeadState;

/* mcpico_world.c: head display decoder + key helpers */
void mcpico_head_reset_display(McpicoHeadState *h);
void mcpico_head_apply_display(McpicoHeadState *h, uint8_t byte);
int mcpico_head_key_code(const char *name);       /* -1 if unknown */

/* the "world" around the chip */
typedef struct McpicoWorldState {
    McpicoHeadState head;
    /* SBUS devices (shared CLK/DATA serial bus). As in the hardware,
     * every device has its own internal shift register and all of them
     * shift on every clock rising edge - unrelated bus traffic runs
     * straight through; only the device's latch strobe makes its
     * register content take effect. */
    uint8_t  sr_shift;           /* 8-bit output shift register (74HC4094-
                                    style): internal stage               */
    uint8_t  sr_outputs;         /* its latched outputs: SR_* bits       */
    uint32_t pll_shift;          /* PLL synthesizer internal register
                                    (MC145158-style, 18 bits kept)       */
    uint16_t pll_n;              /* latched N divider                    */
    uint8_t  pll_a;              /* latched A divider                    */
    uint16_t pll_r;              /* latched R divider                    */
    QEMUTimer *pll_lock_timer;   /* re-lock delay after divider changes  */
    /* discrete inputs (composed into SIO GPIO_IN) */
    bool ptt;          /* GP11, 1 = keyed                    */
    bool swb_off;      /* GP12, 1 = power switch off         */
    bool sql;          /* GP14, 1 = carrier detected         */
    bool pll_lock;     /* GP15, 1 = locked                   */
    bool csq;          /* GP16 */
    bool call_sw_idle; /* GP17, pull-up idle = 1             */
    bool emerg_idle;   /* GP0 */
    bool hub_idle;     /* GP13 */
    bool test_idle;    /* GP3  */
    bool f1_sense;     /* GP9  */
} McpicoWorldState;

struct RP2350State {
    SysBusDevice parent_obj;

    ARMv7MState armv7m;
    Clock *sysclk;
    Clock *refclk;

    MemoryRegion rom;
    MemoryRegion flash;
    MemoryRegion xip_sram;
    MemoryRegion xip_maint;
    MemoryRegion sram;
    MemoryRegion apb_background;
    MemoryRegion sio_mr;
    MemoryRegion dma_mr;

    /* APB blocks (see rp2350.c block table) */
    RP2350ApbBlock *blocks;
    unsigned num_blocks;

    /* SIO state */
    uint32_t gpio_out;
    uint32_t gpio_oe;

    /* UART1 state (PL011-layout subset, FIFOs disabled by firmware) */
    uint32_t uart_regs[0x50 / 4];
    uint8_t  uart_rx_byte;
    bool     uart_rx_valid;

    /* DMA register file (16 ch x 0x40 + control block) */
    uint32_t dma_regs[0x1000 / 4];

    /* fake-bootrom flash doorbell */
    uint32_t flashctl[4];                      /* ADDR SIZE SRC CTRL */

    /* virtual-time base for TIMER0 (us since machine start) */
    int64_t timer_base_ns;

    McpicoWorldState world;
};

/* board -> SoC */
void rp2350_load_firmware(RP2350State *s, const char *filename);

#endif /* HW_ARM_RP2350_H */
