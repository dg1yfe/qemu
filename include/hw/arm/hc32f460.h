/*
 * HC32F460 SoC — Huada Semiconductor Cortex-M4F microcontroller
 *
 * Used in the USWB11A2 wallbox EV charger.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_HC32F460_H
#define HW_ARM_HC32F460_H

#include "hw/core/sysbus.h"
#include "hw/arm/armv7m.h"
#include "qom/object.h"
#include "hw/core/clock.h"
#include "qemu/timer.h"

/* ── Memory map ──────────────────────────────────────────────────── */
#define HC32F460_FLASH_BASE     0x00000000
#define HC32F460_FLASH_SIZE     (512 * 1024)    /* 512 KB */

#define HC32F460_SRAM3_BASE     0x1FFF8000
#define HC32F460_SRAM3_SIZE     (32 * 1024)     /* 32 KB */

#define HC32F460_SRAM12_BASE    0x20000000
#define HC32F460_SRAM12_SIZE    (128 * 1024)    /* 128 KB */

/* ── Peripheral base addresses ───────────────────────────────────── */
#define HC32F460_EFM_BASE       0x40010000
#define HC32F460_EFM_SIZE       0x1000

#define HC32F460_USART1_BASE    0x4001D000
#define HC32F460_USART2_BASE    0x4001D400
#define HC32F460_USART3_BASE    0x40021000
#define HC32F460_USART4_BASE    0x40021400
#define HC32F460_USART_SIZE     0x1C

#define HC32F460_PWC_BASE       0x40048000      /* FCG0-FCG0PC */
#define HC32F460_PWC_SIZE       0x20

#define HC32F460_SRAMC_BASE     0x40050800
#define HC32F460_SRAMC_SIZE     0x20

#define HC32F460_INTC_BASE      0x40051000
#define HC32F460_INTC_SIZE      0x400

#define HC32F460_GPIO_BASE      0x40053800
#define HC32F460_GPIO_SIZE      0x60

#define HC32F460_GPIO_CFG_BASE  0x40053BF0      /* PSPCR, PCR/PFSR regs */
#define HC32F460_GPIO_CFG_SIZE  0x160

#define HC32F460_PWC_CTRL_BASE  0x400543F0      /* FPRC + power config */
#define HC32F460_PWC_CTRL_SIZE  0x10

#define HC32F460_TMR6_1_BASE    0x40018000
#define HC32F460_TMR6_2_BASE    0x40018400
#define HC32F460_TMR6_3_BASE    0x40018800
#define HC32F460_TMR6_SPACING   0x400
#define HC32F460_TMR6_REG_SIZE  0x90            /* 36 registers per unit */
#define HC32F460_NUM_TMR6       3

#define HC32F460_CMU_BASE       0x40054000
#define HC32F460_CMU_SIZE       0x430           /* covers PLL + XTAL cfg */

/* ── NVIC ────────────────────────────────────────────────────────── */
/* HC32F460 has 144 IRQ lines via INTC → 32 NVIC external interrupts */
#define HC32F460_NUM_IRQ        32

/* ── Clock ───────────────────────────────────────────────────────── */
#define HC32F460_SYSCLK_FRQ     (20 * 1000 * 1000)  /* 20 MHz (boot) */

/* ── QOM types ───────────────────────────────────────────────────── */
#define TYPE_HC32F460_SOC "hc32f460-soc"
OBJECT_DECLARE_SIMPLE_TYPE(HC32F460State, HC32F460_SOC)

/* USART register offsets */
#define USART_SR    0x00    /* Status Register (read-only) */
#define USART_TDR   0x04    /* Transmit Data Register (16-bit) */
#define USART_RDR   0x06    /* Receive Data Register (16-bit, read-only) */
#define USART_BRR   0x08    /* Baud Rate Register */
#define USART_CR1   0x0C    /* Control Register 1 */
#define USART_CR2   0x10    /* Control Register 2 */
#define USART_CR3   0x14    /* Control Register 3 */
#define USART_PR    0x18    /* Prescaler Register */

/* USART SR bits */
#define USART_SR_TXE  (1 << 7)   /* TX buffer empty */
#define USART_SR_TC   (1 << 6)   /* TX complete */

/* Number of USART instances */
#define HC32F460_NUM_USART  4

struct HC32F460State {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    ARMv7MState armv7m;

    /* Memory regions */
    MemoryRegion flash;
    MemoryRegion sram3;
    MemoryRegion sram12;

    /* Clocks */
    Clock *sysclk;
    Clock *refclk;

    /* Peripherals */
    MemoryRegion efm;
    MemoryRegion sramc;
    MemoryRegion cmu;
    MemoryRegion intc;
    MemoryRegion gpio;
    MemoryRegion gpio_cfg;      /* GPIO config: PSPCR + PCR/PFSR regs */
    MemoryRegion pwc;           /* PWC: FCG clock gates */
    MemoryRegion pwc_ctrl;      /* PWC: FPRC + power config */
    MemoryRegion usart[HC32F460_NUM_USART];

    /* INTC register backing store: 128 SEL registers */
    uint32_t intc_sel[128];

    /* CMU backing store (initialized to 0xFF — all clocks ready) */
    uint8_t cmu_regs[HC32F460_CMU_SIZE];

    /* GPIO config backing store (PCR/PFSR pin configuration) */
    uint8_t gpio_cfg_regs[HC32F460_GPIO_CFG_SIZE];

    /* PWC backing stores */
    uint8_t pwc_regs[HC32F460_PWC_SIZE];
    uint8_t pwc_ctrl_regs[HC32F460_PWC_CTRL_SIZE];

    /* USART register backing store: BRR, CR1, CR2, CR3, PR per instance */
    uint32_t usart_brr[HC32F460_NUM_USART];
    uint32_t usart_cr1[HC32F460_NUM_USART];
    uint32_t usart_cr2[HC32F460_NUM_USART];
    uint32_t usart_cr3[HC32F460_NUM_USART];
    uint32_t usart_pr[HC32F460_NUM_USART];

    /* Timer6 (3 units) */
    MemoryRegion tmr6[HC32F460_NUM_TMR6];
    uint32_t tmr6_regs[HC32F460_NUM_TMR6][HC32F460_TMR6_REG_SIZE / 4];
    QEMUTimer *tmr6_timer[HC32F460_NUM_TMR6];

    /* NVIC IRQ input lines (cached for peripheral→NVIC signaling) */
    qemu_irq nvic_irq[HC32F460_NUM_IRQ];
};

#endif /* HW_ARM_HC32F460_H */
