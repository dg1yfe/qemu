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
#include "chardev/char-fe.h"
#include "hw/usb/hcd-dwc2.h"

/* ── Memory map ──────────────────────────────────────────────────── */
#define HC32F460_FLASH_BASE     0x00000000
#define HC32F460_FLASH_SIZE     (512 * 1024)    /* 512 KB */

#define HC32F460_SRAM3_BASE     0x1FFF8000
#define HC32F460_SRAM3_SIZE     (32 * 1024)     /* 32 KB */

#define HC32F460_SRAM12_BASE    0x20000000
#define HC32F460_SRAM12_SIZE    (128 * 1024)    /* 128 KB */

/* ── Peripheral base addresses ───────────────────────────────────── */
#define HC32F460_EFM_BASE       0x40010400
#define HC32F460_EFM_SIZE       0x400

#define HC32F460_AOS_BASE       0x40010800
#define HC32F460_AOS_SIZE       0x400

#define HC32F460_USART1_BASE    0x4001D000  /* Gate485 smart meter, 9 600 8N1, RX-only */
#define HC32F460_USART2_BASE    0x4001D400  /* Net485 master/slave, 4 800 8N1, bidirectional */
#define HC32F460_USART3_BASE    0x40021000  /* Modbus RTU debug, 9 600 8N1 */
#define HC32F460_USART4_BASE    0x40021400  /* DWIN display, 57 600 8N1, TX-only */
#define HC32F460_USART_SIZE     0x1C

/* Per-USART baud rates derived from runtime BRR + CR1.OVER8 + PR.PSC
 * against the DDL formula
 *   B = (PCLK1 / PSC_div) × (128 + DIV_F) /
 *       (8 × (2 − OVER8) × (DIV_I + 1) × 256)
 * with PCLK1 = 40 MHz, OVER8 = 1 (8× oversampling) on every USART.
 * All four hit a standard rate within ≤0.25 %.  Source: firmware
 * register state — see EMULATION.md "USART × 4" for the full table. */

#define HC32F460_PWC_BASE       0x40048000      /* FCG0-FCG0PC */
#define HC32F460_PWC_SIZE       0x20

#define HC32F460_WDT_BASE       0x40049000      /* WDT_CR / SR / RR */
#define HC32F460_WDT_SIZE       0x10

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

/* USBFS host controller (Synopsys DWC2 OTG core).  HC32F460 keeps
 * the canonical DWC2 register layout, so QEMU's hw/usb/hcd-dwc2.c
 * model is a drop-in fit.  The system-control block at 0x40055400
 * (host/device mode select) is a separate small region; we stub it
 * since the firmware always runs the controller in host mode. */
#define HC32F460_USBFS_BASE      0x400C0000
#define HC32F460_USBFS_SIZE      0x11000      /* DWC2 MMIO size */
#define HC32F460_USBFS_SYS_BASE  0x40055400
#define HC32F460_USBFS_SYS_SIZE  0x400
/* USBFS IRQ doesn't have a fixed NVIC slot — the firmware's
 * `usbh_isr_handler` programs INTC SEL[N] = INT_SRC_USBFS_GLB (event
 * 275) where N is whatever slot it picks (currently 29).  DWC2's IRQ
 * output is routed through hc32f460_intc_set_source_level() rather than
 * being hardwired with sysbus_connect_irq. */

#define HC32F460_TMR6_1_BASE    0x40018000
#define HC32F460_TMR6_2_BASE    0x40018400
#define HC32F460_TMR6_3_BASE    0x40018800
#define HC32F460_TMR6_SPACING   0x400
#define HC32F460_TMR6_REG_SIZE  0x90            /* 36 registers per unit */
#define HC32F460_NUM_TMR6       3

#define HC32F460_TMRA_1_BASE    0x40015000
#define HC32F460_TMRA_2_BASE    0x40015400
#define HC32F460_TMRA_3_BASE    0x40015800
#define HC32F460_TMRA_4_BASE    0x40015C00
#define HC32F460_TMRA_5_BASE    0x40016000
#define HC32F460_TMRA_6_BASE    0x40016400
#define HC32F460_TMRA_SPACING   0x400
#define HC32F460_TMRA_REG_SIZE  0x160           /* CNTER through PCONR8 */
#define HC32F460_NUM_TMRA       6

#define HC32F460_DMA1_BASE      0x40053000
#define HC32F460_DMA2_BASE      0x40053400
#define HC32F460_DMA_SIZE       0x400           /* 1 KB per unit */
#define HC32F460_DMA_REG_SIZE   0x140           /* global + 4 channels */
#define HC32F460_NUM_DMA        2
#define HC32F460_DMA_NUM_CH     4               /* channels per unit */

#define HC32F460_ADC1_BASE      0x40040000
#define HC32F460_ADC2_BASE      0x40040400
#define HC32F460_ADC_SIZE       0x400           /* 1 KB per unit */
#define HC32F460_ADC_REG_SIZE   0x80            /* registers through DR15 */
#define HC32F460_NUM_ADC        2

#define HC32F460_I2C1_BASE      0x4004E000
#define HC32F460_I2C2_BASE      0x4004E400
#define HC32F460_I2C3_BASE      0x4004E800
#define HC32F460_I2C_SIZE       0x40            /* per unit register space */
#define HC32F460_NUM_I2C        3

#define HC32F460_CMU_BASE       0x40054000
#define HC32F460_CMU_SIZE       0x430           /* covers PLL + XTAL cfg */

/* ── NVIC ────────────────────────────────────────────────────────── */
/* HC32F460 has 144 IRQ lines via INTC → 128 NVIC external interrupts */
#define HC32F460_NUM_IRQ        128

/* ── Clock ───────────────────────────────────────────────────────── */
/* Clock tree, fully verified from the firmware image (no QEMU runtime
 * needed for any of these numbers):
 *
 *   HRC 16 MHz  ← ICG1 @ flash 0x404 = 0xFFFFFEFF, bit 0
 *                (HRCFREQSEL) = 1 → DDL `ICG_HRC_16M`.
 *   ↓
 *   MPLL  ← system_clock_init @ 0x11792 builds a 5-u32 stack struct
 *           {P, Q, R, N, M} = {2, 2, 2, 40, 2}, hands it to
 *           CLK_MpllConfig @ 0x1194c which BFI-encodes
 *           (struct[i] − 1) into PLLCFGR (CMU + 0x100): P=1, Q=1,
 *           R=1, N=39, M=1.
 *   ↓
 *   VCO = HRC × (N+1) / (M+1) = 16 × 40 / 2 = 320 MHz
 *   SYSCLK = VCO / (P+1) = 320 / 2 = 160 MHz
 *   ↓
 *   CMU_SCFGR = 0x00022222 (CMU + 0x20)  ← CLK_SetSysClkDiv @ 0x11d20
 *     HCLK  = SYSCLK/1 = 160 MHz  (CPU core, SysTick — LOAD=159999)
 *     EXCLK = SYSCLK/1 = 160 MHz
 *     PCLK0 = SYSCLK/4 =  40 MHz  (Timer6, PWM)
 *     PCLK1 = SYSCLK/4 =  40 MHz  (TimerA, USART, SPI, I2C)
 *     PCLK2 = SYSCLK/4 =  40 MHz
 *     PCLK3 = SYSCLK/4 =  40 MHz
 *     PCLK4 = SYSCLK/4 =  40 MHz
 *
 * HC32F460_SYSCLK_FRQ is passed to the armv7m model → drives SysTick.
 * FreeRTOS configures SysTick after PLL init with LOAD=159999 (160 MHz).
 */
#define HC32F460_SYSCLK_FRQ     (160 * 1000 * 1000) /* 160 MHz (HCLK post-PLL) */

/* PCLK0 = PCLK1 = SYSCLK/4 = 40 MHz nominal.
 * The internal HRC oscillator (16 MHz ±1%) is typically ~0.5% fast,
 * giving PCLK ≈ 40.2 MHz.  This affects both Timer6 (app tick) and
 * TimerA5 (ADC trigger).  For TimerA5 in triangle mode (period=3998
 * clocks), the +0.5% ensures >200 ADC samples per 50 Hz mains cycle,
 * which the firmware's rms_compute_final threshold requires. */
#define HC32F460_PCLK0_FRQ     (40200000)           /* 40.2 MHz (PCLK0) */
#define HC32F460_PCLK1_FRQ     (40200000)           /* 40.2 MHz (PCLK1) */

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
#define USART_SR_RXNE (1 << 5)   /* RX buffer not empty (byte available) */

/* Number of USART instances */
#define HC32F460_NUM_USART  4

/* ── World model (external physical environment) ───────────────── */

/**
 * Simulates the physical world outside the wallbox: mains voltage,
 * charging current, PE conductor continuity, temperature.  Generates
 * sinusoidal samples at 10 kHz and feeds them into the ADC DR registers
 * which DMA then transfers to SRAM.
 */
typedef struct {
    /* Phase accumulator (radians, wraps at 2π) */
    double phase;
    double phase_increment;     /* 2π × 50Hz / 10kHz per sample */

    /* Mains voltage RMS per phase (V) — 0 = absent */
    double v_rms_l1;
    double v_rms_l2;
    double v_rms_l3;

    /* Charging current RMS (A) — flows when relay + state C */
    double i_rms;

    /* PE conductor continuity */
    bool pe_intact;

    /* NTC housing temperature (°C).  Drives ADC1 DR6, which the
     * firmware's adc_ntc_to_temp_degC (@ flash 0x...) converts back
     * to °C via its embedded lookup table at flash 0x2663C/0x2665C.
     * Default 25 °C — well inside the [-25 … 70] non-error band.
     * temperature_monitor (@ flash 0x...) raises ERROR 1 if the
     * 32-sample moving average is > 75 °C or ≤ -30 °C for 3 s. */
    double temperature_c;

    /* Control Pilot voltage (V) — determines IEC 61851 state:
     *   12V = State A (no vehicle)
     *    9V = State B (vehicle connected)
     *    6V = State C (charging)
     *    0V = fault */
    double cp_voltage;

    /* Zero-crossing detection state */
    uint16_t prev_v_l1_raw;
    uint32_t zc_sample_count;
    uint32_t zc_capture_value;  /* Timer6 capture value for deferred ZC */

    /* ── Rotary configuration switches ──────────────────────────────────
     * Four BCD rotary switches read through a 4:1 multiplexer.  The
     * firmware drives select lines to enable one switch at a time, then
     * reads the four data lines as an active-low BCD nibble.
     *
     * CH2 (node_id) is the master/slave selector:
     *    0 = OFF / standalone (single charger)
     *    1 = MASTER
     *    2-9 = SLAVE 1..8 (network ID for power-sharing)
     */
    uint8_t rotary_node_id;       /* CH2: 0-9 */
    uint8_t rotary_current_step;  /* CH3: 0-4 (max charge current selector) */
    uint8_t rotary_meter_tens;    /* CH1T: 0-9 (smartmeter RS485 addr tens) */
    uint8_t rotary_meter_ones;    /* CH1U: 0-9 (smartmeter RS485 addr units) */
    bool    rotary_role_slave;    /* PF2 strap: false=master, true=slave PCB */
} WorldModelState;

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
    MemoryRegion aos;
    MemoryRegion sramc;
    MemoryRegion cmu;
    MemoryRegion intc;
    MemoryRegion gpio;
    MemoryRegion gpio_cfg;      /* GPIO config: PSPCR + PCR/PFSR regs */
    MemoryRegion pwc;           /* PWC: FCG clock gates */
    MemoryRegion pwc_ctrl;      /* PWC: FPRC + power config */
    MemoryRegion wdt;           /* WDT: Watchdog Timer (CR/SR/RR) */
    MemoryRegion usart[HC32F460_NUM_USART];
    MemoryRegion i2c[HC32F460_NUM_I2C];

    /* INTC register backing store: 128 SEL registers */
    uint32_t intc_sel[128];

    /* AOS backing store (event routing trigger select registers) */
    uint8_t aos_regs[HC32F460_AOS_SIZE];

    /* CMU backing store (initialized to 0xFF — all clocks ready) */
    uint8_t cmu_regs[HC32F460_CMU_SIZE];

    /* GPIO config backing store (PCR/PFSR pin configuration) */
    uint8_t gpio_cfg_regs[HC32F460_GPIO_CFG_SIZE];

    /* PWC backing stores */
    uint8_t pwc_regs[HC32F460_PWC_SIZE];
    uint8_t pwc_ctrl_regs[HC32F460_PWC_CTRL_SIZE];

    /* WDT (Watchdog Timer) state — see "WDT" block in hc32f460.c */
    uint32_t   wdt_cr;            /* full CR config word */
    int64_t    wdt_deadline_ns;   /* absolute QEMU_CLOCK_VIRTUAL deadline */
    int64_t    wdt_period_ns;     /* cached period from CR */
    uint8_t    wdt_rr_state;      /* 0=idle, 1=saw key1 (0x0123) */
    bool       wdt_started;       /* set after first non-zero CR write */
    bool       wdt_tripped;       /* sticky: refresh missed at least once */
    QEMUTimer *wdt_timer;

    /* EFM (Embedded Flash Memory) controller state.  Only FRMC and FWMC
     * have firmware-visible backing; FAPRT collapses into a single
     * unlocked/locked bool. */
    bool     efm_unlocked;
    uint32_t efm_frmc;
    uint32_t efm_fwmc;

    /* Optional flash overlay (write-through file backing, attached via
     * `-flash-overlay <path>`).  fd is -1 when no overlay is configured.
     * `bitmap` caches the on-disk header's per-sector dirty bitmap; bit
     * `n` set ⇔ sector `n` (8 KB) is overlaid in the file.
     * File layout: 256-byte header (magic+version+sector_size+bitmap+
     * reserved), then sector slots at `0x100 + n*0x2000`.  Sparse on
     * disk — only touched sectors take space. */
    int      flash_overlay_fd;
    uint64_t flash_overlay_bitmap;
    char    *flash_overlay_path;   /* for error messages only */

    /* USART register backing store: BRR, CR1, CR2, CR3, PR per instance */
    uint32_t usart_brr[HC32F460_NUM_USART];
    uint32_t usart_cr1[HC32F460_NUM_USART];
    uint32_t usart_cr2[HC32F460_NUM_USART];
    uint32_t usart_cr3[HC32F460_NUM_USART];
    uint32_t usart_pr[HC32F460_NUM_USART];

    /* USART4 chardev frontend (DWIN display serial via -serial) */
    CharFrontend usart4_chr;

    /* USART4 direct PTY master fd (fallback when no chardev configured) */
    int usart4_pty_fd;

    /* USART4 TX completion timer — models byte-on-wire time */
    QEMUTimer *usart4_tx_timer;

    /* USART1 chardev frontend (Gate485 smart-meter bus, attached via
     * `-meter <dev>`).
     * The wallbox firmware reads USART1 RX byte-by-byte from RXNE IRQ
     * (mislabeled `isr_usart3_rxne` in Ghidra @ flash 0x20EEC; the
     * peripheral base it reads is 0x4001D000 = USART1) into the
     * Gate485 RX ringbuffer at 0x2000E0CC, which gate485_task @
     * 0x19780 then frame-parses.  AGENTS.md previously claimed
     * Gate485 lived on USART2 — that was wrong; USART2 (0x4001D400)
     * is Net485 (master/slave). */
    CharFrontend usart1_chr;

    /* USART2 chardev frontend (Net485 master/slave bus, attached via
     * `-net485 <dev>`).  Bidirectional: RX bytes pushed by the
     * chardev backend land in the per-USART RX FIFO and pulse
     * EVT_SRC_USART2_RI; firmware TX bytes (TDR writes) are forwarded
     * to the backend so a host-side peer / hub can see them.  Used
     * by tools/net485_emitter.py — see that file for the protocol. */
    CharFrontend usart2_chr;
    QEMUTimer   *usart2_tx_timer;   /* fires USART2_TI a tick after TDR write */

    /* USART3 chardev frontend (Modbus RTU debug bus, attached via
     * `-debug <dev>`).  Bidirectional: RX bytes pulse EVT_SRC_USART3_RI
     * so `isr_debug_usart3_rxne` runs; firmware TX bytes are forwarded
     * to the backend.  Firmware speaks Modbus RTU FC03/FC10 here —
     * see AGENTS.md "Modbus FC03 Read Holding Registers" for the
     * register map. */
    CharFrontend usart3_chr;
    QEMUTimer   *usart3_tx_timer;   /* fires USART3_TI via AOS after TDR write */

    /* Per-USART RX FIFO.  Sized for one full Gate485 frame (11 bytes)
     * plus headroom; bytes drain via USART_RDR reads.  USART1
     * (Gate485), USART2 (Net485), and USART3 (Modbus debug) are wired
     * to chardevs; USART4 is TX-only. */
    uint8_t  usart_rx_buf[HC32F460_NUM_USART][32];
    uint8_t  usart_rx_head[HC32F460_NUM_USART];
    uint8_t  usart_rx_tail[HC32F460_NUM_USART];

    /* I2C register backing store (3 units × 0x40 bytes) */
    uint8_t i2c_regs[HC32F460_NUM_I2C][HC32F460_I2C_SIZE];

    /* USBFS host controller (Synopsys DWC2 OTG, host mode only) */
    DWC2State    usbfs;
    MemoryRegion usbfs_sys;     /* USBFS_SYCTLREG @ 0x40055400 stub */

    /* Timer6 (3 units) */
    MemoryRegion tmr6[HC32F460_NUM_TMR6];
    uint32_t tmr6_regs[HC32F460_NUM_TMR6][HC32F460_TMR6_REG_SIZE / 4];
    QEMUTimer *tmr6_timer[HC32F460_NUM_TMR6];

    /* TimerA (6 units) — byte-level backing store (mixed 8/16-bit regs) */
    MemoryRegion tmra[HC32F460_NUM_TMRA];
    uint8_t tmra_regs[HC32F460_NUM_TMRA][HC32F460_TMRA_REG_SIZE];
    QEMUTimer *tmra_timer[HC32F460_NUM_TMRA];

    /* DMA (2 units, 4 channels each) */
    MemoryRegion dma[HC32F460_NUM_DMA];
    uint32_t dma_regs[HC32F460_NUM_DMA][HC32F460_DMA_REG_SIZE / 4];

    /* ADC (2 units) */
    MemoryRegion adc[HC32F460_NUM_ADC];
    uint32_t adc_regs[HC32F460_NUM_ADC][HC32F460_ADC_REG_SIZE / 4];

    /* NVIC IRQ input lines (cached for peripheral→NVIC signaling) */
    qemu_irq nvic_irq[HC32F460_NUM_IRQ];

    /* Zero-crossing timer — fires asynchronously between ADC samples
     * to model the real Timer6 hardware capture behavior */
    QEMUTimer *zc_timer;

    /* World model (external physical environment) */
    WorldModelState world;
};

/* ── Forward declarations for attached devices ─────────────────── */
struct AT24C02State;
struct MFRC522State;

/* ── Public API for world model ─────────────────────────────────── */

/**
 * Attach an AT24C02 EEPROM slave to the I2C bus.  Called by the board
 * model after initializing the EEPROM device.
 */
void hc32f460_i2c_attach_eeprom(struct AT24C02State *eeprom);

/**
 * Attach an MFRC522 RFID reader to the bit-banged GPIO I2C bus
 * (PD11=SCL, PD10/PD12=SDA depending on PF2 role strap, PA9=NRST).
 * Called by the board model after mfrc522_init().
 */
void hc32f460_i2c_attach_rfid(struct MFRC522State *rfid);

/**
 * Trigger a DMA channel transfer.  The DMA model reads SAR/DAR/DTCTL
 * from the channel's configured registers, performs the block copy in
 * the QEMU system address space, sets the BTC flag, and fires the
 * corresponding INTC source.
 *
 * This is the primary mechanism: peripheral hardware (ADC completion,
 * timer event via AOS) calls this to initiate the DMA transfer.
 */
void hc32f460_dma_trigger_channel(HC32F460State *s, int dma_unit, int channel);

/**
 * Signal DMA Block Transfer Complete without performing a transfer.
 * Optional shortcut for the world model when it has already written
 * data directly to the destination buffer and just needs the interrupt.
 */
void hc32f460_dma_fire_btc(HC32F460State *s, int dma_unit, int channel);

/**
 * Request a hard (power-cycle equivalent) reset on the next system
 * reset cycle.  Defined in uswb11a2.c — the SoC layer can't carry
 * this out alone since the kernel filename and SRAM region handles
 * live at the board level.  Caller must follow up with
 * qemu_system_reset_request() to actually trigger the reset.
 */
void uswb11a2_request_hard_reset(void);

/**
 * Attach a flash overlay file for EFM write persistence.  Called from
 * the board model after `load_image_targphys` has put the kernel into
 * `s->flash`.  If the file doesn't exist, it's created with a fresh
 * header.  If it does, the header is validated and each overlaid
 * sector is read back over the kernel's content (so the flash MR
 * reflects the persisted state before the vCPU starts).
 *
 * Returns 0 on success, -1 on fatal error (bad magic / version /
 * sector_size / I/O failure).  The caller should abort QEMU on -1.
 */
int hc32f460_flash_overlay_init(HC32F460State *s, const char *path);

/**
 * Reload the kernel image into `s->flash`.  Defined in uswb11a2.c.
 * Used by `world flash reset` to restore the flash MR to the
 * shipped-kernel state after wiping the overlay file.
 */
void uswb11a2_reload_kernel(void);

/**
 * Read the kernel image bytes into `buf`.  `buf_size` must be at
 * least HC32F460_FLASH_SIZE; the buffer is filled with the on-disk
 * kernel padded with 0xFF.  Returns HC32F460_FLASH_SIZE on success
 * or -1 on error.  Used by the SoC's VMState post_load hook to
 * re-sync the flash overlay file against the snapshot's flash MR.
 */
ssize_t uswb11a2_read_kernel_bytes(uint8_t *buf, size_t buf_size);

#endif /* HW_ARM_HC32F460_H */
