/*
 * MFRC522 contactless reader IC — behavioural I²C-bus model.
 *
 * Architecture:
 *   - Bit-banged I²C state machine (same shape as hw/arm/at24c02.c).
 *   - Register-byte protocol: write transactions are
 *       START → 0xA0 (write) → reg → data … → STOP
 *     Read transactions are
 *       START → 0xA0 → reg → REPEATED-START → 0xA1 (read) → data … → STOP
 *   - Most register accesses are pure storage; the magic happens when
 *     the firmware writes the CommandReg (0x01).  At that point we
 *     inspect the TX FIFO contents to figure out which PCD command was
 *     issued (REQA / anticol / select / auth / read) and synthesise the
 *     matching response into the RX FIFO.
 *   - ComIrqReg and Status2Reg always report success once a card is
 *     present; auth is a no-op.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/arm/mfrc522.h"

#include <string.h>

/* ── MFRC522 register offsets we actually care about ─────────────── */

#define REG_COMMAND        0x01
#define REG_COM_IEN        0x02
#define REG_DIV_IEN        0x03
#define REG_COM_IRQ        0x04
#define REG_DIV_IRQ        0x05
#define REG_ERROR          0x06
#define REG_STATUS1        0x07
#define REG_STATUS2        0x08
#define REG_FIFO_DATA      0x09
#define REG_FIFO_LEVEL     0x0A
#define REG_CONTROL        0x0C
#define REG_BIT_FRAMING    0x0D
#define REG_MODE           0x11
#define REG_TX_CONTROL     0x14
#define REG_TX_ASK         0x15
#define REG_CRC_RESULT_H   0x21
#define REG_CRC_RESULT_L   0x22
#define REG_RFCFG          0x26
#define REG_GSN            0x27
#define REG_CWGSP          0x28
#define REG_TMODE          0x2A
#define REG_TPRESCALER     0x2B
#define REG_TRELOAD_H      0x2C
#define REG_TRELOAD_L      0x2D

/* Subset of MFRC522 PCD commands we recognise */
#define CMD_IDLE           0x00
#define CMD_CALC_CRC       0x03
#define CMD_TRANSMIT       0x04
#define CMD_TRANSCEIVE     0x0C
#define CMD_AUTHENT        0x0E   /* firmware uses this for MIFARE auth */
#define CMD_SOFT_RESET     0x0F

/* ComIrqReg bits */
#define IRQ_TX_IRQ         0x40
#define IRQ_RX_IRQ         0x20
#define IRQ_IDLE_IRQ       0x10
#define IRQ_HI_ALERT_IRQ   0x08
#define IRQ_LO_ALERT_IRQ   0x04
#define IRQ_ERR_IRQ        0x02
#define IRQ_TIMER_IRQ      0x01

/* Status2Reg bits */
#define STATUS2_CRYPTO1_ON 0x08

/* ISO 14443-3 PICC commands the firmware sends through the FIFO */
#define PICC_REQA          0x52
#define PICC_ANTICOLL_CL1  0x93   /* 0x93 0x20 = anticol; 0x93 0x70 = select */
#define PICC_READ          0x30   /* MIFARE classic read block command */
#define PICC_AUTH_KEY_A    0x60   /* MIFARE auth, key A                    */
#define PICC_AUTH_KEY_B    0x61

/* ── FIFO helpers ────────────────────────────────────────────────── */

static void mfrc522_rx_clear(MFRC522State *s)
{
    s->rx_len = 0;
    s->rx_pos = 0;
}

static void mfrc522_rx_push(MFRC522State *s, uint8_t b)
{
    if (s->rx_len < MFRC522_FIFO_SIZE) {
        s->rx_fifo[s->rx_len++] = b;
    }
}

static uint8_t mfrc522_rx_pop(MFRC522State *s)
{
    if (s->rx_pos < s->rx_len) {
        return s->rx_fifo[s->rx_pos++];
    }
    return 0;
}

static void mfrc522_tx_clear(MFRC522State *s)
{
    s->tx_len = 0;
}

static void mfrc522_tx_push(MFRC522State *s, uint8_t b)
{
    if (s->tx_len < MFRC522_FIFO_SIZE) {
        s->tx_fifo[s->tx_len++] = b;
    }
}

/* ── Synthesise responses for known PCD commands ──────────────────── */

/* MIFARE Classic 1K:
 *   ATQA = 0x04 0x00
 *   SAK  = 0x08 (we use 0x18 to match firmware's expected reply per
 *                Ghidra notes on rfid_authenticate)
 */
static const uint8_t MIFARE_ATQA[2] = { 0x04, 0x00 };

static void mfrc522_respond_reqa(MFRC522State *s)
{
    /* Clear stale flags first.  In particular, the firmware's transceive
     * helper (FUN_00017616 → mfrc522_transceive @ 0x17490) treats a set
     * TimerIRq as failure even when RxIRq is also set — and the firmware
     * never explicitly clears TimerIRq, so we must not let it leak from
     * one cycle to the next. */
    s->regs[REG_COM_IRQ] &= ~(IRQ_TIMER_IRQ | IRQ_ERR_IRQ |
                              IRQ_RX_IRQ | IRQ_TX_IRQ);
    if (!s->card_present) {
        /* No card: leave RX empty, no IRQs fire.  Firmware's loop
         * counter (~400 iters) will time out internally. */
        return;
    }
    mfrc522_rx_clear(s);
    mfrc522_rx_push(s, MIFARE_ATQA[0]);
    mfrc522_rx_push(s, MIFARE_ATQA[1]);
    s->regs[REG_COM_IRQ] |= IRQ_RX_IRQ | IRQ_IDLE_IRQ;
    s->regs[REG_FIFO_LEVEL] = s->rx_len;
}

/* Clear the IRQ flags the firmware uses to decide success/failure on
 * each new transceive.  TimerIRq is the critical one: a stale set bit
 * from a previous "no card" cycle would otherwise be interpreted as a
 * timeout in mfrc522_transceive @ 0x17490. */
static inline void mfrc522_clear_transceive_irqs(MFRC522State *s)
{
    s->regs[REG_COM_IRQ] &= ~(IRQ_TIMER_IRQ | IRQ_ERR_IRQ |
                              IRQ_RX_IRQ | IRQ_TX_IRQ);
}

static void mfrc522_respond_anticoll(MFRC522State *s)
{
    mfrc522_clear_transceive_irqs(s);
    if (!s->card_present) {
        return;
    }
    mfrc522_rx_clear(s);
    /* 4-byte UID + BCC (XOR of the four UID bytes) */
    uint8_t bcc = 0;
    for (int i = 0; i < MFRC522_UID_SIZE; i++) {
        mfrc522_rx_push(s, s->card_uid[i]);
        bcc ^= s->card_uid[i];
    }
    mfrc522_rx_push(s, bcc);
    s->regs[REG_COM_IRQ] |= IRQ_RX_IRQ | IRQ_IDLE_IRQ;
    s->regs[REG_FIFO_LEVEL] = s->rx_len;
}

static void mfrc522_respond_select(MFRC522State *s)
{
    mfrc522_clear_transceive_irqs(s);
    if (!s->card_present) {
        return;
    }
    mfrc522_rx_clear(s);
    /* SAK byte — 0x18 means MIFARE 4K, but firmware expects 0x18 for
     * its internal compare per the binary analysis.  Then 2 CRC bytes
     * (we leave them 0 since firmware doesn't validate). */
    mfrc522_rx_push(s, 0x18);
    mfrc522_rx_push(s, 0x00);
    mfrc522_rx_push(s, 0x00);
    s->regs[REG_COM_IRQ] |= IRQ_RX_IRQ | IRQ_IDLE_IRQ;
    s->regs[REG_FIFO_LEVEL] = s->rx_len;
}

static void mfrc522_respond_auth(MFRC522State *s)
{
    /* Authentication is faked — set Crypto1On bit and IdleIRq. */
    mfrc522_clear_transceive_irqs(s);
    if (!s->card_present) {
        return;
    }
    s->regs[REG_STATUS2] |= STATUS2_CRYPTO1_ON;
    s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
    mfrc522_rx_clear(s);
    s->regs[REG_FIFO_LEVEL] = 0;
}

static void mfrc522_respond_read(MFRC522State *s, uint8_t block_no)
{
    mfrc522_clear_transceive_irqs(s);
    if (!s->card_present) {
        return;
    }
    mfrc522_rx_clear(s);
    const uint8_t *src;
    if (block_no == 4) {
        src = s->card_block4;
    } else if (block_no == 8) {
        src = s->card_block8;
    } else {
        /* Other blocks: zeros (firmware doesn't read them) */
        for (int i = 0; i < MFRC522_BLOCK_SIZE; i++) {
            mfrc522_rx_push(s, 0);
        }
        s->regs[REG_COM_IRQ] |= IRQ_RX_IRQ | IRQ_IDLE_IRQ;
        s->regs[REG_FIFO_LEVEL] = s->rx_len;
        return;
    }
    for (int i = 0; i < MFRC522_BLOCK_SIZE; i++) {
        mfrc522_rx_push(s, src[i]);
    }
    /* Append two CRC bytes — firmware skips them */
    mfrc522_rx_push(s, 0x00);
    mfrc522_rx_push(s, 0x00);
    s->regs[REG_COM_IRQ] |= IRQ_RX_IRQ | IRQ_IDLE_IRQ;
    s->regs[REG_FIFO_LEVEL] = s->rx_len;
}

/* Decide what synthesised response to emit when the firmware writes
 * the CommandReg.  We look at the bytes currently in the TX FIFO. */
static void mfrc522_dispatch_command(MFRC522State *s, uint8_t cmd)
{
    /* CRC engine — MFRC522 normally computes CRC over the FIFO content
     * and stores the result in CRCResultReg.  Firmware uses CalcCRC
     * (0x03) AND, per Ghidra notes, sometimes uses 0x0E (Authent) for
     * its MIFARE auth wrapper.  We treat both as "success and idle". */
    switch (cmd) {
    case CMD_SOFT_RESET:
        mfrc522_reset(s);
        return;
    case CMD_IDLE:
        s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
        return;
    case CMD_CALC_CRC:
        /* Pretend we've computed the CRC instantly */
        s->regs[REG_CRC_RESULT_L] = 0x00;
        s->regs[REG_CRC_RESULT_H] = 0x00;
        s->regs[REG_DIV_IRQ] |= 0x04;       /* CRCIRq */
        return;
    case CMD_AUTHENT:
        mfrc522_respond_auth(s);
        return;
    case CMD_TRANSCEIVE:
    case CMD_TRANSMIT:
        /* fall through — peek at FIFO[0] to identify the PICC command */
        break;
    default:
        s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
        return;
    }

    if (s->tx_len == 0) {
        s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
        return;
    }

    uint8_t opcode = s->tx_fifo[0];
    if (opcode == PICC_REQA) {
        mfrc522_respond_reqa(s);
    } else if (opcode == PICC_ANTICOLL_CL1 && s->tx_len >= 2) {
        if (s->tx_fifo[1] == 0x20) {
            mfrc522_respond_anticoll(s);
        } else if (s->tx_fifo[1] == 0x70) {
            mfrc522_respond_select(s);
        } else {
            s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
        }
    } else if (opcode == PICC_AUTH_KEY_A || opcode == PICC_AUTH_KEY_B) {
        mfrc522_respond_auth(s);
    } else if (opcode == PICC_READ && s->tx_len >= 2) {
        mfrc522_respond_read(s, s->tx_fifo[1]);
    } else {
        s->regs[REG_COM_IRQ] |= IRQ_IDLE_IRQ;
    }
}

/* ── Register read/write ─────────────────────────────────────────── */

static void mfrc522_reg_write(MFRC522State *s, uint8_t reg, uint8_t val)
{
    if (reg >= MFRC522_NUM_REGS) {
        return;
    }
    switch (reg) {
    case REG_COMMAND:
        s->regs[reg] = val & 0x0F;       /* Bits [3:0] are the command */
        /* Dispatch first — TX FIFO holds the queued PCD-command bytes
         * the firmware just placed via FIFODataReg writes.  Clear
         * TX after dispatching, ready for the next command. */
        mfrc522_dispatch_command(s, val & 0x0F);
        mfrc522_tx_clear(s);
        return;
    case REG_FIFO_DATA:
        mfrc522_tx_push(s, val);
        s->regs[REG_FIFO_LEVEL] = s->tx_len;
        return;
    case REG_FIFO_LEVEL:
        if (val & 0x80) {
            /* FlushBuffer — reset TX FIFO */
            mfrc522_tx_clear(s);
            s->regs[REG_FIFO_LEVEL] = 0;
        }
        return;
    case REG_COM_IRQ:
        /* Bit 7 (Set1) determines whether other bits are SET (1) or
         * CLEARED (0).  Firmware typically writes with Set1=0 to
         * acknowledge IRQs. */
        if (val & 0x80) {
            s->regs[reg] |= (val & 0x7F);
        } else {
            s->regs[reg] &= ~(val & 0x7F);
        }
        return;
    case REG_DIV_IRQ:
        if (val & 0x80) {
            s->regs[reg] |= (val & 0x7F);
        } else {
            s->regs[reg] &= ~(val & 0x7F);
        }
        return;
    case REG_CONTROL:
        /* ControlReg: bits 2..0 (RxLastBits) are read-only status set
         * by the chip after RX.  Bits 7 (TStopNow) and 6 (TStartNow)
         * are write-1-trigger and read back as 0.  Bits 5..3 reserved.
         * The firmware sometimes uses the upper bits as scratch, but
         * we must not let those writes pollute RxLastBits — leaving
         * the register zeroed keeps mfrc522_transceive's bit-count
         * computation accurate. */
        return;
    default:
        s->regs[reg] = val;
        return;
    }
}

static uint8_t mfrc522_reg_read(MFRC522State *s, uint8_t reg)
{
    if (reg >= MFRC522_NUM_REGS) {
        return 0;
    }
    uint8_t val;
    switch (reg) {
    case REG_FIFO_DATA: {
        val = mfrc522_rx_pop(s);
        if (s->rx_pos < s->rx_len) {
            s->regs[REG_FIFO_LEVEL] = s->rx_len - s->rx_pos;
        } else {
            s->regs[REG_FIFO_LEVEL] = 0;
        }
        break;
    }
    case REG_FIFO_LEVEL:
        if (s->rx_pos < s->rx_len) {
            val = s->rx_len - s->rx_pos;
        } else {
            val = s->tx_len;
        }
        break;
    case REG_STATUS1:
        val = 0x60;
        break;
    default:
        val = s->regs[reg];
        break;
    }
    return val;
}

/* ── Bus state machine helpers ────────────────────────────────────── */

static void mfrc522_bus_start(MFRC522State *s)
{
    /* Repeated-START during a transaction also lands here.  Reset the
     * byte-level shifter but keep reg_addr_set so the read-after-write
     * pattern works. */
    s->bus_state = MFRC522_BUS_RECV_ADDR;
    s->bit_count = 0;
    s->shift_reg = 0;
    s->sda_out = true;
}

static void mfrc522_bus_stop(MFRC522State *s)
{
    s->bus_state = MFRC522_BUS_IDLE;
    s->reg_addr_set = false;
    s->sda_out = true;
}

static void mfrc522_scl_rising(MFRC522State *s)
{
    switch (s->bus_state) {
    case MFRC522_BUS_RECV_ADDR:
    case MFRC522_BUS_RECV_REG:
    case MFRC522_BUS_RECV_DATA:
        s->shift_reg = (s->shift_reg << 1) | (s->sda_in ? 1 : 0);
        s->bit_count++;
        break;
    case MFRC522_BUS_RECV_DATA_ACK:
        if (s->sda_in) {
            /* NACK from master — done reading.  Internal address does
             * NOT auto-increment (firmware re-issues reg-addr each
             * transaction). */
            s->bus_state = MFRC522_BUS_IDLE;
        } else {
            /* ACK from master — keep streaming next byte from same
             * register (FIFO_DATA will dequeue next; others repeat).
             * Same off-by-one rule as SEND_ADDR_ACK: MSB pre-placed on
             * SDA, first falling places bit 6, so start bit_count at 1. */
            s->bus_state = MFRC522_BUS_SEND_DATA;
            s->bit_count = 1;
            s->shift_reg = mfrc522_reg_read(s, s->reg_addr);
            s->sda_out = (s->shift_reg & 0x80) ? true : false;
        }
        break;
    default:
        break;
    }
}

static void mfrc522_scl_falling(MFRC522State *s)
{
    switch (s->bus_state) {
    case MFRC522_BUS_RECV_ADDR:
        if (s->bit_count == 8) {
            uint8_t addr = s->shift_reg >> 1;
            s->is_read = (s->shift_reg & 1);
            if (addr == s->i2c_addr) {
                s->bus_state = MFRC522_BUS_SEND_ADDR_ACK;
                s->sda_out = false;
            } else {
                s->bus_state = MFRC522_BUS_IDLE;
                s->sda_out = true;
            }
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case MFRC522_BUS_SEND_ADDR_ACK:
        s->sda_out = true;
        if (s->is_read) {
            /* Restart-after-write read: reg_addr was set in previous
             * transaction, just start sending data.
             *
             * MSB (bit 7) is already on SDA (set below); the firmware's
             * receive_byte loop reads MSB on the FIRST rising edge with
             * no preceding SCL falling, so we must NOT also place bit 7
             * on the first SCL falling — that would shift the byte by
             * one bit.  Start bit_count at 1 so falling #1 places bit 6. */
            s->bus_state = MFRC522_BUS_SEND_DATA;
            s->bit_count = 1;
            s->shift_reg = mfrc522_reg_read(s, s->reg_addr);
            s->sda_out = (s->shift_reg & 0x80) ? true : false;
        } else {
            s->bus_state = MFRC522_BUS_RECV_REG;
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case MFRC522_BUS_RECV_REG:
        if (s->bit_count == 8) {
            s->reg_addr = s->shift_reg & 0x3F;  /* MFRC522 has 64 regs */
            s->reg_addr_set = true;
            s->bus_state = MFRC522_BUS_SEND_REG_ACK;
            s->sda_out = false;
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case MFRC522_BUS_SEND_REG_ACK:
        s->sda_out = true;
        s->bus_state = MFRC522_BUS_RECV_DATA;
        s->bit_count = 0;
        s->shift_reg = 0;
        break;

    case MFRC522_BUS_RECV_DATA:
        if (s->bit_count == 8) {
            mfrc522_reg_write(s, s->reg_addr, s->shift_reg);
            s->bus_state = MFRC522_BUS_SEND_DATA_ACK;
            s->sda_out = false;
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case MFRC522_BUS_SEND_DATA_ACK:
        s->sda_out = true;
        s->bus_state = MFRC522_BUS_RECV_DATA;
        s->bit_count = 0;
        s->shift_reg = 0;
        break;

    case MFRC522_BUS_SEND_DATA:
        if (s->bit_count < 8) {
            int bit = 7 - s->bit_count;
            s->sda_out = (s->shift_reg & (1 << bit)) ? true : false;
            s->bit_count++;
        } else {
            s->sda_out = true;
            s->bus_state = MFRC522_BUS_RECV_DATA_ACK;
            s->bit_count = 0;
        }
        break;

    case MFRC522_BUS_RECV_DATA_ACK:
        break;

    default:
        break;
    }
}

/* ── Public interface ─────────────────────────────────────────────── */

void mfrc522_init(MFRC522State *s, uint8_t i2c_addr)
{
    memset(s, 0, sizeof(*s));
    s->i2c_addr = i2c_addr;
    s->scl = true;
    s->sda_in = true;
    s->sda_out = true;
    s->bus_state = MFRC522_BUS_IDLE;
}

void mfrc522_reset(MFRC522State *s)
{
    /* Soft/hard reset — clear registers + FIFOs but keep card and bus
     * line state. */
    memset(s->regs, 0, sizeof(s->regs));
    mfrc522_tx_clear(s);
    mfrc522_rx_clear(s);
    s->bus_state = MFRC522_BUS_IDLE;
    s->reg_addr_set = false;
}

void mfrc522_set_scl(MFRC522State *s, bool level)
{
    bool old = s->scl;
    s->scl = level;
    if (!old && level) {
        mfrc522_scl_rising(s);
    } else if (old && !level) {
        mfrc522_scl_falling(s);
    }
}

void mfrc522_set_sda(MFRC522State *s, bool level)
{
    bool old = s->sda_in;
    s->sda_in = level;
    if (s->scl) {
        if (old && !level) {
            mfrc522_bus_start(s);
        } else if (!old && level) {
            mfrc522_bus_stop(s);
        }
    }
}

bool mfrc522_get_sda(MFRC522State *s)
{
    return s->sda_out;
}

void mfrc522_present_card(MFRC522State *s, const uint8_t *block4_10b)
{
    s->card_present = true;
    /* Stable hardware UID — first 4 bytes of block 4, just so it varies
     * with the card content the user requests. */
    for (int i = 0; i < MFRC522_UID_SIZE; i++) {
        s->card_uid[i] = block4_10b[i];
    }
    /* Block 4: first 10 bytes from the user, NULs after */
    memset(s->card_block4, 0, MFRC522_BLOCK_SIZE);
    memcpy(s->card_block4, block4_10b, 10);
    /* Block 8 == block 4 so the firmware's anti-clone check passes */
    memcpy(s->card_block8, s->card_block4, MFRC522_BLOCK_SIZE);
}

void mfrc522_remove_card(MFRC522State *s)
{
    s->card_present = false;
    memset(s->card_uid, 0, sizeof(s->card_uid));
    memset(s->card_block4, 0, sizeof(s->card_block4));
    memset(s->card_block8, 0, sizeof(s->card_block8));
}

bool mfrc522_card_present(const MFRC522State *s)
{
    return s->card_present;
}

bool mfrc522_get_card_block4(const MFRC522State *s, uint8_t out_10b[10])
{
    if (!s->card_present) {
        return false;
    }
    memcpy(out_10b, s->card_block4, 10);
    return true;
}
