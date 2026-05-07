/*
 * MFRC522 — NXP/Philips contactless reader IC, modelled as an I²C slave.
 *
 * The wallbox uses an MFRC522 with the EA pin tied so the chip enters
 * I²C mode (rather than its default SPI).  The firmware drives the chip
 * by **bit-banging** SCL/SDA on GPIO pins (not through an I²C
 * controller peripheral), so this model is signal-level: the SoC's GPIO
 * write path forwards SCL/SDA transitions to mfrc522_set_scl/_set_sda,
 * and the GPIO read path reads SDA back via mfrc522_get_sda.
 *
 * Behavioural model — not a full chip simulation:
 *   - Register file holds the last-written byte for the registers the
 *     firmware actually reads/writes (mostly config + FIFO).
 *   - Whenever the firmware kicks a high-level operation by writing the
 *     CommandReg (0x01) we synthesise the response in the FIFO based
 *     on the bytes the firmware just queued.
 *   - Status flags (ComIrqReg, Status2Reg) report "transaction
 *     complete, success" once a card is present.
 *   - Authentication always succeeds — we don't emulate CRYPTO1.
 *
 * Card "presence" is host-driven via mfrc522_present_card / _remove_card.
 * The card carries a 4-byte ATQA-derived UID, a 16-byte block 4 and a
 * 16-byte block 8 (the firmware reads both for an anti-clone check, so
 * we keep them identical).  The firmware copies the first 10 bytes of
 * each block into RAM and compares to the factory string "0123456789"
 * or the enrolled UID @ 0x2000C10C.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_MFRC522_H
#define HW_ARM_MFRC522_H

#include <stdbool.h>
#include <stdint.h>

#define MFRC522_NUM_REGS  0x40    /* MFRC522 has 64 8-bit registers */
#define MFRC522_FIFO_SIZE 64      /* On-chip FIFO depth */
#define MFRC522_BLOCK_SIZE 16     /* MIFARE classic block */
#define MFRC522_UID_SIZE   4      /* 4-byte UID for the anticol/select dance */

/* I²C bus state machine — same shape as AT24C02 */
typedef enum {
    MFRC522_BUS_IDLE,
    MFRC522_BUS_RECV_ADDR,        /* Receiving slave addr+R/W byte         */
    MFRC522_BUS_SEND_ADDR_ACK,
    MFRC522_BUS_RECV_REG,         /* First byte after addr = register addr */
    MFRC522_BUS_SEND_REG_ACK,
    MFRC522_BUS_RECV_DATA,        /* Master writing register data          */
    MFRC522_BUS_SEND_DATA_ACK,
    MFRC522_BUS_SEND_DATA,        /* Master reading register data          */
    MFRC522_BUS_RECV_DATA_ACK,
} MFRC522BusState;

typedef struct MFRC522State {
    /* Register file (only registers ≤ 0x3F are addressable) */
    uint8_t regs[MFRC522_NUM_REGS];

    /* TX FIFO — bytes the firmware has queued for the next PCD command */
    uint8_t tx_fifo[MFRC522_FIFO_SIZE];
    uint8_t tx_len;

    /* RX FIFO — synthesised response, dequeued on FIFODataReg reads */
    uint8_t rx_fifo[MFRC522_FIFO_SIZE];
    uint8_t rx_len;
    uint8_t rx_pos;

    /* Currently presented card */
    bool    card_present;
    uint8_t card_uid[MFRC522_UID_SIZE];
    uint8_t card_block4[MFRC522_BLOCK_SIZE];
    uint8_t card_block8[MFRC522_BLOCK_SIZE];

    /* I²C line state */
    bool scl;
    bool sda_in;
    bool sda_out;

    /* Bit-bang protocol state */
    MFRC522BusState bus_state;
    uint8_t  shift_reg;
    int      bit_count;
    uint8_t  i2c_addr;
    uint8_t  reg_addr;        /* Currently selected register      */
    bool     is_read;
    bool     reg_addr_set;
} MFRC522State;

/**
 * Initialise the MFRC522 model.  i2c_addr is the 7-bit slave address
 * (0x50 on the wallbox).
 */
void mfrc522_init(MFRC522State *s, uint8_t i2c_addr);

/**
 * Hardware reset on PA9 (NRST).  Clears registers, FIFOs and bus state
 * but leaves the configured-card-presence intact.
 */
void mfrc522_reset(MFRC522State *s);

/* I²C signal-level callbacks — same shape as AT24C02 */
void mfrc522_set_scl(MFRC522State *s, bool level);
void mfrc522_set_sda(MFRC522State *s, bool level);
bool mfrc522_get_sda(MFRC522State *s);

/**
 * Make a card visible to the reader.  `block4` is exactly 10 bytes of
 * meaningful payload (the firmware truncates block 4/8 reads to 10
 * bytes); we pad to MFRC522_BLOCK_SIZE.  block 4 and block 8 are stored
 * with the same content so the firmware's anti-clone compare passes.
 */
void mfrc522_present_card(MFRC522State *s, const uint8_t *block4_10b);

/** Remove the card from the reader. */
void mfrc522_remove_card(MFRC522State *s);

/** True if a card is currently presented. */
bool mfrc522_card_present(const MFRC522State *s);

/** Copy out the currently-presented block-4 (10 bytes); false if no card. */
bool mfrc522_get_card_block4(const MFRC522State *s, uint8_t out_10b[10]);

#endif /* HW_ARM_MFRC522_H */
