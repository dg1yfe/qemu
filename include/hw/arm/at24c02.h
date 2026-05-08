/*
 * AT24C02 — 2Kbit (256-byte) I2C EEPROM
 *
 * Signal-level I2C slave model.  The EEPROM state machine is driven by
 * SCL/SDA line transitions exactly as in real hardware:
 *
 *   - SCL rising edge: slave samples SDA (receive bit from master)
 *   - SCL falling edge: slave drives SDA (ACK or TX data bit)
 *   - SDA falling while SCL high: START condition
 *   - SDA rising while SCL high: STOP condition
 *
 * Contents are backed by a file for persistence across emulation runs.
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_AT24C02_H
#define HW_ARM_AT24C02_H

#include <stdbool.h>
#include <stdint.h>

#define AT24C02_SIZE  256   /* 2Kbit = 256 bytes */
/* The wallbox uses 16-byte page writes (eeprom_write @ 0x1541c chunks at
 * 0x10 byte boundaries), which means the populated chip is an
 * AT24C04 / 08 / 16 variant — a strict AT24C02 has 8-byte pages and the
 * firmware's 16-byte writes would wrap.  We only need 96 of the 256
 * bytes so capacity isn't a concern; just match the page width. */
#define AT24C02_PAGE  16    /* 16-byte page write (AT24C04+ family) */

/* I2C bus states for the EEPROM slave state machine */
typedef enum {
    AT24C02_IDLE,           /* Waiting for START */
    AT24C02_RECV_ADDR,      /* Receiving slave address byte (7 addr + R/W) */
    AT24C02_SEND_ADDR_ACK,  /* Driving ACK for address match */
    AT24C02_RECV_WORD,      /* Receiving word (byte) address */
    AT24C02_SEND_WORD_ACK,  /* Driving ACK for word address */
    AT24C02_RECV_DATA,      /* Receiving data byte (master write) */
    AT24C02_SEND_DATA_ACK,  /* Driving ACK for received data */
    AT24C02_SEND_DATA,      /* Transmitting data byte (master read) */
    AT24C02_RECV_DATA_ACK,  /* Sampling master ACK/NACK after read byte */
} AT24C02BusState;

typedef struct AT24C02State {
    /* Persistent storage */
    uint8_t data[AT24C02_SIZE];
    const char *filename;   /* Backing file path (NULL = volatile) */

    /* I2C line state */
    bool scl;               /* Current SCL level */
    bool sda_in;            /* SDA driven by master */
    bool sda_out;           /* SDA driven by this slave (true = released/high) */

    /* Protocol state machine */
    AT24C02BusState state;
    uint8_t shift_reg;      /* Bit shift register */
    int bit_count;          /* Bits shifted in current byte (0-7) */
    uint8_t i2c_addr;       /* 7-bit slave address (default 0x50) */
    uint8_t word_addr;      /* Internal address pointer */
    bool is_read;           /* Current transaction: true=read, false=write */
    bool word_addr_set;     /* Word address received in this transaction */
    uint8_t page_buf[AT24C02_PAGE]; /* Page write buffer */
    int page_offset;        /* Current offset within page write */
} AT24C02State;

/**
 * Initialize the EEPROM model.  Loads contents from file if it exists,
 * otherwise initializes to 0xFF (erased state).
 *
 * @s:        EEPROM state structure
 * @filename: Path to backing file (NULL for volatile/non-persistent)
 * @i2c_addr: 7-bit I2C slave address (typically 0x50)
 */
void at24c02_init(AT24C02State *s, const char *filename, uint8_t i2c_addr);

/**
 * Drive SCL line.  Called by the I2C master (controller) on each clock
 * transition.  The EEPROM samples SDA on rising edges and drives SDA
 * on falling edges.
 */
void at24c02_set_scl(AT24C02State *s, bool level);

/**
 * Drive SDA line (master's output).  When SDA transitions while SCL is
 * high, the EEPROM detects START (falling) or STOP (rising) conditions.
 */
void at24c02_set_sda(AT24C02State *s, bool level);

/**
 * Read the slave's SDA output.  Returns false (pull low) for ACK and
 * data-0 bits; returns true (released) for NACK and data-1 bits.
 * I2C is open-drain: effective SDA = sda_master AND sda_slave.
 */
bool at24c02_get_sda(AT24C02State *s);

/**
 * Flush EEPROM contents to backing file.
 */
void at24c02_flush(AT24C02State *s);

/**
 * Read @len bytes from offset @offset of the EEPROM image into @out.
 * Bypasses the I²C state machine — for HMP/inspection use.
 * Returns 0 on success, -1 if the range is out of bounds.
 */
int at24c02_read_bytes(const AT24C02State *s, unsigned offset,
                       void *out, size_t len);

/**
 * Write @len bytes from @in into offset @offset of the EEPROM image,
 * then flush to the backing file.  Bypasses the I²C state machine —
 * for HMP/test injection use.
 * Returns 0 on success, -1 if the range is out of bounds.
 */
int at24c02_write_bytes(AT24C02State *s, unsigned offset,
                        const void *in, size_t len);

#endif /* HW_ARM_AT24C02_H */
