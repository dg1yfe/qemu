/*
 * AT24C02 — 2Kbit (256-byte) I2C EEPROM with file-backed persistence
 *
 * Bit-level I2C slave state machine.  The device responds to SCL/SDA
 * signal transitions identically to the real AT24C02 hardware:
 *
 * Protocol support:
 *   - Byte write (single address + single data)
 *   - Page write (up to 8 bytes, wrapping within page boundary)
 *   - Current address read
 *   - Random read (write address → repeated start → read)
 *   - Sequential read (continues until master NACKs)
 *
 * Copyright (c) 2025
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/arm/at24c02.h"

#include <string.h>

/* ── File I/O ──────────────────────────────────────────────────── */

static void at24c02_load(AT24C02State *s)
{
    if (!s->filename) {
        return;
    }

    FILE *f = fopen(s->filename, "rb");
    if (f) {
        size_t n = fread(s->data, 1, AT24C02_SIZE, f);
        (void)n;
        fclose(f);
    }
}

void at24c02_flush(AT24C02State *s)
{
    if (!s->filename) {
        return;
    }

    FILE *f = fopen(s->filename, "wb");
    if (f) {
        fwrite(s->data, 1, AT24C02_SIZE, f);
        fclose(f);
    }
}

int at24c02_read_bytes(const AT24C02State *s, unsigned offset,
                       void *out, size_t len)
{
    if (offset + len > AT24C02_SIZE) {
        return -1;
    }
    memcpy(out, s->data + offset, len);
    return 0;
}

int at24c02_write_bytes(AT24C02State *s, unsigned offset,
                        const void *in, size_t len)
{
    if (offset + len > AT24C02_SIZE) {
        return -1;
    }
    memcpy(s->data + offset, in, len);
    at24c02_flush(s);
    return 0;
}

/* ── Commit page write buffer to EEPROM data array ─────────────── */

static void at24c02_commit_page(AT24C02State *s)
{
    if (s->page_offset == 0) {
        return;
    }

    /* AT24C02 page write: address wraps within 8-byte page boundary */
    uint8_t page_start = s->word_addr & ~(AT24C02_PAGE - 1);
    for (int i = 0; i < s->page_offset; i++) {
        uint8_t addr = page_start | ((s->word_addr + i) & (AT24C02_PAGE - 1));
        s->data[addr] = s->page_buf[i];
    }

    s->page_offset = 0;
    at24c02_flush(s);
}

/* ── Initialization ────────────────────────────────────────────── */

void at24c02_init(AT24C02State *s, const char *filename, uint8_t i2c_addr)
{
    memset(s, 0, sizeof(*s));
    memset(s->data, 0xFF, AT24C02_SIZE);  /* Erased state */

    s->filename = filename;
    s->i2c_addr = i2c_addr;
    s->scl = true;
    s->sda_in = true;
    s->sda_out = true;   /* Released (high) */
    s->state = AT24C02_IDLE;

    at24c02_load(s);
}

/* ── START / STOP condition detection ──────────────────────────── */

static void at24c02_start(AT24C02State *s)
{
    /* START resets protocol state for new transaction */
    s->state = AT24C02_RECV_ADDR;
    s->bit_count = 0;
    s->shift_reg = 0;
    s->sda_out = true;  /* Release bus */
}

static void at24c02_stop(AT24C02State *s)
{
    /* STOP commits any pending page write */
    if (s->page_offset > 0) {
        at24c02_commit_page(s);
    }
    s->state = AT24C02_IDLE;
    s->sda_out = true;  /* Release bus */
}

/* ── SCL rising edge: sample SDA (receive bit from master) ─────── */

static void at24c02_scl_rising(AT24C02State *s)
{
    switch (s->state) {
    case AT24C02_RECV_ADDR:
    case AT24C02_RECV_WORD:
    case AT24C02_RECV_DATA:
        /* Shift in one bit from master */
        s->shift_reg = (s->shift_reg << 1) | (s->sda_in ? 1 : 0);
        s->bit_count++;
        break;

    case AT24C02_RECV_DATA_ACK:
        /* Master sends ACK (low) or NACK (high) after we transmitted a byte */
        if (s->sda_in) {
            /* NACK — master is done reading */
            s->state = AT24C02_IDLE;
        } else {
            /* ACK — master wants more data, advance address */
            s->word_addr++;
            s->state = AT24C02_SEND_DATA;
            s->bit_count = 0;
            s->shift_reg = s->data[s->word_addr];
        }
        break;

    default:
        break;
    }
}

/* ── SCL falling edge: advance state, drive SDA for next bit ───── */

static void at24c02_scl_falling(AT24C02State *s)
{
    switch (s->state) {
    case AT24C02_RECV_ADDR:
        if (s->bit_count == 8) {
            /* Full address byte received: bits[7:1]=address, bit[0]=R/W */
            uint8_t addr = s->shift_reg >> 1;
            s->is_read = (s->shift_reg & 1);

            if (addr == s->i2c_addr) {
                /* Address match — drive ACK */
                s->state = AT24C02_SEND_ADDR_ACK;
                s->sda_out = false;  /* ACK = pull SDA low */
            } else {
                /* Not our address — release bus and ignore */
                s->state = AT24C02_IDLE;
                s->sda_out = true;
            }
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case AT24C02_SEND_ADDR_ACK:
        /* ACK bit has been clocked out, transition to next phase */
        s->sda_out = true;  /* Release SDA */
        if (s->is_read) {
            /* Read operation — start transmitting data from current address */
            s->state = AT24C02_SEND_DATA;
            s->bit_count = 0;
            s->shift_reg = s->data[s->word_addr];
            /* Drive first bit immediately */
            s->sda_out = (s->shift_reg & 0x80) ? true : false;
        } else {
            /* Write operation — receive word address (or data if already set) */
            if (!s->word_addr_set) {
                s->state = AT24C02_RECV_WORD;
            } else {
                s->state = AT24C02_RECV_DATA;
            }
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case AT24C02_RECV_WORD:
        if (s->bit_count == 8) {
            /* Word address received */
            s->word_addr = s->shift_reg;
            s->word_addr_set = true;
            s->page_offset = 0;
            s->state = AT24C02_SEND_WORD_ACK;
            s->sda_out = false;  /* ACK */
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case AT24C02_SEND_WORD_ACK:
        /* ACK clocked out, ready for data bytes (write) */
        s->sda_out = true;
        s->state = AT24C02_RECV_DATA;
        s->bit_count = 0;
        s->shift_reg = 0;
        break;

    case AT24C02_RECV_DATA:
        if (s->bit_count == 8) {
            /* Data byte received — buffer it for page write */
            if (s->page_offset < AT24C02_PAGE) {
                s->page_buf[s->page_offset++] = s->shift_reg;
            }
            s->state = AT24C02_SEND_DATA_ACK;
            s->sda_out = false;  /* ACK */
            s->bit_count = 0;
            s->shift_reg = 0;
        }
        break;

    case AT24C02_SEND_DATA_ACK:
        /* ACK clocked out, ready for more data or STOP */
        s->sda_out = true;
        s->state = AT24C02_RECV_DATA;
        s->bit_count = 0;
        s->shift_reg = 0;
        break;

    case AT24C02_SEND_DATA:
        if (s->bit_count < 8) {
            /* Drive next data bit (MSB first) */
            int bit = 7 - s->bit_count;
            s->sda_out = (s->shift_reg & (1 << bit)) ? true : false;
            s->bit_count++;
        } else {
            /* All 8 bits transmitted — release SDA for master's ACK/NACK */
            s->sda_out = true;
            s->state = AT24C02_RECV_DATA_ACK;
            s->bit_count = 0;
        }
        break;

    case AT24C02_RECV_DATA_ACK:
        /* Handled on rising edge */
        break;

    default:
        break;
    }
}

/* ── Public interface ──────────────────────────────────────────── */

void at24c02_set_scl(AT24C02State *s, bool level)
{
    bool old_scl = s->scl;
    s->scl = level;

    if (!old_scl && level) {
        /* Rising edge */
        at24c02_scl_rising(s);
    } else if (old_scl && !level) {
        /* Falling edge */
        at24c02_scl_falling(s);
    }
}

void at24c02_set_sda(AT24C02State *s, bool level)
{
    bool old_sda = s->sda_in;
    s->sda_in = level;

    /* Detect START/STOP only when SCL is high */
    if (s->scl) {
        if (old_sda && !level) {
            /* SDA falling while SCL high → START */
            at24c02_start(s);
        } else if (!old_sda && level) {
            /* SDA rising while SCL high → STOP */
            at24c02_stop(s);
        }
    }
}

bool at24c02_get_sda(AT24C02State *s)
{
    return s->sda_out;
}
