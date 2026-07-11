/*
 * mcpico world models: control-head display decoder and key mapping.
 *
 * Decode tables and protocol semantics ported from the validated MC70
 * head shim (mc70/work head_shim.py, tested against the original
 * firmware) and cross-checked against mcpico io.c char_convert /
 * key_convert. The head end of the display protocol:
 *
 *   0x20-0x4C   single-byte chars (0x40-0x49 digits, 0x4A 'A',
 *               0x4B '_', 0x4C ' '); +0x10 (0x50-0x5C) = blinking
 *   0x4D/4E/4F  two-byte extended char prefixes (solid)
 *   0x5D/5E/5F  same, blinking
 *   0x60-0x67   cursor position 0-7
 *   0x6D-0x6F   arrow at cursor: off / on / blink
 *   0x31-0x33   yellow/green/red LED | 0x04 on | 0x08 blink
 *   0x78        clear display
 *   0x79        clear arrows
 *   0x7A        clear LEDs
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/arm/rp2350.h"

/* single-byte character codes (base, non-blinking form) */
static char head_single_char(uint8_t code)
{
    if (code >= 0x40 && code <= 0x49) {
        return '0' + (code - 0x40);
    }
    switch (code) {
    case 0x4a: return 'A';
    case 0x4b: return '_';
    case 0x4c: return ' ';
    default:   return 0;
    }
}

/* two-byte extended characters: (prefix base, payload) -> ASCII */
static char head_two_byte_char(uint8_t prefix, uint8_t payload)
{
    /* 0x4F prefix covers the alphabet at payload 0x0D..0x26 */
    if (prefix == 0x4f) {
        if (payload >= 0x0d && payload <= 0x26) {
            return 'A' + (payload - 0x0d);
        }
        switch (payload) {
        case 0x29: return '*';
        case 0x28: return '+';
        case 0x27: return '?';
        }
        return '?';
    }
    if (prefix == 0x4d) {
        switch (payload) {
        case 0x45: return '#';
        case 0x35: return '$';
        case 0x28: return '%';
        case 0x47: return '&';
        case 0x71: return '(';
        case 0x11: return ')';
        case 0x08: return ',';
        case 0x04: return '-';
        case 0x01: return '.';
        case 0x18: return ';';
        case 0x05: return '=';
        case 0x0a: return '>';
        case 0x75: return '@';
        case 0x22: return '~';
        }
        return '?';
    }
    if (prefix == 0x4e) {
        switch (payload) {
        case 0x60: return '!';
        case 0x21: return '"';
        case 0x20: return '\'';
        case 0x14: return '<';
        case 0x05: return '^';
        }
        return '?';
    }
    return '?';
}

void mcpico_head_reset_display(McpicoHeadState *h)
{
    memset(h->disp, ' ', sizeof(h->disp));
    memset(h->disp_blink, 0, sizeof(h->disp_blink));
    h->cursor = 0;
    h->pending_prefix = -1;
}

static void head_put_char(McpicoHeadState *h, char ch, bool blink)
{
    if (h->cursor < 8) {
        h->disp[h->cursor] = ch;
        h->disp_blink[h->cursor] = blink;
        h->cursor++;
    }
}

static void head_led_set(McpicoHeadState *h, uint8_t byte)
{
    uint8_t state = (byte & 0x08) ? 2 : ((byte & 0x04) ? 1 : 0);

    switch (byte & 0x33) {
    case 0x31: h->led_yellow = state; break;
    case 0x32: h->led_green = state;  break;
    case 0x33: h->led_red = state;    break;
    }
}

void mcpico_head_apply_display(McpicoHeadState *h, uint8_t byte)
{
    /* second byte of an extended character */
    if (h->pending_prefix >= 0) {
        uint8_t prefix = h->pending_prefix;
        bool blink = prefix >= 0x5d;

        h->pending_prefix = -1;
        head_put_char(h, head_two_byte_char(prefix & ~0x10u, byte), blink);
        return;
    }

    /* extended-char prefixes (solid and blinking forms) */
    if (byte == 0x4d || byte == 0x4e || byte == 0x4f ||
        byte == 0x5d || byte == 0x5e || byte == 0x5f) {
        h->pending_prefix = byte;
        return;
    }

    /* cursor position */
    if (byte >= 0x60 && byte <= 0x67) {
        h->cursor = byte - 0x60;
        return;
    }

    /* arrow at current cursor position (does not advance the cursor) */
    if (byte >= 0x6d && byte <= 0x6f) {
        if (h->cursor < 8) {
            h->arrows[h->cursor] = byte - 0x6d;
        }
        return;
    }

    /* LED commands */
    if ((byte & 0x33) >= 0x31 && (byte & 0x33) <= 0x33 &&
        (byte & ~0x3fu) == 0 && (byte & 0x30) == 0x30) {
        head_led_set(h, byte);
        return;
    }

    /* clears */
    if (byte == 0x78) {
        mcpico_head_reset_display(h);
        return;
    }
    if (byte == 0x79) {
        memset(h->arrows, 0, sizeof(h->arrows));
        return;
    }
    if (byte == 0x7a) {
        h->led_yellow = h->led_green = h->led_red = 0;
        return;
    }

    /* single-byte characters, solid (0x40-0x4C) or blinking (0x50-0x5C) */
    {
        bool blink = (byte >= 0x50 && byte <= 0x5c);
        char ch = head_single_char(blink ? byte - 0x10 : byte);

        if (ch) {
            head_put_char(h, ch, blink);
            return;
        }
    }

    /* anything else: control byte we don't render */
}

/* key names -> head scan codes (control head 3 layout; from the MC70
 * head shim keypad map / io.c key_convert) */
int mcpico_head_key_code(const char *name)
{
    static const struct { const char *name; uint8_t code; } keys[] = {
        { "1", 17 }, { "2", 13 }, { "3",  9 },
        { "4", 18 }, { "5", 14 }, { "6", 10 },
        { "7", 19 }, { "8", 15 }, { "9", 11 },
        { "*", 20 }, { "0", 16 }, { "#", 12 },
        /* buttons below the display */
        { "d1", 1 }, { "d2", 2 }, { "d3", 3 }, { "d4", 4 },
        { "d5", 5 }, { "d6", 6 }, { "d7", 7 }, { "d8", 8 },
        /* aliases: # doubles as ENTER, * as EXIT on head 3 */
        { "enter", 12 }, { "exit", 20 },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(keys); i++) {
        if (g_str_equal(name, keys[i].name)) {
            return keys[i].code;
        }
    }
    /* raw hex scan code, e.g. "0x11" */
    if (g_str_has_prefix(name, "0x")) {
        unsigned long v = strtoul(name, NULL, 16);
        if (v > 0 && v < 0x20) {
            return (int)v;
        }
    }
    return -1;
}
