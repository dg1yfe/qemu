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

#include <math.h>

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
    h->cont_expected = false;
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
        uint8_t base = prefix & ~0x10u;

        h->pending_prefix = -1;
        if (base == 0x4e && h->cont_expected) {
            /* segment bank B of the preceding 0x4D-prefixed char (the
             * firmware always sends this pair; often payload 0x00, e.g.
             * for '.') - part of the same cell, no second char */
            h->cont_expected = false;
            return;
        }
        head_put_char(h, head_two_byte_char(base, byte), blink);
        h->cont_expected = (base == 0x4d);
        return;
    }

    /* extended-char prefixes (solid and blinking forms) */
    if (byte == 0x4d || byte == 0x4e || byte == 0x4f ||
        byte == 0x5d || byte == 0x5e || byte == 0x5f) {
        h->pending_prefix = byte;
        return;
    }

    /* anything other than an immediate 0x4E pair ends a 0x4D sequence */
    h->cont_expected = false;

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

/* in-place iterative radix-2 complex FFT (n = power of two) */
static void fft_radix2(double *re, double *im, unsigned n)
{
    for (unsigned i = 1, j = 0; i < n; i++) {
        unsigned bit = n >> 1;

        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j |= bit;
        if (i < j) {
            double t;

            t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    for (unsigned len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * M_PI / len;
        double wr = cos(ang), wi = sin(ang);

        for (unsigned i = 0; i < n; i += len) {
            double cr = 1.0, ci = 0.0;

            for (unsigned k = 0; k < len / 2; k++) {
                unsigned a = i + k, b = i + k + len / 2;
                double tr = re[b] * cr - im[b] * ci;
                double ti = re[b] * ci + im[b] * cr;
                double nc;

                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                nc = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = nc;
            }
        }
    }
}

/* parabolic interpolation on log magnitudes around local-maximum bin k:
 * refined frequency in *freq (bins), amplitude in duty counts in *ampl
 * (Hann-windowed sine of amplitude A peaks at |X| = A * n / 4) */
static void peak_interpolate(const double *mag, unsigned k, unsigned n,
                             double *freq, double *ampl)
{
    double l0 = log(MAX(mag[k - 1], 1e-12));
    double l1 = log(MAX(mag[k], 1e-12));
    double l2 = log(MAX(mag[k + 1], 1e-12));
    double denom = l0 - 2.0 * l1 + l2;
    double delta = denom ? 0.5 * (l0 - l2) / denom : 0.0;

    delta = MAX(-1.0, MIN(1.0, delta));
    *freq = k + delta;
    *ampl = 4.0 * exp(l1 - 0.25 * (l0 - l2) * delta) / n;
}

/*
 * Extract up to max_tones spectral peaks from a PWM duty-capture ring:
 * Hann-windowed FFT over the newest power-of-two window, local maxima
 * picked strongest-first with a Hann-main-lobe exclusion zone, each
 * refined by parabolic interpolation on the log magnitudes.  The full
 * ring (MCPICO_TONE_RING_LEN = 65536 samples at 50 kHz) gives 0.76 Hz
 * raw bins - enough to separate adjacent CTCSS tones (2.4 Hz apart at
 * the low end) outright; the interpolated peak of a clean DDS tone
 * lands in the centihertz.  Results are sorted by frequency ascending
 * (DTMF convention: low group first).  Returns the number of tones
 * found; peaks below 2 duty counts or below 5 % of the strongest peak
 * (Hann sidelobes are at -31 dB) are not tones.
 */
unsigned mcpico_estimate_tones(const uint16_t *ring, unsigned count,
                               unsigned widx, unsigned ring_size,
                               double sample_hz, unsigned max_tones,
                               double *freqs, double *ampls)
{
    unsigned avail = MIN(count, ring_size);
    unsigned n = 1;
    unsigned start, found = 0;
    double *re, *im, *mag;
    double mean = 0.0;

    while (n * 2 <= avail) {
        n *= 2;
    }
    if (n < 256 || !max_tones) {
        return 0;                            /* too short to bother */
    }

    /* newest n samples, oldest first */
    start = (widx + ring_size - n) % ring_size;

    for (unsigned i = 0; i < n; i++) {
        mean += ring[(start + i) % ring_size];
    }
    mean /= n;

    re = g_new(double, n);
    im = g_new0(double, n);
    for (unsigned i = 0; i < n; i++) {
        double w = 0.5 * (1.0 - cos(2.0 * M_PI * i / (n - 1)));

        re[i] = (ring[(start + i) % ring_size] - mean) * w;
    }

    fft_radix2(re, im, n);

    mag = g_new(double, n / 2);
    for (unsigned k = 0; k < n / 2; k++) {
        mag[k] = hypot(re[k], im[k]);
    }

    /* strongest-first greedy peak pick, skipping the DC remnant in
     * bins 0/1 and anything within 8 bins of an accepted peak (the
     * Hann main lobe is 4 bins wide) */
    while (found < max_tones) {
        unsigned kbest = 0;
        double mbest = 0.0, f, a;

        for (unsigned k = 2; k + 2 < n / 2; k++) {
            bool masked = false;

            if (mag[k] < mag[k - 1] || mag[k] < mag[k + 1] ||
                mag[k] <= mbest) {
                continue;                    /* not a local max / weaker */
            }
            for (unsigned t = 0; t < found; t++) {
                double kprev = freqs[t] * n / sample_hz;

                if (fabs((double)k - kprev) < 8.0) {
                    masked = true;
                    break;
                }
            }
            if (!masked) {
                mbest = mag[k];
                kbest = k;
            }
        }
        if (!kbest) {
            break;
        }

        peak_interpolate(mag, kbest, n, &f, &a);
        if (a < 2.0 || (found && a < 0.05 * ampls[0])) {
            break;                           /* noise floor / sidelobe */
        }
        freqs[found] = f * sample_hz / n;
        ampls[found] = a;
        found++;
    }

    /* sort ascending by frequency (max_tones is small) */
    for (unsigned i = 1; i < found; i++) {
        for (unsigned j = i; j > 0 && freqs[j] < freqs[j - 1]; j--) {
            double t;

            t = freqs[j]; freqs[j] = freqs[j - 1]; freqs[j - 1] = t;
            t = ampls[j]; ampls[j] = ampls[j - 1]; ampls[j - 1] = t;
        }
    }

    g_free(mag);
    g_free(re);
    g_free(im);
    return found;
}

/* dominant single tone; 0.0 if there is no signal worth measuring */
double mcpico_estimate_tone_hz(const uint16_t *ring, unsigned count,
                               unsigned widx, unsigned ring_size,
                               double sample_hz, double *ampl_out)
{
    double f, a;

    if (!mcpico_estimate_tones(ring, count, widx, ring_size,
                               sample_hz, 1, &f, &a)) {
        if (ampl_out) {
            *ampl_out = 0.0;
        }
        return 0.0;
    }
    if (ampl_out) {
        *ampl_out = a;
    }
    return f;
}
