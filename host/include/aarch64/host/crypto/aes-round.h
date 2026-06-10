/*
 * AArch64 specific aes acceleration.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * LOCAL PATCH (2026-06-11): Apple clang (post brew upgrade) rejects
 * `__attribute__((target("+crypto")))` and that cascades into
 * `uint8x16_t` and `vaeseq_u8` being undefined, breaking the build.
 * Our HC32F460 guest is M-profile and never executes ARMv8 AES
 * instructions, so the NEON-accelerated path is dead code for us.
 * Delegate to the generic (pure-C) implementation instead.  Revert
 * this file when QEMU upstream picks up a clang-friendly attribute.
 */

#ifndef AARCH64_HOST_CRYPTO_AES_ROUND_H
#define AARCH64_HOST_CRYPTO_AES_ROUND_H

#include "../../../generic/host/crypto/aes-round.h"

#endif
