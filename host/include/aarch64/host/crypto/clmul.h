/*
 * AArch64 specific clmul acceleration.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * LOCAL PATCH (2026-06-11): same brew-clang upgrade that broke
 * aes-round.h above also breaks this header — `target("+crypto")`
 * rejected → `poly128_t` / `vmull_p64` undeclared.  Our HC32F460
 * guest never uses ARMv8 PMULL/CLMUL JIT helpers, so delegate to
 * the generic implementation.
 */

#ifndef AARCH64_HOST_CRYPTO_CLMUL_H
#define AARCH64_HOST_CRYPTO_CLMUL_H

#include "../../../generic/host/crypto/clmul.h"

#endif
