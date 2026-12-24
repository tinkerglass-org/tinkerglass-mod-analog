// SPDX-License-Identifier: AGPL-3.0-or-later
// Freestanding Wasm uses bulk memory instructions instead of libc.
#pragma once
#include <stddef.h>
void *memcpy(void *dst, const void *src, size_t n);
void *memmove(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
