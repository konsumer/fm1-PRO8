/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: fixed-point helpers. The FM-1 has no FPU (and no 64-bit division): what PRO8 does in double
 * is done here with 32-bit values and 64-bit products. Formats: log2 Q16, levels / coefficients Q30 or Q28,
 * signals Q22 (1.0 = 1 << 22), cents Q8, phases Q32 */
#pragma once
#include <stdint.h>
#include "p800_tables.h"

#define ONE30 (1 << 30)
#define ONE28 (1 << 28)
#define ONE22 (1 << 22)

static inline int32_t m30(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 30); }
static inline int32_t m28(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 28); }
static inline int32_t m22(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 22); }
static inline int32_t m16(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }
static inline int32_t m15(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 15); }
static inline int32_t clampi(int32_t x, int32_t lo, int32_t hi) { return x < lo ? lo : x > hi ? hi : x; }
static inline int32_t absi(int32_t x) { return x < 0 ? -x : x; }

/* a table at position pos (Q8: entry pos >> 8, fraction pos & 255), linear */
static inline int32_t lerp_t(const int32_t *t, int32_t pos) {
  int32_t i = pos >> 8, f = pos & 255;
  return t[i] + (int32_t)(((int64_t)(t[i + 1] - t[i]) * f) >> 8);
}

/* PRO8's interp(): piecewise linear (the log-domain tables are stored as log2, so the same lookup serves both) */
static inline int32_t p8_interp(const p8_pt *t, int n, int32_t x) {
  if (x <= t[0].x) {
    return t[0].y;
  }
  if (x >= t[n - 1].x) {
    return t[n - 1].y;
  }
  int i = 1;
  while (t[i].x < x) {
    i++;
  }
  return t[i - 1].y + (int32_t)(((int64_t)t[i - 1].k * (x - t[i - 1].x)) >> 16);
}
#define INTERP(T, x) p8_interp(T, (int)(sizeof(T) / sizeof(T[0])), (x))

/* 2^(l / 65536) as an integer (saturating) */
static inline uint32_t p8_exp2(int32_t l) {
  int32_t i = l >> 16;
  uint32_t f = (uint32_t)l & 0xFFFF, a = EXP2_T[f >> 8], b = EXP2_T[(f >> 8) + 1];
  uint32_t m = a + (((b - a) * (f & 255)) >> 8); /* Q30, 1..2 */
  if (i >= 32) {
    return 0xFFFFFFFFu;
  }
  if (i >= 30) {
    return m << (i - 30);
  }
  return i <= -2 ? 0 : m >> (30 - i);
}

static inline int p8_msb(uint32_t x) { /* index of the highest set bit, x > 0 */
  int n = 0;
  if (x >> 16) {
    n += 16, x >>= 16;
  }
  if (x >> 8) {
    n += 8, x >>= 8;
  }
  if (x >> 4) {
    n += 4, x >>= 4;
  }
  if (x >> 2) {
    n += 2, x >>= 2;
  }
  return n + (int)(x >> 1);
}

/* log2(x) in Q16, x > 0 */
static inline int32_t p8_log2(uint32_t x) {
  if (!x) {
    return -(32 << 16);
  }
  int e = p8_msb(x);
  uint32_t m = e >= 16 ? x >> (e - 16) : x << (16 - e); /* Q16, 1..2 */
  return (e << 16) + lerp_t(LOG2_T, (int32_t)(m - 65536));
}

/* 1 / d, d and the result Q28 (d > 0) */
static inline int32_t p8_recip28(int32_t d) {
  if (d <= 0) {
    return 0x7FFFFFFF;
  }
  int e = p8_msb((uint32_t)d) - 28; /* d = m 2^e, m in [1, 2) Q28 */
  uint32_t m = e >= 0 ? (uint32_t)d >> e : (uint32_t)d << -e;
  int32_t r = lerp_t((const int32_t *)RECIP_T, (int32_t)((m - ONE28) >> 12)); /* Q30, 0.5..1 */
  int s = 2 + e; /* Q30 -> Q28, / 2^e */
  if (s >= 0) {
    return s > 31 ? 0 : r >> s;
  }
  int64_t v = (int64_t)r << (-s > 8 ? 8 : -s);
  return v > 0x7FFFFFFF ? 0x7FFFFFFF : (int32_t)v;
}

/* one-pole coefficient 1 - exp(-y), y given as log2 (Q16): Q30 */
static inline int32_t p8_opc(int32_t ly) {
  int32_t p = ly - OPC_L0 * 65536;
  if (p < 0) {
    return (int32_t)p8_exp2(ly + (30 << 16)); /* 1 - exp(-y) = y */
  }
  p >>= 4; /* 1/16 octave steps, Q8 */
  return p >= (OPC_N - 1) << 8 ? ONE30 : lerp_t(OPC_T, p);
}

/* PRO8's ftanh, x and the result Q22 */
static inline int32_t p8_ftanh(int32_t x) {
  int32_t a = absi(x);
  if (a >= 3 << 22) {
    return x < 0 ? -ONE22 : ONE22;
  }
  int32_t y = lerp_t(FTANH_T, a >> 8) >> 8; /* 1/64 steps */
  return x < 0 ? -y : y;
}
/* ftanh(z) / z (the secant gain), z Q22, result Q28 */
static inline int32_t p8_fsec(int32_t z) {
  int32_t a = absi(z);
  if (a >= 8 << 22) {
    return p8_recip28(a) >> 6; /* 1 / z */
  }
  return lerp_t(FSEC_T, a >> 8) >> 2;
}
/* tanh, x and the result Q22 */
static inline int32_t p8_tanh(int32_t x) {
  int32_t a = absi(x);
  if (a >= 4 << 22) {
    return x < 0 ? -ONE22 : ONE22;
  }
  int32_t y = lerp_t(TANH_T, a >> 8) >> 8;
  return x < 0 ? -y : y;
}
