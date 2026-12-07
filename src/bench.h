/* SPDX-License-Identifier: GPL-3.0-or-later */
/* bench.h: lines of text to the computer over USB MIDI, for tools/bench.py. Two characters a message, as poly
 * pressure on channel 16 (0xAF, c1, c2; c2 0 when the line ends on an odd count), paced to what USB drains (the
 * platform's out queue holds 64 and drops the rest). Call bench_pump() from every loop(). */
#pragma once
#include "fm1.h"

#define BENCH_Q 4096u
static char bench_q[BENCH_Q];
static uint32_t bench_r, bench_w;

static void bench_puts(const char *s) {
  while (*s && bench_w - bench_r < BENCH_Q) {
    bench_q[bench_w++ % BENCH_Q] = *s++;
  }
}
static void bench_int(int32_t v) {
  char s[12];
  format_int(s, v);
  bench_puts(s);
}
static void bench_pump(void) { /* at most 8 messages a millisecond */
  static uint32_t at;
  if (millis() == at) {
    return;
  }
  at = millis();
  for (int n = 0; n < 8 && bench_r != bench_w; n++) {
    const char a = bench_q[bench_r++ % BENCH_Q];
    const char b = bench_r != bench_w && a != '\n' ? bench_q[bench_r++ % BENCH_Q] : 0;
    midi_send(0xAF, (uint8_t)a, (uint8_t)b);
  }
}

/* ---- micro benchmarks: cycles a step of small loops, from the flash (XIP, through the cache) and from RAM
 * (.ram_text: leaf code only, no calls). "M name cycles x 100" lines; the least of 40 runs (the audio interrupts). */
#define BENCH_RAM __attribute__((section(".ram_text"), noinline, used))
#define BENCH_XIP __attribute__((noinline, used))
static volatile uint32_t bm_a = 123456789u, bm_b = 12345u;
static uint32_t bm_tab_ram[1024];
static const uint32_t bm_tab_rom[1024] = {1, 2, 3}; /* (in the flash, with .rodata) */
#define BM_BODIES(sfx, attr) \
  attr static uint32_t bm_loop_##sfx(uint32_t n) { \
    uint32_t s = 0; \
    for (uint32_t i = 0; i < n; i++) { \
      s += i ^ (s >> 3); \
    } \
    return s; \
  } \
  attr static uint32_t bm_div_##sfx(uint32_t n) { \
    uint32_t a = bm_a, b = bm_b, s = 0; \
    for (uint32_t i = 0; i < n; i++) { \
      s += (a + i) / (b + (s & 7u)); \
    } \
    return s; \
  } \
  attr static uint32_t bm_mul_##sfx(uint32_t n) { \
    int32_t a = (int32_t)bm_a, s = 1; \
    for (uint32_t i = 0; i < n; i++) { \
      s += (int32_t)(((int64_t)(a + (int32_t)i) * (s | 1)) >> 24); \
    } \
    return (uint32_t)s; \
  } \
  attr static uint32_t bm_ram_##sfx(uint32_t n) { \
    uint32_t s = 0; \
    for (uint32_t i = 0; i < n; i++) { \
      s += bm_tab_ram[(s + i * 97u) & 1023u]; \
    } \
    return s; \
  }
BM_BODIES(x, BENCH_XIP)
BM_BODIES(r, BENCH_RAM)
BENCH_XIP static uint32_t bm_rom_x(uint32_t n) {
  uint32_t s = 0;
  for (uint32_t i = 0; i < n; i++) {
    s += bm_tab_rom[(s + i * 97u) & 1023u];
  }
  return s;
}
static uint32_t bm_big[8192]; /* 32 KiB: data-cache size by stride */
#define BM_SPAN(kib) \
  BENCH_XIP static uint32_t bm_span##kib(uint32_t n) { \
    uint32_t s = 0, j = 0; \
    for (uint32_t i = 0; i < n; i++) { \
      s += bm_big[j]; \
      j = (j + 8u + (s & 0u)) & ((kib)*256u - 1u); /* a new 32-byte line each read */ \
    } \
    return s; \
  }
BM_SPAN(2)
BM_SPAN(4)
BM_SPAN(8)
BM_SPAN(16)
BM_SPAN(32)
static volatile uint32_t bm_sink;
static void bench_micro_one(const char *name, uint32_t (*fn)(uint32_t)) {
  const uint32_t n = 2000;
  uint32_t best = 0xFFFFFFFFu;
  for (int r = 0; r < 40; r++) {
    const uint32_t t0 = ticks();
    bm_sink += fn(n);
    const uint32_t t = ticks() - t0;
    best = t < best ? t : best;
  }
  bench_puts("M "), bench_puts(name), bench_puts(" ");
  bench_int((int32_t)(best * 1500u / n)); /* 360 MHz / 24 MHz = 15 cycles a tick; x 100 */
  bench_puts("\n");
}
static void bench_micro(void) {
  for (int i = 0; i < 1024; i++) {
    bm_tab_ram[i] = (uint32_t)i * 2654435761u;
  }
  bench_micro_one("loop-xip", bm_loop_x), bench_micro_one("loop-ram", bm_loop_r);
  bench_micro_one("div-xip", bm_div_x), bench_micro_one("div-ram", bm_div_r);
  bench_micro_one("mul64-xip", bm_mul_x), bench_micro_one("mul64-ram", bm_mul_r);
  bench_micro_one("ramtab-xip", bm_ram_x), bench_micro_one("ramtab-ram", bm_ram_r);
  bench_micro_one("romtab-xip", bm_rom_x);
  for (int i = 0; i < 8192; i++) {
    bm_big[i] = (uint32_t)i;
  }
  bench_micro_one("lines-2k", bm_span2), bench_micro_one("lines-4k", bm_span4), bench_micro_one("lines-8k", bm_span8);
  bench_micro_one("lines-16k", bm_span16), bench_micro_one("lines-32k", bm_span32);
}
