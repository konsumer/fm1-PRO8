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
