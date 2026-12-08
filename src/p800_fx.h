/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: PRO8's effects (dsp/p800_fx.h, (C) 2026 mtzvfilm, https://github.com/mtzvfilm/PRO8) in fixed
 * point: BBD chorus (I / II / I+II), delay (tape / BBD / digital ping-pong, free or synced), reverb (plate / hall /
 * cloud with shimmer). Mono in, stereo out. The chorus runs at 44.1 kHz; the delay and the reverb at 22.05 kHz
 * (memory: the delay line holds 1.49 s, PRO8's 2.5 s) */
#pragma once
#include <stdint.h>

#define FX_N 20
enum {
  FX_CH_ON,
  FX_CH_MODE,
  FX_CH_RATE,
  FX_CH_DEPTH,
  FX_CH_MIX,
  FX_DL_ON,
  FX_DL_TYPE,
  FX_DL_SYNC,
  FX_DL_TIME,
  FX_DL_DIV,
  FX_DL_FB,
  FX_DL_TONE,
  FX_DL_MIX,
  FX_RV_ON,
  FX_RV_TYPE,
  FX_RV_SIZE,
  FX_RV_PRE,
  FX_RV_DAMP,
  FX_RV_MIX,
  FX_RV_SHIM
};
/* defaults (0..65535): chorus off, mode I, rate / depth centre, mix 50 %; delay off, tape, synced 1/8 dotted, fb 35 %,
 * tone centre, mix 25 %; reverb off, hall, size 55 %, pre 15 %, damp 40 %, mix 25 %, shimmer 0 */
static const uint16_t FX_DEFAULT[FX_N] = {0, 0, 32768, 32768, 32768, 0, 0, 65535, 26000, 3 * 5958 + 100, 23000, 32768, 16384, 0, 21846, 36000, 9830, 26214, 16384, 0};

void p8fx_init(void);
void p8fx_set(int k, int v);
void p8fx_set_tempo(uint32_t bpm100);
void p8fx_process(const int32_t *in, int32_t *out, int n); /* in: mono Q15; out: L R L R, Q15; n even */
/* (the same in any sizes: 256 at once or 16 at a time gives the same output) */
