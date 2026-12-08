/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: the PRO-800 voice engine, PRO8's dsp/p800_engine (C) 2026 mtzvfilm
 * (https://github.com/mtzvfilm/PRO8) in fixed point. Call everything from audio() (one thread). */
#pragma once
#include <stdint.h>
#include "p800_patch.h"

#define P8_NV 8 /* voices: the unit's eight */

void p8_init(uint32_t seed);
void p8_set_patch(const p8_patch *p, int smooth); /* smooth: a knob move (continuous values glide ~10 ms) */
void p8_midi(uint8_t st, uint8_t d1, uint8_t d2); /* notes, bend, pressure, CC 1 / 64 / 120 / 123 */
void p8_note_on(int n, int vel);
void p8_note_off(int n);
void p8_all_notes_off(void);
void p8_render(int32_t *out, int n); /* mono, Q15 (PRO8's calibrated level), n a multiple of P8_CR */
void p8_render_fx(int32_t *out, int32_t *st, int n); /* and p8fx_process(out, st, n), overlapped: the same */
extern uint32_t p8_fx_ticks;                          /* p8_render_fx: the effects' ticks() (either core) */

/* user settings */
void p8_set_voices(int n);         /* polyphony 1..8 */
void p8_set_unison_voices(int n);  /* voices stacked in unison 1..8 */
void p8_set_poly_unison(int on);   /* every note gets its own stack */
void p8_set_mono(int on);          /* one voice, last-note priority */
void p8_set_voice_mask(uint8_t m); /* bit = voice enabled */
/* vint, vint_x, spread: Q16 (PRO8 Engine::set_character); cents: Q8 */
void p8_set_character(int32_t vint, int32_t vint_x, int32_t spread);
void p8_set_master_tune(int32_t cents);
void p8_set_tempo(uint32_t bpm100);
void p8_transport_start(void);
void p8_set_arp(int mode, int oct, int div); /* mode -1 = the patch's, 0 off, 1..6; oct 1..3; div 0..9 */
void p8_set_lfo_sync(int on, int div);       /* div 0..10 */
int p8_active_voices(void);
uint32_t p8_voice_bits(void); /* bit v: voice v gated */
#if P8_PROF /* firmware.json "cflags" -DP8_PROF=1: where audio()'s time goes, in ticks() */
enum { P8_PR_CTRL, /* modulation, envelopes, coefficients, output filters */
       P8_PR_OSC,  /* oscillators, poly-mod, mixer, noise */
       P8_PR_VCF,
       P8_PR_VCA,
#if P8_PROF >= 2 /* -DP8_PROF=2: the effects' parts (in X) */
       P8_PR_FXC,
       P8_PR_FXD,
       P8_PR_FXR,
       P8_PR_FXR1, /* reverb: set-up, pre-delay, diffusers */
       P8_PR_FXR2, /* reverb: the 8 lines' taps */
#define P8_PR_LABELS "K O F A C D R R1 R2"
#else
#define P8_PR_LABELS "K O F A"
#endif
       P8_PR_N };
extern uint32_t p8_prof[P8_PR_N]; /* this block's, added up */
#endif
