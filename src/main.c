/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: PRO8 (https://github.com/mtzvfilm/PRO8, (C) 2026 mtzvfilm), an emulation of the Behringer
 * PRO-800, on the M-VAVE FM-1. The engine (p800_engine.c) and the effects (p800_fx.c) are PRO8's in fixed point;
 * this file is the panel: pages of four knobs, the presets, MIDI.
 *
 *   KNOB1..4     the four parameters of the page on the screen
 *   FX SEL ENV LFO EDIT GLO ARP HOME   a section: FX, OSC, AMP, LFO, FILTER, VOICE / GLOBAL, ARP, HOME;
 *                pressed again: the section's next page
 *   SELECT       every page, one after the other
 *   PRESETS      the preset: A00..A99 (PRO8's factory bank), U00..U47 (yours)
 *   ALGORITHM    the tempo (arpeggiator, synced LFO and delay)
 *   SAVE         save to a user slot: PRESETS picks it, SAVE again saves, any other button leaves
 *   PLAY         arpeggiator on / off      REC   hold (sustain pedal)      SEQ   unison on / off
 *   OCT- OCT+    keyboard octave
 *   MIDI in      notes, bend, pressure, wheel, sustain, program change, the PRO-800 CC map; knob moves go out as
 *                the same CCs */
#include "fm1.h"
#include "p800_bank.h"
#include "p800_engine.h"
#include "p800_fx.h"
#include "p800_math.h"
#include "p800_patch.h"

/* ---------------------------------------------------------------- presets and settings (kept in flash) */
#define USER_N 48
#define BANK_N 100
#define PRESET_N (BANK_N + USER_N)
/* the PRO-800 firmware 1.4.6 basic patch (INIT), PRO8 core/basic_patch.h */
static const uint8_t BASIC_PATCH[P8_PATCH_BYTES] = {165, 22, 97, 0, 111, 0, 128, 0, 128, 0, 128, 0, 128, 0, 0, 0, 128, 0, 128, 255, 255, 0, 0, 0, 128, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 255, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 2, 2, 0, 0, 0, 128, 0, 0, 0, 0, 1, 0, 0, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 'I', 'N', 'I', 'T', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0x60};

enum { /* global settings (not in the patch, like PRO8's settings page and arpeggiator) */
       G_MONO,
       G_VOICES,
       G_UNI,
       G_POLYUNI,
       G_VINT,
       G_SPREAD,
       G_TUNE,
       G_LEVEL,
       G_ARPMODE,
       G_ARPOCT,
       G_ARPDIV,
       G_BPM,
       G_LFOSYNC,
       G_LFODIV,
       G_CLOCK,
       G_CHAN,
       G_VEL,
       G_CCOUT,
       G_OCT,
       G_N
};
static const int16_t G_MIN[G_N] = {0, 1, 1, 0, 0, 0, 4150, -24, -1, 1, 0, 20, 0, 0, 0, 0, 1, 0, -2};
static const int16_t G_MAX[G_N] = {1, 8, 8, 1, 100, 100, 4650, 12, 6, 3, 9, 300, 1, 10, 1, 16, 127, 1, 2};
static const int16_t G_DEF[G_N] = {0, 8, 8, 0, 50, 15, 4400, 0, -1, 1, 6, 120, 0, 4, 0, 0, 100, 1, 0};

#define STORE_MAGIC 0x31463850u /* "P8F1" */
static struct {
  uint32_t magic;
  uint16_t preset;
  int16_t g[G_N];
  uint8_t used[USER_N];
  uint8_t user[USER_N][P8_PATCH_BYTES];
  uint16_t user_fx[USER_N][FX_N];
} store;

static uint8_t patch[P8_PATCH_BYTES]; /* the edit buffer */
static uint16_t fxv[FX_N];
static int preset, edited;

/* ---------------------------------------------------------------- loop() -> audio(): MIDI events and the state */
#define MQ 128
static volatile uint32_t mq[MQ];
static volatile uint32_t mq_w, mq_r;
static void to_engine(uint8_t st, uint8_t d1, uint8_t d2) {
  uint32_t w = mq_w;
  if (w - mq_r < MQ) {
    mq[w % MQ] = (uint32_t)st | (uint32_t)d1 << 8 | (uint32_t)d2 << 16;
    mq_w = w + 1;
  }
}
static struct { /* written by loop() between two seq increments (odd: being written), read by audio() */
  volatile uint32_t seq;
  uint32_t patch_ver, fx_ver, set_ver;
  p8_patch patch;
  uint8_t smooth;
  uint16_t fx[FX_N];
  int voices, uni, polyuni, mono, arp_mode, arp_oct, arp_div, lfo_sync, lfo_div, clock_ext;
  uint32_t bpm100;
  int32_t vint, vx, spread, tune, level;
} sh;
static void sh_begin(void) { sh.seq++; }
static void sh_end(void) { sh.seq++; }

static void publish_patch(int smooth) {
  sh_begin();
  p8_patch_parse(&sh.patch, patch);
  sh.smooth = (uint8_t)smooth;
  sh.patch_ver++;
  sh_end();
}
static void publish_fx(void) {
  sh_begin();
  for (int k = 0; k < FX_N; k++) {
    sh.fx[k] = fxv[k];
  }
  sh.fx_ver++;
  sh_end();
}
static void publish_settings(void) {
  const int16_t *g = store.g;
  /* PRO8 Core::apply_settings: VINTAGE 0..50 % brings in the measured traits of the eight voices, above 50 % they
   * grow by up to 50 % plus random per-note detune / cutoff scatter / stronger drift; OSC SPREAD 0..10: up to 4 = x
   * the measured spread, above 4 it grows faster */
  int32_t v = g[G_VINT] * 65536 / 100, e = 2 * v - 65536;
  e = e < 0 ? 0 : e;
  int32_t sp = g[G_SPREAD] * 65536 / 10;
  if (sp > 4 * 65536) {
    sp = (int32_t)p8_exp2(m16(p8_log2((uint32_t)sp) - p8_log2(4 << 16), 117965) + p8_log2(4 << 16)); /* 4 (s/4)^1.8 */
  }
  sh_begin();
  sh.vint = (2 * v > 65536 ? 65536 : 2 * v) + e / 2, sh.vx = e, sh.spread = sp;
  sh.tune = m16(p8_log2((uint32_t)g[G_TUNE]) - p8_log2(4400), 1200 * 256); /* cents Q8 */
  sh.voices = g[G_VOICES], sh.uni = g[G_UNI], sh.polyuni = g[G_POLYUNI], sh.mono = g[G_MONO];
  sh.arp_mode = g[G_ARPMODE], sh.arp_oct = g[G_ARPOCT], sh.arp_div = g[G_ARPDIV];
  sh.lfo_sync = g[G_LFOSYNC], sh.lfo_div = g[G_LFODIV], sh.clock_ext = g[G_CLOCK];
  sh.level = (int32_t)p8_exp2(g[G_LEVEL] * 10885 + (14 << 16)); /* 10^(dB / 20), Q14 */
  if (!sh.clock_ext || !sh.bpm100) {
    sh.bpm100 = (uint32_t)g[G_BPM] * 100;
  }
  sh.set_ver++;
  sh_end();
}

/* ---------------------------------------------------------------- audio() */
/* audio()'s share of the time, % x 10, since loop() last took it (cpu_take): the mean and the worst block */
static volatile uint32_t cpu_sum, cpu_n, cpu_peak, cpu_take;
static int cpu_avg, cpu_pk; /* loop(): the last half second's */
#if P8_PROF
enum { PR_FX = P8_PR_N,
       PR_N };
static volatile uint32_t prof_sum[PR_N], prof_frames; /* ticks() per section, frames, since cpu_take */
static int prof_pc[PR_N];
#endif
static volatile uint32_t ext_bpm100;
static int32_t mono_buf[256], st_buf[512];

void audio(int32_t *out, uint32_t frames) {
  static uint32_t seen = ~0u, pv = ~0u, fv = ~0u, sv = ~0u;
  static int32_t level = 1 << 14;
  const uint32_t t0 = ticks();
  if (cpu_take) { /* loop() has read the meter: start the next half second */
    cpu_take = 0, cpu_sum = cpu_n = cpu_peak = 0;
#if P8_PROF
    for (int k = 0; k < PR_N; k++) {
      prof_sum[k] = 0;
    }
    prof_frames = 0;
#endif
  }
  uint32_t s = sh.seq;
  if (!(s & 1) && s != seen) { /* loop() is not half-way through writing it */
    seen = s;
    if (sh.set_ver != sv) {
      sv = sh.set_ver;
      p8_set_voices(sh.voices), p8_set_unison_voices(sh.uni), p8_set_poly_unison(sh.polyuni), p8_set_mono(sh.mono);
      p8_set_character(sh.vint, sh.vx, sh.spread), p8_set_master_tune(sh.tune);
      p8_set_lfo_sync(sh.lfo_sync, sh.lfo_div);
      p8_set_tempo(sh.bpm100), p8fx_set_tempo(sh.bpm100);
      level = sh.level;
#if FOMA_MIDI_CLOCK
      clock_follow(sh.clock_ext ? MIDI_ANY : 0);
#endif
      if (pv != ~0u) {
        p8_set_arp(sh.arp_mode, sh.arp_oct, sh.arp_div);
      }
    }
    if (sh.patch_ver != pv) {
      int first = pv == ~0u;
      pv = sh.patch_ver;
      p8_set_patch(&sh.patch, sh.smooth);
      if (first) {
        p8_set_arp(sh.arp_mode, sh.arp_oct, sh.arp_div);
      }
    }
    if (sh.fx_ver != fv) {
      fv = sh.fx_ver;
      for (int k = 0; k < FX_N; k++) {
        p8fx_set(k, sh.fx[k]);
      }
    }
  }
#if FOMA_MIDI_CLOCK
  const clock_event_t *ev;
  for (int n = clock_events(&ev), i = 0; i < n; i++) {
    if (ev[i].what == CLOCK_START) {
      p8_transport_start();
    }
  }
  if (sh.clock_ext && ext_bpm100) {
    p8_set_tempo(ext_bpm100), p8fx_set_tempo(ext_bpm100);
  }
#endif
  while (mq_r != mq_w) {
    uint32_t m = mq[mq_r % MQ];
    mq_r++;
    p8_midi((uint8_t)m, (uint8_t)(m >> 8), (uint8_t)(m >> 16));
  }
  for (uint32_t o = 0; o < frames; o += 256) {
    int n = frames - o > 256 ? 256 : (int)(frames - o);
    p8_render_fx(mono_buf, st_buf, n); /* the voices, and the effects alongside on the other core */
#if P8_PROF
    prof_sum[PR_FX] += p8_fx_ticks;
    for (int k = 0; k < P8_PR_N; k++) {
      prof_sum[k] += p8_prof[k];
    }
    prof_frames += n;
#endif
    for (int i = 0; i < 2 * n; i++) {
      int32_t y = (int32_t)(((int64_t)st_buf[i] * level) >> 14);
      out[2 * o + i] += y < -32767 ? -32767 : y > 32767 ? 32767
                                                        : y;
    }
  }
#if FOMA_USB_AUDIO
  const int32_t *in = audio_in(); /* the computer's sound, as it comes */
  for (uint32_t i = 0; in && i < 2 * frames; i++) {
    out[i] += in[i];
  }
#endif
  /* 44.1 kHz: a frame is 544.2 ticks() */
  const uint32_t used = ticks() - t0, avail = frames * 5442 / 10;
  const uint32_t load = avail ? (uint32_t)((uint64_t)used * 1000 / avail) : 0;
  cpu_sum += load, cpu_n++;
  if (load > cpu_peak) {
    cpu_peak = load;
  }
}

/* ---------------------------------------------------------------- the patch: fields, CCs */
static int u16at(int off) { return patch[off] | patch[off + 1] << 8; }
static void set_u16(int off, int v) {
  v = v < 0 ? 0 : v > 65535 ? 65535
                            : v;
  patch[off] = (uint8_t)v, patch[off + 1] = (uint8_t)(v >> 8);
}
static int cc_of(int v) { return (v * 127 + 32767) / 65535; }
static int from_cc(int c) { return (c * 65535 + 63) / 127; } /* lround(val * 65535 / 127) */

static void cc_out(int off) { /* a patch byte changed on the panel: its PRO-800 CC */
  if (!store.g[G_CCOUT]) {
    return;
  }
  uint8_t ch = (uint8_t)(store.g[G_CHAN] ? store.g[G_CHAN] - 1 : 0);
  for (unsigned k = 0; k < sizeof P8_CC_CONT / sizeof P8_CC_CONT[0]; k++) {
    if (P8_CC_CONT[k].off == off) {
      midi_send(0xB0 | ch, P8_CC_CONT[k].cc, (uint8_t)cc_of(u16at(off)));
    }
  }
  for (unsigned k = 0; k < sizeof P8_CC_STEP / sizeof P8_CC_STEP[0]; k++) {
    if (P8_CC_STEP[k].off == off) {
      int n = P8_CC_STEP[k].n, v = patch[off] >= n ? n - 1 : patch[off];
      midi_send(0xB0 | ch, P8_CC_STEP[k].cc, (uint8_t)((v * 128 + 64) / n));
    }
  }
  if (off == 66) { /* LFO destination bits: CC 74 / 75 / 76 */
    midi_send(0xB0 | ch, 74, patch[66] & 1 ? 127 : 0);
    midi_send(0xB0 | ch, 75, patch[66] & 2 ? 127 : 0);
    midi_send(0xB0 | ch, 76, patch[66] & 4 ? 127 : 0);
  }
}
static void unison_pattern_fix(void) { /* PRO8 panel_cc: unison on with an unused pattern: all voices on the root */
  int allff = 1;
  for (int i = 87; i < 94; i++) {
    allff &= patch[i] == 0xFF;
  }
  if (patch[71] && allff) {
    for (int i = 87; i < 94; i++) {
      patch[i] = 0;
    }
  }
}
/* an incoming CC of the PRO-800 MIDI map: 1 when it moved the patch */
static int panel_cc(int cc, int val) {
  int hit = 0;
  for (unsigned k = 0; k < sizeof P8_CC_CONT / sizeof P8_CC_CONT[0]; k++) {
    if (P8_CC_CONT[k].cc == cc) {
      set_u16(P8_CC_CONT[k].off, from_cc(val)), hit = 1;
    }
  }
  for (unsigned k = 0; k < sizeof P8_CC_STEP / sizeof P8_CC_STEP[0]; k++) {
    if (P8_CC_STEP[k].cc == cc) {
      int n = P8_CC_STEP[k].n, sv = val * n / 128;
      patch[P8_CC_STEP[k].off] = (uint8_t)(sv > n - 1 ? n - 1 : sv), hit = 1;
      unison_pattern_fix();
    }
  }
  if (cc == 74 || cc == 75 || cc == 76) {
    int bit = cc == 74 ? 1 : cc == 75 ? 2
                                      : 4;
    patch[66] = (uint8_t)(val >= 64 ? patch[66] | bit : patch[66] & ~bit), hit = 1;
  }
  return hit;
}

/* ---------------------------------------------------------------- pages */
enum { T_NONE,
       T_PC,       /* patch continuous (a: offset), 0..127 */
       T_PCB,      /* the same, bipolar -64..63 */
       T_PS,       /* patch byte (a: offset), b choices */
       T_FREQ,     /* oscillator frequency (a: offset, b: its mode's offset) */
       T_WAVE,     /* saw / tri / pulse switches (a: the saw's offset) */
       T_LFOPITCH, /* LFO -> pitch: off, A + B, A, B */
       T_LFOBIT,   /* LFO -> a destination bit (a) */
       T_PMDEST,   /* poly-mod: off, freq A, filter, both */
       T_PRANGE,   /* bend range */
       T_FX,       /* effect continuous (a: index) */
       T_FXON,     /* effect off / type (a: on index, b: type index) */
       T_FXSW,     /* effect switch */
       T_DLTIME,   /* delay time: free (ms) or synced (division) */
       T_G };      /* global (a: index) */
typedef struct {
  const char *name;
  uint8_t t, a, b;
  const char *const *lab;
} prm_t;
typedef struct {
  const char *title;
  uint8_t sec;
  prm_t p[4];
} page_t;
enum { SEC_HOME,
       SEC_OSC,
       SEC_FILTER,
       SEC_AMP,
       SEC_LFO,
       SEC_VOICE,
       SEC_FX,
       SEC_ARP,
       SEC_N };
static const char *const L_OFFON[] = {"OFF", "ON"};
static const char *const L_MODE[] = {"FREE", "SEMI", "OCT"};
static const char *const L_WAVE[] = {"OFF", "SAW", "TRI", "SAW+TRI", "PULSE", "SAW+PLS", "TRI+PLS", "ALL"};
static const char *const L_KT[] = {"OFF", "HALF", "FULL"};
static const char *const L_SHAPE[] = {"LIN", "EXP"};
static const char *const L_SPEED[] = {"FAST", "SLOW"};
static const char *const L_LFOSHAPE[] = {"PULSE", "TRI", "S&H", "SINE", "NOISE", "SAW"};
static const char *const L_RANGE[] = {"SLOW", "FAST"};
static const char *const L_PITCH[] = {"OFF", "A+B", "A", "B"};
static const char *const L_PM[] = {"OFF", "FREQ A", "FILTER", "BOTH"};
static const char *const L_WHEEL[] = {"LFO", "VIB"};
static const char *const L_WHLAMT[] = {"MIN", "LOW", "MID", "MAX"};
static const char *const L_BEND[] = {"OFF", "VCO", "VCF", "VOL"};
static const char *const L_VOICING[] = {"POLY", "MONO"};
static const char *const L_GLIDE[] = {"TIME", "RATE"};
static const char *const L_KBD[] = {"C1", "C2", "C3", "C4", "C5", "C6", "C7"};
static const char *const L_CHORUS[] = {"OFF", "I", "II", "I+II"};
static const char *const L_DELAY[] = {"OFF", "TAPE", "BBD", "DIGITAL"};
static const char *const L_REVERB[] = {"OFF", "PLATE", "HALL", "CLOUD"};
static const char *const L_SYNC[] = {"FREE", "SYNC"};
static const char *const L_DLDIV[] = {"1/2", "1/4.", "1/4", "1/8.", "1/4T", "1/8", "1/8T", "1/16.", "1/16", "1/16T", "1/32"};
static const char *const L_ARP[] = {"PATCH", "OFF", "UP", "DOWN", "UP/DN", "UP>DN", "RANDOM", "PLAYED"};
static const char *const L_ARPDIV[] = {"1/2", "1/4", "1/8.", "1/8", "1/8S", "1/8T", "1/16", "1/16S", "1/16T", "1/32"};
static const char *const L_LFODIV[] = {"4 BARS", "2 BARS", "1 BAR", "1/2", "1/4", "1/8.", "1/8", "1/8T", "1/16", "1/16T", "1/32"};
static const char *const L_CLOCK[] = {"INT", "EXT"};

#define PC_(n, off) \
  { n, T_PC, off, 0, 0 }
#define PB_(n, off) \
  { n, T_PCB, off, 0, 0 }
#define PS_(n, off, k, l) \
  { n, T_PS, off, k, l }
#define FX_(n, i) \
  { n, T_FX, i, 0, 0 }
#define G_(n, i, l) \
  { n, T_G, i, 0, l }
#define NONE_ \
  { 0, T_NONE, 0, 0, 0 }
static const page_t PAGES[] = {
    {"HOME", SEC_HOME, {PC_("CUTOFF", 19), PC_("RESO", 21), PC_("ATTACK", 39), PC_("RELEASE", 33)}},
    {"OSC A", SEC_OSC, {{"FREQ", T_FREQ, 5, 74, 0}, {"WAVE", T_WAVE, 55, 0, L_WAVE}, PC_("PW", 9), PC_("LEVEL", 7)}},
    {"OSC B", SEC_OSC, {{"FREQ", T_FREQ, 11, 75, 0}, {"WAVE", T_WAVE, 58, 0, L_WAVE}, PC_("PW", 15), PC_("LEVEL", 13)}},
    {"OSC TUNE", SEC_OSC, {PS_("MODE A", 74, 3, L_MODE), PS_("MODE B", 75, 3, L_MODE), PB_("FINE B", 17), PS_("SYNC", 61, 2, L_OFFON)}},
    {"NOISE P-MOD", SEC_OSC, {PC_("NOISE", 142), PB_("PM ENV", 41), PC_("PM OSCB", 43), {"PM DEST", T_PMDEST, 0, 0, L_PM}}},
    {"FILTER", SEC_FILTER, {PC_("CUTOFF", 19), PC_("RESO", 21), PB_("ENV AMT", 23), PS_("KEYTRK", 67, 3, L_KT)}},
    {"FILTER ENV", SEC_FILTER, {PC_("ATTACK", 31), PC_("DECAY", 29), PC_("SUSTAIN", 27), PC_("RELEASE", 25)}},
    {"FILTER MOD", SEC_FILTER, {PS_("SHAPE", 68, 2, L_SHAPE), PS_("SPEED", 69, 2, L_SPEED), PC_("VELO", 53), PC_("AT", 146)}},
    {"AMP ENV", SEC_AMP, {PC_("ATTACK", 39), PC_("DECAY", 37), PC_("SUSTAIN", 35), PC_("RELEASE", 33)}},
    {"AMP MOD", SEC_AMP, {PS_("SHAPE", 70, 2, L_SHAPE), PS_("SPEED", 148, 2, L_SPEED), PC_("VELO", 51), PC_("AT", 144)}},
    {"LFO", SEC_LFO, {PC_("RATE", 45), PC_("AMOUNT", 47), PS_("SHAPE", 64, 6, L_LFOSHAPE), PS_("RANGE", 65, 2, L_RANGE)}},
    {"LFO DEST", SEC_LFO, {{"PITCH", T_LFOPITCH, 0, 0, L_PITCH}, {"PW", T_LFOBIT, 4, 0, L_OFFON}, {"FILTER", T_LFOBIT, 2, 0, L_OFFON}, PC_("DELAY", 76)}},
    {"LFO SYNC", SEC_LFO, {G_("SYNC", G_LFOSYNC, L_OFFON), G_("DIV", G_LFODIV, L_LFODIV), PC_("AT LFO", 166), PS_("WHL AMT", 73, 4, L_WHLAMT)}},
    {"VIBRATO", SEC_LFO, {PC_("RATE", 78), PC_("AMOUNT", 80), PS_("WHEEL", 84, 2, L_WHEEL), PS_("BEND", 72, 4, L_BEND)}},
    {"VOICE", SEC_VOICE, {G_("VOICING", G_MONO, L_VOICING), PC_("GLIDE", 49), PS_("G.MODE", 170, 2, L_GLIDE), PS_("UNISON", 71, 2, L_OFFON)}},
    {"UNISON", SEC_VOICE, {PC_("DETUNE", 82), G_("UNI VCS", G_UNI, 0), G_("POLYUNI", G_POLYUNI, L_OFFON), G_("VOICES", G_VOICES, 0)}},
    {"KEYBOARD", SEC_VOICE, {{"B.RANGE", T_PRANGE, 171, 0, 0}, PS_("KBD REF", 169, 7, L_KBD), G_("KEY VEL", G_VEL, 0), G_("OCTAVE", G_OCT, 0)}},
    {"CHARACTER", SEC_VOICE, {G_("VINTAGE", G_VINT, 0), G_("SPREAD", G_SPREAD, 0), G_("TUNE", G_TUNE, 0), G_("LEVEL", G_LEVEL, 0)}},
    {"MIDI", SEC_VOICE, {G_("CHANNEL", G_CHAN, 0), G_("CLOCK", G_CLOCK, L_CLOCK), G_("CC OUT", G_CCOUT, L_OFFON), G_("BPM", G_BPM, 0)}},
    {"CHORUS", SEC_FX, {{"MODE", T_FXON, FX_CH_ON, FX_CH_MODE, L_CHORUS}, FX_("RATE", FX_CH_RATE), FX_("DEPTH", FX_CH_DEPTH), FX_("MIX", FX_CH_MIX)}},
    {"DELAY", SEC_FX, {{"TYPE", T_FXON, FX_DL_ON, FX_DL_TYPE, L_DELAY}, {"TIME", T_DLTIME, 0, 0, L_DLDIV}, FX_("FEEDBK", FX_DL_FB), FX_("MIX", FX_DL_MIX)}},
    {"REVERB", SEC_FX, {{"TYPE", T_FXON, FX_RV_ON, FX_RV_TYPE, L_REVERB}, FX_("SIZE", FX_RV_SIZE), FX_("DAMP", FX_RV_DAMP), FX_("MIX", FX_RV_MIX)}},
    {"FX MORE", SEC_FX, {{"DL SYNC", T_FXSW, FX_DL_SYNC, 0, L_SYNC}, FX_("DL TONE", FX_DL_TONE), FX_("RV PRE", FX_RV_PRE), FX_("SHIMMER", FX_RV_SHIM)}},
    {"ARPEGGIATOR", SEC_ARP, {G_("MODE", G_ARPMODE, L_ARP), G_("OCTAVES", G_ARPOCT, 0), G_("RATE", G_ARPDIV, L_ARPDIV), G_("BPM", G_BPM, 0)}},
};
#define PAGE_N ((int)(sizeof PAGES / sizeof PAGES[0]))
static const uint16_t SEC_COLOR[SEC_N] = {RGB(235, 235, 235), RGB(80, 200, 255), RGB(255, 150, 40), RGB(110, 220, 110), RGB(190, 130, 255), RGB(255, 220, 70), RGB(90, 150, 255), RGB(255, 100, 170)};
static int page;

static int fx_enum(int k, int n) {
  int e = fxv[k] * n >> 16;
  return e > n - 1 ? n - 1 : e;
}
static void fx_set_enum(int k, int i, int n) { fxv[k] = (uint16_t)(n == 3 ? i * 21846 : i * 5958 + 100); }

/* a parameter's position (what a knob steps) */
static int pv_get(const prm_t *p) {
  switch (p->t) {
    case T_PC:
    case T_PCB:
      return cc_of(u16at(p->a));
    case T_PS:
      return patch[p->a] >= p->b ? p->b - 1 : patch[p->a];
    case T_FREQ: {
      int v = u16at(p->a), m = patch[p->b];
      return m == 1 ? (v * 24 + 32768) >> 16 : m == 2 ? (v * 7) >> 16
                                                      : cc_of(v);
    }
    case T_WAVE:
      return (patch[p->a] ? 1 : 0) | (patch[p->a + 1] ? 2 : 0) | (patch[p->a + 2] ? 4 : 0);
    case T_LFOPITCH: {
      int t = patch[66];
      if (!(t & 1)) {
        return 0;
      }
      return (t & 8) && !(t & 16) ? 2 : (t & 16) && !(t & 8) ? 3
                                                             : 1;
    }
    case T_LFOBIT:
      return patch[66] & p->a ? 1 : 0;
    case T_PMDEST:
      return (patch[62] ? 1 : 0) | (patch[63] ? 2 : 0);
    case T_PRANGE:
      return (u16at(p->a) + 1024) / 2048;
    case T_FX:
      return cc_of(fxv[p->a]);
    case T_FXON:
      return fxv[p->a] > 32767 ? 1 + fx_enum(p->b, 3) : 0;
    case T_FXSW:
      return fxv[p->a] > 32767;
    case T_DLTIME:
      return fxv[FX_DL_SYNC] > 32767 ? fx_enum(FX_DL_DIV, 11) : cc_of(fxv[FX_DL_TIME]);
    case T_G:
      return store.g[p->a];
  }
  return 0;
}
static void pv_range(const prm_t *p, int *lo, int *hi) {
  *lo = 0;
  switch (p->t) {
    case T_PS:
      *hi = p->b - 1;
      break;
    case T_FREQ:
      *hi = patch[p->b] == 1 ? 24 : patch[p->b] == 2 ? 6
                                                     : 127;
      break;
    case T_WAVE:
      *hi = 7;
      break;
    case T_LFOPITCH:
    case T_PMDEST:
    case T_FXON:
      *hi = 3;
      break;
    case T_LFOBIT:
    case T_FXSW:
      *hi = 1;
      break;
    case T_PRANGE:
      *hi = 32;
      break;
    case T_DLTIME:
      *hi = fxv[FX_DL_SYNC] > 32767 ? 10 : 127;
      break;
    case T_G:
      *lo = G_MIN[p->a], *hi = G_MAX[p->a];
      break;
    default:
      *hi = 127;
  }
}
static void settings_changed(void);
static void patch_changed(int off) {
  edited = 1;
  publish_patch(1);
  if (off >= 0) {
    cc_out(off);
  }
}
static void pv_set(const prm_t *p, int v) {
  switch (p->t) {
    case T_PC:
    case T_PCB:
      set_u16(p->a, from_cc(v));
      patch_changed(p->a);
      break;
    case T_PS:
      patch[p->a] = (uint8_t)v;
      unison_pattern_fix();
      patch_changed(p->a);
      break;
    case T_FREQ: {
      int m = patch[p->b];
      set_u16(p->a, m == 1 ? (v * 65536 + 12) / 24 : m == 2 ? v * 9362 + 4681
                                                            : from_cc(v));
      patch_changed(p->a);
      break;
    }
    case T_WAVE:
      for (int k = 0; k < 3; k++) {
        patch[p->a + k] = (uint8_t)(v >> k & 1);
        patch_changed(p->a + k);
      }
      break;
    case T_LFOPITCH: {
      static const uint8_t B[4] = {0, 1, 1 | 8, 1 | 16};
      patch[66] = (uint8_t)((patch[66] & ~(1 | 8 | 16)) | B[v]);
      patch_changed(66);
      break;
    }
    case T_LFOBIT:
      patch[66] = (uint8_t)(v ? patch[66] | p->a : patch[66] & ~p->a);
      patch_changed(66);
      break;
    case T_PMDEST:
      patch[62] = (uint8_t)(v & 1), patch[63] = (uint8_t)(v >> 1 & 1);
      patch_changed(62), cc_out(63);
      break;
    case T_PRANGE:
      set_u16(p->a, v * 2048);
      patch_changed(p->a);
      break;
    case T_FX:
      fxv[p->a] = (uint16_t)from_cc(v);
      break;
    case T_FXON:
      fxv[p->a] = v ? 65535 : 0;
      if (v) {
        fx_set_enum(p->b, v - 1, 3);
      }
      break;
    case T_FXSW:
      fxv[p->a] = v ? 65535 : 0;
      break;
    case T_DLTIME:
      if (fxv[FX_DL_SYNC] > 32767) {
        fx_set_enum(FX_DL_DIV, v, 11);
      } else {
        fxv[FX_DL_TIME] = (uint16_t)from_cc(v);
      }
      break;
    case T_G:
      store.g[p->a] = (int16_t)v;
      settings_changed();
      return;
  }
  if (p->t >= T_FX && p->t <= T_DLTIME) {
    edited = 1;
    publish_fx();
  }
}
static void put_num(char *s, int v) { format_int(s, v); }
static void put_dec(char *s, int v, int div) { /* v / div with one decimal */
  format_int(s, v / div);
  int n = 0;
  while (s[n]) {
    n++;
  }
  s[n] = '.', s[n + 1] = (char)('0' + (v % div) * 10 / div), s[n + 2] = 0;
}
static void pv_text(const prm_t *p, char *s) {
  int v = pv_get(p);
  s[0] = 0;
  if (p->lab && p->t != T_DLTIME) {
    const char *l = p->lab[p->t == T_G ? v - G_MIN[p->a] : v];
    int i = 0;
    for (; l[i] && i < 11; i++) {
      s[i] = l[i];
    }
    s[i] = 0;
    return;
  }
  switch (p->t) {
    case T_PCB:
      put_num(s, v - 64);
      break;
    case T_FREQ:
      if (patch[p->b] == 1 || patch[p->b] == 2) {
        int d = patch[p->b] == 1 ? v - 12 : v - 3;
        s[0] = d > 0 ? '+' : 0;
        put_num(s + (d > 0), d);
      } else {
        put_num(s, v);
      }
      break;
    case T_DLTIME:
      if (fxv[FX_DL_SYNC] > 32767) {
        const char *l = L_DLDIV[v];
        int i = 0;
        for (; l[i]; i++) {
          s[i] = l[i];
        }
        s[i] = 0;
      } else { /* 0.01 x 200^u s, in ms */
        int32_t ms = (int32_t)p8_exp2(m16(fxv[FX_DL_TIME], L2_200) + p8_log2(10));
        put_num(s, ms);
      }
      break;
    case T_G:
      if (p->a == G_SPREAD) {
        put_dec(s, v, 10);
      } else if (p->a == G_TUNE) {
        put_dec(s, v, 10);
      } else if (p->a == G_LEVEL || p->a == G_OCT) {
        s[0] = v > 0 ? '+' : 0;
        put_num(s + (v > 0), v);
      } else if (p->a == G_CHAN && v == 0) {
        s[0] = 'O', s[1] = 'M', s[2] = 'N', s[3] = 'I', s[4] = 0;
      } else {
        put_num(s, v);
      }
      break;
    default:
      put_num(s, v);
  }
}

/* ---------------------------------------------------------------- presets */
static void preset_label(int n, char *s) {
  s[0] = n < BANK_N ? 'A' : 'U';
  int k = n < BANK_N ? n : n - BANK_N;
  s[1] = (char)('0' + k / 10), s[2] = (char)('0' + k % 10), s[3] = 0;
}
static void load_preset(int n) {
  const uint8_t *p = BASIC_PATCH;
  const uint16_t *f = FX_DEFAULT;
  if (n < BANK_N) {
    p = P8_BANK[n], f = P8_BANK_FX[n];
  } else if (store.used[n - BANK_N]) {
    p = store.user[n - BANK_N], f = store.user_fx[n - BANK_N];
  }
  for (int i = 0; i < P8_PATCH_BYTES; i++) {
    patch[i] = p[i];
  }
  for (int k = 0; k < FX_N; k++) {
    fxv[k] = f[k];
  }
  preset = n, edited = 0;
  publish_patch(0), publish_fx();
}

#if P8_BENCH
/* ---------------------------------------------------------------- the bench (firmware.json "cflags":
 * -DP8_BENCH=1 -DP8_PROF=1, run by tools/bench.py): every factory patch with an 8-note chord (arpeggiator off), then
 * the heavy set-ups, over and over; one line each to the computer:
 *   R name notes mean peak K O F A X    (load in % x 10 of the real-time budget; sections in % x 10 too) */
#include "bench.h"
enum { B_FORCED = 5,
       B_N = BANK_N + B_FORCED };
static const char *const B_FORCED_NAME[B_FORCED] = {"idle", "A00-nofx", "A55-nofx", "A55-fx", "A55-uni8-fx"};
static void bench_step(void) {
  static const int CHORD[8] = {48, 52, 55, 59, 60, 64, 67, 71};
  static int s = -1, phase, notes;
  static uint32_t at;
  static char name[24];
  const uint32_t now = millis();
  const int forced = s >= BANK_N;
  if (s < 0) { /* a pass begins */
    bench_puts("BEGIN PRO8 " P8_PR_LABELS " X\n");
    bench_micro();
    store.g[G_ARPMODE] = 0, store.g[G_VOICES] = 8, store.g[G_UNI] = 8, store.g[G_POLYUNI] = 0, store.g[G_MONO] = 0;
    publish_settings();
    s = P8_BENCH == 2 ? BANK_N : 0, phase = 4, at = now; /* 2: the set-ups only */
  }
  if (phase == 4) { /* the header out before any sound */
    if (bench_r == bench_w && now - at >= 100u) {
      phase = 0;
    }
  } else if (phase == 0) { /* load the sound, play the chord */
    to_engine(0xB0, 120, 0);
    notes = 8;
    if (!forced) {
      load_preset(s);
      preset_label(s, name);
    } else {
      const int f = s - BANK_N;
      const char *n = B_FORCED_NAME[f];
      int i = 0;
      for (; n[i]; i++) {
        name[i] = n[i];
      }
      name[i] = 0;
      load_preset(f <= 1 ? 0 : 55);
      notes = f == 0 ? 0 : f == 4 ? 1
                                  : 8;
      fxv[FX_CH_ON] = fxv[FX_DL_ON] = fxv[FX_RV_ON] = f >= 3 ? 65535 : 0;
      patch[71] = f == 4; /* unison */
      publish_patch(0), publish_fx();
    }
    for (int i = 0; i < notes; i++) {
      to_engine(0x90, (uint8_t)CHORD[i], 100);
    }
    at = now, phase = 1;
  } else if (phase == 1 && now - at >= (forced ? (notes ? 1000u : 8000u) : 300u)) { /* settled: measure from here
                                                                                     * (idle: the last sound's tail gone) */
    cpu_take = 1;
    at = now, phase = 2;
  } else if (phase == 2 && now - at >= (forced ? 3000u : 700u) && !cpu_take && cpu_n) {
    bench_puts("R "), bench_puts(name), bench_puts(" "), bench_int(notes), bench_puts(" ");
    bench_int((int32_t)(cpu_sum / cpu_n)), bench_puts(" "), bench_int((int32_t)cpu_peak);
#if P8_PROF /* the sections (without it: the load alone, no timer reads in the engine) */
    const uint32_t budget = prof_frames * 544u;
    for (int k = 0; k < PR_N; k++) {
      bench_puts(" ");
      bench_int(budget ? (int32_t)((uint64_t)prof_sum[k] * 1000u / budget) : 0);
    }
#endif
    bench_puts("\n");
    to_engine(0xB0, 120, 0);
    at = now, phase = 3;
  } else if (phase == 3 && bench_r == bench_w && now - at >= 100u) {
    /* sent while quiet: an overloaded audio() leaves no time for USB */
    if (++s == B_N) {
      bench_puts("END\n");
      s = -1;
    }
    phase = 0;
  }
  {
    static int shown = -2;
    if (shown != s) {
      shown = s;
      char t[32] = "BENCH ";
      format_int(t + 6, s < 0 ? 0 : s + 1);
      rect(0, 100, SCREEN_W, 20, BLACK);
      text(10, 100, t, WHITE, FONT_SMALL);
    }
  }
  bench_pump();
}
#endif

/* ---------------------------------------------------------------- the screen */
#define DIM RGB(110, 110, 110)
#define DARK RGB(40, 40, 40)
#define HDR_BG RGB(25, 25, 32)
static int focus, saving = -1;
static uint32_t popup_until;
static char popup[24];
enum { D_HEADER = 1,
       D_TITLE = 2,
       D_FOCUS = 4,
       D_STATUS = 8,
       D_COLS = 0xF0,
       D_ALL = 0xFF };
static uint32_t dirty = D_ALL;

static int sec_page_index(int pg, int *count) {
  int idx = 0, n = 0;
  for (int i = 0; i < PAGE_N; i++) {
    if (PAGES[i].sec == PAGES[pg].sec) {
      if (i == pg) {
        idx = n;
      }
      n++;
    }
  }
  *count = n;
  return idx;
}
static void draw_header(void) {
  char s[24];
  rect(0, 0, SCREEN_W, 22, HDR_BG);
  preset_label(saving >= 0 ? saving : preset, s);
  text(6, 3, s, saving >= 0 ? RGB(255, 80, 80) : SEC_COLOR[PAGES[page].sec], FONT_SMALL);
  if (saving >= 0) {
    text(42, 3, "SAVE? PRESS SAVE", RGB(255, 80, 80), FONT_SMALL);
    return;
  }
  const uint8_t *nm = patch + P8_NAME;
  int i = 0;
  for (; i < 16 && nm[i] >= 32 && nm[i] < 127; i++) {
    s[i] = (char)nm[i];
  }
  s[i] = 0;
  if (preset >= BANK_N && !store.used[preset - BANK_N] && !edited) {
    s[0] = '-', s[1] = '-', s[2] = '-', s[3] = 0;
  }
  text(42, 3, s, WHITE, FONT_SMALL);
  if (edited) {
    text(SCREEN_W - 14, 3, "*", RGB(255, 80, 80), FONT_SMALL);
  }
}
static void draw_title(void) {
  const page_t *pg = &PAGES[page];
  int n, i = sec_page_index(page, &n);
  rect(0, 24, SCREEN_W, 34, BLACK);
  text(6, 25, pg->title, SEC_COLOR[pg->sec], FONT_BIG);
  for (int k = 0; k < n; k++) { /* the section's pages */
    rect(SCREEN_W - 8 - (n - k) * 9, 50, 6, 6, k == i ? SEC_COLOR[pg->sec] : DARK);
  }
}
static int is_env_page(void) { return page == 6 || page == 8; }
static void draw_focus(void) {
  const page_t *pg = &PAGES[page];
  uint16_t col = SEC_COLOR[pg->sec];
  rect(0, 60, SCREEN_W, 80, BLACK);
  if (popup_until && (int32_t)(millis() - popup_until) < 0) {
    text((SCREEN_W - text_width(popup, FONT_BIG)) / 2, 84, popup, WHITE, FONT_BIG);
    return;
  }
  if (is_env_page()) { /* the envelope's shape */
    int a = u16at(pg->p[0].a), d = u16at(pg->p[1].a), s = u16at(pg->p[2].a), r = u16at(pg->p[3].a);
    int x0 = 14, y0 = 132, h = 64, xa = x0 + 4 + a * 52 / 65535, xd = xa + 4 + d * 52 / 65535, ys = y0 - s * h / 65535;
    int xs = xd + 40, xr = xs + 4 + r * 52 / 65535;
    line(x0, y0, xa, y0 - h, col), line(xa, y0 - h, xd, ys, col), line(xd, ys, xs, ys, col), line(xs, ys, xr, y0, col);
    line(x0, y0 + 1, xr, y0 + 1, DARK);
    for (int k = 0; k < 4; k++) {
      int x = k == 0 ? xa : k == 1 ? xd
                        : k == 2   ? (xd + xs) / 2
                                   : xr;
      int y = k == 0 ? y0 - h : k == 3 ? y0
                                       : ys;
      rect(x - 2, y - 2, 5, 5, k == focus ? WHITE : col);
    }
    return;
  }
  const prm_t *p = &pg->p[focus];
  if (p->t == T_NONE) {
    return;
  }
  char s[16];
  pv_text(p, s);
  text((SCREEN_W - text_width(p->name, FONT_SMALL)) / 2, 64, p->name, DIM, FONT_SMALL);
  int font = text_width(s, FONT_BIG) <= SCREEN_W - 20 ? FONT_BIG : FONT_SMALL;
  text((SCREEN_W - text_width(s, font)) / 2, 84, s, WHITE, font);
  int lo, hi, v = pv_get(p);
  pv_range(p, &lo, &hi);
  int w = hi > lo ? (v - lo) * 200 / (hi - lo) : 0;
  rect(20, 124, 200, 6, DARK);
  if (p->t == T_PCB) {
    int c = 100, x = (v)*200 / 127;
    rect(20 + (x < c ? x : c), 124, x < c ? c - x : x - c + 1, 6, col);
  } else {
    rect(20, 124, w, 6, col);
  }
}
static void draw_status(void) {
  rect(0, 142, SCREEN_W, 16, BLACK);
  int x = 6;
#if !P8_PROF
  static const char *const VOICE_LABEL[] = {"POLY", "MONO"};
  char s[12];
  int arp_on = store.g[G_ARPMODE] > 0 || (store.g[G_ARPMODE] < 0 && patch[149]);
  x = text(x, 142, arp_on ? "ARP" : "arp", arp_on ? RGB(255, 100, 170) : DARK, FONT_SMALL) + 8;
  x = text(x, 142, patch[71] ? "UNI" : "uni", patch[71] ? RGB(255, 220, 70) : DARK, FONT_SMALL) + 8;
  x = text(x, 142, VOICE_LABEL[store.g[G_MONO]], DIM, FONT_SMALL) + 8;
  s[0] = 'O', s[1] = store.g[G_OCT] < 0 ? '-' : '+', s[2] = (char)('0' + (store.g[G_OCT] < 0 ? -store.g[G_OCT] : store.g[G_OCT])), s[3] = 0;
  x = text(x, 142, s, DIM, FONT_SMALL) + 8;
#endif
  { /* the mean / the worst block, over the last half second */
    char c[16];
    format_int(c, cpu_avg);
    int n = 0;
    while (c[n]) {
      n++;
    }
    c[n++] = '/';
    format_int(c + n, cpu_pk);
    while (c[n]) {
      n++;
    }
    c[n] = '%', c[n + 1] = 0;
    text(SCREEN_W - 6 - text_width(c, FONT_SMALL), 142, c, cpu_pk > 85 ? RGB(255, 80, 80) : DARK, FONT_SMALL);
  }
#if P8_PROF /* control, oscillators, VCF, VCA, FX: % of the time, in place of the labels */
  {
    static const char L[PR_N] = {'K', 'O', 'F', 'A', 'X'};
    char t[40];
    int n = 0;
    for (int k = 0; k < PR_N; k++) {
      t[n++] = L[k];
      format_int(t + n, prof_pc[k]);
      while (t[n]) {
        n++;
      }
      t[n++] = ' ';
    }
    t[n - 1] = 0;
    text(x, 142, t, DIM, FONT_SMALL);
  }
#endif
  (void)x;
}
static void draw_col(int k) {
  const prm_t *p = &PAGES[page].p[k];
  uint16_t col = SEC_COLOR[PAGES[page].sec];
  int x = k * 60;
  rect(x, 162, 60, 78, BLACK);
  if (p->t == T_NONE) {
    return;
  }
  char s[16];
  pv_text(p, s);
  text(x + (60 - text_width(p->name, FONT_SMALL)) / 2, 164, p->name, k == focus ? WHITE : DIM, FONT_SMALL);
  int font = text_width(s, FONT_BIG) <= 58 ? FONT_BIG : FONT_SMALL;
  text(x + (60 - text_width(s, font)) / 2, font == FONT_BIG ? 186 : 194, s, col, font);
  int lo, hi, v = pv_get(p);
  pv_range(p, &lo, &hi);
  rect(x + 6, 226, 48, 4, DARK);
  rect(x + 6, 226, hi > lo ? (v - lo) * 48 / (hi - lo) : 0, 4, col);
}
static void redraw(void) {
  static uint32_t last;
  if (!dirty || millis() - last < 30) {
    return;
  }
  last = millis();
  if (dirty & D_HEADER) {
    draw_header();
  }
  if (dirty & D_TITLE) {
    draw_title();
  }
  if (dirty & D_FOCUS) {
    draw_focus();
  }
  if (dirty & D_STATUS) {
    draw_status();
  }
  for (int k = 0; k < 4; k++) {
    if (dirty & (0x10u << k)) {
      draw_col(k);
    }
  }
  dirty = 0;
}
static void show_popup(const char *s) {
  int i = 0;
  for (; s[i] && i < 23; i++) {
    popup[i] = s[i];
  }
  popup[i] = 0;
  popup_until = millis() + 900;
  dirty |= D_FOCUS;
}
static void goto_page(int pg) {
  page = (pg + PAGE_N) % PAGE_N;
  focus = 0;
  dirty = D_ALL;
}

/* ---------------------------------------------------------------- settings in flash */
static uint32_t save_at; /* when to write the settings (0: nothing to write) */
static void settings_changed(void) {
  publish_settings();
  save_at = millis() + 3000;
  dirty |= D_STATUS | D_COLS;
}
static void store_save(void) {
  store.preset = (uint16_t)preset;
  settings_save(&store, sizeof store);
  save_at = 0;
}

/* ---------------------------------------------------------------- setup / loop */
void setup(void) {
  if (settings_load(&store, sizeof store) || store.magic != STORE_MAGIC) {
    for (uint32_t k = 0; k < sizeof store; k++) {
      ((uint8_t *)&store)[k] = 0;
    }
    store.magic = STORE_MAGIC;
    for (int k = 0; k < G_N; k++) {
      store.g[k] = G_DEF[k];
    }
  }
  for (int k = 0; k < G_N; k++) {
    if (store.g[k] < G_MIN[k] || store.g[k] > G_MAX[k]) {
      store.g[k] = G_DEF[k];
    }
  }
  p8_init(millis() * 2654435761u + 1);
  p8fx_init();
  publish_settings();
  load_preset(store.preset < PRESET_N ? store.preset : 0);
#if FOMA_MIDI_CLOCK
  clock_send(0);
#endif
  clear(BLACK);
  line(0, 158, SCREEN_W, 158, DARK);
  goto_page(0);
}

/* detents turned this pass -> steps: a slow turn is 1 a detent, a fast spin more */
static int accel(int e, int32_t detents, int span) {
  static uint32_t last[ENC_COUNT];
  uint32_t now = millis(), dt = now - last[e];
  if (!detents) {
    return 0;
  }
  last[e] = now;
  if (span <= 12) {
    return detents;
  }
  return detents * (dt < 25 ? (span > 200 ? 10 : 4) : dt < 60 ? 2
                                                              : 1);
}

static void set_hold(int on) {
  static int hold;
  if (on != hold) {
    hold = on;
    to_engine(0xB0, 64, on ? 127 : 0);
  }
}

static void handle_midi(void) {
  uint8_t st, d1, d2;
  while (midi_read(&st, &d1, &d2)) {
    if (st >= 0xF0) {
      continue;
    }
    if (store.g[G_CHAN] && (st & 0x0F) != store.g[G_CHAN] - 1) {
      continue;
    }
    uint8_t t = st & 0xF0;
    if (t == 0xC0) { /* program change: A00..A99, then U00.. */
      if (d1 < PRESET_N) {
        load_preset(d1);
        dirty = D_ALL;
      }
      continue;
    }
    if (t == 0xB0 && panel_cc(d1, d2)) { /* the PRO-800 MIDI map moves the patch like its panel */
      edited = 1;
      publish_patch(1);
      dirty |= D_COLS | D_FOCUS | D_HEADER | D_STATUS;
      continue;
    }
    if (t == 0x80 || t == 0x90 || t == 0xA0 || t == 0xB0 || t == 0xD0 || t == 0xE0) {
      to_engine(t, d1, d2);
    }
  }
}

void loop(void) {
#if P8_BENCH
  bench_step();
  return;
#endif
  static uint8_t held[KEY_COUNT];
  /* keys */
  for (int k = 0; k < KEY_COUNT; k++) {
    if (key_pressed(k)) {
      int n = KEY_FIRST_NOTE + k + 12 * store.g[G_OCT];
      n = n < 0 ? 0 : n > 127 ? 127
                              : n;
      held[k] = (uint8_t)n;
      to_engine(0x90, held[k], (uint8_t)store.g[G_VEL]);
      midi_send(0x90 | (store.g[G_CHAN] ? store.g[G_CHAN] - 1 : 0), held[k], (uint8_t)store.g[G_VEL]);
    }
    if (key_released(k)) {
      to_engine(0x80, held[k], 0);
      midi_send(0x80 | (store.g[G_CHAN] ? store.g[G_CHAN] - 1 : 0), held[k], 0);
    }
  }
  handle_midi();

  /* sections */
  static const struct {
    uint8_t btn, sec;
  } SEC_BTN[] = {{BTN_HOME, SEC_HOME}, {BTN_SEL, SEC_OSC}, {BTN_EDIT, SEC_FILTER}, {BTN_ENV, SEC_AMP}, {BTN_LFO, SEC_LFO}, {BTN_GLO, SEC_VOICE}, {BTN_FX, SEC_FX}, {BTN_ARP, SEC_ARP}};
  for (unsigned b = 0; b < sizeof SEC_BTN / sizeof SEC_BTN[0]; b++) {
    if (button_pressed(SEC_BTN[b].btn)) {
      if (saving >= 0) {
        saving = -1, dirty |= D_HEADER;
      }
      int s = SEC_BTN[b].sec, next = -1;
      if (PAGES[page].sec == s) { /* again: the section's next page */
        for (int i = 1; i < PAGE_N && next < 0; i++) {
          if (PAGES[(page + i) % PAGE_N].sec == s) {
            next = (page + i) % PAGE_N;
          }
        }
      } else {
        for (int i = 0; i < PAGE_N && next < 0; i++) {
          if (PAGES[i].sec == s) {
            next = i;
          }
        }
      }
      goto_page(next);
    }
  }
  int d = encoder(ENC_SELECT);
  if (d) {
    goto_page(page + (d > 0 ? 1 : -1));
  }

  /* the four knobs */
  for (int k = 0; k < 4; k++) {
    const prm_t *p = &PAGES[page].p[k];
    int32_t det = encoder(ENC_KNOB1 + k);
    if (!det || p->t == T_NONE) {
      continue;
    }
    int lo, hi;
    pv_range(p, &lo, &hi);
    int v = pv_get(p), nv = v + accel(ENC_KNOB1 + k, det, hi - lo);
    nv = nv < lo ? lo : nv > hi ? hi
                                : nv;
    if (focus != k) {
      focus = k, dirty |= D_FOCUS | D_COLS;
    }
    if (nv != v) {
      pv_set(p, nv);
      dirty |= (0x10u << k) | D_FOCUS | (edited ? D_HEADER : 0) | D_STATUS;
      if (p->t == T_FXSW || p->t == T_FREQ || p->t == T_PS) {
        dirty |= D_COLS; /* a switch can change how its neighbours read */
      }
    }
  }

  /* presets */
  d = encoder(ENC_PRESETS);
  if (d) {
    if (saving >= 0) {
      saving = BANK_N + ((saving - BANK_N + d) % USER_N + USER_N) % USER_N;
    } else {
      load_preset((preset + d % PRESET_N + PRESET_N) % PRESET_N);
      save_at = millis() + 3000;
    }
    dirty = D_ALL;
  }
  if (button_pressed(BTN_SAVE)) {
    if (saving < 0) {
      saving = preset >= BANK_N ? preset : BANK_N;
      if (preset < BANK_N) { /* the first free user slot */
        for (int i = 0; i < USER_N; i++) {
          if (!store.used[i]) {
            saving = BANK_N + i;
            break;
          }
        }
      }
    } else {
      int u = saving - BANK_N;
      for (int i = 0; i < P8_PATCH_BYTES; i++) {
        store.user[u][i] = patch[i];
      }
      for (int k = 0; k < FX_N; k++) {
        store.user_fx[u][k] = fxv[k];
      }
      store.used[u] = 1;
      preset = saving, edited = 0, saving = -1;
      store_save(); /* stops the sound for a moment */
      show_popup("SAVED");
    }
    dirty |= D_HEADER;
  }

  /* tempo */
  d = encoder(ENC_ALGORITHM);
  if (d) {
    int b = store.g[G_BPM] + accel(ENC_ALGORITHM, d, 280);
    store.g[G_BPM] = (int16_t)(b < 20 ? 20 : b > 300 ? 300
                                                     : b);
    settings_changed();
    char s[16] = "BPM ";
    format_int(s + 4, store.g[G_BPM]);
    show_popup(s);
  }
#if FOMA_MIDI_CLOCK
  if (store.g[G_CLOCK]) {
    ext_bpm100 = clock_bpm();
  }
#endif

  /* performance buttons */
  if (button_pressed(BTN_PLAY)) { /* arpeggiator on / off */
    static int16_t last_mode = 1;
    int on = store.g[G_ARPMODE] > 0 || (store.g[G_ARPMODE] < 0 && patch[149]);
    if (on) {
      if (store.g[G_ARPMODE] > 0) {
        last_mode = store.g[G_ARPMODE];
      }
      store.g[G_ARPMODE] = 0;
    } else {
      store.g[G_ARPMODE] = last_mode;
    }
    settings_changed();
    show_popup(store.g[G_ARPMODE] ? "ARP ON" : "ARP OFF");
  }
  static int hold;
  if (button_pressed(BTN_REC)) {
    hold = !hold;
    set_hold(hold);
    show_popup(hold ? "HOLD ON" : "HOLD OFF");
  }
  if (button_pressed(BTN_SEQ)) {
    patch[71] = !patch[71];
    unison_pattern_fix();
    patch_changed(71);
    show_popup(patch[71] ? "UNISON ON" : "UNISON OFF");
    dirty |= D_COLS | D_HEADER | D_STATUS;
  }
  int oct = store.g[G_OCT] + button_pressed(BTN_OCT_UP) - button_pressed(BTN_OCT_DOWN);
  if (oct != store.g[G_OCT] && oct >= -2 && oct <= 2) {
    store.g[G_OCT] = (int16_t)oct;
    settings_changed();
  }

  /* lights */
  int arp_on = store.g[G_ARPMODE] > 0 || (store.g[G_ARPMODE] < 0 && patch[149]);
  led_button(BTN_PLAY, arp_on);
  led_button(BTN_REC, hold);
  led_button(BTN_SEQ, patch[71] != 0);
  led_button(BTN_SAVE, saving >= 0 ? (millis() >> 8) & 1 : edited);
  led_button(BTN_OCT_DOWN, store.g[G_OCT] < 0);
  led_button(BTN_OCT_UP, store.g[G_OCT] > 0);
  static const uint8_t SEC_LED[] = {BTN_HOME, BTN_SEL, BTN_EDIT, BTN_ENV, BTN_LFO, BTN_GLO, BTN_FX, BTN_ARP};
  for (int s = 0; s < SEC_N; s++) {
    led_button(SEC_LED[s], PAGES[page].sec == s);
  }
  for (int k = 0; k < KEY_COUNT; k++) {
    led_key(k, key_held(k));
  }
  if (popup_until && (int32_t)(millis() - popup_until) >= 0) {
    popup_until = 0;
    dirty |= D_FOCUS;
  }
  static uint32_t status_at;
  if (millis() - status_at > 500 && cpu_n && !cpu_take) { /* the CPU load */
    status_at = millis();
    cpu_avg = (int)(cpu_sum / cpu_n / 10), cpu_pk = (int)(cpu_peak / 10);
#if P8_PROF
    const uint32_t budget = prof_frames * 544u; /* ticks() per frame: 24 MHz / 44.1 kHz */
    for (int k = 0; k < PR_N; k++) {
      prof_pc[k] = budget ? (int)((uint64_t)prof_sum[k] * 100u / budget) : 0;
    }
#endif
    cpu_take = 1;
    dirty |= D_STATUS;
  }
  redraw();

  if (save_at && (int32_t)(millis() - save_at) >= 0 && !p8_voice_bits()) { /* saving stalls the sound: when quiet */
    store_save();
  }
}
