/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: the PRO-800 behavioural engine of PRO8 (dsp/p800_engine.cpp, (C) 2026 mtzvfilm,
 * https://github.com/mtzvfilm/PRO8), ported to fixed point for a chip without an FPU. The structure, the laws and
 * the constants are PRO8's (the tables come from tools/gen_pro8.py); what differs, and why:
 *   - it runs at 44.1 kHz without PRO8's 2x oversampling and its decimation FIR (no CPU for it)
 *   - pitch, filter coefficients and envelopes are computed every P8_CR samples (PRO8: every sample, mostly
 *     memoized); the oscillators, poly-mod, filter, VCA and its CV slews run every sample
 *   - 8 voices (PRO8: up to 64), no worker threads; the per-voice traits are the measured eight
 *   - VOICE_NOISE and CIRCUIT_NOISE come from one generator (their rms sum); the 41 kHz output biquad is gone
 *     (above the FM-1's Nyquist), the 17 kHz output one-pole stays */
#include "p800_engine.h"
#include "p800_math.h"
#include "p800_fx.h"
#include "fm1.h" /* sine() */

#define STEAL_N 221 /* 5 ms fade of a stolen voice, samples */
#define HELD_MAX 32
#define PC(i) (E.P.c[i] >> 8) /* a continuous field 0..65535 */

/* ---------------------------------------------------------------- envelopes */
enum { E_IDLE,
       E_ATTACK,
       E_DECAY,
       E_SUSTAIN,
       E_RELEASE };
typedef struct {
  uint8_t st;
  int32_t lv, start, under; /* Q30; under < 0: EXP_FALL_UNDER */
} env_t;
typedef struct {
  int32_t ainc, ac, dinc, dc, rinc, rc, sus; /* per control tick: linear steps, exponential coefficients (Q30) */
  uint8_t exp;
} envc_t;

static void env_gate_on(env_t *e, int from_zero) {
  if (from_zero || e->lv <= 0) {
    e->lv = e->start;
  }
  e->st = E_ATTACK;
}
static void env_gate_off(env_t *e) {
  if (e->st != E_IDLE) {
    e->st = E_RELEASE;
  }
}
static int32_t env_tick(env_t *e, const envc_t *c) {
  int32_t S = c->sus, un = e->under < 0 ? EXP_FALL_UND : e->under;
  switch (e->st) {
    case E_IDLE:
      e->lv = 0;
      break;
    case E_ATTACK:
      e->lv += c->exp ? m30(EXP_ATT_TGT - e->lv, c->ac) : c->ainc;
      if (e->lv >= ONE30) {
        e->lv = ONE30, e->st = E_DECAY;
      }
      break;
    case E_DECAY:
      if (c->exp) {
        int32_t tg = S - m30(un, ONE30 - S);
        e->lv += m30(tg - e->lv, c->dc);
        if (e->lv <= S + ENV_EPS) {
          e->lv = S, e->st = E_SUSTAIN;
        }
      } else {
        e->lv -= c->dinc;
        if (e->lv <= S) {
          e->lv = S, e->st = E_SUSTAIN;
        }
      }
      break;
    case E_SUSTAIN:
      e->lv = S;
      break;
    case E_RELEASE:
      if (c->exp) {
        e->lv += m30(-un - e->lv, c->rc);
        if (e->lv <= ENV_EPS) {
          e->lv = 0, e->st = E_IDLE;
        }
      } else {
        e->lv -= c->rinc;
        if (e->lv <= 0) {
          e->lv = 0, e->st = E_IDLE;
        }
      }
      break;
  }
  return e->lv;
}

/* ---------------------------------------------------------------- voices */
typedef struct {
  int note, vel;
  uint8_t gate, cv_ok;
  uint32_t age;
  int32_t pitch, pitch_target, glide_rate; /* cents Q8 (MIDI note x 25600); rate per control tick */
  uint32_t aph, bph;                       /* oscillator phases */
  int32_t a_pre;                           /* > 0: osc A before its start after a sync reset (phase -a_pre) */
  env_t aenv, fenv;
  uint32_t t_on; /* samples since note on (mod delay) */
  int32_t s[5], sfb, spost;
  int32_t steal; /* > 0: samples left of the fade before a stolen voice restarts */
  int pend_note, pend_vel, uslot, pend_uslot;
  int32_t interval, pend_iv; /* cents Q8 */
  int32_t rja, rjb, rjf;     /* VINTAGE > 50 %: per-note detune (cents Q8), cutoff (log2 Q16) */
  uint32_t rs;               /* own noise generator */
  int32_t nz, a_prev;
  int32_t vca_sm, cv_amp, cv_as; /* Q30 */
  int32_t cv_a, cv_b;            /* cents Q8 */
  int32_t cv_f, cv_fs;           /* octaves Q16 */
  int32_t mx_a, mx_b;
  int32_t drift_a, drift_b; /* cents Q24 */
  int32_t rbp, rlp, ring_b; /* VCA CV ring, Q30 */
  /* this control tick */
  int32_t lia; /* log2 of osc A's phase step (before poly-mod) */
  uint32_t inc_a, inc_b, da, db;
  uint32_t ra, rb;               /* triangle trough */
  int32_t ka1, ka2, kb1, kb2;    /* triangle slopes, Q28 */
  int32_t oct;                   /* filter CV, octaves Q16 */
  int32_t Gl, H1, G, ain, Gq, A; /* filter coefficients, Q28 */
  int32_t G2, G3, K;
  int32_t vmul; /* VCA: velocity, aftertouch, bend, Q28 */
} voice_t;

typedef struct {
  envc_t amp, fil;
  int32_t md, md_rinv;
  int32_t fca, fcb;
  uint32_t pwa, pwb;
  int32_t vol_a, vol_b, noise_amp;
  int32_t lu, lwk_wlu;
  int32_t k0, fenv_oct, glide_T, pm_env_c;
  int32_t pma_amt, pmf_amt, pm_wst, pm_wsq;
  uint32_t lfo_inc, vib_inc;
  int32_t vib_amt_c;
} derived_t;

static struct {
  p8_patch P, Pt; /* current (gliding) and target patch */
  uint8_t glide_p, has_patch;
  derived_t D;
  int32_t last_pitch;
  voice_t V[P8_NV];
  uint8_t mask;
  int32_t u_vint, u_vx, u_spread, u_tune;
  int nvoices, uni_n;
  uint8_t poly_uni, mono, sustain_pedal;
  int rr;
  uint32_t clock, rng;
  uint32_t lfo_ph, vib_ph;
  int32_t lfo_rand, lfo_noise, lfo_pw_sm; /* Q15 */
  int32_t bend, wheel, pressure;          /* -8192..8191, 0..127, 0..127 */
  int32_t hp_x, hp_y, lp1_x, lp1_y;
  uint8_t keys[128];
  int8_t uni_held[HELD_MAX][2], mono_held[HELD_MAX][2];
  int n_uni, n_mono;
  /* arpeggiator */
  int arp_mode, arp_held[HELD_MAX], n_arp, arp_pos, arp_note, arp_vel;
  int32_t arp_t, arp_off_t; /* Q2 samples */
  int arp_ui_mode, arp_oct, arp_div;
  long arp_stepno;
  uint32_t bpm100;
  uint8_t lfo_sync;
  int lfo_div;
  uint32_t ticks;
  /* this control tick */
  int32_t sh_lfo, sh_vib, sh_lamt, sh_lpp;
} E;

static inline uint32_t rnd32(uint32_t *s) { /* xorshift32 */
  uint32_t x = *s;
  x ^= x << 13, x ^= x >> 17, x ^= x << 5;
  return *s = x;
}
static inline int32_t uni15(void) { return (int32_t)rnd32(&E.rng) >> 16; }       /* -1..1, Q15 */
static inline int32_t vrnd22(voice_t *v) { return (int32_t)rnd32(&v->rs) >> 9; } /* -1..1, Q22 */
static int32_t gauss16(void) {                                                   /* ~N(0, 1), Q16: four uniforms */
  int32_t s = 0;
  for (int k = 0; k < 4; k++) {
    s += (int32_t)rnd32(&E.rng) >> 15;
  }
  return m16(s, 56756); /* / sqrt(4/3) */
}

/* ---------------------------------------------------------------- patch-derived values (PRO8's memos) */
static int32_t freq_cents(int mode, int32_t v) { /* knob -> cents Q8: 0 Free, 1 Semi, 2 Oct, 3 FiHD -> Free */
  if (mode == 1) {
    int32_t s = (v * 24 + 32768) >> 16;
    return ((s > 24 ? 24 : s) - 12) * 25600;
  }
  if (mode == 2) {
    static const int32_t Z[7] = {-3600, -2400, -1200, 0, 1200, 2400, 3600};
    int32_t z = (v * 7) >> 16;
    return Z[z > 6 ? 6 : z] * 256;
  }
  return INTERP(FREE_CENTS_P, v);
}
static int32_t cutoff_l2(int32_t v) {      /* cutoff_hz_tab(v, GB_FC_RAW) as log2 Hz, Q16 */
  int32_t m = v * 127 + ((v * 127) >> 16); /* MIDI, Q16 */
  if (m <= 16 << 16) {
    return L2_GB_KNOB0 + m16(m >> 4, GB_FC_L2[0] - L2_GB_KNOB0);
  }
  if (m >= 120 << 16) {
    return INTERP(CUTOFF_L2_P, v) + GB_FC_L2[13] - INTERP(CUTOFF_L2_P, 61922);
  }
  int i = (m - (16 << 16)) >> 19;
  i = i > 12 ? 12 : i;
  int32_t f = (m - ((16 + 8 * i) << 16)) >> 3;
  return GB_FC_L2[i] + m16(f, GB_FC_L2[i + 1] - GB_FC_L2[i]);
}
static int32_t warp_l2(const int32_t *t, int32_t x) { /* WARP_T / UNWARP_T at log2 Hz x */
  if (x <= 0) {
    return x;
  }
  int32_t p = x >> 4;
  return p >= 384 << 8 ? t[384] + (t == UNWARP_T ? x - (24 << 16) : 0) : lerp_t(t, p);
}
static void env_coefs(envc_t *c, int32_t a, int32_t d, int32_t r, int speed, int32_t l2t) {
  int32_t la = (speed ? INTERP(ATT_SLOW_P, a) : INTERP(ATT_FAST_P, a)) + l2t;
  int32_t ld = (speed ? INTERP(DEC_SLOW_P, d) : INTERP(DEC_FAST_P, d)) + l2t;
  int32_t lr = (speed ? INTERP(REL_SLOW_P, r) : INTERP(REL_FAST_P, r)) + l2t;
  c->ainc = (int32_t)p8_exp2(L2_DT_CR - la + (30 << 16));
  c->dinc = (int32_t)p8_exp2(L2_DT_CR - ld + (30 << 16));
  c->rinc = (int32_t)p8_exp2(L2_DT_CR - lr + (30 << 16));
  c->ac = p8_opc(L2_DT_CR - L2_EXP_ATT_TAU - la);
  c->dc = p8_opc(L2_DT_CR - L2_EXP_FALL_TAU - ld);
  c->rc = p8_opc(L2_DT_CR - L2_EXP_FALL_TAU - lr);
}
static uint32_t lfo_inc(void) {
  static const uint16_t LFO_TICKS[11] = {384, 192, 96, 48, 24, 18, 12, 8, 6, 4, 3}; /* LFO_BEATS x 24 */
  if (E.lfo_sync) {
    return (uint32_t)(((uint64_t)E.bpm100 * LFO_SYNC_K) >> 16) / LFO_TICKS[E.lfo_div];
  }
  int32_t l = E.P.s[S_LFO_RANGE] ? INTERP(LFO_FAST_P, E.P.c[C_LFO_FREQ] >> 8) : INTERP(LFO_SLOW_P, E.P.c[C_LFO_FREQ] >> 8);
  return p8_exp2(l + (32 << 16) - L2_SR);
}
static void derive(void) {
  const p8_patch P = E.P;
  derived_t *D = &E.D;
  env_coefs(&D->amp, PC(C_AE_A), PC(C_AE_D), PC(C_AE_R), P.s[S_AE_SPEED], 0);
  D->amp.sus = INTERP(SUSTAIN_P, PC(C_AE_S));
  D->amp.exp = P.s[S_AE_SHAPE];
  env_coefs(&D->fil, PC(C_FE_A), PC(C_FE_D), PC(C_FE_R), P.s[S_FE_SPEED], L2_FENV_T); /* filter env 7 % longer */
  D->fil.sus = (PC(C_FE_S) << 14) + (PC(C_FE_S) >> 2);                                /* linear (A-05 pitch check) */
  D->fil.exp = P.s[S_FE_SHAPE];
  D->md = INTERP(MOD_DELAY_P, PC(C_MOD_DELAY));
  int32_t ramp = (D->md * 28180) >> 16; /* 0.43 md */
  D->md_rinv = ramp > 0 ? (int32_t)(0x7FFFFFFFu / (uint32_t)ramp) : 0;
  D->fca = freq_cents(P.s[S_FREQMODE_A], PC(C_FREQ_A));
  D->fcb = freq_cents(P.s[S_FREQMODE_B], PC(C_FREQ_B));
  int32_t fb = PC(C_FINE_B) - 32768;
  D->fcb += fb > 0 ? fb * 6528 / 32767 : fb * 5632 / 32768; /* +25.5 / -22 cents */
  D->pwa = (uint32_t)(ONE30 - INTERP(PW_HIGH_P, PC(C_PW_A))) << 2;
  D->pwb = (uint32_t)(ONE30 - INTERP(PW_HIGH_P, PC(C_PW_B))) << 2;
  D->vol_a = PC(C_VOL_A) > 5240 ? (PC(C_VOL_A) - 5240) * 4452 : 0; /* mixer: linear, dead zone up to 5240, Q28 */
  D->vol_b = PC(C_VOL_B) > 5240 ? (PC(C_VOL_B) - 5240) * 4452 : 0;
  D->noise_amp = PC(C_NOISE) ? m30(NOISE_AMP_Q28, (int32_t)p8_exp2(INTERP(NOISE_L2_P, PC(C_NOISE)) + (30 << 16))) : 0;
  int32_t lwk = L2_WC_SCALE + cutoff_l2(PC(C_CUTOFF));
  D->lu = warp_l2(UNWARP_T, lwk);
  D->lwk_wlu = lwk - warp_l2(WARP_T, D->lu);
  D->k0 = INTERP(GB_RES_K_P, PC(C_RES));
  D->fenv_oct = ((PC(C_FENV_AMT) - 32768) * 2826) >> 7; /* (amt - 32768) / 4096 x 1.38 octaves */
  D->glide_T = INTERP(GLIDE_P, PC(C_GLIDE));
  D->pm_env_c = ((PC(C_PM_ENV) - 32768) * 47710) >> 10; /* (pm_env - 32768) / 1000 x 182 cents */
  D->pma_amt = INTERP(PM_FREQ_AMT_P, PC(C_PM_OSCB));
  D->pmf_amt = PC(C_PM_OSCB) ? (int32_t)p8_exp2(m16(p8_log2((uint32_t)PC(C_PM_OSCB)) - p8_log2(65535), 81920) + (16 << 16)) : 0; /* ^1.25 */
  {                                                                                                                              /* poly-mod source: the selected B waves averaged, saw / tri weighted 1.5, pulse 1.0 */
    int32_t n2 = 3 * P.s[S_SAW_B] + 3 * P.s[S_TRI_B] + 2 * P.s[S_SQR_B];                                                         /* 2 n */
    D->pm_wst = n2 ? (3 * P.s[S_SAW_B] * 65536 + 3 * P.s[S_TRI_B] * PM_TRI_Q16) / n2 : 0;
    D->pm_wsq = n2 && P.s[S_SQR_B] ? 2 * 65536 / n2 : 0;
  }
  D->lfo_inc = lfo_inc();
  D->vib_inc = p8_exp2(INTERP(VIB_P, PC(C_VIB_SPEED)) + (32 << 16) - L2_SR);
  D->vib_amt_c = (int32_t)(((int64_t)PC(C_VIB_AMT) * 179203) >> 16); /* 700 cents x amount, Q8 */
}

/* ---------------------------------------------------------------- notes (PRO8 Engine) */
static int pool(void) { return E.poly_uni && E.P.s[S_UNISON] ? P8_NV : E.nvoices; }
static int on(int i) { return i < pool() && (E.mask >> i & 1); }
static void release(voice_t *v) {
  v->gate = 0, v->pend_note = -1;
  env_gate_off(&v->aenv), env_gate_off(&v->fenv);
}

static void start_voice(int i, int note, int vel, int32_t interval, int from_zero) {
  voice_t *v = &E.V[i];
  v->steal = 0, v->pend_note = -1, v->pend_uslot = -1;
  int32_t target = note * 25600 + interval;
  int had = v->note >= 0;
  if (!had && E.last_pitch >= 0) { /* a voice that never played glides from the last note played */
    v->pitch = E.last_pitch, had = 1;
  }
  if (v->aenv.st == E_IDLE && !v->gate) { /* the 3340s run all the time */
    v->aph = rnd32(&E.rng), v->bph = rnd32(&E.rng), v->a_pre = 0;
    v->cv_ok = 0;
  }
  v->note = note, v->vel = vel, v->gate = 1, v->age = ++E.clock, v->interval = interval, v->t_on = 0;
  if (E.u_vx > 0) {
    v->rja = (int32_t)(((int64_t)E.u_vx * 768 * gauss16()) >> 32); /* 3 cents sigma, Q8 */
    v->rjb = (int32_t)(((int64_t)E.u_vx * 768 * gauss16()) >> 32);
    v->rjf = (int32_t)(((int64_t)E.u_vx * 2836 * gauss16()) >> 32); /* exp(0.03 g): 0.0433 g octaves, Q16 */
  } else {
    v->rja = v->rjb = v->rjf = 0;
  }
  v->pitch_target = target, E.last_pitch = target;
  int32_t T = E.D.glide_T;
  if (!had || T <= 0) {
    v->pitch = target, v->glide_rate = 0;
  } else if (E.P.s[S_GLIDE_MODE] == 0) {
    int32_t d = absi(target - v->pitch);
    v->glide_rate = (int32_t)((uint32_t)d * P8_CR / (uint32_t)T);
    if (!v->glide_rate && d) {
      v->glide_rate = 1;
    }
  } else {
    v->glide_rate = 1200 * 256 * P8_CR / T;
  }
  env_gate_on(&v->aenv, from_zero), env_gate_on(&v->fenv, from_zero);
}

static void held_remove(int8_t h[][2], int *n, int note) {
  int j = 0;
  for (int k = 0; k < *n; k++) {
    if (h[k][0] != note) {
      h[j][0] = h[k][0], h[j][1] = h[k][1], j++;
    }
  }
  *n = j;
}
static void held_push(int8_t h[][2], int *n, int note, int vel) {
  held_remove(h, n, note);
  if (*n == HELD_MAX) {
    held_remove(h, n, h[0][0]);
  }
  h[*n][0] = (int8_t)note, h[*n][1] = (int8_t)vel, (*n)++;
}

static int alloc_voice(int oldest) { /* a free voice (round robin), else steal the oldest (or newest) held one */
  const int N = pool();
  for (int k = 1; k <= N; k++) {
    int i = (E.rr + k) % N;
    if (on(i) && !E.V[i].gate) {
      E.rr = i;
      return i;
    }
  }
  int pick = -1;
  uint32_t best = oldest ? 0xFFFFFFFFu : 0;
  for (int i = 0; i < N; i++) {
    if (on(i) && E.V[i].gate && (oldest ? E.V[i].age < best : E.V[i].age >= best)) {
      best = E.V[i].age, pick = i;
    }
  }
  return pick;
}

static void steal(voice_t *v, int n, int vel, int32_t iv, int uslot) {
  v->steal = STEAL_N, v->pend_note = n, v->pend_vel = vel, v->pend_iv = iv, v->pend_uslot = uslot;
  v->gate = 1, v->note = n, v->age = ++E.clock;
}

static void uni_play(int n, int vel) { /* all enabled voices play the note: slot 0 = root, slot j = pattern[j-1] */
  int j = 0;
  for (int i = 0; i < P8_NV; i++) {
    if (!on(i)) {
      continue;
    }
    int iv = j >= E.uni_n ? 0xFF : j == 0 ? 0
                                          : E.P.unison_pattern[j - 1];
    j++;
    if (iv == 0xFF) {
      release(&E.V[i]);
      continue;
    }
    E.V[i].uslot = i;
    start_voice(i, n, vel, iv * 25600, 0);
  }
}

static void note_on_poly(int n, int vel) {
  if (E.P.s[S_UNISON] && E.poly_uni) { /* POLY UNISON: every note gets its own stack */
    for (int i = 0; i < P8_NV; i++) {
      if (E.V[i].gate && (E.V[i].note == n || E.V[i].pend_note == n)) {
        release(&E.V[i]);
      }
    }
    for (int k = 0; k < E.uni_n; k++) {
      int iv = k == 0 ? 0 : E.P.unison_pattern[k - 1];
      if (iv == 0xFF) {
        continue;
      }
      int i = alloc_voice(1);
      if (i < 0) {
        break;
      }
      voice_t *v = &E.V[i];
      if (v->gate) {
        steal(v, n, vel, iv * 25600, k);
      } else {
        E.rr = i, v->uslot = k;
        start_voice(i, n, vel, iv * 25600, 0);
      }
    }
    return;
  }
  /* the same note goes back to the voice that played it (held or releasing): it retriggers from its level */
  int pick = -1;
  for (int i = 0; i < P8_NV; i++) {
    if (on(i) && E.V[i].note == n && E.V[i].steal <= 0 && E.V[i].pend_note < 0) {
      pick = i;
      break;
    }
  }
  if (pick >= 0) {
    start_voice(pick, n, vel, 0, 0);
    return;
  }
  for (int k = 1; k <= E.nvoices; k++) { /* round robin over voices that are not held */
    int i = (E.rr + k) % E.nvoices;
    if (on(i) && !E.V[i].gate) {
      pick = i;
      break;
    }
  }
  if (pick >= 0) {
    E.rr = pick, E.V[pick].uslot = -1;
    start_voice(pick, n, vel, 0, 0);
    return;
  }
  uint32_t best = 0; /* steal the newest held note */
  for (int i = 0; i < P8_NV; i++) {
    if (on(i) && E.V[i].gate && E.V[i].age >= best) {
      best = E.V[i].age, pick = i;
    }
  }
  if (pick >= 0) {
    steal(&E.V[pick], n, vel, 0, -1);
  }
}

static void release_note(int k) {
  for (int i = 0; i < P8_NV; i++) {
    if (E.V[i].gate && (E.V[i].note == k || E.V[i].pend_note == k)) {
      release(&E.V[i]);
    }
  }
}

/* arpeggiator: 1 up, 2 down, 3 up/down, 4 up then down, 5 random, 6 as played */
static const uint8_t ARP_TICKS[10] = {48, 24, 18, 12, 12, 8, 6, 6, 4, 3}; /* ARP_BEATS x 24 */
static const uint8_t ARP_SWING[10] = {0, 0, 0, 0, 1, 0, 0, 1, 0, 0};
static int32_t arp_step_len(void) { /* Q2 samples */
  uint32_t t = ARP_TICKS[E.arp_div];
  if (ARP_SWING[E.arp_div]) {
    t = E.arp_stepno % 2 == 0 ? t * 4 / 3 : t * 2 / 3; /* swing 2:1 within each pair */
  }
  return (int32_t)(t * (uint32_t)ARP_LEN_K / (E.bpm100 ? E.bpm100 : 12000));
}
static void arp_step(void) {
  if (E.arp_note >= 0) {
    int n = E.arp_note;
    E.arp_note = -1;
    release_note(n);
  }
  if (!E.n_arp) {
    return;
  }
  int base[HELD_MAX], nb = E.n_arp;
  for (int k = 0; k < nb; k++) {
    base[k] = E.arp_held[k];
  }
  if (E.arp_mode != 6) {
    for (int a = 1; a < nb; a++) { /* sort */
      for (int b = a; b > 0 && base[b - 1] > base[b]; b--) {
        int t = base[b];
        base[b] = base[b - 1], base[b - 1] = t;
      }
    }
  }
  int order[HELD_MAX * 3], N = 0;
  for (int o = 0; o < E.arp_oct; o++) {
    for (int k = 0; k < nb; k++) {
      if (base[k] + 12 * o <= 127) {
        order[N++] = base[k] + 12 * o;
      }
    }
  }
  if (!N) {
    return;
  }
  int idx;
  if (E.arp_mode == 2) {
    idx = N - 1 - E.arp_pos % N;
  } else if (E.arp_mode == 3) { /* up/down, ends once */
    int L = 2 * N - 2 < 1 ? 1 : 2 * N - 2, k = E.arp_pos % L;
    idx = k < N ? k : L - k;
  } else if (E.arp_mode == 4) { /* up then down, ends twice */
    int L = 2 * N, k = E.arp_pos % L;
    idx = k < N ? k : L - 1 - k;
  } else if (E.arp_mode == 5) {
    idx = (int)(rnd32(&E.rng) % (uint32_t)N);
  } else {
    idx = E.arp_pos % N;
  }
  E.arp_pos++, E.arp_stepno++, E.arp_note = order[idx];
  /* arp notes are not keys: they bypass the held-note lists */
  if (E.P.s[S_UNISON] && !E.poly_uni) {
    uni_play(E.arp_note, E.arp_vel);
  } else if (E.mono && !E.P.s[S_UNISON]) {
    E.V[0].uslot = -1;
    start_voice(0, E.arp_note, E.arp_vel, 0, 0);
  } else {
    note_on_poly(E.arp_note, E.arp_vel);
  }
}
static int arp_has(int n) {
  for (int k = 0; k < E.n_arp; k++) {
    if (E.arp_held[k] == n) {
      return 1;
    }
  }
  return 0;
}
static void arp_remove(int n) {
  int j = 0;
  for (int k = 0; k < E.n_arp; k++) {
    if (E.arp_held[k] != n) {
      E.arp_held[j++] = E.arp_held[k];
    }
  }
  E.n_arp = j;
}

void p8_note_on(int n, int vel) {
  n &= 127;
  if (vel == 0) {
    p8_note_off(n);
    return;
  }
  E.keys[n] = 1;
  if (E.arp_mode) {
    E.arp_vel = vel;
    if (!E.n_arp) {
      E.arp_pos = 0, E.arp_t = 0, E.arp_stepno = 0;
      E.arp_held[E.n_arp++] = n;
      arp_step();
      E.arp_off_t = arp_step_len() / 2;
    } else if (!arp_has(n) && E.n_arp < HELD_MAX) {
      E.arp_held[E.n_arp++] = n;
    }
    return;
  }
  if (E.P.s[S_UNISON] && !E.poly_uni) {
    held_push(E.uni_held, &E.n_uni, n, vel);
    uni_play(n, vel);
    return;
  }
  if (E.mono && !E.P.s[S_UNISON]) { /* MONO: voice 1, last-note priority */
    held_push(E.mono_held, &E.n_mono, n, vel);
    E.V[0].uslot = -1;
    start_voice(0, n, vel, 0, 0);
    return;
  }
  note_on_poly(n, vel);
}

void p8_note_off(int n) {
  n &= 127;
  E.keys[n] = 0;
  if (E.arp_mode) {
    if (E.sustain_pedal) {
      return;
    }
    arp_remove(n);
    if (!E.n_arp && E.arp_note >= 0) {
      int k = E.arp_note;
      E.arp_note = -1, E.arp_off_t = -1;
      release_note(k);
    }
    return;
  }
  if (E.mono && !E.P.s[S_UNISON]) {
    int top = E.n_mono && E.mono_held[E.n_mono - 1][0] == n;
    held_remove(E.mono_held, &E.n_mono, n);
    if (E.sustain_pedal) {
      return;
    }
    if (top && E.n_mono) {
      start_voice(0, E.mono_held[E.n_mono - 1][0], E.mono_held[E.n_mono - 1][1], 0, 0);
      return;
    }
    if (E.n_mono) {
      return;
    }
  }
  if (E.P.s[S_UNISON] && !E.poly_uni) { /* releasing the sounding key returns to the previous held one */
    int top = E.n_uni && E.uni_held[E.n_uni - 1][0] == n;
    held_remove(E.uni_held, &E.n_uni, n);
    if (E.sustain_pedal) {
      return;
    }
    if (top && E.n_uni) {
      uni_play(E.uni_held[E.n_uni - 1][0], E.uni_held[E.n_uni - 1][1]);
      return;
    }
    if (E.n_uni) {
      return;
    }
  }
  if (E.sustain_pedal) {
    return;
  }
  release_note(n);
}

void p8_all_notes_off(void) {
  for (int i = 0; i < P8_NV; i++) {
    release(&E.V[i]);
  }
  for (int k = 0; k < 128; k++) {
    E.keys[k] = 0;
  }
  E.sustain_pedal = 0;
  E.n_uni = E.n_mono = E.n_arp = 0;
  E.arp_note = -1, E.arp_off_t = -1;
}

static void change_arp_mode(int m) { /* on <-> off while playing: no hanging notes, the keys still down carry on */
  if ((m != 0) == (E.arp_mode != 0)) {
    E.arp_mode = m;
    return;
  }
  for (int i = 0; i < P8_NV; i++) {
    if (E.V[i].gate) {
      release(&E.V[i]);
    }
  }
  E.arp_note = -1, E.arp_off_t = -1, E.n_arp = E.n_mono = E.n_uni = 0;
  E.arp_mode = m;
  if (E.arp_mode) {
    for (int k = 0; k < 128; k++) {
      if (E.keys[k]) {
        p8_note_on(k, E.arp_vel);
      }
    }
  }
}

static void sustain_release(void) { /* pedal up: release the voices whose key is up */
  if (E.arp_mode) {
    int j = 0;
    for (int k = 0; k < E.n_arp; k++) {
      if (E.keys[E.arp_held[k] & 127]) {
        E.arp_held[j++] = E.arp_held[k];
      }
    }
    E.n_arp = j;
    if (!E.n_arp && E.arp_note >= 0) {
      int k = E.arp_note;
      E.arp_note = -1, E.arp_off_t = -1;
      release_note(k);
    }
    return;
  }
  if (E.mono && !E.P.s[S_UNISON] && E.n_mono) {
    if (E.V[0].note != E.mono_held[E.n_mono - 1][0]) {
      start_voice(0, E.mono_held[E.n_mono - 1][0], E.mono_held[E.n_mono - 1][1], 0, 0);
    }
    return;
  }
  if (E.P.s[S_UNISON] && !E.poly_uni && E.n_uni) {
    int sounding = -1;
    for (int i = 0; i < P8_NV; i++) {
      if (E.V[i].gate) {
        sounding = E.V[i].note;
        break;
      }
    }
    if (sounding != E.uni_held[E.n_uni - 1][0]) {
      uni_play(E.uni_held[E.n_uni - 1][0], E.uni_held[E.n_uni - 1][1]);
    }
    return;
  }
  for (int i = 0; i < P8_NV; i++) {
    voice_t *v = &E.V[i];
    if (v->gate && v->note >= 0 && !E.keys[v->note & 127]) {
      release(v);
    }
  }
}

void p8_midi(uint8_t st, uint8_t d1, uint8_t d2) {
  switch (st & 0xF0) {
    case 0x90:
      p8_note_on(d1, d2);
      break;
    case 0x80:
      p8_note_off(d1);
      break;
    case 0xE0:
      E.bend = (d2 << 7 | d1) - 8192;
      break;
    case 0xD0:
      E.pressure = d1;
      break;
    case 0xB0:
      if (d1 == 1) {
        E.wheel = d2;
      } else if (d1 == 64) {
        uint8_t was = E.sustain_pedal;
        E.sustain_pedal = d2 >= 64;
        if (was && !E.sustain_pedal) {
          sustain_release();
        }
      } else if (d1 == 123 || d1 == 120) {
        p8_all_notes_off();
      }
      break;
  }
}

/* ---------------------------------------------------------------- the voice */
static inline uint32_t frac16(uint32_t a, uint32_t b) { /* a / b in Q16, a < b */
  int e = p8_msb(b), s = e > 15 ? e - 15 : 0;
  return ((a >> s) << 16) / (b >> s);
}
static inline int32_t polyblep(uint32_t t, uint32_t dt) { /* Q22 */
  if (t < dt) {
    int32_t x = (int32_t)frac16(t, dt);
    return (x << 7) - (int32_t)(((int64_t)x * x) >> 10) - ONE22;
  }
  if (t > (uint32_t)-dt) {
    int32_t u = (int32_t)frac16((uint32_t)-t, dt);
    return (int32_t)(((int64_t)u * u) >> 10) - (u << 7) + ONE22;
  }
  return 0;
}
static inline int32_t tri_wave(uint32_t q, uint32_t r, int32_t k1, int32_t k2) {
  return q < r ? TRI_AMP_Q22 - m28((int32_t)(q >> 10), k1) : m28((int32_t)((q - r) >> 10), k2) - TRI_AMP_Q22;
}
/* osc_sample: saw (jump +2 at the wrap), triangle with its trough at 0.5 + skew, pulse whose rising edge comes
 * EDGE_DLY late; returns Q22, advances the phase */
/* 1.0 Q22, read at run time: -ONE22 as an immediate lies in the FM-1's chip ROM range */
int32_t p8_one22 = ONE22;
static inline uint32_t pulse_edge(uint32_t duty, uint32_t inc) { /* the pulse's rising edge, with its slew */
  uint64_t e64 = (uint64_t)duty + (uint32_t)m30((int32_t)(inc >> 2), EDGE_K) * 4ull;
  return e64 > PW_HI ? PW_HI : (uint32_t)e64;
}
static inline int32_t osc_sample(uint32_t *ph, uint32_t inc, int saw, int tri, int sqr, uint32_t e, uint32_t r, int32_t k1, int32_t k2, int *wrapped) {
  uint32_t p = *ph;
  int32_t y = 0;
  if (saw) {
    y += ONE22 - (int32_t)(p >> 9) + polyblep(p, inc);
  }
  if (tri) {
    y += tri_wave(p, r, k1, k2);
  }
  if (sqr) { /* (e: pulse_edge(duty, inc)) */
    y += m22(SQR_AMP_Q22, (p < e ? -p8_one22 : p8_one22) - polyblep(p, inc) + polyblep(p - e, inc));
  }
  *ph = p + inc;
  *wrapped = *ph < p;
  return y;
}
/* the pulse level, read at run time: -SQR_AMP_Q22 as an immediate lies in the FM-1's chip ROM range */
int32_t p8_sqr_amp = SQR_AMP_Q22;
/* osc A's naked waveform at a signed phase (Q31; negative = just after a sync reset: the ramp overshoots) */
static inline int32_t wave_a(const voice_t *v, int32_t p) {
  const p8_patch *P = &E.P;
  int32_t y = 0;
  if (p < 0) {
    if (P->s[S_SAW_A]) {
      y += ONE22 - (p >> 8);
    }
    if (P->s[S_TRI_A]) {
      y += TRI_AMP_Q22 - m28(p >> 9, v->ka1);
    }
    if (P->s[S_SQR_A]) {
      y -= p8_sqr_amp;
    }
    return y;
  }
  uint32_t q = (uint32_t)p << 1;
  if (P->s[S_SAW_A]) {
    y += ONE22 - (int32_t)(q >> 9);
  }
  if (P->s[S_TRI_A]) {
    y += tri_wave(q, v->ra, v->ka1, v->ka2);
  }
  if (P->s[S_SQR_A]) {
    y += q < v->da ? -p8_sqr_amp : p8_sqr_amp;
  }
  return y;
}
/* poly-mod osc B source (octaves Q16 at amount max): saw / tri -> DC + the B triangle core; pulse -> 0..max square */
static inline int32_t pm_src(uint32_t ph, uint32_t duty, int32_t dc, int32_t ac, int32_t sq) {
  int32_t core = (int32_t)(ph < 0x80000000u ? ONE30 - (int64_t)ph : (int64_t)ph - 3 * (int64_t)ONE30);
  int32_t y = m16(E.D.pm_wst, dc + m30(ac, core));
  if (E.D.pm_wsq && ph >= duty) {
    y += m16(E.D.pm_wsq, 2 * sq);
  }
  return y;
}

#ifndef P8_PMF_TABLE
#define P8_PMF_TABLE 1
#endif
/* The pole's leak gain, its TPT gain and the loop-gain slope are functions of the cutoff (lwc) alone: poly-mod to the
 * filter (the coefficients every sample) reads them from a table of 64 points an octave, linear between them. Against
 * the formulas: under 2e-5 relative, 0.03 cent in the pole frequency (issue #4). -DP8_PMF_TABLE=0: the formulas */
#define FC_SH 10
#define FC_N (((L2_WC_MAX - L2_WC_MIN) >> FC_SH) + 2)
static int32_t FC[FC_N][3]; /* ain, Gl, ks: Q28 */
static void fc_point(int32_t lwc, int32_t *ain, int32_t *Gl, int32_t *ks) {
  int32_t e = (int32_t)p8_exp2(L2_LEAK - lwc + (28 << 16)); /* leak / wc, Q28 */
  *ain = p8_recip28(ONE28 + e);                             /* DC gain of a leaky pole */
  int32_t lf = lwc - L2_SR + (int32_t)(((int64_t)e * 94548) >> 28);
  lf = lf > L2_045 ? L2_045 : lf;
  *Gl = lerp_t(TPT_T, (lf - TPT_L0 * 65536) >> 3) >> 2;
  *ks = (int32_t)p8_exp2(m16(KSLOPE_Q16, lwc - L2_1000) + (28 << 16)); /* loop gain ~ (wc / 1 kHz)^KSLOPE */
}
static void fc_init(void) {
  for (int n = 0; n < FC_N; n++) {
    fc_point(L2_WC_MIN + (n << FC_SH), &FC[n][0], &FC[n][1], &FC[n][2]);
  }
}
static void filt_coefs(voice_t *v, int i, int32_t oct, int table) {
  /* V3320 knob -> pole frequency as measured (compression included); the summed CV acts in the uncompressed domain */
  int32_t lwc = oct == 0 ? E.D.lwk_wlu + warp_l2(WARP_T, E.D.lu) : E.D.lwk_wlu + warp_l2(WARP_T, E.D.lu + oct);
  if (E.u_vx > 0) {
    lwc += v->rjf;
  }
  if (E.u_vint > 0) { /* per-voice V/oct offset and scale (measured) */
    int k = i % 8;
    lwc += m16(E.u_vint, VOICE_CUTOFF_L2[k] + m16(VOICE_CSLOPE_Q16[k], lwc - L2_1000));
  }
  lwc = clampi(lwc, L2_WC_MIN, L2_WC_MAX);
  int32_t ain, Gl, ks;
  if (table) {
    const int32_t p = lwc - L2_WC_MIN, n = p >> FC_SH, f = p & ((1 << FC_SH) - 1);
    const int32_t *c0 = FC[n], *c1 = FC[n + 1];
    ain = c0[0] + (int32_t)(((int64_t)(c1[0] - c0[0]) * f) >> FC_SH);
    Gl = c0[1] + (int32_t)(((int64_t)(c1[1] - c0[1]) * f) >> FC_SH);
    ks = c0[2] + (int32_t)(((int64_t)(c1[2] - c0[2]) * f) >> FC_SH);
  } else {
    fc_point(lwc, &ain, &Gl, &ks);
  }
  int32_t lq = lwc + L2_RQ - L2_SR;
  lq = lq > L2_042 ? L2_042 : lq;
  int32_t Gq = lerp_t(TPT_T, (lq - TPT_L0 * 65536) >> 3) >> 2;
  int32_t G = m28(Gl, ain), G2 = m28(G, G);
  v->Gl = Gl, v->H1 = ONE28 - Gl, v->G = G, v->ain = ain, v->Gq = Gq, v->G2 = G2, v->G3 = m28(G2, G);
  v->A = m28(G2, G2) - m28(GB_RHF_Q28, G2) - m28(GB_RR_Q28, m28(Gq, G2));
  int32_t vm = E.u_vint > 0 ? ONE28 + m16(E.u_vint, VOICE_RES_K_Q28[i % 8]) : ONE28;
  v->K = m28(m28(E.D.k0, vm), ks);
}

/* the control part of tick_voice: glide, envelopes, modulation, pitch and filter CVs; returns 0 when silent */
static int voice_control(voice_t *v, int i) {
  const p8_patch *P = &E.P;
  const derived_t *D = &E.D;
  v->t_on += P8_CR;
  if (v->pitch != v->pitch_target) { /* glide, linear in pitch */
    int32_t d = v->pitch_target - v->pitch;
    if (v->glide_rate <= 0 || absi(d) <= v->glide_rate) {
      v->pitch = v->pitch_target;
    } else {
      v->pitch += d > 0 ? v->glide_rate : -v->glide_rate;
    }
  }
  env_tick(&v->aenv, &D->amp);
  int32_t fe = env_tick(&v->fenv, &D->fil);
  fe = fe < 0 ? 0 : fe;
  { /* VCA CV ring (band-pass) after fast moves, at the control rate (it is 1.2 Hz) */
    int32_t a = v->cv_as < 0 ? 0 : v->cv_as;
    int32_t hp = m30(a - m28(RING_2R_G, v->rbp) - v->rlp, RING_D);
    int32_t b = m30(RING_G, hp) + v->rbp, l = m30(RING_G, b) + v->rlp;
    v->rbp = m30(RING_G, hp) + b, v->rlp = m30(RING_G, b) + l;
    if (absi(v->rbp) + absi(v->rlp - a) < 107) {
      v->rbp = 0, v->rlp = a;
    }
    v->ring_b = b;
    if (v->aenv.st == E_IDLE && !v->gate && absi(v->rbp) < 1074) {
      v->rbp = v->rlp = 0;
    }
  }
  /* modulation depth with mod delay */
  int32_t mdf = 32768;
  if (D->md > 0) {
    int32_t t = (int32_t)v->t_on - D->md;
    mdf = t < 0 ? 0 : (int32_t)(((int64_t)t * D->md_rinv) >> 16);
    mdf = mdf > 32768 ? 32768 : mdf;
  }
  int32_t lfo_c = (int32_t)(((int64_t)E.sh_lpp * E.sh_lfo * mdf) >> 31); /* 0.5 x p-p cents x LFO, Q8 */
  /* pitch, cents Q8 relative to A440 */
  int32_t common = v->pitch - 69 * 25600 + E.sh_vib + E.u_tune;
  if (P->s[S_BEND_TARGET] == 1) {
    common += (int32_t)(((int64_t)E.bend * PC(C_PITCH_RANGE) * 100) >> 16);
  }
  if (P->s[S_UNISON]) {
    int32_t dm = PC(C_DETUNE) * 127 + ((PC(C_DETUNE) * 127) >> 16); /* MIDI steps, Q16 */
    int us = v->uslot >= 0 ? v->uslot : i % 8;
    common += m16(DETUNE_SLOPE_Q8[us], dm) + m16(DETUNE_OFS_Q8[us], dm >> 3 > 65536 ? 65536 : dm >> 3);
  }
  /* PWM by LFO: +-0.42 duty at full, the shared PW CV smoothed (~14 Hz) */
  int64_t pwl = 0;
  if (P->s[S_LFO_TARGET] & 4) {
    int32_t x = (int32_t)(((int64_t)m15(E.lfo_pw_sm, mdf) * E.sh_lamt) >> 16);
    pwl = (int64_t)x * 55050; /* x 0.42, Q15 -> Q32 */
  }
  int64_t da = (int64_t)D->pwa + pwl, db = (int64_t)D->pwb + pwl;
  v->da = (uint32_t)(da < PW_LO ? PW_LO : da > PW_HI ? PW_HI
                                                     : da);
  v->db = (uint32_t)(db < PW_LO ? PW_LO : db > PW_HI ? PW_HI
                                                     : db);
  int lf = P->s[S_LFO_TARGET] & 1, la = P->s[S_LFO_TARGET] & 8, lb = P->s[S_LFO_TARGET] & 16;
  if (lf && !la && !lb) {
    la = lb = 1;
  }
  int32_t ca = common + D->fca + (lf && la ? lfo_c : 0);
  int32_t cb = common + D->fcb + (lf && lb ? lfo_c : 0);
  if (E.u_vint > 0) { /* each oscillator's own tuning (measured) + slow drift */
    int32_t n = v->pitch, sc = m16(E.u_vint, E.u_spread), dx = 65536 + 2 * E.u_vx;
    for (int k = 0; k < 2; k++) {
      const int32_t *d = OSC_DEV_Q8[k][i % 8];
      int32_t dev;
      if (n <= 69 * 25600) {
        int32_t f = clampi((int32_t)(((int64_t)(n - 33 * 25600) * 4660) >> 16), 0, 65536); /* (n - 33) / 36 */
        dev = d[0] + m16(d[1] - d[0], f);
      } else {
        int32_t f = clampi((int32_t)(((int64_t)(n - 69 * 25600) * 6991) >> 16), 0, 65536); /* (n - 69) / 24 */
        dev = d[1] + m16(d[2] - d[1], f);
      }
      int32_t c = m16(sc, dev + m16(dx, (k ? v->drift_b : v->drift_a) >> 16)) + (k ? v->rjb : v->rja);
      if (k) {
        cb += c;
      } else {
        ca += c;
      }
    }
  }
  int32_t fvel = 65536 - ((PC(C_FILT_VEL) * (127 - v->vel) * 516) >> 16); /* Q16 */
  if (P->s[S_PM_FREQ]) {                                                  /* filter env -> freq A (DAC CV) */
    ca += (int32_t)(((int64_t)m30(D->pm_env_c, fe) * fvel) >> 16);
  }
  if (!v->cv_ok) { /* pitch CVs leave the DAC through the S&H RC (723 Hz) */
    v->cv_a = ca, v->cv_b = cb;
  }
  v->cv_a += m30(ca - v->cv_a, CV_RC_CR), v->cv_b += m30(cb - v->cv_b, CV_RC_CR);
  v->lia = L2_INC_A440 + m16(v->cv_a, 13981); /* cents Q8 -> octaves Q16 */
  int32_t lib = L2_INC_A440 + m16(v->cv_b, 13981);
  lib = clampi(lib, L2_INC_MIN, 0x7FFFFFFF);
  v->inc_a = p8_exp2(clampi(v->lia, L2_INC_MIN, 0x7FFFFFFF));
  v->inc_a = v->inc_a > INC_MAX ? INC_MAX : v->inc_a;
  v->inc_b = p8_exp2(lib);
  v->inc_b = v->inc_b > INC_MAX ? INC_MAX : v->inc_b;
  /* triangle trough at 0.5 + skew (skew grows with pitch) */
  for (int k = 0; k < 2; k++) {
    int32_t note = 69 * 256 + (int32_t)(((int64_t)(k ? v->cv_b : v->cv_a) * 42949673) >> 32); /* MIDI Q8 */
    uint32_t r = 0x80000000u + (uint32_t)INTERP(TRI_SKEW_P, note);
    int32_t k1 = (int32_t)(((int64_t)TRI_AMP2_Q28 * p8_recip28((int32_t)(r >> 4))) >> 26);
    int32_t k2 = (int32_t)(((int64_t)TRI_AMP2_Q28 * p8_recip28((int32_t)((0u - r) >> 4))) >> 26);
    if (k) {
      v->rb = r, v->kb1 = k1, v->kb2 = k2;
    } else {
      v->ra = r, v->ka1 = k1, v->ka2 = k2;
    }
  }
  /* cutoff CV: env + keytrack + LFO + bend + AT (octaves Q16) */
  int32_t oct = (int32_t)(((int64_t)m30(D->fenv_oct, fe) * fvel) >> 16);
  int32_t kt = KT_Q16[P->s[S_KEYTRK] > 2 ? 2 : P->s[S_KEYTRK]];
  oct += m16(kt, m16(v->pitch - (24 + 12 * P->s[S_KBD_REF]) * 25600, 13981));
  oct -= m16(kt, m16(INTERP(PITCH_DEV_P, (int32_t)(((int64_t)v->pitch * 42949673) >> 32)), 13981));
  if (P->s[S_LFO_TARGET] & 2) {
    oct += m16(m16(lfo_c, 13981), 4 * 65536 + 32768); /* filter swing = 4.5x the pitch swing */
  }
  if (P->s[S_BEND_TARGET] == 2) {
    oct += (int32_t)(((int64_t)E.bend * PC(C_PITCH_RANGE) * 20316) >> 26);
  }
  oct += (int32_t)(((int64_t)E.pressure * PC(C_VCF_AT) * 3080) >> 15);
  { /* S&H RC, then FSLEW (RC 15 ms; big steps pass through the diodes) */
    if (!v->cv_ok) {
      v->cv_f = v->cv_fs = oct;
    }
    v->cv_f += m30(oct - v->cv_f, CV_RC_CR);
    int32_t d = v->cv_f - v->cv_fs;
    v->cv_fs += m30(d, FSLEW_CR);
    d = v->cv_f - v->cv_fs;
    if (d > FSLEW_OCT_Q16) {
      v->cv_fs = v->cv_f - FSLEW_OCT_Q16;
    } else if (d < -FSLEW_OCT_Q16) {
      v->cv_fs = v->cv_f + FSLEW_OCT_Q16;
    }
    v->oct = v->cv_fs;
    v->cv_ok = 1;
  }
  if (!P->s[S_PM_FILT]) {
    filt_coefs(v, i, v->oct, 0);
  }
  /* VCA: velocity, aftertouch, bend -> volume (Q28) */
  int32_t avel = ONE30 - (int32_t)(((int64_t)(32768 - VELPOW_T[v->vel & 127]) * 32768 * PC(C_AMP_VEL)) >> 16);
  int32_t vm = avel >> 2;
  if (PC(C_VCA_AT) > 0 && E.pressure > 0) {
    vm = m28(vm, ONE28 + (int32_t)(((int64_t)PC(C_VCA_AT) * E.pressure * 33026) >> 15)); /* / 65535 / 127 */
  }
  if (P->s[S_BEND_TARGET] == 3) {
    vm = m28(vm, clampi(ONE28 + (E.bend << 15), 0, 2 * ONE28));
  }
  v->vmul = vm;
  return 1;
}

/* the audio part of tick_voice, n samples added to out */
/* a released voice is quiet below these (Q30): its output (y a vmul / 2^65 in 16-bit steps, |y| <= 2.8 in Q22
 * measured over every patch, 4 assumed, vmul <= 1) stays under half a step: a = cv_as + 0.07 x the ring's state */
#define P8_QUIET_CV 2048
/* the resonance solve's passes a sample. One: 7.6 % less load; against two, per 46 ms frame and third-octave band
 * within 0.46 dB at worst (median 0.001 dB), under what the engine's own match to the PRO-800 resolves (issue #4) */
#ifndef P8_RES_ITERS
#define P8_RES_ITERS 1
#endif
#define P8_QUIET_RING 40000
#if P8_PROF
uint32_t p8_prof[P8_PR_N];
static uint32_t p8_prof1[P8_PR_N]; /* (the second core's, not reported) */
#define PROF_LAP(k)              \
  do {                           \
    const uint32_t t_ = ticks(); \
    pr[k] += t_ - tp;            \
    tp = t_;                     \
  } while (0)
#else
#define PROF_LAP(k)
#endif
static void voice_audio(voice_t *v, int i, int32_t *out, int n, int32_t g0, int32_t gstep, uint32_t *pr) {
  (void)pr;
#if P8_PROF
  uint32_t tp = ticks();
#endif
  const p8_patch *P = &E.P;
  const derived_t *D = &E.D;
  const int saw_a = P->s[S_SAW_A], tri_a = P->s[S_TRI_A], sqr_a = P->s[S_SQR_A];
  const int saw_b = P->s[S_SAW_B], tri_b = P->s[S_TRI_B], sqr_b = P->s[S_SQR_B];
  const int pmf = P->s[S_PM_FREQ], pmfl = P->s[S_PM_FILT], sync = P->s[S_SYNC];
  const int32_t ae_t = v->aenv.lv < 0 ? 0 : v->aenv.lv;
  const int ring = v->aenv.st != E_ATTACK;
  int32_t sg = g0; /* steal gain, Q15 */
  const uint32_t eb = sqr_b ? pulse_edge(v->db, v->inc_b) : 0, ea0 = sqr_a ? pulse_edge(v->da, v->inc_a) : 0;
  for (int s = 0; s < n; s++, sg += gstep) {
    uint32_t inc_a = v->inc_a;
    int32_t pm_ph_b = 0;
    if (pmf) { /* osc B -> FM: poly-mod OTA (audio rate) */
      pm_ph_b = pm_src(v->bph, v->db, PMA_DC_Q16, PMA_AC_Q16, PMA_SQ_Q16);
      int32_t l = clampi(v->lia + m16(pm_ph_b, D->pma_amt), L2_INC_MIN, 0x7FFFFFFF);
      inc_a = p8_exp2(l);
      inc_a = inc_a > INC_MAX ? INC_MAX : inc_a;
    }
    int wb, wa;
    int32_t ob = osc_sample(&v->bph, v->inc_b, saw_b, tri_b, sqr_b, eb, v->rb, v->kb1, v->kb2, &wb);
    int32_t oa;
    if (v->a_pre > 0) {
      oa = wave_a(v, -(v->a_pre >> 1));
      v->a_pre -= (int32_t)inc_a;
      if (v->a_pre <= 0) {
        v->aph = (uint32_t)-v->a_pre, v->a_pre = 0;
      }
    } else {
      const uint32_t ea = !sqr_a ? 0 : pmf ? pulse_edge(v->da, inc_a)
                                           : ea0; /* (poly-mod moves inc_a every sample) */
      oa = osc_sample(&v->aph, inc_a, saw_a, tri_a, sqr_a, ea, v->ra, v->ka1, v->ka2, &wa);
    }
    /* osc A goes out one sample late so a sync reset can be band-limited on both sides */
    int32_t oa_out = v->a_prev;
    if (sync && wb) {
      int32_t t = (int32_t)frac16(v->bph, v->inc_b); /* samples since B wrapped, Q16 */
      t = t > 65536 ? 65536 : t;
      int32_t pre = SYNC_DELTA_Q32 - (int32_t)(((int64_t)t * inc_a) >> 16);
      int32_t nv = wave_a(v, pre > 0 ? -(pre >> 1) : (int32_t)((uint32_t)-pre >> 1)), J = nv - oa;
      oa_out += m16(m16(J, t), t) >> 1;
      v->a_prev = nv - (m16(m16(J, 65536 - t), 65536 - t) >> 1);
      if (pre > 0) {
        v->a_pre = pre;
      } else {
        v->a_pre = 0, v->aph = (uint32_t)-pre;
      }
    } else {
      v->a_prev = oa;
    }
    oa = oa_out;
    /* per-VCO coupling capacitor and level-OTA input */
    v->mx_a += m30(oa - v->mx_a, MIX_KH), oa -= v->mx_a;
    v->mx_b += m30(ob - v->mx_b, MIX_KH), ob -= v->mx_b;
    oa = p8_ftanh(m30(oa, MIX_OTA_K_Q)) * 10, ob = p8_ftanh(m30(ob, MIX_OTA_K_Q)) * 10;
    int32_t x = m28(D->vol_a, oa) + m28(D->vol_b, ob);
    if (D->noise_amp) {
      v->nz += m30(vrnd22(v) - v->nz, NOISE_C);
      x += m28(D->noise_amp, v->nz);
    }
    x += m22(HISS_Q22, vrnd22(v)); /* VCO / mixer hiss and the circuit noise that starts self-oscillation */
    PROF_LAP(P8_PR_OSC);
    if (pmfl) { /* osc B -> cutoff at audio rate: the coefficients follow every sample */
      filt_coefs(v, i, v->oct + m16(pm_src(v->bph, v->db, PMF_DC_Q16, PMF_AC_Q16, PMF_SQ_Q16), D->pmf_amt), P8_PMF_TABLE);
    }
    /* ---- V3320 grey-box: 4 OTA-C poles; resonance OTA fed from OUT4 against OUT2 through C1 (QCOMP) */
    const int32_t G = v->G, Gl = v->Gl, H1 = v->H1, Gq = v->Gq, A = v->A, G2 = v->G2;
    int32_t xin; /* IN1 gain cell: one-sided cut-off (GB_IN_POL = -1) */
    {
      int32_t z = ONE22 + m28(x, GB_IN_IVS); /* 1 - (-x) / R */
      int32_t h;
      if (z >= 8 << 22) {
        h = z;
      } else if (z <= -(8 << 22)) {
        h = 0;
      } else {
        h = lerp_t(CELLH_T, (z + (8 << 22)) >> 9);
      }
      xin = -m22(GB_IN_VS_Q22, CELL_C0 - h);
    }
    int32_t S1 = m28(H1, v->s[0]), S2 = m28(H1, v->s[1]), S3 = m28(H1, v->s[2]), S4 = m28(H1, v->s[3]);
    int32_t Sq = m28(ONE28 - Gq, v->s[4]);
    int32_t o2c = m28(G, S1) + S2;
    int32_t B = (m28(v->G3, S1) + m28(G2, S2) + m28(G, S3) + S4) - m28(GB_RHF_Q28, o2c) - m28(GB_RR_Q28, m28(Gq, o2c) + Sq);
    int32_t u = 0, fbh = v->sfb;
    for (int it = 0; it < P8_RES_ITERS; it++) { /* resonance OTA tanh: secant gain from the previous estimate, refined once */
      int32_t ke = m28(v->K, p8_fsec(m28(fbh, GB_RES_IVT)));
      int32_t kc = m28(ke, GB_C1);
      u = m28(xin - m28(kc, B - v->spost), p8_recip28(ONE28 + m28(kc, A)));
      fbh = m28(GB_C1, m28(A, u) + B - v->spost);
    }
    u = m22(GB_STG_VS_Q22, p8_ftanh(m28(u, GB_STG_IVS))); /* stage-1 cell input limit */
    int32_t y = u, y2 = 0;
    for (int st = 0; st < 4; st++) { /* stages 2-4: each cell has its own input limit */
      if (st > 0) {
        y = m22(GB_STG2_Q22, p8_ftanh(m28(y, GB_STG2_I)));
      }
      int32_t vv = m28(m28(v->ain, y) - v->s[st], Gl), o = vv + v->s[st];
      v->s[st] = o + vv, y = o;
      if (st == 1) {
        y2 = y;
      }
    }
    int32_t y2l;
    {
      int32_t vv = m28(y2 - v->s[4], Gq);
      y2l = vv + v->s[4], v->s[4] = y2l + vv;
    }
    {
      int32_t fb = y - m28(GB_RHF_Q28, y2) - m28(GB_RR_Q28, y2l);
      int32_t vv = m28(fb - v->spost, GB_GH), o = vv + v->spost;
      v->spost = o + vv, v->sfb = fb - o;
    }
    PROF_LAP(P8_PR_VCF);
    /* VCA: env -> firmware smoothing -> S&H RC -> AMP CV slew (RC bridged by diodes) -> ring */
    v->vca_sm += m30(ae_t - v->vca_sm, VCA_C);
    v->cv_amp += m30(v->vca_sm - v->cv_amp, CV_RC_C);
    {
      int32_t a = v->cv_amp, d = a - v->cv_as;
      v->cv_as += m30(d, ASLEW_C);
      d = a - v->cv_as;
      if (d > ASLEW_V_Q30) {
        v->cv_as = a - ASLEW_V_Q30;
      } else if (d < -ASLEW_V_Q30) {
        v->cv_as = a + ASLEW_V_Q30;
      }
    }
    int32_t a = v->cv_as < 0 ? 0 : v->cv_as;
    if (ring) {
      a += m30(RING_K, v->ring_b);
      a = a < 0 ? 0 : a;
    }
    int32_t vca = m28(a, v->vmul);
    if (sg < 32768) {
      vca = m15(vca, sg);
    }
    out[s] += m30(y, vca);
    PROF_LAP(P8_PR_VCA);
  }
}

/* ---------------------------------------------------------------- shared modulation, output */
static void shared(void) {
  p8_patch *P = &E.P;
  if (E.glide_p && (E.ticks & 1) == 0) { /* knob glide, every 16 samples: one-pole ~10 ms */
    int more = 0;
    for (int k = 0; k < NC; k++) {
      int32_t t = E.Pt.c[k], x = P->c[k];
      x += m30(t - x, KNOB_KG);
      if (absi(t - x) > 128) {
        more = 1;
      } else {
        x = t;
      }
      P->c[k] = x;
    }
    E.glide_p = (uint8_t)more;
    derive();
  }
  int32_t lfo;
  uint32_t p = E.lfo_ph;
  switch (P->s[S_LFO_SHAPE]) {
    case 0:
      lfo = p < 0x80000000u ? 32768 : -32768;
      break;
    case 1:
      lfo = p < 0x80000000u ? (int32_t)(p >> 15) - 32768 : 3 * 32768 - (int32_t)(p >> 15);
      break;
    case 2:
      lfo = E.lfo_rand;
      break;
    case 3:
      lfo = sine(p);
      break;
    case 5:
      lfo = (int32_t)(p >> 16) - 32768;
      break;
    default:
      lfo = 0;
      break;
  }
  uint32_t half = p >> 31;
  E.lfo_ph += E.D.lfo_inc * P8_CR;
  if (E.lfo_ph >> 31 != half) { /* S&H: a new value twice a period */
    E.lfo_rand = uni15();
  }
  E.lfo_noise += m30(m16(uni15(), LFO_NSCALE) - E.lfo_noise, LFO_NC_CR);
  int32_t vt = E.vib_ph < 0x80000000u ? (int32_t)(E.vib_ph >> 15) - 32768 : 3 * 32768 - (int32_t)(E.vib_ph >> 15);
  E.vib_ph += E.D.vib_inc * P8_CR;
  int32_t vib = m15(vt, E.D.vib_amt_c);
  E.sh_vib = P->s[S_MW_TARGET] == 1 ? vib * E.wheel / 127 : vib;
  if (E.arp_mode && E.n_arp) {
    E.arp_t += P8_CR * 4;
    int32_t L = arp_step_len();
    if (E.arp_off_t >= 0 && E.arp_t >= E.arp_off_t && E.arp_note >= 0) { /* the step's note ends at half the step */
      int k = E.arp_note;
      E.arp_note = -1, E.arp_off_t = -1;
      release_note(k);
    }
    if (E.arp_t >= L) {
      E.arp_t -= L;
      arp_step();
      E.arp_off_t = arp_step_len() / 2;
    }
  }
  int32_t src = P->s[S_LFO_SHAPE] == 4 ? E.lfo_noise : lfo;
  E.lfo_pw_sm += m30(src - E.lfo_pw_sm, PW_CV_CR); /* the PW CV is shared and smoothed on the unit */
  E.sh_lfo = src;
  int32_t lamt = PC(C_LFO_AMT) + PC(C_LFO_AT) * E.pressure / 127;
  if (P->s[S_MW_TARGET] == 0) {
    lamt += E.wheel * MW_AMT_Q16[P->s[S_MW_AMT] > 3 ? 3 : P->s[S_MW_AMT]] / 127;
  }
  E.sh_lamt = lamt > 65535 ? 65535 : lamt;
  E.sh_lpp = INTERP(LFO_PP_P, E.sh_lamt);
  if ((E.ticks & 31) == 0) { /* VCO drift: per oscillator OU process */
    for (int i = 0; i < P8_NV; i++) {
      voice_t *v = &E.V[i];
      v->drift_a = m30(DRIFT_A, v->drift_a) + (int32_t)(((int64_t)DRIFT_B_Q24 * gauss16()) >> 16);
      v->drift_b = m30(DRIFT_A, v->drift_b) + (int32_t)(((int64_t)DRIFT_B_Q24 * gauss16()) >> 16);
    }
  }
  E.ticks++;
}

/* A control block's voices on one core or two: core 0 decides, in voice order, what each voice does (idle, quiet,
 * a steal's restart: those use the shared random numbers and the last pitch), then each core runs its half into its
 * own mix, and core 0 adds the two. Voices touch only their own state: the same output as one pass */
enum { VA_SKIP,
       VA_FENV,
       VA_QUIET,
       VA_RUN };
static struct {
  uint8_t act[P8_NV];
  int32_t g0[P8_NV], gstep[P8_NV];
  int32_t mix[2][P8_CR];
  int v1;              /* core 1 runs voices v1.. */
  const int32_t *fxIn; /* and first the effects of the chunk before (0: none) */
  int32_t *fxOut;
  uint32_t fxT, vT, vN; /* ticks: the effects, core 0's voices; core 0's running voices */
  int32_t cf, cv;       /* smoothed ticks a chunk: the effects, a voice (the split; the sound does not depend on it) */
} RV;
uint32_t p8_fx_ticks; /* the effects' time this block (p8_render_fx) */

static void runVoices(uint32_t k) {
  int32_t *mix = RV.mix[k];
  const uint32_t t0 = ticks();
  if (k && RV.fxIn) {
    p8fx_process(RV.fxIn, RV.fxOut, P8_CR);
    RV.fxT = ticks() - t0;
  }
  for (int s = 0; s < P8_CR; s++) {
    mix[s] = 0;
  }
#if P8_PROF
  uint32_t *pr = k ? p8_prof1 : p8_prof;
#else
  uint32_t *pr = 0;
#endif
  for (int i = k ? RV.v1 : 0; i < (k ? P8_NV : RV.v1); i++) {
    voice_t *v = &E.V[i];
    switch (RV.act[i]) {
      case VA_FENV: /* a silent voice's filter envelope keeps running */
        env_tick(&v->fenv, &E.D.fil);
        break;
      case VA_QUIET:
        voice_control(v, i);
        break;
      case VA_RUN:
        voice_control(v, i);
        voice_audio(v, i, mix, P8_CR, RV.g0[i], RV.gstep[i], pr);
        break;
    }
  }
  if (!k) {
    RV.vT = ticks() - t0;
  }
}

#if defined(FOMA_SECOND_CORE) && FOMA_SECOND_CORE
static int twoCores(void (*fn)(uint32_t)) { /* fn(1) on the second core while this one does fn(0) */
  if (!core2_run(fn, 1)) {
    return 0;
  }
  fn(0);
  if (core2_wait() < 0) {
    fn(1); /* (it stopped for good: a misread, a fault) */
  }
  return 1;
}
#else
static int twoCores(void (*fn)(uint32_t)) {
  (void)fn;
  return 0;
}
#endif

static void render(int32_t *out, int32_t *st, int n) {
  RV.fxIn = 0;
  p8_fx_ticks = 0;
#if P8_PROF
  const uint32_t t0 = ticks();
  for (int k = 0; k < P8_PR_N; k++) {
    p8_prof[k] = 0;
  }
#endif
  if (!E.has_patch) {
    for (int s = 0; s < n; s++) {
      out[s] = 0;
    }
    if (st) {
      p8fx_process(out, st, n);
    }
    return;
  }
  for (int o = 0; o < n; o += P8_CR) {
    shared();
    const int N = pool();
    int busy = 0;
    for (int i = 0; i < P8_NV; i++) {
      voice_t *v = &E.V[i];
      RV.act[i] = VA_SKIP;
      int in_pool = i < N && (E.mask >> i & 1);
      int ringing = i >= N && (v->gate || v->aenv.st != E_IDLE || v->steal > 0);
      if (!in_pool && !ringing) {
        continue;
      }
      if (v->aenv.st == E_IDLE && !v->gate && v->steal <= 0 && absi(v->rbp) + absi(v->rlp) < 1074 && v->cv_as < 1074) {
        if (v->fenv.st != E_IDLE) {
          RV.act[i] = VA_FENV;
        }
        v->vca_sm = v->cv_amp = 0;
        continue;
      }
      if (v->aenv.st == E_IDLE && !v->gate && v->steal <= 0 && absi(v->rbp) + absi(v->rlp) < P8_QUIET_RING && v->cv_as < P8_QUIET_CV &&
          v->vca_sm < P8_QUIET_CV && v->cv_amp < P8_QUIET_CV) {
        /* released, and its VCA too low to reach the 16-bit output (under half a bit, for any filter level): the
         * audio waits; the VCA ring (1.2 Hz, seconds) runs on at the control rate until the voice is idle */
        v->vca_sm = v->cv_amp = v->cv_as = 0;
        RV.act[i] = VA_QUIET;
        continue;
      }
      int32_t g0 = 32768, gstep = 0;
      if (v->steal > 0) { /* stolen voice: 5 ms fade, then restart from zero */
        if (v->steal <= P8_CR) {
          int pn = v->pend_note, pv = v->pend_vel;
          v->pend_note = -1, v->steal = 0, v->uslot = v->pend_uslot;
          if (pn < 0) {
            continue;
          }
          start_voice(i, pn, pv, v->pend_iv, 1);
        } else {
          g0 = (v->steal * 32768) / STEAL_N, gstep = -(P8_CR * 32768) / STEAL_N / P8_CR;
          v->steal -= P8_CR;
        }
      }
      RV.act[i] = VA_RUN, RV.g0[i] = g0, RV.gstep[i] = gstep;
      busy++;
    }
    /* core 1: the upper voices, and the effects of the chunk before: core 0 gets enough voices to match */
    int c1 = busy / 2;
    if (RV.fxIn && RV.cv > 0) {
      c1 = (int)(((int64_t)busy * RV.cv - RV.cf + RV.cv) / (2 * RV.cv)); /* (rounded) */
      c1 = c1 < 0 ? 0 : c1 > busy ? busy
                                  : c1;
    }
    int half = busy - c1, v1 = 0;
    while (v1 < P8_NV && half > 0) {
      half -= RV.act[v1++] == VA_RUN;
    }
    RV.v1 = v1;
    int two = RV.fxIn != 0;
    for (int i = v1; i < P8_NV; i++) {
      two |= RV.act[i] != VA_SKIP;
    }
    if (!two || !twoCores(runVoices)) {
      runVoices(0), runVoices(1);
    }
    if (RV.fxIn) {
      p8_fx_ticks += RV.fxT;
      RV.cf += ((int32_t)RV.fxT - RV.cf) >> 3;
    }
    if (busy - c1 > 0) {
      RV.cv += ((int32_t)(RV.vT / (uint32_t)(busy - c1)) - RV.cv) >> 3;
    }
    for (int s = 0; s < P8_CR; s++) { /* DC block, output one-pole, calibrated level */
      int32_t x = RV.mix[0][s] + RV.mix[1][s];
      int32_t y = m30(OUT_HPA, E.hp_y + x - E.hp_x);
      E.hp_x = x, E.hp_y = y;
      int32_t lo = m30(OUT_LP_B, y + E.lp1_x) - m30(OUT_LP_A, E.lp1_y);
      E.lp1_x = y, E.lp1_y = lo;
      out[o + s] = m30(lo, OUT_GAIN_Q30) >> 7; /* Q22 -> Q15 */
    }
    if (st) {
      RV.fxIn = out + o, RV.fxOut = st + 2 * o;
    }
  }
  if (RV.fxIn) { /* the last chunk's effects */
    const uint32_t t = ticks();
    p8fx_process(RV.fxIn, RV.fxOut, P8_CR);
    p8_fx_ticks += ticks() - t;
    RV.fxIn = 0;
  }
#if P8_PROF
  p8_prof[P8_PR_CTRL] = ticks() - t0 - p8_prof[P8_PR_OSC] - p8_prof[P8_PR_VCF] - p8_prof[P8_PR_VCA];
#endif
}

void p8_render(int32_t *out, int n) { render(out, 0, n); }
/* p8_render, then p8fx_process(out, st, n): the same output, the effects of each 16 samples alongside the voices of
 * the next on two cores */
void p8_render_fx(int32_t *out, int32_t *st, int n) { render(out, st, n); }

/* ---------------------------------------------------------------- settings */
void p8_init(uint32_t seed) {
  for (uint32_t k = 0; k < sizeof E; k++) {
    ((uint8_t *)&E)[k] = 0;
  }
  fc_init();
  E.rng = seed ? seed : 12345;
  E.mask = 0xFF, E.nvoices = P8_NV, E.uni_n = P8_NV, E.u_spread = 65536, E.bpm100 = 12000;
  E.last_pitch = -1, E.arp_note = -1, E.arp_off_t = -1, E.arp_ui_mode = -1, E.arp_oct = 1, E.arp_div = 6, E.arp_vel = 100, E.lfo_div = 4;
  for (int i = 0; i < P8_NV; i++) {
    voice_t *v = &E.V[i];
    v->note = -1, v->pend_note = -1, v->uslot = -1, v->pend_uslot = -1;
    v->aph = rnd32(&E.rng), v->bph = rnd32(&E.rng);
    v->aenv.start = AMP_ATT_START, v->aenv.under = -1;
    v->fenv.start = 0, v->fenv.under = 0; /* filter env: no attack start offset */
    v->rs = 0x9E3779B9u * (uint32_t)(i + 1) ^ E.rng;
  }
}
void p8_set_patch(const p8_patch *p, int smooth) {
  if (!smooth || !E.has_patch) {
    E.P = *p, E.Pt = *p, E.glide_p = 0;
  } else {
    p8_patch keep = E.P;
    E.P = *p;
    for (int k = 0; k < NC; k++) {
      E.P.c[k] = keep.c[k];
    }
    E.Pt = *p, E.glide_p = 1;
  }
  E.has_patch = 1;
  derive();
  change_arp_mode(E.arp_ui_mode >= 0 ? E.arp_ui_mode : p->s[S_ARP]);
}
void p8_set_voices(int n) {
  n = n < 1 ? 1 : n > P8_NV ? P8_NV
                            : n;
  if (n == E.nvoices) {
    return;
  }
  p8_all_notes_off();
  E.nvoices = n, E.rr = 0;
}
void p8_set_unison_voices(int n) { E.uni_n = n < 1 ? 1 : n > P8_NV ? P8_NV
                                                                   : n; }
void p8_set_poly_unison(int on) {
  if (!on == !E.poly_uni) {
    return;
  }
  p8_all_notes_off();
  E.poly_uni = (uint8_t) !!on;
}
void p8_set_mono(int on) {
  if (!on == !E.mono) {
    return;
  }
  p8_all_notes_off();
  E.mono = (uint8_t) !!on, E.n_mono = 0;
}
void p8_set_voice_mask(uint8_t m) { E.mask = m; }
void p8_set_character(int32_t vint, int32_t vint_x, int32_t spread) { E.u_vint = vint, E.u_vx = vint_x, E.u_spread = spread; }
void p8_set_master_tune(int32_t cents) { E.u_tune = cents; }
void p8_set_tempo(uint32_t b) {
  b = b < 2000 ? 2000 : b > 30000 ? 30000
                                  : b;
  if (b != E.bpm100) {
    E.bpm100 = b;
    if (E.has_patch && E.lfo_sync) {
      E.D.lfo_inc = lfo_inc();
    }
  }
}
void p8_transport_start(void) { E.arp_t = 0, E.arp_pos = 0, E.arp_stepno = 0, E.lfo_ph = 0; }
void p8_set_arp(int mode, int oct, int div) {
  E.arp_ui_mode = mode;
  E.arp_oct = oct < 1 ? 1 : oct > 3 ? 3
                                    : oct;
  E.arp_div = div < 0 ? 0 : div > 9 ? 9
                                    : div;
  if (E.has_patch) {
    change_arp_mode(mode >= 0 ? mode : E.P.s[S_ARP]);
  }
}
void p8_set_lfo_sync(int on, int div) {
  E.lfo_sync = (uint8_t) !!on, E.lfo_div = div < 0 ? 0 : div > 10 ? 10
                                                                  : div;
  if (E.has_patch) {
    E.D.lfo_inc = lfo_inc();
  }
}
int p8_active_voices(void) {
  int n = 0;
  for (int i = 0; i < P8_NV; i++) {
    n += E.V[i].aenv.st != E_IDLE;
  }
  return n;
}
uint32_t p8_voice_bits(void) {
  uint32_t b = 0;
  for (int i = 0; i < P8_NV; i++) {
    b |= (uint32_t)(E.V[i].gate != 0) << i;
  }
  return b;
}
