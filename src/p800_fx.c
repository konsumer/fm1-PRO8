/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: PRO8's effects (dsp/p800_fx.h, (C) 2026 mtzvfilm, https://github.com/mtzvfilm/PRO8) in fixed
 * point. Signals Q15 (1.0 = 32768), lines int16, delay times Q16 samples. The chorus runs at 44.1 kHz, the delay
 * and the reverb on pairs of samples (22.05 kHz: their lines would not fit in the FM-1's RAM at the full rate),
 * linearly interpolated back up */
#include "p800_fx.h"
#include "p800_math.h"
#include "fm1.h"
#if P8_PROF >= 2
#include "p800_engine.h" /* p8_prof */
#endif

typedef struct { /* circular delay line with a cubic (Hermite) fractional read */
  int16_t *b;
  int32_t n, w, filled;
} line_t;

static inline int32_t wrapi(int32_t i, int32_t n) { /* i in (-n, 2n) */
  return i < 0 ? i + n : i >= n ? i - n
                                : i;
}
static inline int32_t lread(const line_t *l, int32_t idx) {
  idx = wrapi(idx, l->n);
  if (l->filled == l->n) {
    return l->b[idx]; /* (a full line: every distance holds a sample) */
  }
  int32_t dist = wrapi(l->w - idx - 1, l->n) + 1;
  return dist <= l->filled ? l->b[idx] : 0;
}
static inline void lpush(line_t *l, int32_t x) {
  l->b[l->w] = (int16_t)clampi(x, -32768, 32767);
  l->w = l->w + 1 == l->n ? 0 : l->w + 1;
  if (l->filled < l->n) {
    l->filled++;
  }
}
static inline int32_t ltap(const line_t *l, int32_t d) { /* d samples back, Q16 (>= 2) */
  d = clampi(d, 2 << 16, (l->n - 3) << 16);
  int32_t p = (l->w << 16) - d, i = p >> 16, f = (p & 0xFFFF) >> 1; /* Q15 */
  int32_t y0 = lread(l, i - 1), y1 = lread(l, i), y2 = lread(l, i + 1), y3 = lread(l, i + 2);
  int32_t c1 = y2 - y0, c2 = 2 * y0 - 5 * y1 + 4 * y2 - y3, c3 = (y3 - y0) + 3 * (y1 - y2); /* x 2 */
  int32_t t = ((c3 * f) >> 15) + c2;
  t = (int32_t)(((int64_t)t * f) >> 15) + c1;
  return (int32_t)(((int64_t)t * f) >> 16) + y1;
}
#ifndef P8_FX_FULL
#define P8_FX_FULL 0 /* 1: the reverb as PRO8 (cubic taps, line modulation every sample); 0: linear taps, modulation \
                      * every 16 samples: a sixth of the effects' load (the PRO-800 has no effects; issue #4) */
#endif
static inline int32_t ltap_lin(const line_t *l, int32_t d) { /* d samples back, Q16 (>= 2): linear */
  d = clampi(d, 2 << 16, (l->n - 3) << 16);
  int32_t p = (l->w << 16) - d, i = p >> 16, f = p & 0xFFFF;
  int32_t y1 = lread(l, i), y2 = lread(l, i + 1);
  return y1 + (int32_t)(((int64_t)(y2 - y1) * f) >> 16);
}
static inline int32_t lat(const line_t *l, int32_t d) { return d <= 0 ? 0 : lread(l, l->w - (d < l->n - 1 ? d : l->n - 1)); }
static void lclear(line_t *l) { l->w = l->filled = 0; }

typedef struct {
  line_t l;
  int32_t d, g; /* g Q15 */
} allpass_t;
static inline int32_t allpass(allpass_t *a, int32_t x) {
  int32_t v = lat(&a->l, a->d), u = x + m15(a->g, v);
  lpush(&a->l, u);
  return v - m15(a->g, u);
}

static int16_t ch_b[FX_CH_LEN] POOL, dlL_b[FX_DL_LEN] POOL, dlR_b[FX_DL_LEN] POOL, pre_b[FX_PRE_MAX] POOL, sh_b[FX_SH_LEN] POOL;
static int16_t fdn_b[FDN_TOTAL] POOL;
static int16_t dif_b[4][320] POOL;

static struct {
  int32_t p[FX_N];
  uint32_t bpm100;
  line_t ch, dlL, dlR, pre, sh, fdn[8];
  allpass_t dif[4];
  uint32_t ph1, ph2, wph, fph, mph, gph;
  int32_t dcur;                                         /* Q16 samples */
  int32_t hp_z, hp_r, dz[8], tone_l, tone_r, tone_fb;   /* Q15 states */
  int32_t chGate, dlGate, rvGate, rvPreCur, rvScaleCur; /* Q30, Q30, Q30, Q16 samples, Q16 */
  int32_t bl1, bl2, br1, br2;                           /* BBD low-pass states */
  int activeDlType, lastDlType, activeRvType, lastRvType, shActive;
  int32_t dyl, dyr, ryl, ryr; /* last half-rate outputs (for the interpolation) */
  uint32_t pos;               /* samples processed (the reverb's gains every 64: in step whatever the calls' sizes) */
  int32_t md[8];              /* the reverb lines' modulation (cheap: every 16 samples) */
  int32_t chCm, chNrm;        /* the chorus mix and its normalisation (chCm -1: none yet) */
} F;

static int32_t u16(int k) { return F.p[k]; } /* p / 65535 ~ p / 65536 */
static int enum3(int k) {
  int e = (int)((F.p[k] * 3) >> 16);
  return e > 2 ? 2 : e;
}
static int32_t reverb_scale(int type, int32_t size) { /* Q16 */
  return type == 0 ? 36045 + m16(size, 16384) : type == 1 ? 58982 + m16(size, 39322)
                                                          : 91750 + m16(size, 78643);
}
static int32_t delay_target(void) {                                            /* Q16 samples (half rate) */
  static const uint8_t DL_TICKS[11] = {48, 36, 24, 18, 16, 12, 8, 9, 6, 4, 3}; /* DL_BEATS x 24 */
  int32_t d;
  if (F.p[FX_DL_SYNC] > 32767) {
    int div = (int)((F.p[FX_DL_DIV] * 11) >> 16);
    d = (int32_t)(DL_TICKS[div > 10 ? 10 : div] * 44100000u / (F.bpm100 ? F.bpm100 : 12000)); /* Q3 */
    d = d > FX_DL_MAX << 3 ? FX_DL_MAX << 16 : d << 13;
  } else {
    d = (int32_t)p8_exp2(L2_DL_FREE0 + m16(u16(FX_DL_TIME), L2_200) + (16 << 16)); /* 0.01 x 200^u s */
    d = d > FX_DL_MAX << 16 || d < 0 ? FX_DL_MAX << 16 : d;
  }
  return d;
}
static void clear_chorus(void) {
  lclear(&F.ch);
  F.bl1 = F.bl2 = F.br1 = F.br2 = 0;
}
static void clear_delay(void) {
  lclear(&F.dlL), lclear(&F.dlR);
  F.tone_l = F.tone_r = F.tone_fb = F.hp_z = F.hp_r = 0;
}
static void clear_reverb(void) {
  lclear(&F.pre), lclear(&F.sh);
  F.shActive = 0, F.gph = 0;
  for (int k = 0; k < 8; k++) {
    lclear(&F.fdn[k]), F.dz[k] = 0;
  }
  for (int k = 0; k < 4; k++) {
    lclear(&F.dif[k].l);
  }
}
/* smooth on / off and type changes: the effect fades out, switches, fades in */
static int ramp_gate(int32_t *gate, int *active, int target, int enabled, int32_t a) {
  if (*gate < 1073742) { /* 0.001 */
    if (*active != target) {
      *active = target, *gate = 0;
    }
    if (!enabled) {
      *gate = 0;
    }
  }
  *gate += m30((enabled && *active == target ? ONE30 : 0) - *gate, a);
  if (*gate < 10737 && (!enabled || *active != target)) {
    *gate = 0;
  }
  return *gate > 0;
}

void p8fx_init(void) {
  for (int k = 0; k < FX_N; k++) {
    F.p[k] = FX_DEFAULT[k];
  }
  F.bpm100 = 12000;
  F.chCm = -1;
  F.ch = (line_t){ch_b, FX_CH_LEN, 0, 0};
  F.dlL = (line_t){dlL_b, FX_DL_LEN, 0, 0};
  F.dlR = (line_t){dlR_b, FX_DL_LEN, 0, 0};
  F.pre = (line_t){pre_b, FX_PRE_MAX, 0, 0};
  F.sh = (line_t){sh_b, FX_SH_LEN, 0, 0};
  for (int k = 0, o = 0; k < 8; o += FDN_LEN[k], k++) {
    F.fdn[k] = (line_t){fdn_b + o, FDN_LEN[k], 0, 0};
  }
  for (int k = 0; k < 4; k++) {
    F.dif[k].l = (line_t){dif_b[k], DIF_LEN[k] + 4, 0, 0};
    F.dif[k].d = DIF_LEN[k] < 1 ? 1 : DIF_LEN[k];
    F.dif[k].g = 22938; /* 0.7 */
  }
  F.ph2 = 0x40000000u;
  clear_chorus(), clear_delay(), clear_reverb();
  F.activeDlType = F.lastDlType = enum3(FX_DL_TYPE);
  F.activeRvType = F.lastRvType = enum3(FX_RV_TYPE);
  F.chGate = F.p[FX_CH_ON] > 32767 ? ONE30 : 0;
  F.dlGate = F.p[FX_DL_ON] > 32767 ? ONE30 : 0;
  F.rvGate = F.p[FX_RV_ON] > 32767 ? ONE30 : 0;
  F.dcur = delay_target();
  F.rvPreCur = m16(u16(FX_RV_PRE), 4410 << 16);
  F.rvScaleCur = reverb_scale(F.activeRvType, u16(FX_RV_SIZE));
}
void p8fx_set(int k, int v) {
  if (k >= 0 && k < FX_N) {
    F.p[k] = clampi(v, 0, 65535);
  }
}
void p8fx_set_tempo(uint32_t b) { F.bpm100 = b < 2000 ? 2000 : b > 40000 ? 40000
                                                                         : b; }

static inline int32_t onepole(int32_t *z, int32_t x, int32_t a) { return *z += m30(x - *z, a); }
static int32_t tone_coef(int32_t l2hz, int32_t l2sr) { /* 1 - exp(-2 pi f / sr), f <= 0.45 sr */
  int32_t lim = l2sr + L2_045;
  return p8_opc(L2_2PI + (l2hz > lim ? lim : l2hz) - l2sr);
}
static inline int32_t tri15(uint32_t ph) { return ph < 0x80000000u ? (int32_t)(ph >> 15) - 32768 : 3 * 32768 - (int32_t)(ph >> 15); }

void p8fx_process(const int32_t *in, int32_t *out, int n) {
  const int chOn = F.p[FX_CH_ON] > 32767, dlOn = F.p[FX_DL_ON] > 32767, rvOn = F.p[FX_RV_ON] > 32767;
  const int chMode = enum3(FX_CH_MODE), targetDlType = enum3(FX_DL_TYPE), targetRvType = enum3(FX_RV_TYPE);
  /* chorus: BBD, two taps modulated in anti-phase (L / R); I slow and shallow, II faster and deeper, I+II both LFOs */
  const int32_t rmul = (int32_t)p8_exp2(m16(2 * u16(FX_CH_RATE) - 65536, L2_4) + (16 << 16)); /* 4^(2u - 1), Q16 */
  const int32_t dmul = 2 * u16(FX_CH_DEPTH);                                                  /* Q16 */
  const int32_t chMix = u16(FX_CH_MIX) >> 1;                                                  /* Q15 */
  const uint32_t i1 = (uint32_t)(((uint64_t)(chMode == 1 ? FX_INC_083 : FX_INC_05) * (uint32_t)rmul) >> 16);
  const uint32_t i2 = (uint32_t)(((uint64_t)FX_INC_083 * (uint32_t)rmul) >> 16);
  const int32_t dep = m16(chMode == 1 ? FX_CH_DEP2_Q16 : FX_CH_DEP1_Q16, dmul); /* Q16 samples */
  /* delay */
  const int32_t dtarget = delay_target();
  const int32_t fb = m16(u16(FX_DL_FB), 31130) >> 1; /* 0.95 u, Q15 */
  const int32_t dlMix = u16(FX_DL_MIX) >> 1;
  /* reverb */
  const int32_t size = u16(FX_RV_SIZE), damp = u16(FX_RV_DAMP), rvMix = u16(FX_RV_MIX) >> 1;
  const int32_t preTarget = m16(u16(FX_RV_PRE), 4410 << 16); /* 0.2 s, Q16 samples */

#if P8_PROF >= 2
  uint32_t tq = ticks(), tq1;
#define FXLAP(k) (tq1 = ticks(), p8_prof[k] += tq1 - tq, tq = tq1)
#else
#define FXLAP(k)
#endif
  for (int i = 0; i < n; i += 2) {
    int32_t L[2], R[2];
    for (int j = 0; j < 2; j++) { /* ---- chorus (full rate) */
      int32_t x = in[i + j], l = x, r = x;
      const int chWas = F.chGate > 0;
      F.chGate += m30((chOn ? ONE30 : 0) - F.chGate, FX_GATE_A);
      if (F.chGate < 10737 && !chOn) {
        F.chGate = 0;
      }
      if (F.chGate > 0) {
        F.ph1 += i1, F.ph2 += i2;
        int32_t m = chMode == 2 ? m15(19661, tri15(F.ph1)) + m15(13107, tri15(F.ph2)) : tri15(F.ph1); /* Q15 */
        lpush(&F.ch, x);
        const int32_t base = FX_CH_BASE_Q16 + (2 << 16);
        int32_t wl = ltap(&F.ch, base + (int32_t)(((int64_t)dep * (32768 + m)) >> 16));
        int32_t wr = ltap(&F.ch, base + (int32_t)(((int64_t)dep * (32768 - m)) >> 16));
        F.bl1 += m30(wl - F.bl1, FX_BBD_A), F.bl2 += m30(F.bl1 - F.bl2, FX_BBD_A);
        F.br1 += m30(wr - F.br1, FX_BBD_A), F.br2 += m30(F.br1 - F.br2, FX_BBD_A);
        const int32_t cm = m30(chMix, F.chGate); /* Q15 */
        if (cm != F.chCm) {                      /* 1 / (1 + 0.5 cm), Q15: a new value only while the gate ramps */
          F.chCm = cm, F.chNrm = p8_recip28(ONE28 + (cm << 12)) >> 13;
        }
        const int32_t nrm = F.chNrm;
        l = m15(x + m15(cm, F.bl2), nrm), r = m15(x + m15(cm, F.br2), nrm);
      } else if (chWas) {
        clear_chorus();
      }
      L[j] = l, R[j] = r;
    }
    FXLAP(P8_PR_FXC);
    /* ---- delay (half rate) */
    int32_t mono = (L[0] + L[1] + R[0] + R[1]) >> 2;
    int32_t yl = 0, yr = 0;
    const int dlWas = F.dlGate > 0;
    if (ramp_gate(&F.dlGate, &F.activeDlType, targetDlType, dlOn, FX_GATE_A2)) {
      if (F.activeDlType != F.lastDlType) {
        if ((F.activeDlType == 2) != (F.lastDlType == 2)) {
          clear_delay();
        }
        F.lastDlType = F.activeDlType;
      }
      const int t = F.activeDlType;
      const int32_t ltone = t == 0 ? L2_1500 + m16(u16(FX_DL_TONE), L2_6) : t == 1 ? L2_900 + m16(u16(FX_DL_TONE), L2_5)
                                                                                   : L2_2500 + m16(u16(FX_DL_TONE), L2_7);
      const int32_t ta = tone_coef(ltone, L2_SR2);
      F.dcur += m30(dtarget - F.dcur, t ? FX_DLGLIDE1 : FX_DLGLIDE0);
      int32_t wob = 0;
      if (t == 0) {
        F.wph += FX_INC_055, F.fph += FX_INC_58;
        wob = m15(FX_WOB_TAPE1_Q16, sine(F.wph)) + m15(FX_WOB_TAPE2_Q16, sine(F.fph));
      } else if (t == 1) {
        F.wph += FX_INC_03;
        wob = m15(FX_WOB_BBD_Q16, sine(F.wph));
      }
      int32_t d = F.dcur + wob;
      d = d < 2 << 16 ? 2 << 16 : d;
      const int32_t dm = m30(dlMix, F.dlGate);
      if (t == 2) { /* digital ping-pong: L -> R -> L */
        yl = onepole(&F.tone_l, ltap(&F.dlL, d), ta);
        yr = onepole(&F.tone_r, ltap(&F.dlR, d), ta);
        F.hp_z += m30(yl - F.hp_z, FX_HP_A), yl -= F.hp_z;
        F.hp_r += m30(yr - F.hp_r, FX_HP_A), yr -= F.hp_r;
        lpush(&F.dlL, mono + m15(fb, yr));
        lpush(&F.dlR, m15(fb, yl));
      } else { /* tape / BBD: one line, saturated, darker on every pass; R reads a little later for width */
        int32_t rawL = ltap(&F.dlL, d), rawR = m15(31130, ltap(&F.dlL, d + FX_DL_R_OFS_Q16));
        int32_t f = onepole(&F.tone_fb, rawL, ta);
        F.hp_z += m30(f - F.hp_z, FX_HP_A), f -= F.hp_z;
        /* tanh(drive f) / drive: 1.6 tape, 1.2 BBD */
        f = t == 0 ? (int32_t)(((int64_t)p8_tanh(m15(f, 52429) << 7) * 20480) >> 22) : (int32_t)(((int64_t)p8_tanh(m15(f, 39322) << 7) * 27307) >> 22);
        lpush(&F.dlL, mono + m15(fb, f));
        yl = onepole(&F.tone_l, rawL, ta);
        yr = onepole(&F.tone_r, rawR, ta);
      }
      yl = m15(dm, yl), yr = m15(dm, yr);
    } else if (dlWas) {
      clear_delay();
    }
    FXLAP(P8_PR_FXD);
    /* ---- reverb (half rate) */
    int32_t wl = 0, wr = 0;
    const int rvWas = F.rvGate > 0;
    if (ramp_gate(&F.rvGate, &F.activeRvType, targetRvType, rvOn, FX_GATE_A2)) {
      if (F.activeRvType != F.lastRvType) {
        clear_reverb();
        F.lastRvType = F.activeRvType;
        F.rvScaleCur = reverb_scale(F.activeRvType, size);
      }
      const int t = F.activeRvType;
      const int32_t shim = t == 2 ? u16(FX_RV_SHIM) : 0; /* Q16 */
      F.rvScaleCur += m30(reverb_scale(t, size) - F.rvScaleCur, FX_GATE_A2);
      F.rvPreCur += m30(preTarget - F.rvPreCur, FX_GATE_A2);
      const int32_t ldamp = (t == 0 ? L2_12000 : t == 1 ? L2_8000
                                                        : L2_6000) +
                            m16(damp, L2_012);
      const int32_t da = tone_coef(ldamp, L2_SR2);
      const int32_t modDepth = t == 2 ? FX_RV_MOD2_Q16 : t == 1 ? FX_RV_MOD1_Q16
                                                                : FX_RV_MOD0_Q16;
      const int32_t dg = t == 0 ? 24576 : 21299; /* 0.75 / 0.65 */
      for (int k = 0; k < 4; k++) {
        F.dif[k].g = dg;
      }
      const int32_t monoIn = (mono * 2 + yl + yr) >> 1; /* 0.5 (l + r) after the delay */
      lpush(&F.pre, monoIn);
      int32_t s = F.rvPreCur <= 65536 ? monoIn : ltap(&F.pre, F.rvPreCur < 2 << 16 ? 2 << 16 : F.rvPreCur);
      if (F.rvPreCur > 65536 && F.rvPreCur < 3 << 16) {
        s = monoIn + m16(s - monoIn, (F.rvPreCur - 65536) >> 1);
      }
      for (int k = 0; k < 4; k++) {
        s = allpass(&F.dif[k], s);
      }
      FXLAP(P8_PR_FXR1);
      /* rt60 (Q16 s): plate 0.6 + 3.4 size, hall 1.2 + 7 size, cloud 3 + 17 size */
      const int32_t rt60 = t == 0 ? 39322 + m16(size, 222822) : t == 1 ? 78643 + m16(size, 458752)
                                                                       : 196608 + m16(size, 1114112);
      const int32_t lrt = p8_log2((uint32_t)rt60) - (16 << 16);
      F.mph += t == 2 ? FX_INC_035 : FX_INC_08;
      int32_t o[8];
      static int32_t g[8]; /* feedback gains: 10^(-3 dl / (rt60 sr)) (1 - 0.12 shim) */
      for (int k = 0; k < 8; k++) {
        int32_t dl = m16(FDN_BASE_Q16[k], F.rvScaleCur); /* Q16 samples */
        if (((F.pos + (uint32_t)i) & 63) == 0) {
          /* -log2 g = 3 log2(10) dl / sr / rt60 */
          int32_t lx = L2_3LOG10 + p8_log2((uint32_t)dl) - (16 << 16) - L2_SR2 - lrt;
          int32_t ng = (int32_t)p8_exp2(lx + (16 << 16)); /* Q16 */
          g[k] = (int32_t)p8_exp2(-ng + (15 << 16));      /* Q15 */
          g[k] = m16(g[k], 65536 - m16(shim, 7864));
        }
#if P8_FX_FULL
        int32_t md = m15(modDepth, sine(F.mph + (uint32_t)k * 0x20000000u));
        int32_t dd = dl + md;
        o[k] = ltap(&F.fdn[k], dd < 4 << 16 ? 4 << 16 : dd);
#else /* the modulation (under 1 Hz) every 16 samples */
        if (((F.pos + (uint32_t)i) & 15) == 0) {
          F.md[k] = m15(modDepth, sine(F.mph + (uint32_t)k * 0x20000000u));
        }
        int32_t dd = dl + F.md[k];
        o[k] = ltap_lin(&F.fdn[k], dd < 4 << 16 ? 4 << 16 : dd);
#endif
        o[k] = onepole(&F.dz[k], o[k], da);
      }
      FXLAP(P8_PR_FXR2);
      int32_t sum = 0;
      for (int k = 0; k < 8; k++) {
        sum += o[k];
      }
      sum >>= 2; /* Householder: o - 2/N sum */
      int32_t shv = 0;
      if (shim > 6) { /* octave up: two crossfaded grains reading at double speed */
        F.shActive = 1;
        lpush(&F.sh, (o[0] + o[3]) >> 1);
        F.gph += FX_SH_INC;
        uint32_t ph2 = F.gph + 0x80000000u;
        int32_t g1 = m15(ltap(&F.sh, (int32_t)((((uint64_t)(0u - F.gph) * FX_SH_G) >> 16) + (2 << 16))), sine(F.gph >> 1));
        int32_t g2 = m15(ltap(&F.sh, (int32_t)((((uint64_t)(0u - ph2) * FX_SH_G) >> 16) + (2 << 16))), sine(ph2 >> 1));
        shv = m16(m16(shim, 11796), g1 + g2); /* shim x 0.18 */
      } else if (F.shActive) {
        lclear(&F.sh), F.gph = 0, F.shActive = 0;
      }
      for (int k = 0; k < 8; k++) {
        lpush(&F.fdn[k], m15(g[k], o[k] - sum) + ((k & 1 ? -s : s) >> 1) + (k < 2 ? m15(shv, g[k]) : 0));
      }
      const int32_t rm = m15(m30(rvMix, F.rvGate), 22938); /* x 0.7 */
      wl = m15(rm, o[0] - o[2] + o[4] - o[6]), wr = m15(rm, o[1] - o[3] + o[5] - o[7]);
    } else if (rvWas) {
      clear_reverb();
    }
    FXLAP(P8_PR_FXR);
    /* back to the full rate: linear interpolation of the half-rate outputs */
    int32_t el = yl + wl, er = yr + wr;
    out[2 * i] = L[0] + ((F.dyl + el) >> 1);
    out[2 * i + 1] = R[0] + ((F.dyr + er) >> 1);
    out[2 * i + 2] = L[1] + el;
    out[2 * i + 3] = R[1] + er;
    F.dyl = el, F.dyr = er;
  }
  F.pos += (uint32_t)n;
}
