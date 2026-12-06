/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PRO8 for the FM-1: the PRO-800 patch, decoded SysEx data (format 0x6F, firmware 1.4.6), as PRO8's dsp/p800_patch.h,
 * and the PRO-800 MIDI map of PRO8's core/pro8_core.cpp (FIELDS, STEP_CC). (C) 2026 mtzvfilm, PRO8
 * https://github.com/mtzvfilm/PRO8 */
#pragma once
#include <stdint.h>

#define P8_PATCH_BYTES 173

/* continuous fields (0..65535), in PRO8's each_cont() order */
enum {
  C_FREQ_A,
  C_VOL_A,
  C_PW_A,
  C_FREQ_B,
  C_VOL_B,
  C_PW_B,
  C_FINE_B,
  C_CUTOFF,
  C_RES,
  C_FENV_AMT,
  C_FE_A,
  C_FE_D,
  C_FE_S,
  C_FE_R,
  C_AE_A,
  C_AE_D,
  C_AE_S,
  C_AE_R,
  C_PM_ENV,
  C_PM_OSCB,
  C_LFO_FREQ,
  C_LFO_AMT,
  C_GLIDE,
  C_AMP_VEL,
  C_FILT_VEL,
  C_MOD_DELAY,
  C_VIB_SPEED,
  C_VIB_AMT,
  C_DETUNE,
  C_NOISE,
  C_VCA_AT,
  C_VCF_AT,
  C_LFO_AT,
  C_PITCH_RANGE,
  NC
};
/* stepped fields */
enum {
  S_SAW_A,
  S_TRI_A,
  S_SQR_A,
  S_SAW_B,
  S_TRI_B,
  S_SQR_B,
  S_SYNC,
  S_PM_FREQ,
  S_PM_FILT,
  S_LFO_SHAPE,
  S_LFO_RANGE,
  S_LFO_TARGET,
  S_KEYTRK,
  S_FE_SHAPE,
  S_FE_SPEED,
  S_AE_SHAPE,
  S_UNISON,
  S_BEND_TARGET,
  S_MW_AMT,
  S_FREQMODE_A,
  S_FREQMODE_B,
  S_MW_TARGET,
  S_AE_SPEED,
  S_VOICE_SPREAD,
  S_KBD_REF,
  S_GLIDE_MODE,
  S_ARP,
  NS
};

/* byte offsets in the decoded patch */
static const uint8_t P8_C_OFF[NC] = {5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 31, 29, 27, 25, 39, 37, 35, 33, 41, 43, 45, 47, 49, 51, 53, 76, 78, 80, 82, 142, 144, 146, 166, 171};
static const uint8_t P8_S_OFF[NS] = {55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 84, 148, 168, 169, 170, 149};
#define P8_UNISON_PATTERN 87 /* 7 bytes */
#define P8_NAME 150          /* 16 bytes */

typedef struct {
  int32_t c[NC]; /* 0..65535, Q8 (the knob glide moves in between) */
  uint8_t s[NS];
  uint8_t unison_pattern[7];
} p8_patch;

static inline int32_t p8_u16(const uint8_t *d, int o) { return d[o] | (d[o + 1] << 8); }

/* Patch::parse: d = decoded patch data, 173 bytes */
static inline void p8_patch_parse(p8_patch *p, const uint8_t *d) {
  for (int i = 0; i < NC; i++) {
    p->c[i] = p8_u16(d, P8_C_OFF[i]) << 8;
  }
  for (int i = 0; i < NS; i++) {
    p->s[i] = d[P8_S_OFF[i]];
  }
  for (int i = 0; i < 7; i++) {
    p->unison_pattern[i] = d[P8_UNISON_PATTERN + i];
  }
}

/* the PRO-800 MIDI map (PRO8 FIELDS: continuous parameters with a CC; STEP_CC: stepped ones, value * N / 128) */
typedef struct {
  uint8_t cc, off;
} p8_cc_field;
static const p8_cc_field P8_CC_CONT[] = {
  {8, 5}, {9, 7}, {10, 9}, {11, 11}, {12, 13}, {13, 15}, {14, 17}, {15, 19}, {16, 21}, {17, 23}, {18, 25}, {19, 27}, {20, 29}, {21, 31}, {22, 33}, {23, 35}, {24, 37}, {25, 39}, {26, 41}, {27, 43}, {28, 45}, {29, 47}, {30, 49}, {31, 51}, {32, 53}, {33, 76}, {37, 142},
};
typedef struct {
  uint8_t cc, off, n;
} p8_cc_step;
static const p8_cc_step P8_CC_STEP[] = {
  {48, 55, 2}, {49, 56, 2}, {50, 57, 2}, {51, 58, 2}, {52, 59, 2}, {53, 60, 2}, {54, 61, 2}, {55, 62, 2}, {56, 63, 2}, {65, 71, 2}, {60, 67, 3}, {57, 64, 6},
};
/* CC 74 / 75 / 76: LFO destination bits 1 (freq) / 2 (filter) / 4 (PW), on at >= 64 */
