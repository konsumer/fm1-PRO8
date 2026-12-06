#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""PRO8 for the FM-1: the integer tables and the factory bank.

  python3 tools/gen_pro8.py      writes src/p800_tables.h and src/p800_bank.h

The FM-1 has no FPU, so every law of PRO8's engine (dsp/p800_tables.h, dsp/p800_tables_gen.h and the constants of
dsp/p800_engine.cpp / dsp/p800_fx.h, https://github.com/mtzvfilm/PRO8, (C) 2026 mtzvfilm, GPL-3.0-or-later) is
copied here as it is, in floating point, and written out as fixed point: log2 in Q16, levels in Q30, cents in Q8,
signals in Q22. Change a law here, not in the generated header.
"""

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SR = 44100.0  # the FM-1's rate (PRO8 runs at 2 x 48 kHz; here there is no oversampling)
CR = 8  # control rate: pitch, filter coefficients, envelopes are updated every CR samples
SR2 = SR / 2  # delay and reverb run at half rate (memory)

# ---------------------------------------------------------------- PRO8 dsp/p800_tables.h (verbatim)
PW_HIGH = [(0, 0.9192), (2580, 0.8862), (5160, 0.8528), (7740, 0.8174), (10320, 0.7859), (12901, 0.7520), (15481, 0.7186), (18061, 0.6846), (20641, 0.6512), (23221, 0.6183), (25801, 0.5843), (28381, 0.5504), (30961, 0.5165), (33542, 0.4855), (36122, 0.4526), (38702, 0.4202), (41282, 0.3862), (43862, 0.3533), (46442, 0.3209), (49022, 0.2874), (51602, 0.2545), (54182, 0.2211), (56763, 0.1876), (59343, 0.1552), (61923, 0.1213), (64503, 0.0878), (65535, 0.0734)]  # fmt: skip
NOISE_DB = [(0, -120), (4096, -40), (8192, -26.8), (16384, -14.9), (32768, -5.8), (49152, -2.7), (65535, 0)]
CUTOFF_HZ = [(0, 30), (2048, 48), (4096, 71), (6143, 102), (8191, 123), (10239, 158.5), (12287, 195.2), (14335, 240.5), (16383, 286.9), (18431, 347.8), (20479, 428.5), (22527, 519.5), (24575, 609.9), (26623, 716.0), (28671, 882.1), (30719, 1069.4), (32767, 1296.5), (34815, 1571.7), (36863, 1967.6), (38911, 2310.0), (40959, 2891.8), (43007, 3505.8), (45055, 4459.7), (47103, 5494.0), (49151, 6989.0), (51199, 8472.9), (53247, 10606.9), (55295, 15841.4), (57343, 20809.0), (59391, 25635.3), (61439, 34772.3), (63487, 50292.3), (65535, 60000)]  # fmt: skip
ATT_T_FAST = [(0, 0.002615), (8192, 0.0065375), (16384, 0.022228), (24576, 0.06276), (32768, 0.12029), (40960, 0.29942), (49152, 0.63675), (57344, 1.0957), (65535, 1.5952)]  # fmt: skip
ATT_T_SLOW = [(0, 0.0039225), (8192, 0.035303), (16384, 0.14775), (24576, 0.4354), (32768, 0.84072), (40960, 2.0962), (49152, 4.469), (57344, 7.6818), (65535, 11.15)]  # fmt: skip
DEC_T_FAST = [(0, 0.0011165), (8192, 0.004466), (16384, 0.0203), (24576, 0.0609), (32768, 0.11957), (40960, 0.29658), (49152, 0.63833), (57344, 1.0973), (65535, 1.5992)]  # fmt: skip
DEC_T_SLOW = [(0, 0.004466), (8192, 0.036134), (16384, 0.14657), (24576, 0.43422), (32768, 0.84133), (40960, 2.1021), (49152, 4.4863), (57344, 7.713), (65535, 11.246)]  # fmt: skip
REL_T_FAST = [(0, 0.0169), (8192, 0.0193), (16384, 0.0284), (24576, 0.069), (32768, 0.128), (40960, 0.308), (49152, 0.647), (57344, 1.107), (65535, 1.61)]  # fmt: skip
REL_T_SLOW = [(0, 0.0113), (8192, 0.0429), (16384, 0.156), (24576, 0.444), (32768, 0.849), (40960, 2.11), (49152, 4.5), (57344, 7.72), (65535, 11.2)]  # fmt: skip
SUSTAIN = [(0, 0), (5240, 0.002), (8192, 0.088), (16384, 0.217), (24576, 0.348), (32768, 0.479), (40960, 0.610), (49152, 0.740), (57344, 0.870), (65535, 1.0)]  # fmt: skip
LFO_HZ_FAST = [(0, 0.1424), (3612, 0.2034), (6708, 0.2705), (10320, 0.3574), (13933, 0.4702), (17029, 0.5966), (20641, 0.7891), (24253, 1.039), (27349, 1.322), (30961, 1.743), (34574, 2.296), (38186, 3.024), (41282, 3.841), (44894, 5.053), (48506, 6.656), (51602, 8.496), (55215, 11.09), (58827, 14.79), (61923, 18.15), (65535, 23.49)]  # fmt: skip
LFO_HZ_SLOW = [(0, 0.0391), (8192, 0.0448), (16384, 0.0643), (24576, 0.1336), (32768, 0.251), (40960, 0.439), (49152, 0.882), (57344, 1.655), (65535, 3.097)]  # fmt: skip
LFO_PP_CENTS = [(0, 0), (4096, 367), (8192, 747), (16384, 1491), (32768, 2924), (49152, 4408), (65535, 5720)]
MOD_DELAY_S = [(0, 0), (15480, 0.15), (30960, 0.92), (46440, 2.85), (65535, 10.0)]
VIB_HZ = [(0, 0.33), (16384, 1.14), (32768, 3.99), (49152, 12.48), (65535, 33.3)]
GLIDE_T = [(0, 0), (8192, 0.01), (16384, 0.067), (32768, 0.378), (40960, 0.944), (49152, 2.0), (57344, 3.43), (65535, 5.0)]
DETUNE_SLOPE = [0.8097, -0.8038, 1.6204, -1.6051, 2.3761, -2.3487, 3.1469, -3.0885]
DETUNE_OFS = [-0.22, 4.21, 0.14, 3.62, 0.32, 3.32, 0.90, 3.60]
PM_FREQ_AMT = [(0, 0), (8256, 0.044), (16512, 0.181), (24768, 0.324), (33024, 0.468), (41280, 0.609), (49536, 0.750), (57792, 0.887), (65535, 1.013)]  # fmt: skip
VOICE_CUTOFF = [0.99987, 0.99949, 0.99338, 0.99849, 0.99125, 0.99477, 0.99500, 0.98807]
VOICE_CSLOPE = [0.00142, 0.00264, 0.00433, 0.00603, 0.00819, 0.01033, 0.01338, 0.01794]
PITCH_DEV = [(0, 300), (24, 136.2), (31, 52.2), (36, 20.2), (43, 16.2), (48, 14.2), (55, 9.2), (60, 6.2), (67, 1.2), (72, -1.8), (79, -6.8), (84, -10.8), (91, -15.8), (96, -19.8), (127, -40)]  # fmt: skip
OSC_DEV = [
  [[-1.25, 0.35, 1.40], [4.00, -0.05, -2.73], [2.00, -0.84, -2.90], [-1.98, -0.30, 1.03], [1.92, 0.31, -1.24], [0.97, -0.17, -1.03], [-1.39, -0.16, 0.33], [-1.47, -0.62, 0.38]],
  [[-3.43, 1.11, 3.02], [4.13, 0.49, -1.60], [5.80, -0.21, -3.99], [-0.47, 0.96, 1.89], [-4.04, -0.59, 1.59], [-0.99, -0.05, 0.58], [-0.08, -0.04, 0.36], [-3.72, -0.20, 2.89]],
]  # fmt: skip
OUT_GAIN_CAL = 0.0827
OUT_HP_HZ = 9.9
# dsp/p800_tables_gen.h
FREE_CENTS = [(0.0, -3436.6), (2048.0, -3226.7), (4095.9, -3019.4), (6143.9, -2814.9), (8191.9, -2613.9), (10239.8, -2434.7), (12287.8, -2225.5), (14335.8, -1999.3), (16383.8, -1773.9), (18431.7, -1552.7), (20479.7, -1329.2), (22527.7, -1106.8), (24575.6, -880.8), (26623.6, -658.0), (28671.6, -433.5), (30719.5, -209.8), (32767.5, 12.9), (34815.5, 234.7), (36863.4, 460.1), (38911.4, 685.0), (40959.4, 908.9), (43007.3, 1128.0), (45055.3, 1352.0), (47103.3, 1577.8), (49151.2, 1802.8), (51199.2, 2023.7), (53247.2, 2246.9), (55295.2, 2469.3), (57343.1, 2695.1), (59391.1, 2917.4), (61439.1, 3141.6), (63487.0, 3364.8), (65535.0, 3587.4)]  # fmt: skip
VOICE_RES_K = [1.0097, 1.0109, 0.9748, 0.9984, 0.9961, 0.9743, 0.9869, 0.9547]
FILT_FC_MIDI = [16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120]
# dsp/p800_engine.cpp
EXP_ATT_TARGET, EXP_ATT_TAU = 1.2, 0.66
EXP_FALL_UNDER, EXP_FALL_TAU = 0.05, 0.46
SYNC_DELTA = 0.14
OUT_LP_HZ = 17000.0
PW_CV_HZ = 14.0
FENV_T = 1.07
TRI_SKEW_T = [(24, 0.0014), (36, 0.0020), (48, 0.0030), (60, 0.0031), (72, 0.0035), (84, 0.0030), (96, 0.0030)]
TRI_AMP, SQR_AMP, NOISE_FULL = 1.39, 0.82, 0.365
VCA_RING_F, VCA_RING_Q, VCA_RING_K = 1.2, 0.5, -0.07
NOISE_LP_HZ = 40000.0
VOICE_NOISE, CIRCUIT_NOISE = 2.2e-3, 3e-4
GB_KNOB0 = 70
GB_R, GB_RHF, GB_RQ, GB_C1_HZ, GB_WC_SCALE, GB_LEAK_HZ, GB_KSLOPE = 1.0, 0.70, 0.30, 1.6, 1.13, 0.5, 0.015
CV_RC_HZ, FSLEW_TAU, FSLEW_OCT = 723.4, 0.015, 1.0
GB_WC_MIN, GB_WC_MAX = 39.4, 36000.0
GB_WARP_F, GB_WARP_N = 35000.0, 3.0
MIX_HP_HZ, MIX_OTA_K = 6.0, 0.1
VCO_MIN_HZ = 5.0
DRIFT_TAU, DRIFT_C = 90.0, 0.25
AMP_ATT_START = -0.02
ASLEW_TAU, ASLEW_V = 0.03, 0.06
GB_RES_VT, GB_IN_VS, GB_STG2, GB_STG_VS, GB_CELL_E = 4.5, 2.6, 16.0, 6.0, 0.4
GB_FC_RAW = [135.6, 197.6, 288.1, 422.1, 618.2, 906.0, 1326.8, 1942.1, 2861.4, 4234.0, 6291.0, 9473.6, 15644.4, 26018.3]
GB_RES_K = [(0, 0.21), (8256, 0.54), (16513, 0.88), (24769, 1.12), (33026, 1.45), (41282, 1.74), (49538, 1.99), (57795, 2.26), (65535, 2.51)]  # fmt: skip
PMF_DC, PMF_AC, PMF_SQ = 2.03, 0.56, 0.69
PMA_DC, PMA_AC, PMA_SQ = 0.697, 0.24, 0.241
PM_TRI = 1.03
EDGE_DLY = 4e-6
MW_AMT = [0.03, 0.125, 0.5, 1.0]
KT = [0.0, 0.47, 0.945]


def ftanh(x):  # PRO8's rational tanh
  if x > 3:
    return 1.0
  if x < -3:
    return -1.0
  x2 = x * x
  return x * (27 + x2) / (27 + 9 * x2)


# ---------------------------------------------------------------- writers
L = []


def q(v, bits):
  r = int(round(v * (1 << bits)))
  assert -(2**31) <= r < 2**31, (v, bits)
  return r


def define(name, v, comment=""):
  L.append(f"#define {name} {v}" + (f" /* {comment} */" if comment else ""))


def arr(ctype, name, vals, per=8):
  L.append(f"static const {ctype} {name}[{len(vals)}] = {{")
  for i in range(0, len(vals), per):
    L.append("  " + ", ".join(str(v) for v in vals[i : i + per]) + ",")
  L.append("};")


def ptab(name, pts, fx, fy):
  """a piecewise-linear law as {x, y, slope}: interp() of PRO8 without a division (slope = dy / dx in Q16)"""
  xs = [fx(x) for x, _ in pts]
  ys = [fy(y) for _, y in pts]
  rows = []
  for i in range(len(xs)):
    k = 0
    if i + 1 < len(xs):
      k = int(round((ys[i + 1] - ys[i]) * 65536 / (xs[i + 1] - xs[i])))
      assert -(2**31) <= k < 2**31, (name, i)
    rows.append(f"{{{xs[i]}, {ys[i]}, {k}}}")
  L.append(f"static const p8_pt {name}[{len(rows)}] = {{" + ", ".join(rows) + "};")


def l2(v):
  return q(math.log2(v), 16)


def opc(c):  # one-pole coefficient 1 - exp(-c), Q30
  return q(1.0 - math.exp(-c), 30)


# ---------------------------------------------------------------- p800_tables.h
L.append("/* SPDX-License-Identifier: GPL-3.0-or-later */")
L.append("/* generated by tools/gen_pro8.py from PRO8's measured laws (https://github.com/mtzvfilm/PRO8, (C) 2026 mtzvfilm): do not edit */")
L.append("#pragma once")
L.append("#include <stdint.h>")
L.append("typedef struct {\n  int32_t x, y, k;\n} p8_pt;")
define("P8_SR", int(SR))
define("P8_CR", CR, "control rate: samples per control tick")
define("P8_SR2", int(SR2), "delay and reverb rate")

# math tables
arr("uint32_t", "EXP2_T", [int(round(2 ** (i / 256) * (1 << 30))) for i in range(257)])
arr("int32_t", "LOG2_T", [q(math.log2(1 + i / 256), 16) for i in range(257)])
arr("uint32_t", "RECIP_T", [int(round((1 << 30) / (1 + i / 256))) for i in range(257)])
# 1 - exp(-2^l), l = -24 .. +4 in 1/16
OPC_L0, OPC_STEP = -24, 16
arr("int32_t", "OPC_T", [opc(2 ** (OPC_L0 + i / OPC_STEP)) for i in range((4 - OPC_L0) * OPC_STEP + 1)])
define("OPC_L0", OPC_L0)
define("OPC_N", (4 - OPC_L0) * OPC_STEP + 1)
# TPT pole gain g / (1 + g), g = tan(pi f), f = 2^l (cycles per sample), l = -16 .. log2(0.45) in 1/32
TPT_L0 = -16
tpt = []
i = 0
while True:
  f = 2 ** (TPT_L0 + i / 32)
  if f > 0.45:
    break
  g = math.tan(math.pi * f)
  tpt.append(q(g / (1 + g), 30))
  i += 1
arr("int32_t", "TPT_T", tpt)
define("TPT_L0", TPT_L0)
define("TPT_N", len(tpt))
define("L2_045", l2(0.45))
define("L2_042", l2(0.42))
# ftanh (PRO8's rational tanh), x 0..3 in 1/64; its secant gain ftanh(z)/z, z 0..8 in 1/64
arr("int32_t", "FTANH_T", [q(ftanh(i / 64), 30) for i in range(3 * 64 + 2)])
arr("int32_t", "FSEC_T", [q(1.0 if i == 0 else ftanh(i / 64) / (i / 64), 30) for i in range(8 * 64 + 2)])
# tanh (the delay's saturation), x 0..4 in 1/64
arr("int32_t", "TANH_T", [q(math.tanh(i / 64), 30) for i in range(4 * 64 + 2)])
# V3320 gain cell: h(z) = 0.5 (z + sqrt(z^2 + e^2)), z -8 .. 8 in 1/32, Q22
arr("int32_t", "CELLH_T", [q(0.5 * (z + math.sqrt(z * z + GB_CELL_E**2)), 22) for z in [-8 + i / 32 for i in range(16 * 32 + 2)]])
define("CELL_C0", q(0.5 * (1.0 + math.sqrt(1.0 + GB_CELL_E**2)), 22))


# V3320 exponential converter compression: W(x) = log2 warp(2^x), and the knob's unwarp U(x) = log2 wl0 (x = log2 Hz), 0..24 in 1/16
def warp(w):
  return w / (1.0 + (w / GB_WARP_F) ** GB_WARP_N) ** (1.0 / GB_WARP_N)


def unwarp(wk):
  r = min(0.95, (wk / GB_WARP_F) ** GB_WARP_N)
  return wk / (1.0 - r) ** (1.0 / GB_WARP_N)


arr("int32_t", "WARP_T", [l2(warp(2 ** (i / 16))) for i in range(24 * 16 + 2)])
arr("int32_t", "UNWARP_T", [l2(unwarp(2 ** (i / 16))) for i in range(24 * 16 + 2)])
# velocity laws: (v / 127)^1.15 (VCA), Q15
arr("int32_t", "VELPOW_T", [q((v / 127) ** 1.15, 15) for v in range(128)])
# tri skew trough (phase Q32 offset from 0.5), x = MIDI note Q8
ptab("TRI_SKEW_P", TRI_SKEW_T, lambda x: x * 256, lambda y: int(round(y * 2**32)))

# measured laws (x: knob 0..65535)
ptab("PW_HIGH_P", PW_HIGH, int, lambda y: q(y, 30))
ptab("NOISE_L2_P", NOISE_DB, int, lambda y: q(y * math.log2(10) / 20, 16))  # dB -> log2 amplitude (linear in dB = linear in log2)
ptab("CUTOFF_L2_P", CUTOFF_HZ, int, l2)  # interp(.., true): linear in log2
for nm, t in (
  ("ATT_FAST", ATT_T_FAST),
  ("ATT_SLOW", ATT_T_SLOW),
  ("DEC_FAST", DEC_T_FAST),
  ("DEC_SLOW", DEC_T_SLOW),
  ("REL_FAST", REL_T_FAST),
  ("REL_SLOW", REL_T_SLOW),
):
  ptab(nm + "_P", t, int, l2)
ptab("SUSTAIN_P", SUSTAIN, int, lambda y: q(y, 30))
ptab("LFO_FAST_P", LFO_HZ_FAST, int, l2)
ptab("LFO_SLOW_P", LFO_HZ_SLOW, int, l2)
ptab("LFO_PP_P", LFO_PP_CENTS, int, lambda y: q(y, 8))
ptab("MOD_DELAY_P", MOD_DELAY_S, int, lambda y: int(round(y * SR)))
ptab("VIB_P", VIB_HZ, int, l2)
ptab("GLIDE_P", GLIDE_T, int, lambda y: int(round(y * SR)))
ptab("PM_FREQ_AMT_P", PM_FREQ_AMT, int, lambda y: q(y, 16))
ptab("FREE_CENTS_P", FREE_CENTS, lambda x: int(round(x)), lambda y: q(y - 14.0, 8))  # + FREE_CORR (-14 c everywhere)
ptab("PITCH_DEV_P", PITCH_DEV, lambda x: x * 256, lambda y: q(y, 8))
ptab("GB_RES_K_P", GB_RES_K, int, lambda y: q(y, 28))
arr("int32_t", "DETUNE_SLOPE_Q8", [q(v, 8) for v in DETUNE_SLOPE])
arr("int32_t", "DETUNE_OFS_Q8", [q(v, 8) for v in DETUNE_OFS])
arr("int32_t", "VOICE_CUTOFF_L2", [l2(v) for v in VOICE_CUTOFF])
arr("int32_t", "VOICE_CSLOPE_Q16", [q(v, 16) for v in VOICE_CSLOPE])
arr("int32_t", "VOICE_RES_K_Q28", [q(v - 1.0, 28) for v in VOICE_RES_K])
L.append("static const int32_t OSC_DEV_Q8[2][8][3] = {")
for k in range(2):
  L.append("  {" + ", ".join("{" + ", ".join(str(q(c, 8)) for c in v) + "}" for v in OSC_DEV[k]) + "},")
L.append("};")
arr("int32_t", "GB_FC_L2", [l2(v) for v in GB_FC_RAW])
arr("int32_t", "MW_AMT_Q16", [q(v, 16) for v in MW_AMT])
arr("int32_t", "KT_Q16", [q(v, 16) for v in KT])

# constants
dt = 1.0 / SR
define("L2_INC_A440", l2(440.0 / SR * 2**32), "log2 of the phase step of A440")
define("L2_INC_MIN", l2(VCO_MIN_HZ / SR * 2**32), "VCO floor")
define("INC_MAX", int(0.45 * 2**32))
define("L2_SR", l2(SR))
define("L2_DT_CR", l2(CR / SR), "log2 seconds of a control tick")
define("L2_EXP_ATT_TAU", l2(EXP_ATT_TAU))
define("L2_EXP_FALL_TAU", l2(EXP_FALL_TAU))
define("L2_FENV_T", l2(FENV_T))
define("EXP_ATT_TGT", q(EXP_ATT_TARGET, 30))
define("EXP_FALL_UND", q(EXP_FALL_UNDER, 30))
define("AMP_ATT_START", q(AMP_ATT_START, 30))
define("ENV_EPS", q(1e-4, 30))
define("VCA_C", q(1.0 - math.exp(-dt / 0.000665), 30), "VCA control smoothing (firmware)")
define("CV_RC_C", q(1.0 - math.exp(-2 * math.pi * CV_RC_HZ * dt), 30), "S&H RC 723 Hz, per sample")
define("CV_RC_CR", q(1.0 - math.exp(-2 * math.pi * CV_RC_HZ * dt * CR), 30), "the same, per control tick")
define("FSLEW_CR", q(1.0 - math.exp(-dt * CR / FSLEW_TAU), 30))
define("FSLEW_OCT_Q16", q(FSLEW_OCT, 16))
define("ASLEW_C", q(1.0 - math.exp(-dt / ASLEW_TAU), 30))
define("ASLEW_V_Q30", q(ASLEW_V, 30))
define("MIX_KH", q(1.0 - math.exp(-2 * math.pi * MIX_HP_HZ * dt), 30))
define("MIX_OTA_K_Q", q(MIX_OTA_K, 30))
c11 = 1.0 - math.exp(-2 * math.pi * 11000.0 * dt)
noise_norm = 1.0 / math.sqrt(c11 / (2 - c11))
define("NOISE_C", q(1.0 - math.exp(-2 * math.pi * NOISE_LP_HZ * dt), 30))
define("NOISE_AMP_Q28", q(NOISE_FULL * noise_norm, 28), "NOISE_FULL x noise_norm")
define("HISS_Q22", q(math.sqrt(VOICE_NOISE**2 + CIRCUIT_NOISE**2), 22), "VOICE_NOISE and CIRCUIT_NOISE, one generator")
g = math.tan(math.pi * VCA_RING_F * dt * CR)
R = 0.5 / VCA_RING_Q
define("RING_G", q(g, 30))
define("RING_2R_G", q(2 * R + g, 28))
define("RING_D", q(1.0 / (1 + 2 * R * g + g * g), 30))
define("RING_K", q(VCA_RING_K, 30))
define("PW_CV_CR", q(1.0 - math.exp(-2 * math.pi * PW_CV_HZ * dt * CR), 30))
nc = 1.0 - math.exp(-2 * math.pi * 40.0 * dt * CR)
define("LFO_NC_CR", q(nc, 30))
define("LFO_NSCALE", q(0.36 / 0.577 / math.sqrt(nc / (2 - nc)), 16), "noise LFO: sd 0.36, ~40 Hz wide")
define("OUT_HPA", q(1.0 / (1.0 + 2 * math.pi * OUT_HP_HZ * dt), 30))
w1 = math.tan(math.pi * min(OUT_LP_HZ, 0.45 * SR) / SR)
define("OUT_LP_B", q(w1 / (1 + w1), 30))
define("OUT_LP_A", q((w1 - 1) / (w1 + 1), 30))
define("OUT_GAIN_Q30", q(OUT_GAIN_CAL, 30))
define("KNOB_KG", q(1.0 - math.exp(-2 * CR * dt / 0.010), 30), "knob glide: one-pole ~10 ms, every 2 control ticks")
T = 32 * CR * dt
a = math.exp(-T / DRIFT_TAU)
define("DRIFT_A", q(a, 30), "VCO drift, every 32 control ticks")
define("DRIFT_B_Q24", q(DRIFT_C * math.sqrt(1 - a * a), 24), "cents Q24 (x gauss Q16 >> 16)")
define("TRI_AMP_Q22", q(TRI_AMP, 22))
define("SQR_AMP_Q22", q(SQR_AMP, 22))
define("TRI_AMP2_Q28", q(2 * TRI_AMP, 28 - 2), "2 TRI_AMP, Q26 (x 1/r Q30 -> Q28 via >> 28)")
define("SYNC_DELTA_Q32", int(SYNC_DELTA * 2**32))
define("EDGE_K", q(EDGE_DLY * SR, 30), "pulse edge delay: phase per phase step")
define("PW_LO", int(0.02 * 2**32))
define("PW_HI", int(0.98 * 2**32))
define("PMA_DC_Q16", q(PMA_DC, 16))
define("PMA_AC_Q16", q(PMA_AC, 16))
define("PMA_SQ_Q16", q(PMA_SQ, 16))
define("PMF_DC_Q16", q(PMF_DC, 16))
define("PMF_AC_Q16", q(PMF_AC, 16))
define("PMF_SQ_Q16", q(PMF_SQ, 16))
define("PM_TRI_Q16", q(PM_TRI, 16))
define("L2_GB_KNOB0", l2(GB_KNOB0))
define("L2_WC_SCALE", l2(GB_WC_SCALE))
define("L2_WC_MIN", l2(GB_WC_MIN))
define("L2_WC_MAX", l2(min(GB_WC_MAX, 0.42 * SR)))
define("L2_RQ", l2(GB_RQ))
define("L2_1000", l2(1000.0))
define("KSLOPE_Q16", q(GB_KSLOPE, 16))
define("L2_LEAK", l2(GB_LEAK_HZ))
gh = math.tan(math.pi * GB_C1_HZ * dt)
define("GB_GH", q(gh / (1 + gh), 28))
define("GB_C1", q(1 - gh / (1 + gh), 28))
define("GB_RHF_Q28", q(GB_RHF, 28))
define("GB_RR_Q28", q(GB_R - GB_RHF, 28))
define("GB_RES_IVT", q(1.0 / GB_RES_VT, 28))
define("GB_IN_VS_Q22", q(GB_IN_VS, 22))
define("GB_IN_IVS", q(1.0 / GB_IN_VS, 28))
define("GB_STG_VS_Q22", q(GB_STG_VS, 22))
define("GB_STG_IVS", q(1.0 / GB_STG_VS, 28))
define("GB_STG2_Q22", q(GB_STG2, 22))
define("GB_STG2_I", q(1.0 / GB_STG2, 28))

# ---------------------------------------------------------------- effects (dsp/p800_fx.h)
PL = [0.0213, 0.0279, 0.0331, 0.0397, 0.0437, 0.0491, 0.0553, 0.0617]
DF = [0.0047, 0.0036, 0.0127, 0.0093]
arr("int32_t", "FDN_BASE_Q16", [q(v * SR2, 16) for v in PL])
arr("int32_t", "FDN_LEN", [int(v * 2.6 * SR2) + 128 for v in PL])
define("FDN_TOTAL", sum(int(v * 2.6 * SR2) + 128 for v in PL))
arr("int32_t", "DIF_LEN", [int(v * SR2) for v in DF])
define("FX_GATE_A", q(1.0 - math.exp(-1.0 / (0.008 * SR)), 30))
define("FX_GATE_A2", q(1.0 - math.exp(-1.0 / (0.008 * SR2)), 30))
define("FX_BBD_A", q(1.0 - math.exp(-2 * math.pi * min(9000.0, 0.45 * SR) / SR), 30))
define("FX_HP_A", q(1.0 - math.exp(-2 * math.pi * 70.0 / SR2), 30))
define("FX_DLGLIDE0", q(1.0 - math.exp(-4.0 / SR2), 30))
define("FX_DLGLIDE1", q(1.0 - math.exp(-20.0 / SR2), 30))
define("L2_SR2", l2(SR2))
define("L2_2PI", l2(2 * math.pi))
define("L2_200", l2(200.0))
define("L2_DL_FREE0", l2(0.01 * SR2), "free delay: 0.01 s x 200^u")
define("L2_3LOG10", l2(3 * math.log2(10)))
define("L2_6", l2(6.0))
define("L2_5", l2(5.0))
define("L2_7", l2(7.0))
define("L2_012", l2(0.12))
define("L2_1500", l2(1500.0))
define("L2_900", l2(900.0))
define("L2_2500", l2(2500.0))
define("L2_12000", l2(12000.0))
define("L2_8000", l2(8000.0))
define("L2_6000", l2(6000.0))
define("L2_4", l2(4.0))
define("FX_CH_BASE_Q16", q(3.6e-3 * SR, 16))
define("FX_CH_DEP1_Q16", q(1.6e-3 * SR, 16))
define("FX_CH_DEP2_Q16", q(2.2e-3 * SR, 16))
define("FX_WOB_TAPE1_Q16", q(0.0011 * SR2, 16))
define("FX_WOB_TAPE2_Q16", q(0.00018 * SR2, 16))
define("FX_WOB_BBD_Q16", q(0.0007 * SR2, 16))
define("FX_DL_R_OFS_Q16", q(0.011 * SR2, 16))
define("FX_RV_MOD0_Q16", q(0.0003 * SR2, 16))
define("FX_RV_MOD1_Q16", q(0.0006 * SR2, 16))
define("FX_RV_MOD2_Q16", q(0.0024 * SR2, 16))
define("FX_PRE_MAX", int(0.25 * SR2) + 8)
define("FX_SH_LEN", int(0.2 * SR2) + 8)
define("FX_SH_G", int(0.1 * SR2))
define("FX_CH_LEN", 2048)
define("FX_DL_LEN", 32768, "delay line (half rate): 1.486 s")
define("FX_DL_MAX", 32768 - 16, "longest delay, half-rate samples")
for name, hz in (("FX_INC_055", 0.55), ("FX_INC_58", 5.8), ("FX_INC_03", 0.3), ("FX_INC_035", 0.35), ("FX_INC_08", 0.8)):
  define(name, int(round(hz / SR2 * 2**32)))
define("FX_INC_05", int(round(0.5 / SR * 2**32)), "chorus LFO 1 (x rmul), full rate")
define("FX_INC_083", int(round(0.83 / SR * 2**32)))
define("LFO_SYNC_K", int(round(2**32 * 24 / (6000 * SR) * 65536)), "bpm100 x this >> 16 / ticks: LFO phase step")
define("ARP_LEN_K", int(round(4 * 60 * SR * 100 / 24)), "ticks x this / bpm100: arp step, Q2 samples")
define("FX_SH_INC", int(round(2**32 / (0.1 * SR2))))

Path(ROOT / "src/p800_tables.h").write_text("\n".join(L) + "\n")

# ---------------------------------------------------------------- the factory bank: tools/pro8/A.syx (PRO8's 100-patch bank)
HDR = bytes([0xF0, 0x00, 0x20, 0x32, 0x00, 0x01, 0x24, 0x00])
FXHDR = bytes([0xF0, 0x7D, ord("P"), ord("8"), ord("F"), ord("X"), 0x01])
FX_DEFAULT = [0, 0, 32768, 32768, 32768, 0, 0, 65535, 26000, 3 * 5958 + 100, 23000, 32768, 16384, 0, 21846, 36000, 9830, 26214, 16384, 0]


def dec87(d):
  o = []
  for i in range(0, len(d), 8):
    msb = d[i]
    for j in range(1, 8):
      if i + j < len(d):
        o.append(d[i + j] | (((msb >> (j - 1)) & 1) << 7))
  return o


def normalize_patch(d):  # core/pro8_core.cpp normalize_patch
  if len(d) < 150:
    return d
  ok = len(d) >= 173 and d[4] == 0x6F
  for k in range(150, 166):
    if ok and d[k] != 0 and (d[k] < 32 or d[k] > 126):
      ok = False
  if ok:
    return d[:173]
  k = 150
  while k < len(d) and k < 166 and 32 <= d[k] < 127:
    k += 1
  j = k + 1 if (k < len(d) and d[k] == 0) else k
  lfo_at = 0
  if j + 1 < len(d) and d[j] < 128 and d[j + 1] < 128 and (d[j] | d[j + 1]) and j + 1 < 168:
    lfo_at = d[j] | (d[j + 1] << 8)
  o = d[:150] + [d[q] if q < k else 0 for q in range(150, 166)]
  if d[4] == 0x6F:
    o += [lfo_at & 255, lfo_at >> 8, 0, 0, 0, 0, 0]
  else:
    o += [lfo_at & 255, lfo_at >> 8, 0, 3, 0, 0x00, 0x60]
  if d[4] == 0x6E:
    la = max(0, (o[47] | (o[48] << 8)) - 2048)
    o[47], o[48] = la & 255, la >> 8
  o[4] = 0x6F
  return o


raw = (ROOT / "tools/pro8/A.syx").read_bytes()
patches, fxs, nums = [], [], []
i = 0
while i < len(raw):
  if raw[i] != 0xF0:
    i += 1
    continue
  j = i
  while j < len(raw) and raw[j] != 0xF7:
    j += 1
  m = raw[i : j + 1]
  if m[:7] == FXHDR and patches:
    d = dec87(list(m[9:-1]))
    fxs[-1] = [d[2 * k] | (d[2 * k + 1] << 8) for k in range(20)]
  elif j - i > 160 and m[:8] == HDR and m[8] == 0x78 and not (m[9] == 0x7E and m[10] == 0x03):
    d = dec87(list(m[11:-1]))
    if len(d) >= 150:
      nums.append(m[9] | (m[10] << 7))
      p = normalize_patch(d)
      p += [0] * (173 - len(p))
      patches.append(p)
      fxs.append(list(FX_DEFAULT))
  i = j + 1
bank = [None] * 100
byNum = len({n % 100 for n in nums}) == len(nums)
for k, p in enumerate(patches[:100]):
  bank[nums[k] % 100 if byNum else k] = (p, fxs[k])
B = ["/* SPDX-License-Identifier: GPL-3.0-or-later */"]
B.append("/* generated by tools/gen_pro8.py from tools/pro8/A.syx, PRO8's factory bank ((C) 2026 mtzvfilm): do not edit */")
B.append("#pragma once")
B.append("#include <stdint.h>")
B.append(f"#define P8_BANK_N {len(bank)}")
B.append("static const uint8_t P8_BANK[P8_BANK_N][173] = {")
for e in bank:
  p = e[0] if e else [0] * 173
  B.append("  {" + ",".join(str(b) for b in p) + "},")
B.append("};")
B.append("static const uint16_t P8_BANK_FX[P8_BANK_N][20] = {")
for e in bank:
  f = e[1] if e else FX_DEFAULT
  B.append("  {" + ",".join(str(v) for v in f) + "},")
B.append("};")
Path(ROOT / "src/p800_bank.h").write_text("\n".join(B) + "\n")
names = ["".join(chr(c) for c in e[0][150:166] if 32 <= c < 127).strip() if e else "-" for e in bank]
print(f"src/p800_tables.h, src/p800_bank.h: {sum(1 for e in bank if e)} patches ({', '.join(names[:6])}, ...)")
