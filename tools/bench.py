#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Measure the sound's CPU time on the FM-1 attached over USB: build each variant as a bench firmware (-DP8_BENCH=1
-DP8_PROF=1 plus the variant's flags), install it, read one pass of its results, compare. Then the normal firmware
goes back on.

  tools/bench.py                      the variants below: -Os (as released) and the engine at -O2
  tools/bench.py NAME='{"src/x.c": ["-O2"]}' ...   your own variants (firmware.json "cflags", added to the bench's)
  tools/bench.py NAME='{"cflags": {...}, "options": {"usb_audio": false}}'   a variant with other options too
  tools/bench.py --quick ...          only the set-ups, not every factory sound (-DP8_BENCH=2: a minute, not four)
  tools/bench.py --listen             only read the bench firmware that is already running
  tools/bench.py --keep               leave the bench firmware on (no reinstall of the normal one)

Needs Docker (the build) and the FM-1 on USB, nothing else using its MIDI port. Results: build/bench/NAME.tsv.
The firmware sends text as poly pressure on channel 16, two characters a message (src/bench.h).
"""

import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import flash  # noqa: E402

BENCH = {"src/*.c": ["-DP8_PROF=1", "-DP8_BENCH=1"]}
VARIANTS = {"Os": {}, "O2": {"src/p800*.c": ["-O2"]}}
TIMEOUT = 600
MICRO = {}  # variant -> {test: cycles a step}


class Text:  # poly pressure ch 16 -> lines
  def __init__(self, link):
    self.lines, self.buf, self.st, self.d = [], bytearray(), 0, []
    self.sysex = link.feed
    link.feed = self.feed

  def feed(self, data):
    self.sysex(data)
    for b in data:
      if b & 0x80:
        self.st, self.d = (b if b == 0xAF else 0), []
        continue
      if self.st != 0xAF:
        continue
      self.d.append(b)
      if len(self.d) == 2:
        for c in self.d:
          if c == 10:
            self.lines.append(self.buf.decode(errors="replace"))
            self.buf = bytearray()
          elif c:
            self.buf.append(c)
        self.d = []


def build(cflags, options=None):
  fw = ROOT / "firmware.json"
  orig = fw.read_text()
  cfg = json.loads(orig)
  if options:
    cfg["options"] = {**cfg.get("options", {}), **options}
  merged = {}
  for src in (cfg.get("cflags", {}), cflags):
    for k, v in src.items():
      merged[k] = merged.get(k, []) + v
  cfg["cflags"] = merged
  try:
    fw.write_text(json.dumps(cfg, indent=2) + "\n")
    r = subprocess.run([str(ROOT / "fm1"), "build"], cwd=ROOT, capture_output=True, text=True)
  finally:
    fw.write_text(orig)
  if r.returncode:
    raise SystemExit(f"bench: build failed\n{r.stdout}{r.stderr}")
  name = re.sub(r"[^a-z0-9.-]+", "-", cfg["name"].lower()).strip("-") or "firmware"
  return ROOT / "build" / f"{name}-{cfg['version']}.fwsc"


def install(pkg):
  r = subprocess.run([sys.executable, str(ROOT / "tools/flash.py"), str(pkg)], cwd=ROOT)
  if r.returncode:
    raise SystemExit("bench: install failed")


def listen(label):
  up = flash.Updater([flash.project_name()])
  end = time.monotonic() + 30
  dev = None
  while not dev and time.monotonic() < end:
    dev = up.find()
    if not dev:
      up.sleep(1)
  if not dev:
    raise SystemExit("bench: no FM-1 found (USB cable, and no other app using it?)")
  text = Text(dev[0])
  rows, started, seen, heads = [], False, 0, []
  end = time.monotonic() + TIMEOUT
  try:
    while time.monotonic() < end:
      up.sleep(0.2)
      while seen < len(text.lines):
        ln = text.lines[seen].split()
        seen += 1
        if ln[:1] == ["BEGIN"]:
          started, rows, heads = True, [], ln[2:]
          MICRO[label] = {}
        elif started and ln[:1] == ["M"] and len(ln) == 3:
          MICRO[label][ln[1]] = int(ln[2]) / 100
        elif started and ln[:1] == ["R"] and len(ln) >= 5:
          rows.append([ln[1], int(ln[2])] + [int(x) for x in ln[3:]])
          print(f"\r{label}: {len(rows)} {ln[1]:<22}", end="", flush=True)
        elif started and ln[:1] == ["END"]:
          print()
          return heads, rows
  finally:
    up.midi.close()
  raise SystemExit(f"bench: no complete pass in {TIMEOUT} s")


def pct(v):
  return f"{v / 10:.1f}"


def report(heads, results):
  names = list(results)
  tests = list(dict.fromkeys(t for m in MICRO.values() for t in m))  # every variant's, in order
  if tests:
    print("\ncycles a step (360 MHz)  " + "  ".join(f"{n:>8}" for n in names))
    for t in tests:
      print(f"{t:<24} " + "  ".join(f"{MICRO.get(n, {}).get(t, 0):8.1f}" for n in names))
  first = results[names[0]]
  forced = [r[0] for r in first if not re.fullmatch(r"[A-Z]\d\d", r[0])]
  by = {n: {r[0]: r for r in rows} for n, rows in results.items()}
  heavy = sorted((r for r in first if r[0] not in forced), key=lambda r: -r[2])[:10]
  col = "  ".join(f"{n + ' mean/peak':>16}" for n in names)
  print(f"\n{'scenario':<22} {col}   {names[0]}: " + " ".join(f"{h:>5}" for h in heads))
  for title, keys in (("set-ups", forced), (f"heaviest factory sounds ({names[0]})", [r[0] for r in heavy])):
    print(f"-- {title}")
    for k in keys:
      cells = []
      for n in names:
        r = by[n].get(k)
        cells.append(f"{(pct(r[2]) + '/' + pct(r[3])) if r else '-':>16}")
      r0 = by[names[0]][k]
      print(f"{k:<22} {'  '.join(cells)}   {' ' * len(names[0])}  " + " ".join(f"{pct(v):>5}" for v in r0[4:]))
  for n in names[1:]:
    common = [k for k in by[names[0]] if k in by[n]]
    a = sum(by[names[0]][k][2] for k in common)
    b = sum(by[n][k][2] for k in common)
    if a:
      print(f"\n{n} vs {names[0]}: mean load {100 * (b - a) / a:+.1f} % over {len(common)} scenarios")


def main():
  args = sys.argv[1:]
  keep, quick = "--keep" in args, "--quick" in args
  args = [a for a in args if a not in ("--keep", "--quick")]
  if quick:
    BENCH["src/*.c"] = ["-DP8_PROF=1", "-DP8_BENCH=2"]
  out = ROOT / "build/bench"
  out.mkdir(parents=True, exist_ok=True)
  if args == ["--listen"]:
    heads, rows = listen("running")
    results = {"running": rows}
  else:
    variants = dict(VARIANTS)
    if args:
      variants = {}
      for a in args:
        k, _, v = a.partition("=")
        variants[k] = json.loads(v) if v else {}
    results, heads = {}, []
    try:
      for name, spec in variants.items():
        opts = spec.get("options") if "options" in spec or "cflags" in spec else None
        cf = spec.get("cflags", {}) if opts is not None or "cflags" in spec else spec
        cflags = {k: list(v) for k, v in BENCH.items()}
        for k, v in cf.items():
          cflags[k] = cflags.get(k, []) + v
        print(f"{name}: building")
        pkg = build(cflags, opts)
        print(f"{name}: installing")
        install(pkg)
        heads, results[name] = listen(name)
    finally:
      if not keep:
        print("putting the normal firmware back")
        install(build({}))
  for name, rows in results.items():
    (out / f"{name}.tsv").write_text("".join("\t".join(map(str, r)) + "\n" for r in rows))
  report(heads, results)


if __name__ == "__main__":
  os.chdir(ROOT)
  main()
