# PRO8

Firmware for the M-VAVE FM-1, made with [foma](https://github.com/konsumer/foma).

An FM-1 port of [PRO8](https://github.com/mtzvfilm/PRO8) by mtzvfilm, an emulation of the Behringer PRO-800. PRO8's
engine (`src/p800_engine.c`) and effects (`src/p800_fx.c`) are carried over in fixed point with the same laws,
tables and MIDI map. The 100 factory patches are bank A. The tables and bank are generated from PRO8's sources by
`tools/gen_pro8.py`.

Differences from PRO8, needed to fit the chip: no 2x oversampling; pitch, filter coefficients and envelopes update
every 8 samples; 8 voices; the delay and reverb run at 22.05 kHz; the delay is at most 1.5 s.

## Controls

| Control                | What it does                                                                                          |
| ---------------------- | ----------------------------------------------------------------------------------------------------- |
| KNOB1-4                | the four parameters on the screen; the last one touched is shown large                                |
| SEL / EDIT / ENV / LFO | OSC, FILTER, AMP, LFO sections; press again for the section's next page (the dots show where you are) |
| GLO / FX / ARP / HOME  | VOICE (unison, keyboard, character, MIDI), effects, arpeggiator, a page of the most-used knobs        |
| SELECT                 | step through every page                                                                               |
| PRESETS                | A00-A99 (factory), U00-U47 (yours)                                                                    |
| SAVE                   | pick a user slot with PRESETS, SAVE again to store it (any section button cancels)                    |
| ALGORITHM              | tempo (arpeggiator, synced LFO and delay)                                                             |
| PLAY / REC / SEQ       | arpeggiator on/off, hold, unison on/off                                                               |
| OCT- / OCT+            | keyboard octave                                                                                       |

Pages: OSC A, OSC B, OSC TUNE, NOISE P-MOD | FILTER, FILTER ENV, FILTER MOD | AMP ENV, AMP MOD | LFO, LFO DEST,
LFO SYNC, VIBRATO | VOICE, UNISON, KEYBOARD, CHARACTER, MIDI | CHORUS, DELAY, REVERB, FX MORE | ARPEGGIATOR.

MIDI in: notes, bend, pressure, mod wheel, sustain, program change (0-99 A, 100- U), the PRO-800 CC map (as PRO8),
and clock (MIDI > CLOCK EXT). Knob moves are sent out as the same CCs (MIDI > CC OUT).

The screen shows the CPU load over the last half second, mean / worst block. Over 100 % the sound breaks up: lower
UNISON > VOICES. The voices run on both of the chip's cores (foma's `second_core`), half on each; an FM-1 whose
second core misreads falls back to one.

Try it in the browser, and install it on the FM-1 from Chrome or Edge: <https://konsumer.github.io/fm1-PRO8/>

## Develop

Only Docker is needed:

```sh
./fm1 dev          # http://localhost:8000: the emulator, the installer, the rescue; rebuilds when you save
./fm1 build        # build/pro8-VERSION.fwsc
```

To see where the time goes, build with `"cflags": {"src/*.c": ["-DP8_PROF=1"]}` in firmware.json: the status line
then shows each part's share of the time (K control (modulation, envelopes, coefficients, output
filters), O oscillators, mixer and noise, F VCF, A VCA (O, F and A: the first core's voices), X effects).
`tools/bench.py` builds a test firmware that plays every patch and reports the load over USB MIDI.

The firmware is in `src/`; what it can call is in [platform/fm1.h](platform/fm1.h). Name, version and package
identity: [firmware.json](firmware.json). The rules of the chip (no floats, keep `audio()` short, ...) are in
[foma's README](https://github.com/konsumer/foma#the-rules-of-the-chip).

Every push to `main` publishes the emulator and the installer to GitHub Pages (Settings → Pages → Source: GitHub
Actions); a tag (`v0.2`) also makes a release with the `.fwsc`.

Installing firmware is at your own risk. If the FM-1 does not start, hold OCT- while switching it on (the USB rescue),
then install from the page.

## License

GPL-3.0-only (PRO8 is GPL-3.0-or-later). Credits and third-party parts: [LICENSING.md](LICENSING.md).
