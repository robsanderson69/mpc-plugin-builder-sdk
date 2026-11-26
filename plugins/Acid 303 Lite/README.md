# Acid 303 Lite

A circuit-modelled TB-303 bass synth for Akai MPC standalone hardware, by RS. It is the CPU-lean variant of
[mpc-vst-acid303](https://github.com/robsanderson69/mpc-vst-acid303) (branch `lite-no-devilfish`), built with this SDK.

Requires MPC OS 3.10.1 or later with External Plugin Support enabled (Preferences -> Enhancements (Beta) -> Enable
Enhancements and External Plugin Support).

## What it is

The voice is the TB-303 machine from [Lemus](https://github.com/lemus-dev/lemus) (v0.1.3, AGPL-3.0): the oscillator and
square shaper, the ladder filter with its resonance loop, the envelopes, accent, slide and VCA, solved as circuits.
`src/voice.cpp`, `voice.h`, `oversampler.*` and `midi.h` come from that voice (with this variant's changes);
`src/Acid303Lite.cpp` is the SDK wrapper. As a derivative of AGPL-3.0 code, this plugin is AGPL-3.0 too.

Compared with the full plugin it has no Devil Fish mods, and three things are cheaper to compute: the BA662 VCA's tanh
(a rational approximation, error 3e-7), the saw's oscillator (half the VCO rate; the square keeps the full rate), and
a few divisions. Details and measurements are in the branch README of mpc-vst-acid303.

## Playing it

- Monophonic. **Velocity 100 or more is an accent.** A note that starts while another is held slides to it (no new
  gate); releasing the newest of several held notes slides back to the one before. CC65 >= 64 (portamento) also slides
  a note that starts while the gate is up. Pitch bend, mod wheel and aftertouch are ignored.
- *Accent Hold* forces the accent on for every note.

## Parameters

| Name | Range | What it does |
|---|---|---|
| Volume (parameter 0) | 0 - 10 | VOLUME pot |
| Cut Off | 0 - 10 | CUT OFF pot |
| Resonance | 0 - 10 | RESONANCE pot |
| Env Mod | 0 - 10 | ENV MOD pot |
| Decay | 0 - 10 | DECAY pot (accented notes bypass it, as on the hardware) |
| Accent | 0 - 10 | ACCENT pot |
| Tune | +/-700 ct | TUNE pot |
| Waveform | Saw / Square | oscillator waveform |
| Accent Hold | on / off | accent on every note |
| Quality | HQ / Auto / ECO | HQ = 4x filter/VCA rate, ECO = 2x. Auto: HQ on the 64-bit (Gen2) build, ECO on the 32-bit (Gen1) build |

4 starting-point programs: Init 303, Squelch, Square Bass, Open Sweep. They are knob positions, not fitted to a recording.

## Notes and limitations

- It sleeps (renders silence) once the gate has been off and the output silent for half a second, and wakes on a note or
  control change.
- The first note after a long silence, or after switching Quality, renders from a cold circuit state for a few ms.
- Measured only on a desktop CPU (host_sim, about 3% of a core per 128-frame block, but that includes scheduling noise);
  not measured on MPC hardware. Not tested on a real MPC yet.
- Built with `build.flags` (-O3 -ffast-math -fno-finite-math-only), which `tools/build.py` reads from the project folder.
- The parameter set differs from the full plugin's, so presets are not interchangeable.

## Build

```
python tools/build.py "plugins/Acid 303 Lite"
python tools/package.py "plugins/Acid 303 Lite"
```
