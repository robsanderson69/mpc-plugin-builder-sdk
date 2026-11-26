# Acid 303 Lite

A circuit-modelled TB-303 bass synth plugin for Akai MPC standalone hardware, by RS. It is the CPU-lean variant of
[mpc-vst-acid303](https://github.com/robsanderson69/mpc-vst-acid303) (branch `lite-no-devilfish`): the Devil Fish mods
and their page are removed, the VCA's tanh is cheaper and the saw's oscillator runs at half rate.

The voice is the TB-303 machine from [Lemus](https://github.com/lemus-dev/lemus) (v0.1.3), licensed **AGPL-3.0**; this
plugin is therefore AGPL-3.0-only and its source is this folder. It models the oscillator and square shaper, the
ladder filter with its resonance loop, the envelopes, accent, slide and VCA as circuit equations. Not affiliated with
or endorsed by Roland.

Requires MPC OS 3.10.1 or later with External Plugin Support enabled (Preferences -> Enhancements (Beta) -> Enable
Enhancements and External Plugin Support).

## Playing it

- Monophonic, last note wins. Velocity 100 or more is an accent.
- Slide: a note that starts while another is held glides to it without a new gate. Releasing the newest of several
  held notes glides back to the one before. CC65 >= 64 also slides a note that starts after the gate has dropped.
- Accent Hold forces every note to be accented.

## Parameters (one page)

Cut Off, Resonance, Env Mod, Decay, Accent (0-10), Tune (+/-700 cents), Volume (0-10, parameter 0), Waveform
(Saw / Square), Accent Hold, Quality (HQ / Auto / ECO). Auto = HQ on the 64-bit (Gen2) build, ECO on the 32-bit
(Gen1) build. Four starting-point programs: Init 303, Squelch, Square Bass, Open Sweep (knob positions, not voiced
against hardware).

## What was changed for CPU, and what it costs in sound

Measured on a desktop x86 CPU with the voice's own test bench (not on MPC hardware):

- Devil Fish removed: with it off the voice output is bit-identical to before.
- VCA tanh: a single-value rational approximation (max error 3e-7, -130 dB) instead of a 4-lane exp; inaudible
  (renders differ by less than -125 dBFS).
- Saw at half VCO rate (176.4 kHz): the one change that moves the sound. Mean spectral distance to the original
  Lemus renders goes from 0.007-0.04 dB to 0.014-0.09 dB, with the largest frames 0.1-1.8 dB at extreme resonance and
  a wide-open filter. The square keeps the full rate because its edges alias below 352.8 kHz.
- Fewer divisions in the ladder solve and the high-pass filters (inaudible).
- Total: about 11-12% less CPU than the previous code on x86 (ECO 7.6% -> 6.7% of a core, HQ 10.5% -> 9.3%).

To run the saw at the full rate again, set `kSawHalfRate = false` in `src/voice.cpp`.

## Build

```
python tools/build.py "plugins/Acid 303 Lite"
python tools/package.py "plugins/Acid 303 Lite"
```

`build.flags` adds `-O3 -ffast-math -fno-finite-math-only`, the flags the voice was tuned and measured with. To refresh
the silver skin after changing `ui.json`: `python tools/build.py "plugins/Acid 303 Lite" --target native`, then
`python "plugins/Acid 303 Lite/make_silver_skin.py"`.

## Limits

Not tested on a real MPC. The voice is a full circuit simulation, so CPU is much higher than a simple synth's; check it
on your device. Presets are starting points.
