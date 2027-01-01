# ARCA_BOX

A standalone, dual-stick FM synthesizer, drone machine, and 4-track groovebox written in pure C and SDL2 for the **R36S** handheld console (ArkOS / ARM64 Linux).

No external fonts, no audio libraries, no sample packs—just a single compiled binary, four real-time DSP layers, and spring-physics joystick automation.

## Architecture

* **Tab 1 — FM SUB:** Dedicated mono sub-bass bus (bypasses stereo FX to stay clean in the center) with wavefolding, pitch bend, and a comb resonator.
* **Tab 2 — FM LEAD:** Detuned stereo FM pluck/sustain synth with low-pass filtering.
* **Tab 3 — PERC:** 8-voice synthesized drum kit (`KICK`, `RIM`, `SNARE`, `CLANG`, `HAT`, `ZAP`, `TOM`, `REST`) with live ratchet rolls.
* **Tab 4 — NOISE:** Enveloped texture noise with resonant state-variable filtering and bit/sample-rate crushing (`RUMBLE` to `WHISTLE`).
* **Tab 5 — MASTER:** Persistent DJ Filter + Drive, Beat Repeat stutter sequencer, per-layer Mute/Solo, and Master Stereo FX (`PING-PONG`, `VOC SHIFT`, `VOC INV`).

## Controls

### Global
| Input | Action |
|---|---|
| **L2 / R2** | Switch Tab (`SUB` / `LEAD` / `PERC` / `NOISE` / `MASTER`) |
| **Select** | Tap Tempo (triggers an 8-beat click) |
| **Hold Start** | Show Controls Overlay |
| **Start + X** | Clear All Layers & Master Loops (Fresh Jam) |
| **Start + Select** | Quit to ArkOS |

### Tabs 1–4 (Synth / Perc / Noise)
| Input | Action |
|---|---|
| **Left Stick** | Timbre / FM Index / Filter / Decay |
| **Right Stick** | 8-slice Scale Wheel / Kit Selector / Noise Preset |
| **L3 / R3 Click** | Save Waypoint (up to 16 steps) — **Hold 0.5s** to clear |
| **Hold R1 + R3** | Live-stamp Gate or Perc Ratchet onto the currently playing step |
| **Hold L1 + R-Stick** | Comb Resonator (`SUB` / `PERC`) |
| **A / B / X / Y** | Step Division (`1/2`–`1/16`) / Wavefold Mode / Mute / Master FX |
| **D-Pad Up / Down** | Transpose (`SUB` shifts `LEAD` too while keeping its interval) |
| **D-Pad Left / Right** | FM Ratio |

### Tab 5 (Master Perform)
Master loops stay active across all tabs so you can lock a filter sweep or stutter pattern and keep editing Tabs 1–4 underneath.

| Input | Action |
|---|---|
| **Left Stick + L3** | DJ Filter (LP/HP) + Drive — 1 click locks, 2+ clicks loop, **Hold 0.5s** to clear |
| **Right Stick + R3** | Beat Repeat — click tilted to save a Stutter step, click **centered** to save a Clean step, **Hold 0.5s** to clear |
| **A / B / X / Y** | Mute Layer 1–4 (**Hold L1 + Button** to Solo) |
| **D-Pad Up / Down** | BPM +/- 1 |
| **D-Pad Left / Right** | Cycle Master Stereo FX |

## Building

Requires `SDL2` and `libm`.

```bash
gcc arca_box.c -o arca_box -O3 -lSDL2 -lm
