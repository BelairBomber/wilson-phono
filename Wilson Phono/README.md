# The Wilson Phono Preamp Mark 1, by Belaire Electronics (MPC edition)

An insert effect for Akai MPC hardware, by Belaire Electronics (formerly "Wilson Phono" by HUSS, and before that "HUSS Test Phono Preamp"). It models a corrected two-stage NE5532 moving-magnet phono stage component by component (the schematic is in the desktop project, `Docs/corrected_schematic.svg`). On the **MPC Sample** it runs as a **Knob FX** or **Input FX** (firmware 1.4.0 or later).

## Two modes

- **Color** (default): the circuit with **flat** EQ. Use it on audio that is already mastered: your phone, streams, files, a mixer. You get the preamp's character, the NE5532 rail saturation when you push the gain, plus the cartridge-loading treble rolloff and resonance, and no muffled tone.
- **Phono**: real **RIAA playback EQ** (within 0.03 dB from 20 Hz to 20 kHz). Use it only on a raw, flat transfer, i.e. a turntable recorded with no phono stage. On normal music it sounds boomy and dull, because that music already has the EQ.

Both modes are level-matched at 1 kHz.

## MPC Sample knobs

| Knob | Normal | With SHIFT |
|---|---|---|
| K1 | **Gain**: 30 / 35 / 40 / 45 / 50 dB. 40 dB = unity; 45–50 dB drives the op-amps into saturation | **Mode**: Color / Phono |
| K2 | **Load**: Ideal, 47, 100, 150, 220, 330 pF. Ideal = flat; bigger values = darker top with a resonant bump near 10 kHz | **Subsonic**: 15 Hz, 12 dB/oct rumble filter, Off / On |
| K3 | **Output**: −24 to +24 dB, into a warm ceiling just under the MPC's maximum. Turn it up for quiet samples | **Mono**: sums L+R, Off / On |

**How the knobs move (v1.1):**
- **Gain and Load** fit all their steps into the first third of the turn, so each step is a short turn. Gain changes about every 7 % of the turn, Load about every 6 %. Past the first third the knob stays on the last step (50 dB / 330 pF).
- **Mode, Subsonic and Mono** are two-position switches. All the way down = Color / Off; a small turn up (10 %) = Phono / On.
- **Louder (v1.3):** Output now goes to +24 dB (was +12). Peaks above −4 dBFS are rounded off warmly and never reach 0 dBFS, so turning Output up makes quiet samples louder without the MPC's harsh hard clip. Projects saved with v1.2 or earlier: check the Output knob, as the same knob position now means a different level.
- **On screen (v1.2):** Gain and Load show their step with a moving marker, e.g. `40 [--#--]`; the switches show `[#-] Off` / `[-#] On`. The MPC Sample's font only has plain keyboard characters, so this is drawn with `[`, `#` and `-`.
- Projects saved with v1.0 load these five knobs at their defaults (40 dB, Ideal, Color, Off, Off).

Built-in programs: Color (default), Color Warm, Color Hot, Phono Flat, Phono Mono.

**Sampling from your phone:** put Wilson Phono on **Input FX** in Color mode and sample through it. Or sample dry, put it on the pad as Knob FX, then use **Resample Pad / Flatten Pad** to print it.

**Getting saturation:** set Gain to 45 or 50 dB and Output to −5 or −10 dB. Saturation starts about 8 dB above the input level that comes out at 0 dBFS with Gain at 40 dB, so loud input plus high gain is where it happens.

## Install on the MPC Sample

1. Put a microSD card in the MPC Sample and connect it to a computer with USB.
2. On the MPC Sample, open **MIDI Config → Dev Enhancements (Beta)**. Turn on **Dev Enhancements (Beta)**, then **Custom Plug-In Support** (one-time).
3. From the **Project** screen, enter **SD Card Access** mode. The card appears as a drive.
4. Updating from v1.3.0 or earlier? First delete the old folder `HUSS - VST - Wilson Phono` from `VST2 Plugins`: the renamed plugin is the same plugin, and two copies would clash.
5. Copy the whole folder `Belaire Electronics - VST - The Wilson Phono Preamp Mark 1` into a folder named exactly `VST2 Plugins` at the top of the card (create it if needed).
6. Eject the card on the computer, then exit SD Card Access mode.
7. **The Wilson Phono Preamp Mark 1** appears at the bottom of the **FX Select** list (and in Input FX).

The same folder works on the other standalone MPCs (MPC OS 3.10.1+, with *Preferences → Enhancements (Beta) → External Plugin Support* on). There it gets a two-page touch UI.

## Build

Use the MPC Plugin SDK (https://github.com/inmusic-software/mpc-plugin-builder-sdk). Put this folder in the SDK's `plugins/` folder, then run:

```
python3 tools/build.py "plugins/Wilson Phono"
python3 tools/package.py "plugins/Wilson Phono"
```

The first build downloads the Zig cross compiler (about 50 MB). The ready folder lands in `build/Belaire Electronics - VST - The Wilson Phono Preamp Mark 1/`, and the zip in `dist/`.

Tests:
- `tests/test_dsp.cpp` checks the full path at 44.1 kHz: oversampler, RIAA accuracy at every gain, Color flatness, level match, saturation bound, a parameter stress run.
- The SDK's host simulator: `.sdk-tools/host_sim build/native/wilson-phono.so test`.

## Technical notes

- Runs at 88.2 kHz internally through a 127-tap linear-phase halfband FIR: 0.001 dB passband, −85 dB stopband.
- **Latency:** 63 samples (1.4 ms), reported to the host.
- The 75 µs RIAA pole is a biquad fitted for 88.2 kHz (error < 0.0001 dB).
- **CPU:** about 0.9 % of a desktop core per instance in the host simulator. The ARM MPCs will be several times higher; it is designed to stay within a few percent there, but this has not been measured on hardware yet.
- **Not on the MPC Sample:** the desktop plugin's photoreal faceplate. The MPC Sample has no plugin screen, only the six knobs.
- **License:** MIT (the SDK framework is MIT too).
