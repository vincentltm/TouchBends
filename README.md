# TouchBends: Circuit Bending Laboratory
**by Vincent Maurer**

TouchBends is a virtual circuit bending laboratory for the **Synthux Touch 2** platform, running on the Electro-Smith Daisy Seed.

It is a lo-fi delay that can be bent with your fingers from chorus to glitchy looper and nasty distortion, everything is possible. Bridge the touch contacts with your fingers to short, starve, and corrupt the audio circuit. It can be played on its own or with audio feeding the delay line.

---

## What is Virtual Circuit Bending?

Pioneered by Reed Ghazala in the 1960s, circuit bending is the art of deliberately shorting and altering electronic circuits (like toy keyboards, drum machines, and samplers) to discover unexpected sonic failures.

TouchBends brings this practice into the Touch: every pad is an exposed circuit node, and your skin acts as the variable resistor. You get all the tactile chaos, voltage sag, and serendipitous discovery, without ever letting out the magic smoke!

---

## Video Manual

[![TouchBends Video Manual](https://img.youtube.com/vi/HYf-jqImdlk/maxresdefault.jpg)](https://youtu.be/HYf-jqImdlk)

---

## Controls

<img src="manual/touchbends_layout.jpg" alt="TouchBends Layout" width="420">

### Knobs
- **S30 (AMP)**: Input volume and preamp drive.
- **S31 (FLT)**: Low-pass / high-pass filter cutoff (low-pass CCW, flat bypass at noon, high-pass CW).
- **S32 (MIX)**: Dry / wet mix balance.
- **S33 (CLK)**: Delay sample rate and speed (varispeed: crunchy lo-fi downclock up to 2x speed).
- **S34 (DLY)**: Delay line length (tight comb filtering up to multi-second echoes).
- **S35 (FBK)**: Feedback (center = off, CCW = dual-mono, CW = ping-pong).

### Faders
- **S36 (Left Fader / OSC)**: Bending oscillator pitch (from slow LFO sweeps to audio rate).
- **S37 (Right Fader / VCC)**: Circuit voltage. Slide down to starve the virtual battery into brownout.

### Switches
- **Switch A (Left / Waveform)**:
  - **Up**: Sine wave
  - **Center**: Sawtooth wave
  - **Down**: Stepped Random (chaotic sample and hold loops)
- **Switch B (Right / Play Mode)**:
  - **Up (Freeze)**: Locks delay buffer recording and loops captured audio.
  - **Center (Live)**: Momentary touch response. Bends release when fingers lift.
  - **Down (Latch)**: "Solders" active bends so they stay latched hands-free.

---

## Touch Pads & Circuit Nodes

The 12 capacitive touch pads on the panel act as test points and circuit pins:

```text
                 [ P10: IN ]                  [ P11: OUT ]

                                [ P01: RST ]
                    [ P00: MIX ]             [ P02: CLK ]

       [ P03: OSC ] [ P04: FLT ]             [ P06: DLY ] [ P07: VCC ]

                    [ P08: AMP ] [ P05: GND ][ P09: FBK ]
```

| Pad | Node | Function |
|---|---|---|
| **P00** | **MIX** | Master dry / wet summing junction |
| **P01** | **RST** | Memory reset bus |
| **P02** | **CLK** | Master delay clock & sample rate |
| **P03** | **OSC** | Bending probe oscillator output |
| **P04** | **FLT** | Resonant state-variable filter cutoff |
| **P05** | **GND** | Circuit ground plane (0V) |
| **P06** | **DLY** | Delay read head & time node |
| **P07** | **VCC** | Virtual power rail supply |
| **P08** | **AMP** | Preamp overdrive & input stage |
| **P09** | **FBK** | Feedback return loop |
| **P10** | **IN** | Audio input probe & tactile contact mic |
| **P11** | **OUT** | Audio output probe test point |

### How to Bend

Bridge two or more pads with your fingers or conductive objects like coins. **The firmer you press, the lower the contact resistance and the stronger the connection.**

Every pad corresponds to an exposed part of the circuit (see the diagram above). All connections will do something: you can modulate the filter or delay speed with the bending oscillator, feed the output back into the amp, or crash the circuit by grounding the voltage.

* **Top Logo Pads (P10 IN & P11 OUT)**: Expose the audio input and output nodes. The **P10 IN** pad also doubles as an acoustic contact mic (tap, rub, or scrape it with your fingernails!). Bridging **P10 IN + P11 OUT** creates direct no-input feedback loops.
* **P01 RST (Reset Pad)**: Exposes the memory reset bus. Bridging **P01 RST + P05 GND** instantly flushes the delay memory.

## The Power Rail & Oscillator

- **S37 VCC (Right Fader)**: Circuit voltage. Slide it down to starve the virtual battery. The preamp will saturate faster, repeats will get crunchy and start skipping, and at the bottom the circuit browns out. All bends pull from this same power rail: the more pads you touch, the more the voltage sags!
- **S36 OSC (Left Fader & Switch A)**: A bending oscillator that sweeps from slow pulses up to audio rate. Switch A picks Sine (up), Saw (center), or Stepped Random (down). It is silent until you bend it into the circuit.

---

## Exploring the Bends

Try these in order to get a feel for the instrument:

### 1. The Bending Oscillator
Bridge **OSC + AMP (P03 + P08)** to hear the oscillator through the preamp.
- Move the **S36 OSC** fader to sweep pitch from slow clicks to high tones.
- Flip **Switch A** to compare Sine, Saw, and Stepped Random.
- Turn up **S30 AMP** to overdrive it into warm saturation or harsh distortion.

### 2. Shaping with the Filter
- **OSC + FLT (P03 + P04)**: Modulates the filter cutoff with the oscillator for vocal, buzzing tones.
- **OSC + AMP + FLT (P03 + P08 + P04, Switch A Down)**: Put the oscillator in Stepped Random and turn the OSC fader down low. This pings the resonant filter in generative melodic sequences like a modular sample and hold.

### 3. Modulating Delay
- **OSC + CLK (P03 + P02)**: Modulates delay clock for pitch vibrato, chorus, and FM sidebands.
- **OSC + DLY (P03 + P06)**: Modulates delay time based on the oscillator waveform:
  - **Saw**: Granular scrubbing (buffer scrub at low speeds, grain clouds at high speeds).
  - **Sine**: Smooth back-and-forth delay time sweep.
  - **Stepped Random**: Rhythmic stutter and random tap jumps.

### 4. Bending External Audio & Delay
Plug in a synth or drum machine (or tap the **P10 IN** pad), set **S32 MIX** to taste, and turn up **S34 DLY** and **S35 FBK**:
- **CLK + GND (P02 + P05)**: Pulls the clock to ground. Decelerates delay repeats into crunchy lo-fi grit; release to snap back to tempo.
- **CLK + DLY (P02 + P06)**: Chops the delay line with the clock into rhythmic stutters.
- **DLY + VCC (P06 + P07)**: Connects the delay to high voltage for an octave-up shimmer. Press firmly to scatter memory repeats.
- **DLY + FBK (P06 + P09)**: Glitches the buffer into feedback and micro-loops.
- **DLY + GND (P06 + P05)**: Corrupts delay memory into bitcrush and address skips.
- **IN + OUT (P10 + P11)**: Direct no-input feedback loop. Sculpt the squeal with **S30 AMP** and **S31 FLT**.

### 5. Acoustic String Resonator
Turn **S34 DLY** down short (counter-clockwise) and turn up **S35 FBK** (CCW or CW). Tap the **P10 IN** pad or send in drums to turn the delay into a plucked acoustic string. Modulate the pitch with **OSC + CLK (P03 + P02)**!

### 6. Reverse & Reset
- **CLK + RST (P02 + P01)**: Reverses delay playback backward through memory while writes are frozen.
- **RST + GND (P01 + P05)**: Instantly flushes the delay buffer clean.

---

You can bend as many pads together as your hands can reach, circuit bending is all about exploration. Try unexpected combinations, play with the knobs, oscillator waveforms, and feedback (just watch out, it might get a little loud!).

---

## Building and Flashing

### Flashing via Web Browser
Download `touchbends.bin` from [Releases](https://github.com/vincentltm/TouchBends/releases), connect the Daisy Seed via USB, hold **BOOT**, tap **RESET**, release **BOOT**, and flash at [https://flash.daisy.audio/](https://flash.daisy.audio/).

### Requirements
- `arm-none-eabi-gcc` (10.3+ or 14.x recommended)
- `make`
- `dfu-util`

### Setup & Compilation

```bash
# 1. Clone repository with submodules
git clone --recursive -b beta https://github.com/vincentltm/TouchBends.git
cd TouchBends

# 2. Initialize submodules and apply DaisySeed patches
make setup-libs

# 3. Build firmware
make -j8

# 4. Flash to Daisy Seed
# Hold BOOT button on Daisy Seed, press RESET, then release BOOT
make program-dfu
```

### Running Host Unit Tests
To test the delay engine and bend matrix locally on your machine (macOS/Linux):
```bash
make test
```

## Technical Architecture & DSP

For in-depth documentation covering the embedded architecture, virtual circuit solver, DSP signal blocks, and diagnostic profiling tools, see [manual/technical_reference.md](manual/technical_reference.md).

## License

MIT License. See [LICENSE](LICENSE) for details.  
Copyright (c) 2026 Vincent Maurer.
