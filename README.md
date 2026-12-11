# TouchBends: Circuit Bending Laboratory
**by Vincent Maurer · Synthux Design Residency 2026**

A virtual circuit bending laboratory for the **Synthux Touch 2**, running on the Electro-Smith Daisy Seed. Bend a lo-fi delay with your fingers from warm chorus to glitchy loops and broken distortion. Play it on its own or feed audio through the delay line.

- **Web app & interactive manual:** [vincentltm.github.io/TouchBendsWeb](https://vincentltm.github.io/TouchBendsWeb/) (runs the same DSP in your browser with playable manual demos, built-in loops, mic input, and bend notebook)
- **Video manual:** [Watch on YouTube](https://youtu.be/HYf-jqImdlk)
- **Firmware download:** [GitHub Releases](https://github.com/vincentltm/TouchBends/releases)

[![TouchBends Video Manual](https://img.youtube.com/vi/HYf-jqImdlk/maxresdefault.jpg)](https://youtu.be/HYf-jqImdlk)

---

## What is Circuit Bending?

Circuit bending (popularized by Reed Ghazala in the 1960s) is the practice of shorting exposed electronic circuits, like toy keyboards and drum machines, to find sounds the circuit was never designed to make.

On TouchBends, every touch pad is an exposed point in the circuit and your fingers (or coins) act as variable resistors. Light touch gives subtle drift; firm pressure creates harder shorts. You get the tactile unpredictability, voltage sag, and happy accidents of hardware bending without letting out the magic smoke.

---

## Signal Path

```text
IN  -->  AMP  -->  FLT  -->  DELAY (CLK / DLY / FBK)  -->  MIX  -->  OUT
                               ^
                    OSC probe  |  GND (0V)  |  VCC (0-18V rail)
```

---

## Controls

<img src="manual/touchbends_layout.jpg" alt="TouchBends Layout" width="420">

### Knobs
| Control | Name | What it does |
|---|---|---|
| **S30** | **AMP** | Input volume and preamp drive. |
| **S31** | **FLT** | Filter cutoff. Low-pass left, flat bypass at center, high-pass right. |
| **S32** | **MIX** | Dry / wet balance. |
| **S33** | **CLK** | Delay clock and sample rate (crunchy lo-fi downclock to 2x speed). |
| **S34** | **DLY** | Delay time (short comb filter to multi-second echoes). |
| **S35** | **FBK** | Feedback. Off at center, dual-mono left, ping-pong right. |

### Faders
- **OSC (Left / S36):** Bending oscillator speed, from a slow 0.13 Hz LFO at the bottom to C3 at the center tick and 1 octave per tick up to C7. Silent until you bridge the **OSC** pad into the circuit.
- **VCC (Right / S37):** Circuit voltage rail. Center is normal **9V**.
  - **Slide down (0-9V):** Starves the virtual battery. The preamp breaks up earlier, repeats get crunchy, and touching more pads drags the rail down further into brownout.
  - **Slide up (9-18V):** Overvolts the circuit. Held bends drift, and unstable phantom shorts start popping in.
  - **Daisy Seed LED:** Shows the live voltage rail (dim when starved, steady at 9V, hot and shimmering when overvolted).

### Switches
- **Switch A (Left / OSC Waveform):**
  - **Left / Down:** Stepped Random
  - **Center:** Sawtooth
  - **Right / Up:** Sine
- **Switch B (Right / Play Mode):**
  - **Left / Down (Latch):** Locks active bends hands-free. You can still play other pads on top while the locked bend holds.
  - **Center (Live):** Momentary touch. Bends release as soon as you lift your fingers.
  - **Right / Up (Freeze):** Stops recording into the delay and loops whatever is in memory. Turn **FBK** to scrub the loop start position through the buffer.

### Audio Jacks
- **IN:** Stereo or mono 3.5 mm input (a mono TS cable automatically feeds both channels).
- **OUT:** Stereo 3.5 mm output.

---

## The Touch Pads

Each copper pad exposes a point in the circuit. Bridge two or more pads with your fingers or conductive objects. Pressing harder lowers resistance and deepens the bend.

| Pad | Node | Role |
|---|---|---|
| **IN** | Input | Audio input node. Tap or rub it like touching the tip of a live cable. |
| **OUT** | Output | Audio output test point. Bridge **IN + OUT** for no-input feedback. |
| **AMP** | Preamp | Input gain and overdrive stage. |
| **FLT** | Filter | Resonant filter cutoff. |
| **MIX** | Mixer | Dry / wet summing point. |
| **CLK** | Clock | Delay sample rate and playback speed. |
| **DLY** | Delay | Delay time and memory read head. |
| **FBK** | Feedback | Delay feedback return loop. |
| **RST** | Reset | Memory reset bus. **RST + GND** flushes the delay clean. |
| **OSC** | Oscillator | Internal bending probe oscillator. |
| **GND** | Ground | 0V circuit ground. Pulls voltages and clocks down. |
| **VCC** | Power | 0-18V power rail. Pushes voltages and clocks up. |

---

## Getting Started

Start with all knobs, faders, and switches centered for a clean baseline. Try these in order to get a feel for the instrument. You don't need to memorize every pair, just follow what sounds good.

### 1. Hear the oscillator
The oscillator is silent until you patch it in. Touch **OSC** and **AMP** together, move the **OSC** fader from slow clicks up to audio tones, and flip the left switch between **Random**, **Saw**, and **Sine**. Turn up **AMP** for overdrive.

### 2. Feed it audio
Plug a synth, drum machine, or phone into **IN**, or tap and rub the top **IN** pad like touching the tip of a live cable. Bring up **MIX**, **DLY**, and **FBK** to hear the delay come alive.

### 3. Shape the filter
Set **FLT** around 9 o'clock and **MIX** near center. Touch **FLT + GND** to pull the filter dark, **FLT + VCC** to open it bright, or **FLT + OSC** to modulate it with the oscillator. Try **OSC + AMP + FLT** on **Stepped Random** for generative sample-and-hold pings.

### 4. Analog chorus
Bends can be subtle too. Set **DLY** short, pull **OSC** slow on **Sine**, and lightly bridge **OSC + CLK** for warm pitch vibrato and stereo chorus.

### 5. Bend the delay
With audio running through the delay, try:
- **CLK + GND:** Slows the clock into crunchy lo-fi grit, then whips back on release.
- **CLK + DLY:** Chops the delay line into rhythmic stutters.
- **DLY + GND:** Shorts memory address lines for bitcrush and glitch skips.
- **CLK + VCC / DLY + VCC:** Pushes the delay into octave shimmer and stereo clouds.
- **OSC + DLY:** Scrubs the delay buffer (grain clouds on Saw, smooth sweep on Sine, random jumps on Random).

### 6. Starve or push the voltage
Leave **VCC** at center for clean 9V operation. Pull it down to starve the battery into sagging crunch, or push it up into overvoltage so held bends drift and unexpected phantom glitches creep in.

### 7. Latch, freeze & reset
Flip the right switch to **Latch** to hold a bend hands-free while you turn knobs or play other pads. Flip to **Freeze** to loop the delay buffer. Touch **RST + GND** to flush the delay clean, or **CLK + RST** to play the buffer backward.

### 8. Explore
Bridge as many pads as you can reach. Stack three or four at once, turn knobs while holding a bend, or bridge **IN + OUT** with nothing plugged in for pure no-input feedback.

---

## Flashing the Daisy Seed

1. Download `touchbends.bin` from [GitHub Releases](https://github.com/vincentltm/TouchBends/releases).
2. Connect the Daisy Seed to your computer via USB.
3. Put it in bootloader mode: hold **BOOT**, tap **RESET**, then release **BOOT**.
4. Open [flash.daisy.audio](https://flash.daisy.audio/) in Chrome or Edge, select `touchbends.bin`, and click **Program**.

<details>
<summary>Building from source &amp; developer notes</summary>

### Requirements
- `arm-none-eabi-gcc` (10.3+ or 14.x recommended)
- `make`
- `dfu-util`

### Build & Flash
```bash
git clone --recursive -b beta https://github.com/vincentltm/TouchBends.git
cd TouchBends
make setup-libs
make -j8
# Hold BOOT on Daisy Seed, tap RESET, release BOOT
make program-dfu
```

### Host Unit Tests
```bash
make test
```

For embedded architecture, circuit solver math, DSP blocks, and profiling tools, see [manual/technical_reference.md](manual/technical_reference.md).

</details>

---

## License

MIT License. See [LICENSE](LICENSE) for details.  
Copyright (c) 2026 Vincent Maurer.
