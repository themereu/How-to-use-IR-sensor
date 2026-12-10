# E3Z-D66-BG Diffuse-Reflective Photoelectric Sensor · User Manual

**[简体中文](README.md) ｜ [繁體中文](README.zh-TW.md) ｜ English ｜ [Cheat sheet](cheatsheet.en.md)**

> **ROBOCON Robot Team · Electronics Group Internal Textbook**
> Model covered: `E3Z-D66-BG` (diffuse-reflective, 100 mm class sensing distance, NPN open-collector output)
> Who this is for: new members who can blink an LED but have never wired a sensor
> Time budget: 40 minutes reading + 2 hours hands-on

![The sensor itself](assets/sensor-front.jpg)

---

## Contents

- [Repository layout](#repository-layout)
- [0. Thirty-Second Start](#0-thirty-second-start)
- [1. What This Sensor Does on the Robot](#1-what-this-sensor-does-on-the-robot)
- [2. How It Works](#2-how-it-works)
  - [2.1 Diffuse-Reflective: It Emits and Reads Its Own Light](#21-diffuse-reflective-it-emits-and-reads-its-own-light)
  - [2.2 The Internal Signal Chain](#22-the-internal-signal-chain)
  - [2.3 Why Black Targets Disappear and White Targets Reach Farther](#23-why-black-targets-disappear-and-white-targets-reach-farther)
  - [2.4 Light-ON and Dark-ON](#24-light-on-and-dark-on)
  - [2.5 Hysteresis, Spot Size, and Margin](#25-hysteresis-spot-size-and-margin)
- [3. Specifications and Model Code](#3-specifications-and-model-code)
- [4. Wiring](#4-wiring)
  - [4.1 The Four Wires](#41-the-four-wires)
  - [4.2 NPN vs PNP: What Actually Changes](#42-npn-vs-pnp-what-actually-changes)
  - [4.3 Four Ways to Connect to an MCU](#43-four-ways-to-connect-to-an-mcu)
  - [4.4 Choosing the Supply](#44-choosing-the-supply)
  - [4.5 Noise-Resistant Wiring](#45-noise-resistant-wiring)
- [5. Connecting to the MCU and "Communication"](#5-connecting-to-the-mcu-and-communication)
  - [5.1 It Is Not a Communication Device](#51-it-is-not-a-communication-device)
  - [5.2 Logic-Level Compatibility](#52-logic-level-compatibility)
  - [5.3 Sampling, Debounce, Edge Detection](#53-sampling-debounce-edge-detection)
  - [5.4 Catching Fast Objects with an Interrupt](#54-catching-fast-objects-with-an-interrupt)
  - [5.5 Multiple Sensors](#55-multiple-sensors)
  - [5.6 Reporting to the Host PC (ROS2)](#56-reporting-to-the-host-pc-ros2)
- [6. Programming](#6-programming)
  - [6.1 Arduino: Minimal Working Sketch](#61-arduino-minimal-working-sketch)
  - [6.2 Arduino: Debounce and Counting](#62-arduino-debounce-and-counting)
  - [6.3 Arduino: Interrupt Counting](#63-arduino-interrupt-counting)
  - [6.4 Arduino: Serial Bridge](#64-arduino-serial-bridge)
  - [6.5 STM32 HAL](#65-stm32-hal)
  - [6.6 The ROS2 Side](#66-the-ros2-side)
  - [6.7 Common Programming Traps](#67-common-programming-traps)
- [7. Mounting and Calibration](#7-mounting-and-calibration)
- [8. Troubleshooting](#8-troubleshooting)
- [9. Selection and Alternatives](#9-selection-and-alternatives)
- [10. Safety Red Lines](#10-safety-red-lines)
- [11. Practice Tasks for New Members](#11-practice-tasks-for-new-members)
- [Appendix A: Glossary](#appendix-a-glossary)
- [Appendix B: Sources](#appendix-b-sources)

---

## Repository layout

```
e3z-sensor-manual/
├── README.md                ← this manual (Simplified Chinese)
├── README.zh-TW.md          ← Traditional Chinese version
├── README.en.md             ← English version
├── cheatsheet.zh-CN.md      ← one-page cheat sheet (Simplified Chinese)
├── cheatsheet.zh-TW.md      ← one-page cheat sheet (Traditional Chinese)
├── cheatsheet.en.md         ← one-page cheat sheet (EN)
├── assets/                  ← photos and wiring diagrams (SVG scales up)
│   ├── box-label.jpg             package label
│   ├── sensor-front.jpg          sensor photo
│   ├── sensor-marking.jpg        laser marking on the body
│   ├── diagram-block.svg         internal signal chain block diagram
│   ├── diagram-npn.svg           NPN to MCU (recommended)
│   └── diagram-pnp.svg           PNP + voltage divider
├── code/
│   ├── arduino/             ← four sketches, easy to harder
│   │   ├── 01_basic_read/            minimal read
│   │   ├── 02_debounce_counter/      debounce + count
│   │   ├── 03_interrupt_counter/     interrupt count
│   │   └── 04_serial_bridge/         serial reporting
│   ├── stm32/               ← HAL example
│   └── ros2/                ← serial node
└── docs/
    └── research-notes.md    ← where the numbers came from, and what is still unmeasured
```



## 0. Thirty-Second Start

If all you want is to see it light up, these five rules are enough:

| # | Point | In one line |
|---|-------|-------------|
| 1 | **Wire colors** | Brown = +V, Blue = 0V (GND), Black = output, White = mode select |
| 2 | **Supply** | Factory spec 12~24 VDC; the label on our unit says 5~24 VDC, so 5 V is the easy path |
| 3 | **Output** | NPN open collector: **it pulls the black wire to 0 V when it detects a target** |
| 4 | **To the MCU** | Black wire to a GPIO with the pull-up on (`INPUT_PULLUP`), **detected = LOW** |
| 5 | **Common ground** | Sensor 0 V and MCU GND must be tied together, or the reading jumps around |

Minimal code to prove it works (Arduino, full version in [6.1](#61-arduino-minimal-working-sketch)):

```cpp
void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT_PULLUP);   // NPN output must be pulled up
  pinMode(13, OUTPUT);
}

void loop() {
  bool detected = (digitalRead(2) == LOW);  // pulled low = detected
  digitalWrite(13, detected ? HIGH : LOW);
  Serial.println(detected ? "1" : "0");
  delay(50);
}
```

---

## 1. What This Sensor Does on the Robot

A photoelectric sensor is the robot's **non-contact eye**. It never touches the object; a beam of light answers one question: is something in front of me?

On a ROBOCON robot it shows up in four places:

| Job | Where it sits | What it decides |
|-----|---------------|-----------------|
| Scoring props | Side of a conveyor or chute, facing the passing blocks | Object passed → count +1 |
| In-position check | Gripper station, launch station, magazine mouth | Has the prop reached the target position yet |
| Mechanism limit | End of a flap, a door, a lift platform | Did the mechanism reach the stop (no wear, unlike a limit switch) |
| Start line / boundary | Bottom or side of the chassis | Crossed the white line, sitting on the start zone |

It outputs a **switching state** (present / absent), not a distance value. If you need "how far", use a laser rangefinder or ultrasound. This sensor has exactly one job: **within its set distance, decide whether something reflects the light back**.

> Why not a limit switch? Because a limit switch has to be hit to actuate, and it will nudge your prop out of position. A photoelectric sensor knows 10 cm early, without touching anything.

---

## 2. How It Works

### 2.1 Diffuse-Reflective: It Emits and Reads Its Own Light

This one is **diffuse-reflective**. Emitter and receiver sit in the **same housing**, side by side, both facing forward:

```
      +---------------- sensor body ---------------------+
      | emitter LED --> emitter lens                     |
      |                     (light leaves, hits target)  |
      | photodiode  <-- receiver lens                    |
      +--------------------------+-----------------------+
                                 |
                            +----v----+
                            | target  |  <- the surface scatters
                            +---------+     light back in all directions
```

Compare it with the other two photoelectric types so you never mix them up at selection time:

| Type | Structure | What it judges | Trade-off |
|------|-----------|----------------|-----------|
| **Diffuse-reflective** (this model) | Emitter and receiver in one body | How much light comes **back** | Easiest to mount on one side; very sensitive to color and surface finish |
| Through-beam | Separate emitter and receiver, facing each other | Light being **blocked** | Most reliable, ignores color, but you must mount and align both ends |
| Retro-reflective | One body plus a reflector | Light being blocked (returns via the reflector) | Longer range, still needs a reflector |

> In one sentence: **diffuse-reflective relies on light coming back, through-beam relies on light being cut.**

### 2.2 The Internal Signal Chain

From light to logic level, five steps:

![Internal signal chain](assets/diagram-block.svg)

1. **Emit**: the emitter LED (the factory spec sheet says infrared, 860 nm, treat that as the safe assumption) flashes at a high modulation frequency rather than burning steady. That modulation is the whole trick behind its ambient-light immunity.
2. **Receive**: a photodiode turns the returned light intensity into a tiny current.
3. **Amplify and filter**: only light at the same frequency gets amplified. Sunlight and fluorescent tubes are filtered out.
4. **Threshold compare**: light above threshold → "target present". The sensitivity trimmer adjusts exactly this threshold.
5. **Output stage**: the decision becomes a switching output, and the NPN transistor pulls the black wire to 0 V.

What the two indicator LEDs mean (factory definition):

- **Orange = operation indicator**: follows the output state, so on/off tells you "detected or not" directly.
- **Green = stability indicator**: returned light is strong enough, operating margin is healthy. If green is off while orange still switches, your **margin is too thin** and competition-floor vibration will make it drop counts.

> The light source may be infrared (860 nm, invisible to the eye) or a red LED. **Never judge the sensor by "I cannot see any light"**. To check whether the emitter works, point a phone camera at the lens (some phones pick up infrared as a dim purple dot). The reliable checks are always: **look at the orange operation indicator / measure the black wire voltage**.

### 2.3 Why Black Targets Disappear and White Targets Reach Farther

Diffuse-reflective sensing distance is rated on **white paper (100 × 100 mm)**. Returned light depends on the **reflectance** of the target surface:

| Target | Relative returned light | Real sensing distance (rule of thumb) |
|--------|------------------------|---------------------------------------|
| White paper / white prop | 100% | Rated distance (100 mm) |
| Gray / bare wood | ~50% | Roughly 60~80% of rated |
| Matte black | < 10% | Maybe 20~30%, sometimes nothing at all |
| Mirror / polished metal | Highly directional | May flicker "on and off" (light bounces elsewhere) |
| Clear / translucent | Mostly passes through | Basically undetectable, switch to through-beam |

**Bottom line**: if the target on the field is black or mirror-like, do not count on this sensor. Move it closer, or change to through-beam.

### 2.4 Light-ON and Dark-ON

Same hardware, two logics (L-ON / D-ON), selected by the **white wire**:

| White wire | Mode | When the output actuates | Good for |
|------------|------|--------------------------|----------|
| **Floating (not connected)** | Light-ON (L-ON) | Output actuates when light returns (target present) | "Is something there?" ← **the ROBOCON default** |
| **Tied to 0V (blue wire)** | Dark-ON (D-ON) | Output actuates when no light returns (blocked, or nothing there) | Out-of-stock alarm, guarding |

Our package label prints exactly these two lines:

```
Light-ON:  Brown +, Blue -, Black output, White not connected
Dark-ON:   Brown +, Blue -, Black output, White to 0V
```

> ⚠️ The white wire is **mode select**, not an NPN/PNP switch. The label printing both "NPN NO / PNP NO" is **series-wide printing** (the same part number family is sold in NPN and PNP versions). The real output type is decided by the model, so measure it as described in [4.2](#42-npn-vs-pnp-what-actually-changes).

### 2.5 Hysteresis, Spot Size, and Margin

Three concepts that get ignored and then ruin your stability:

- **Spot size**: at 100 mm the beam is a circle a few millimeters across. Target smaller than the spot → less light returned → shorter actuation distance. **The target must be bigger than the spot.**
- **Hysteresis**: factory spec is ≤ 20% of the set distance. "Actuate on approach" and "reset on retreat" do not use the same threshold; there is a buffer in between. That is why it does not chatter at the trip point. But **hysteresis cannot save you when the margin is thin**.
- **Margin**: keep at least 30% in hand. If the station distance is 70 mm, do not trim the sensitivity so it just barely trips at 70 mm. Temperature, dust and supply droop will kill it. **Green stability LED solid on = you have margin.**

---

## 3. Specifications and Model Code

### 3.1 Specification Table

| Item | Factory E3Z-D66 spec | Label on our unit | Note |
|------|----------------------|-------------------|------|
| Sensing method | Diffuse-reflective | — | Emitter and receiver in one body |
| Sensing distance | 100 mm (white paper 100×100) | — | Dark targets cut this a lot |
| Light source | Factory spec: infrared LED 860 nm (some batches red) | — | Modulated emission, ambient-light immune |
| Supply voltage | 12~24 VDC ±10% | **5~24 VDC** | The labeled version runs at 5 V |
| Current consumption | ≤ 30 mA | — | One 5V/1A supply carries a dozen of them |
| Output type | NPN open collector | NPN/PNP (series-wide printing) | Measure it, do not trust the print |
| Output rating | 100 mA max (at 26.4 V) | — | Driving a relay needs a transistor |
| Residual voltage | ≤ 1 V | — | "Low" is not a hard 0 V |
| Response time | ≤ 1 ms | — | Sets your sampling period |
| Operation mode | L-ON / D-ON selectable | White wire | Already on the label |
| Sensitivity adjust | Single-turn potentiometer | Front cross-slot trimmer | Sets the threshold |
| Protection | Reverse polarity, output short circuit, mutual interference suppression | — | Reverse polarity may survive, do not test it |
| Ambient illuminance | Incandescent 3000 lx / sunlight 10000 lx | — | Keep sunlight off the lens |
| Operating temperature | −25~55 °C | — | Watch condensation outdoors in winter |
| Ingress protection | IP67 | — (domestic versions often IP65) | Dust and splash proof, not submersible |
| Housing size | 10.8 × 31 × 20 mm | Same size family | PBT plastic |
| Weight | About 120 g (2 m cable version) | — | Light enough for zip ties |

### 3.2 Reading the Model Code

Split `E3Z - D 6 6 - BG`:

| Field | Meaning |
|-------|---------|
| `E3Z` | Series: compact, amplifier built in, DC 3-wire/4-wire photoelectric |
| `D` | Sensing method: **D** = diffuse, T = through-beam, R = retro-reflective |
| Tens digit `6/8` | Output type: `6` = NPN, `8` = PNP |
| Units digit `1/2/6/7` | Distance and connection: `1` = 100 mm cabled, `6` = 100 mm with M8 connector, `2` = 1 m cabled, `7` = 1 m with M8 connector |

> Naming rules differ between vendors. **Check the table below when selecting; do not decode letters and guess.**

Factory cross-reference for the same series (selection use):

| Model | Method | Distance | Output | Connection |
|-------|--------|----------|--------|------------|
| E3Z-D61 | Diffuse | 100 mm | NPN | 2 m cable |
| **E3Z-D66** | Diffuse | 100 mm | NPN | M8 connector |
| E3Z-D62 / D67 | Diffuse | 1 m | NPN | Cable / connector |
| E3Z-D81 / D86 | Diffuse | 100 mm | PNP | Cable / connector |
| E3Z-D82 / D87 | Diffuse | 1 m | PNP | Cable / connector |
| E3Z-T61 / T81 | Through-beam | 15 m | NPN / PNP | 2 m cable |
| E3Z-R61 / R81 | Retro-reflective | 4 m | NPN / PNP | 2 m cable |

> **"-BG" is not a factory suffix.** It is the in-house code of a domestic compatible version (you also see `E3Z-D66-BG`, `EZ-D66-BG` and similar). Body shape, wire colors and logic follow the original, but **voltage range, ingress rating and output current may be lower**. The label on the actual unit plus your own measurements are the only authority.

---

## 4. Wiring

### 4.1 The Four Wires

| Color | Name | Connects to | Note |
|-------|------|-------------|------|
| **Brown** | +V | Supply positive (5V / 12V / 24V) | Reverse-polarity protection exists, do not test it on purpose |
| **Blue** | 0V | Supply negative / GND | **Must be common ground with the MCU** |
| **Black** | OUT | MCU GPIO (pull-up on) | NPN: pulls to 0 V when active |
| **White** | Select | Floating or tied to 0V | Floating = light-ON; 0V = dark-ON |

Package label and the laser marking on the body:

| Package label | Body marking |
|---|---|
| ![Label](assets/box-label.jpg) | ![Body](assets/sensor-marking.jpg) |

### 4.2 NPN vs PNP: What Actually Changes

This is where new members get lost. Remember one line: **the only difference is which rail the black wire gets pulled to when the output actuates.**

```
   NPN (Sinking)                        PNP (Sourcing)
   +------------------+                 +------------------+
   |  +V -- circuitry |                 |  +V -- circuitry |
   |         |        |                 |         |        |
   |   [transistor]   |                 |   [transistor]   |
   |         |        |                 |         |        |
   |      black wire  |                 |      black wire  |
   |         |        |                 |         |        |
   |     switched ON  |                 |     switched ON  |
   |    to 0V (LOW)   |                 |    to +V (HIGH)  |
   +------------------+                 +------------------+
   Active: black -> 0V                  Active: black -> +V
   Idle:   black floating (Hi-Z)        Idle:   black floating (Hi-Z)
   MCU: pull-up required                MCU: pull-down, or read high
```

| | NPN | PNP |
|---|---|---|
| Black wire when active | 0 V (pulled low) | +V (pulled high) |
| Common names | Sinking / active-low | Sourcing / active-high |
| With Japanese PLCs / Arduino | Common | Rare |
| With European PLCs | Rare | Common |
| Risk when wired to an MCU | Low (the pin only sees the pull-up rail) | **High (the pin sees 12/24 V)** |

**How do you confirm which one you are holding?** (30 seconds, multimeter on DC volts)

1. Brown to +5V (or 12V), blue to 0V, white floating. Keep the MCU disconnected for now.
2. Black probe on 0V, red probe on the **black wire**:
   - No target: reading ≈ 0V or floating/erratic. Put white paper in front and it jumps to **≈ supply voltage** → **PNP**.
   - No target: reading ≈ supply voltage (internal weak pull-up / leakage). Put white paper in front and it drops to **≈ 0~1V** → **NPN**.
3. More reliable: hang a 10 kΩ resistor between the black wire and 0V as a dummy load, then measure. NPN pulls to nearly 0V when active; PNP sits near the supply voltage.
4. You can also read the model (NPN: `D61/D66/D62/D67`; PNP: `D81/D86/D82/D87`), but **do not trust the model number alone on a domestic part**.

> Our unit behaves like NPN in practice (`INPUT_PULLUP`, detected = LOW), which matches the code already in this repository.

### 4.3 Four Ways to Connect to an MCU

#### Option A: 5V supply + NPN + internal pull-up (**recommended, least work**)

![NPN wiring](assets/diagram-npn.svg)

- Sensor brown → 5V, blue → GND, white floating, black → GPIO.
- Arduino: `pinMode(pin, INPUT_PULLUP)`, `digitalRead()==LOW` means detected.
- STM32: `GPIO_MODE_INPUT` + `GPIO_PULLUP`, reading 0 means detected.
- Why it is safe: **the pull-up rail is set by the MCU side**, so the black wire never exceeds 5V regardless of the sensor supply.

#### Option B: 12/24V supply + NPN + external pull-up (**competition pick**)

The robot already has 24V, it is noise-tolerant, and the sensor is happier on it (its internal regulator holds a steadier operating point).

```
   24V --> Brown
   0V  --> Blue
   Black --+-- 1kΩ --> GPIO
           |
           +-- 4.7kΩ --> 3.3V (MCU pull-up supply)
```

- The one rule that matters: **the pull-up goes to the MCU's 3.3V/5V, never to 24V**.
- `1kΩ` in series on the signal line limits current and works with the GPIO clamp diodes against spikes. Add `100nF` to GND and you have a first-order RC low-pass (cutoff ≈ 1.6 kHz) that visibly kills motor PWM noise.
- The internal pull-up (20~50 kΩ) is weak on cables longer than 1 m. **Use an external 4.7 kΩ for competition.**

#### Option C: PNP output + resistive divider

![PNP wiring](assets/diagram-pnp.svg)

- 24V supply: R1 = 22 kΩ, R2 = 3.3 kΩ → about 3.1 V after division
- 12V supply: R1 = 10 kΩ, R2 = 3.3 kΩ → about 3.0 V after division
- Put a 3.3V zener or a Schottky clamp on the divider node, so a surge cannot punch through the GPIO.
- Downside: the divider burns current continuously (about 1 mA at 24V), and the PNP "low" state is really floating, so you need a pull-down on the MCU side to read a defined 0.

#### Option D: Opto-isolator (**mandatory when grounds are separate, cables are long, or noise is brutal**)

```
   PNP/NPN output --> [1kΩ] --> PC817 pin 1
                                  PC817 pin 2 --> sensor 0V

   MCU 3.3V --> [1kΩ] --> PC817 pin 4 (collector) --> GPIO (pull-up)
   MCU GND  --> PC817 pin 3 (emitter)
```

- Upside: full galvanic isolation, the 24V side can blow up without touching the MCU, and it inverts the 24V logic to active-low for free.
- Downside: two extra parts and slower edges (PC817 is tens of μs, irrelevant against a 1 ms sensor).

#### How to Choose

| Situation | Pick | Why |
|-----------|------|-----|
| Bench test, one sensor | A | One USB cable is enough |
| 24V system on the robot, NPN | B | Best noise immunity, cost is one resistor |
| You bought a PNP by accident | C | Works, just do the divider math |
| Motors/solenoids in the same bay, long cables, grounds hard to tie | D | Trade isolation for stability |

### 4.4 Choosing the Supply

| Supply | Upside | Downside | Recommendation |
|--------|--------|----------|----------------|
| **5V** (USB / 5V buck) | Levels match, simplest wiring | The 5V rail is usually noisy; cable drop is visible | Bench test, single sensor |
| **12V** | Same rail as ESCs and pneumatic valves, same noise environment | Needs pull-up / divider | Small and mid mechanisms |
| **24V** (main battery) | Best noise immunity, most stable | Level shifting is mandatory | Competition main robot |

**Three hard rules**:

1. Sensor supply and MCU supply **must share ground** (unless you use the opto-isolator option).
2. If solenoids or motors hang on the 24V rail, give the sensor **LC or 100 μF electrolytic + 100 nF** decoupling.
3. **Never power the sensor from the MCU 5V pin.** 30 mA will drag down the board regulator and inject noise straight into the MCU.

### 4.5 Noise-Resistant Wiring

Noise sources on a robot, worst first: motor PWM > solenoid switching > relay coils > radio modules.

- Signal wires (black/white) **must not be bundled with motor or solenoid wires**. Route them apart; cross at 90°.
- Signal runs longer than 30 cm: **twist the pair** (black twisted with 0V).
- Zip-tie both ends of every cable and **avoid repeated flexing in the vibration**. A broken wire is the number one field failure.
- Heat-shrink plus a zip tie at each joint for strain relief; never let the solder joint carry load.
- Do not run the sensor cable in the same duct as the battery positive, and do not steal power from the same header pins.

---

## 5. Connecting to the MCU and "Communication"

### 5.1 It Is Not a Communication Device

The most common beginner misunderstanding:

> ❌ "The photoelectric sensor talks to the MCU" → as if there were a protocol, an address, a baud rate
> ✅ Truth: it drives **one sensor output wire** carrying a switching output. The MCU reads it like a **push button**.

So the word "communication" has two layers here:

| Layer | Content | Chapters in this manual |
|-------|---------|------------------------|
| Electrical | High/low on one GPIO line | [4](#4-wiring), [5.2](#52-logic-level-compatibility) |
| Protocol | MCU samples it, then reports over UART/I2C/CAN to the host or ROS2 | [5.6](#56-reporting-to-the-host-pc-ros2), [6.4](#64-arduino-serial-bridge) |

When a project says "wire the sensor into comms", it always means layer two: **MCU reads GPIO → packs a message → sends it to the main controller**.

### 5.2 Logic-Level Compatibility

| MCU | Pin voltage | 5V supply + NPN + internal pull-up | Note |
|-----|-------------|------------------------------------|------|
| Arduino Uno / Mega / Nano | 5V | ✅ Connect directly | `INPUT_PULLUP` is enough |
| STM32F1/F4 (FT pins) | 3.3V | ⚠️ Usable, but pull up to 3.3V | FT pins tolerate 5V, non-FT pins do not |
| STM32 non-FT pins | 3.3V | ❌ No direct 5V | Pull up to 3.3V |
| ESP32 / ESP32-S3 | 3.3V | ❌ Not 5V tolerant | Pull up to 3.3V, or divide 5V→3.3V |
| Raspberry Pi GPIO | 3.3V | ❌ Not 5V tolerant | Pull up to 3.3V, add 1 kΩ in series |
| 8051 | 5V | ✅ Connect directly | Remember port P0 needs an external pull-up |

> **Golden rule**: the pull-up resistor goes to the **MCU supply voltage**, not the sensor supply voltage.

### 5.3 Sampling, Debounce, Edge Detection

The sensor responds in ≤ 1 ms, but that does not mean reading it once per millisecond is enough:

- **Sample every 2~5 ms**: gives the signal 2~5× headroom.
- **Debounce for 5~20 ms**: mechanical vibration and bouncing props make the signal chatter at the threshold, so the program must require "stable for N milliseconds before you believe it".
- **Detect edges, not levels**: count the transition from "HIGH last time to LOW this time". Count levels and one object becomes dozens.

State machine (the recommended shape):

```mermaid
stateDiagram-v2
    state "Idle (not detected)" as Idle
    state "Pending LOW" as PendOn
    state "Detected (stable)" as On
    state "Pending HIGH" as PendOff

    [*] --> Idle
    Idle --> PendOn: read LOW
    PendOn --> On: LOW held ≥ 8 ms
    PendOn --> Idle: back to HIGH
    On --> PendOff: read HIGH
    PendOff --> Idle: HIGH held ≥ 8 ms
    PendOff --> On: back to LOW
```

> This logic is implemented in full in [6.2](#62-arduino-debounce-and-counting). Copy it.

### 5.4 Catching Fast Objects with an Interrupt

An object crossing at 1 m/s through a 5 mm spot is only blocking the beam for **5 ms**. If your main loop still has `delay()` or long tasks in it, polling will miss it. Use an interrupt:

```cpp
volatile unsigned long count = 0;

void onSensor() {
  if (digitalRead(2) == LOW) count++;   // count on the falling edge only
}

void setup() {
  pinMode(2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), onSensor, CHANGE);
}
```

**Do the absolute minimum inside the ISR**: change a variable, set a flag. No `Serial.print`, no `delay`, no big `digitalWrite` work.

Pins that support interrupts on Arduino: Uno/Nano are 2, 3; Mega is 2, 3, 18, 19, 20, 21.

### 5.5 Multiple Sensors

- **One GPIO per sensor** is the simplest reliable answer. A Mega has 50+ IOs, plenty.
- Short on IO: `74HC165` (parallel in, serial out, chainable) or `PCF8574` (I2C expander, 8 channels). But watch the **I2C read latency** (a few ms); do not use it for fast counting.
- When several identical sensors sit side by side, the factory part supports **mutual interference suppression** (interleaved emission). Domestic versions may not. If interference persists, **offset the pair by 20 mm or more** or **power them alternately**.

### 5.6 Reporting to the Host PC (ROS2)

The usual chain on the robot is **Arduino samples → serial → Raspberry Pi or industrial PC → ROS2**. The protocol is yours to define, but obey three rules:

1. **Line protocol** (terminated by `\n`) so `readline()` can parse it.
2. **Always prefix it**; never send a bare `1`/`0` that collides with other debug output.
3. **Add a heartbeat/timeout** so the host knows how long silence means "link is dead".

The protocol our r2 robot runs today (see `r2代码 气动+传感器.txt`):

| Direction | Payload | Meaning |
|-----------|---------|---------|
| Host → MCU | `[1,0,0]` | Three relay switches |
| Host → MCU | `OFF` / `STOP` / `ALL_OFF` | Emergency stop |
| Host → MCU | `STATUS` | Query state |
| MCU → Host | `1` / `0` | Detected / not detected (sent only on change) |
| MCU → Host | `READY` / `TIMEOUT` | Power-on ready / 200 ms with no command |

Suggested upgrade (adopt it in new projects):

```
S:1\n          sensor detected
S:0\n          sensor not detected
SB:<ms>\n      heartbeat, once every 500 ms
TIMEOUT\n      200 ms without a command -> park all actuators
```

---

## 6. Programming

Every sketch below lives in the `code/` directory. Copy it straight into Arduino IDE or an STM32 project.
Comments in the source files are **bilingual** (Chinese + English).

### 6.1 Arduino: Minimal Working Sketch

`code/arduino/01_basic_read/01_basic_read.ino`

```cpp
/*
 * E3Z-D66-BG minimal read example
 * Wiring: Brown -> 5V, Blue -> GND, White floating, Black -> D2
 * Behavior: on-board LED on when a target is detected, serial prints 1
 */
const byte SENSOR_PIN = 2;
const byte LED_PIN    = 13;

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR_PIN, INPUT_PULLUP);   // NPN requires a pull-up
  pinMode(LED_PIN, OUTPUT);
  Serial.println("E3Z-D66-BG ready");
}

void loop() {
  bool detected = (digitalRead(SENSOR_PIN) == LOW);  // pulled low = detected
  digitalWrite(LED_PIN, detected ? HIGH : LOW);
  Serial.println(detected ? "1" : "0");
  delay(50);
}
```

### 6.2 Arduino: Debounce and Counting

`code/arduino/02_debounce_counter/02_debounce_counter.ino`

```cpp
/*
 * Debounce + counting: one object counts exactly once
 * Implemented as a state machine, replacing the bad habit of delay() debounce
 */
const byte SENSOR_PIN  = 2;
const byte LED_PIN     = 13;
const unsigned long DEBOUNCE_MS = 8;

bool stableState   = false;   // stable state after debounce
bool candidate     = false;   // new state being confirmed
unsigned long candidateSince = 0;
unsigned long count = 0;

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  Serial.println("debounce counter ready");
}

void loop() {
  bool raw = (digitalRead(SENSOR_PIN) == LOW);   // raw reading

  if (raw != candidate) {          // reading changed, restart the timer
    candidate = raw;
    candidateSince = millis();
  } else if (raw != stableState && (millis() - candidateSince) >= DEBOUNCE_MS) {
    stableState = raw;             // held long enough, accept it
    digitalWrite(LED_PIN, stableState ? HIGH : LOW);
    if (stableState) {
      count++;
      Serial.print("DETECT count=");
      Serial.println(count);
    } else {
      Serial.println("RELEASE");
    }
  }
}
```

### 6.3 Arduino: Interrupt Counting

`code/arduino/03_interrupt_counter/03_interrupt_counter.ino`

```cpp
/*
 * Interrupt counting: catches fast objects (even an occlusion shorter than 5 ms)
 * The ISR only sets a flag; the main loop does the printing
 */
const byte SENSOR_PIN = 2;
volatile bool edgeFlag = false;

void onEdge() { edgeFlag = true; }

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onEdge, FALLING);  // NPN: falling edge = detected
  Serial.println("interrupt counter ready");
}

void loop() {
  if (edgeFlag) {
    edgeFlag = false;
    Serial.println("HIT");
  }
}
```

### 6.4 Arduino: Serial Bridge

`code/arduino/04_serial_bridge/04_serial_bridge.ino`

```cpp
/*
 * Sensor -> serial -> host (ROS2)
 * Protocol: S:1 / S:0 on state change, SB:<ms> heartbeat every 500 ms
 */
const byte SENSOR_PIN = 2;
const unsigned long DEBOUNCE_MS  = 8;
const unsigned long HEARTBEAT_MS = 500;

bool stableState = false, candidate = false;
unsigned long candidateSince = 0, lastHeartbeat = 0;

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  Serial.println("READY");
}

void loop() {
  bool raw = (digitalRead(SENSOR_PIN) == LOW);

  if (raw != candidate) {
    candidate = raw;
    candidateSince = millis();
  } else if (raw != stableState && (millis() - candidateSince) >= DEBOUNCE_MS) {
    stableState = raw;
    Serial.print("S:");
    Serial.println(stableState ? 1 : 0);
  }

  if (millis() - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = millis();
    Serial.print("SB:");
    Serial.println(lastHeartbeat);
  }
}
```

### 6.5 STM32 HAL

`code/stm32/e3z_stm32_hal.c`

```c
/* CubeMX setup:
 *   PA0 -> GPIO_Input, Pull-up, name it SENSOR_PIN
 *   PA0 -> EXTI0, Falling edge (NPN: the falling edge is the active one)
 */
#include "main.h"

volatile uint32_t g_hits = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == SENSOR_PIN_Pin) {
        static uint32_t last_ms = 0;
        uint32_t now = HAL_GetTick();
        if (now - last_ms > 5) {   /* software debounce 5 ms */
            g_hits++;
            last_ms = now;
        }
    }
}

/* Polling version (when you do not need an interrupt) */
bool e3z_detected(void)
{
    return HAL_GPIO_ReadPin(SENSOR_PIN_GPIO_Port, SENSOR_PIN_Pin) == GPIO_PIN_RESET;
}
```

### 6.6 The ROS2 Side

`code/ros2/e3z_serial_node.py`

```python
#!/usr/bin/env python3
"""Read S:0/S:1 lines from the Arduino serial port and publish std_msgs/Bool."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import serial

class E3ZNode(Node):
    def __init__(self):
        super().__init__('e3z_sensor')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.pub = self.create_publisher(Bool, 'e3z/detected', 10)
        self.ser = serial.Serial(self.port, self.baud, timeout=1.0)
        self.create_timer(0.01, self.poll)       # 100 Hz
        self.get_logger().info(f'E3Z node on {self.port}')

    def poll(self):
        try:
            line = self.ser.readline().decode(errors='ignore').strip()
            if line.startswith('S:'):
                self.pub.publish(Bool(data=(line[2:] == '1')))
            elif line == 'READY':
                self.get_logger().info('Arduino READY')
        except Exception as exc:                 # a dropped serial link must not kill the node
            self.get_logger().warn(f'serial: {exc}')

def main():
    rclpy.init()
    node = E3ZNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 6.7 Common Programming Traps

| Trap | Symptom | Do this instead |
|------|---------|-----------------|
| Forgetting the pull-up | Reading stuck HIGH or random | `INPUT_PULLUP` or an external 4.7 kΩ |
| Treating `HIGH` as detected | Logic inverted, never triggers | NPN is **LOW = detected** |
| Debouncing with `delay()` | Main loop stalls, fast objects missed | `millis()` state machine (6.2) |
| Counting edges as levels | One object counts dozens of times | Count transitions only (6.2/6.3) |
| `Serial.print` inside an ISR | Hangs, drops data | ISR sets a flag, nothing else |
| Several `delay()` calls fighting | Buttons and serial all slow down | Write the whole loop non-blocking |
| Sensor sharing pins 0/1 with serial | Upload fails, readings garbage | Keep the sensor off RX/TX |

---

## 7. Mounting and Calibration

### 7.1 Mechanical Mounting

- Aim the **optical axis square at the target surface**, keep the tilt within 10° (factory pointing angle 2~10°).
- Fix it with the bottom slot plus an L bracket. Tighten the M3 screws **until it stops wobbling**, not until the plastic cracks.
- Keep **background out of the first 100 mm** in front of the lens (conveyor wall, bracket, another sensor). Diffuse sensing hates background returns; lower the sensitivity instead.
- Point the cable exit downward, or add a **drip loop** with a zip tie, so water cannot crawl up the cable into the housing.
- On high-vibration mechanisms, put a **rubber pad** between sensor and bracket.

### 7.2 Sensitivity Calibration (10-Minute Routine)

> The front cross-slot knob is a **single-turn potentiometer**. Direction differs between factories, so **trust the indicator LEDs, not the direction**.

**Prepare**: the real target, the station fixture, a multimeter (optional), a log sheet.

| Step | Action | Pass criterion |
|------|--------|----------------|
| 1 | Power up, white wire floating (light-ON) | Green LED on; cover the lens and orange goes off |
| 2 | Put the target at the **real station distance** | Orange LED solid, no flicker |
| 3 | Move the target 20~30% closer, turn the knob until it just actuates | Note the "just on" position |
| 4 | Move the target 20~30% farther, turn the other way until it just resets | Note the "just off" position |
| 5 | Leave the knob **halfway between the two positions** | This is the max-margin point |
| 6 | Swap in the worst target (black / mirror) and repeat | If it fails → move closer or switch to through-beam |
| 7 | Start motors and solenoids, watch the LEDs | No flicker; flicker = noise or thin margin |
| 8 | Fill in the log sheet and keep it | See below |

**Calibration log (keep a copy on the robot)**

| Item | Value |
|------|-------|
| Sensor ID / mounting position | |
| Supply voltage | |
| Station distance | |
| Actuation distance (near→far) | |
| Reset distance (far→near) | |
| Margin | % |
| Target material / color | |
| Ambient light (indoor / sunlight) | |
| Calibrated by / date | |

### 7.3 Ambient Light on Site

- Keep **direct sunlight** off the lens (factory limit 10000 lx).
- Avoid close **incandescent or halogen** lamps (limit 3000 lx). LED and fluorescent lighting is friendlier because of its high-frequency modulation.
- If venue lighting flickers (stripes on camera), the supply quality is poor; add LC filtering to the sensor.
- Never "test" the lens with a laser pointer or a strong torch. You can cook the optical filter.

---

## 8. Troubleshooting

Work in the order symptom → likely cause → action. **Measure voltages first, edit code second.**

| Symptom | Likely cause | Action |
|---------|--------------|--------|
| Nothing at all, no indicator | No supply / brown-blue swapped / voltage too low | Measure brown-blue; expect 5/12/24V |
| Indicator on, MCU reading never changes | Black wire not connected / no pull-up / wrong pin | Measure the black wire: ≈ pull-up when idle, ≈ 0V when detected |
| Reading always LOW ("detected" forever) | Black wire shorted to ground / pull-up not active / PNP wired with NPN logic | Unplug the black wire and read again; still LOW means the pin is shorted |
| Reading always HIGH ("never detected") | White wire wrong (D-ON mode) / target too far / sensitivity too low | Float the white wire; move the target closer; turn the knob |
| Intermittent, chatters near the trip point | Thin margin / debounce too short / vibration | Shorten the station distance; raise debounce to 10~20 ms |
| Jumps as soon as a motor spins | Noise / poor common ground / signal routed with power | Add 4.7 kΩ pull-up + 100 nF, reroute, add an opto-isolator |
| Black object never detected | Reflectance too low (physics) | Move within 30 mm, or switch to through-beam |
| Clear object never detected | Light passes straight through | Through-beam or ultrasound |
| Range clearly short of rated | Low supply / dirty lens / dark target | Clean the lens (anhydrous alcohol on a lint-free wipe), check the voltage |
| Hot to the touch right after power-up | Supply reversed / overvoltage | Cut power immediately, check for more than 24V |
| Serial has data but the host sees nothing | Wrong baud / software serial / no common ground | 115200 on both ends, USB ground tied to the sensor ground |

**Three-minute localization**:

1. **Watch the LED**: orange follows the target → the sensor is fine, look at wiring or code. LED never changes → supply or sensor problem.
2. **Measure the wire**: multimeter on the black wire. Voltage moves when the target moves → the wire is good. No movement → broken or miswired.
3. **Swap parts**: another jumper, another GPIO, another board. Bisect the problem.

---

## 9. Selection and Alternatives

| Requirement | Recommended model | Why |
|-------------|-------------------|-----|
| Detect props within 10 cm (our case) | **E3Z-D66/D61** (NPN 100 mm) | Cheap, one-sided mounting, 1 ms response |
| Detect black / mirror / clear targets | E3Z-T61 through-beam (15 m) | Blocks the beam, surface-independent |
| Need more range (30~100 cm) | E3Z-D62/D67 (1 m class) | But it is rated on 300×300 white paper; real range is shorter |
| Need PNP for a European PLC | E3Z-D81/D86 | Same size, different output type |
| Very tight space | E3Z-F series / fiber-optic sensors | Smaller, or split head and amplifier |
| Need to know "how far" | Laser rangefinder / ultrasound | Photoelectric only gives a switching state |

**Notes on domestic substitutes**:

- Shape, wire colors and logic are basically the same, so they **are interchangeable**.
- But **5~24V wide range, IP65 vs IP67, 100 mA vs 50 mA** are where they cut corners. Check the label item by item when selecting.
- Cheap parts are inconsistent: across 10 units from one batch the sensitivity can differ noticeably. **Use factory parts in competition-critical positions, or at least carry 2 spares.**

---

## 10. Safety Red Lines

1. **This is not a safety device.** Never use it for personnel protection (e-stop, safety door, light curtain). That requires a safety light curtain plus a safety relay.
2. **24V never enters the MCU.** Any PNP output, or any output type you are unsure about, must be divided or isolated before it touches an MCU pin.
3. **Do not exceed the rated voltage.** If the label says 5~24V, treat 24V as the ceiling. Battery packs above 26V on the robot need a regulator.
4. **Never drive a relay or solenoid coil straight from the output.** 100 mA is the limit, and the inductive kickback will punch through the output transistor. Use a transistor/MOS plus a flyback diode.
5. **Do not hot-plug.** Especially on the 24V side: the arc and surge at the connector are the fastest way to kill a sensor.
6. **Do not clean the lens with strong solvents.** Anhydrous alcohol on a lint-free cloth, gently.
7. **Power down before mounting or removing.** Keep your fingers off the pins; static kills the internal IC (worse in winter).

---

## 11. Practice Tasks for New Members

Finish these in order and you own this sensor:

| # | Task | Deliverable | Pass criterion |
|---|------|-------------|----------------|
| 1 | Determine the output type (NPN/PNP) with a multimeter | One log sheet | Your call matches the measurement |
| 2 | Blink the on-board LED: on with target, off without | Code screenshot | Responds within 3 s, no flicker |
| 3 | Build a counter: +1 per passing object, print over serial | Code + serial screenshot | 10 objects in quick succession counts exactly 10 |
| 4 | Calibrate: measure actuation/reset distance, compute margin | Calibration log | Margin ≥ 30% |
| 5 | Noise test: count while the motors run | Test report | 0 false counts in 10 runs |
| 6 | Publish to ROS2, verify with `ros2 topic echo` | Code + screenshot | Stable rate, no dropped frames |

**Pre-race checklist** (tick every line before the robot goes out):

- [ ] All four wires (brown/blue/black/white) soldered and heat-shrunk
- [ ] Sensor and MCU share ground
- [ ] Pull-up goes to the MCU supply, not 24V
- [ ] White wire matches this project's logic (floating = light-ON)
- [ ] Sensitivity calibrated, green stability LED solid
- [ ] Cables strain-relieved, not flexing with the mechanism
- [ ] Code has debounce and a timeout
- [ ] At least one spare on hand

---

## Appendix A: Glossary

| Term | Meaning |
|------|---------|
| Diffuse-reflective | Light hits a rough surface and scatters in all directions |
| Open collector | The output is the collector of a transistor, so it can only sink or float; the high level comes from an external pull-up |
| NPN / Sinking | Pulls the output line to 0V when active |
| PNP / Sourcing | Pulls the output line to +V when active |
| Pull-up | A resistor that ties the signal line to a supply so it has a defined high level while floating |
| L-ON / D-ON | Light-ON / Dark-ON |
| Hysteresis | Gap between the actuation point and the reset point, used to reject chatter |
| Margin | Headroom between the actual operating point and the calibrated point, in percent |
| Response time | Time from a light change to the output flipping (≤ 1 ms on this model) |

## Appendix B: Sources

Factory material, cross-checked while writing:

- Omron US product page <https://automation.omron.com/en/us/products/family/E3Z/e3z-d66>
- Omron Europe product page <https://industrial.omron.eu/en/products/E3Z-D66>
- Omron E3Z Data Sheet (PDF) <https://media.digikey.com/pdf/Data%20Sheets/Omron%20PDFs/E3Z.pdf>
- LCSC E3Z-D66 page <https://item.szlcsc.com/2859891.html>

Other:

- Team code: `光电传感器.txt`, `r2代码 气动+传感器.txt`
- Research notes behind this manual: [`docs/research-notes.md`](docs/research-notes.md)

> Factory parameters follow the datasheet. The voltage range, ingress rating and output current of our actual unit follow the **package label plus measurement**; the two may differ.

---

## License

- Documentation: CC BY 4.0 (reuse with attribution)
- Code: MIT

---

<sub>ROBOCON Robot Team · Electronics Group · This manual is revised every season. Found a problem? Open an issue or send a PR.</sub>
