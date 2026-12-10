# E3Z-D66-BG Cheat Sheet (print-and-tape-to-the-wall)

[简体中文](cheatsheet.zh-CN.md) ｜ [繁體中文](cheatsheet.zh-TW.md) ｜ **English**

> Full manual: [README.en.md](README.en.md)

## Wire colors

| Wire | Connect to | Notes |
|----|----|------|
| Brown | +V | 5 / 12 / 24 V |
| Blue | 0V | **Must share ground with MCU** |
| Black | Output | NPN: pulls to 0V when active |
| White | Mode | Open = light-ON ｜ to 0V = dark-ON |

## Three lines of code

```cpp
pinMode(2, INPUT_PULLUP);                    // NPN needs a pull-up
bool hit = (digitalRead(2) == LOW);          // LOW = detected
```

## Identify NPN / PNP (multimeter)

1. Brown → 5V, blue → 0V, leave white open;
2. Red probe on black wire, black probe on 0V;
3. Move white paper closer: reading jumps to **near supply voltage** → PNP; drops to **0~1V** → NPN.

## Key specs

| Item | Value |
|----|-----|
| Sensing distance | 100 mm (white paper 100×100) |
| Light source | Infrared 860 nm (may be red; invisible does not mean broken) |
| Response time | ≤ 1 ms |
| Output | NPN open collector, ≤ 100 mA, residual ≤ 1 V |
| Voltage | Factory 12~24 V ｜ team label 5~24 V |
| Current | ≤ 30 mA |
| Protection | IP67 (domestic version may be IP65) |

## Wiring: pick one of four

| Case | Option |
|------|------|
| Bench debug | 5V supply + internal pull-up |
| 24V on robot + NPN | 1 kΩ in series on black, 4.7 kΩ pull-up to **3.3V** (not 24V!) |
| PNP output | 24V: 22k/3.3k divider ｜ 12V: 10k/3.3k divider |
| Heavy noise / no common ground | PC817 optocoupler isolation |

## Three-minute troubleshooting

1. **Watch the lamp**: orange lamp follows the target → sensor is fine, check wiring and code;
2. **Measure the wire**: does the black wire voltage change when active?
3. **Swap parts**: swap wire, pin, board — narrow down by halves.

## Pre-run checklist

- [ ] All four wires soldered + heat shrink
- [ ] Common ground
- [ ] Pull-up tied to MCU supply
- [ ] White-wire mode matches the logic
- [ ] Sensitivity calibrated, green stable lamp steady on
- [ ] Cables strain-relieved
- [ ] Code has debounce + timeout guard
- [ ] Carry 1 spare

## Red lines

❌ 24V straight into MCU ｜ ❌ Output driving a relay coil directly ｜ ❌ Hot-plugging ｜ ❌ Using it as a safety device
