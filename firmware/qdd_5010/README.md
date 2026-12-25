# QDD-5010 Firmware (`ST B-G431B-ESC1` + `MT6701` + `5010 360KV`)

Starter **PlatformIO + SimpleFOC** firmware implementing 25 kHz space-vector FOC current control and the **MIT Cheetah impedance control law** (`Kp, Kd, tau_ff`) for the QDD-5010 actuator.

---

## Wiring Map (`B-G431B-ESC1` ↔ `MT6701` ↔ `5010 360KV`)

| Subsystem | B-G431B-ESC1 Pad | Connection | Notes |
|---|---|---|---|
| **Motor Phases** | `U`, `V`, `W` | `5010 360KV` 3 phase leads | Any order (SimpleFOC auto-detects direction) |
| **Power Input** | `VBUS+`, `GND` | 12V bench PSU (bring-up) → 24V SMPS + 4700 µF 35V cap or 4S–6S LiPo | Always start on a current-limited supply (2–3 A) |
| **MT6701 Power** | `5V` or `3V3`, `GND` | `VCC`, `GND` on `XJX-134` | Check board jumper for ABZ mode (1024 PPR default) |
| **MT6701 A/B/Z** | `H1 (PB6)`, `H2 (PB7)`, `H3 (PB8)` | `A`, `B`, `Z` on `MT6701` | Driven by STM32 **TIM4 hardware quadrature** (0 µs bus latency) |
| **CAN Bus** | `CANH`, `CANL` | Twisted pair + 120 Ω end terminators | Onboard transceiver wired to `PA11` / `PB9` |

---

## Safe Bench Bring-Up Sequence (Do Not Skip!)

1. **Keep the detachable ST-LINK daughterboard attached** during initial bring-up.
2. Flash from VS Code PlatformIO (or CLI on your PC):
   ```bash
   cd firmware/qdd_5010
   pio run -t upload
   pio device monitor -b 115200
   ```
3. **Unloaded motor test first (outside gearbox):**
   - Power from a **12V, 2–3A current-limited bench supply**.
   - Verify `motor.initFOC()` prints `MOT: Success!` and `sensor.getAngle()` moves smoothly when spinning the `5010` bell by hand.
   - Send `E1` over serial monitor → twist the motor bell by hand to feel the virtual spring (`Kp = 1.5`).
   - Send `P1.57` to command a smooth 90° move; send `E0` to release.
4. **Install into 3D-printed QDD-5010 gearbox:**
   - Raise `SUPPLY_VOLTAGE_V` to `24.0f` and gradually step `CURRENT_LIMIT_A` from `4.0f` → `12.0f` while monitoring MOSFET temperature.
5. **Host CAN Integration:**
   - Use [`host/mit_can_codec.py`](host/mit_can_codec.py) for bit-exact MIT Cheetah / CubeMars 8-byte CAN command & 6-byte telemetry frames (`[-12.5, +12.5] rad`, `[-30, +30] rad/s`, `Kp [0, 500]`, `Kd [0, 5]`, `tau_ff [-12, +12] N·m`).
