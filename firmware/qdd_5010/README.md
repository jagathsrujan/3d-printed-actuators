# QDD-5010 Firmware (`ST B-G431B-ESC1` + `MT6701` + `5010 360KV`)

Production **PlatformIO + SimpleFOC** firmware implementing 25 kHz space-vector FOC current control, native **STM32G431 `TIM4` hardware quadrature**, native **STM32G431 `FDCAN1` 1 Mbps MIT Cheetah CAN protocol**, hardware **VBUS/NTC/overcurrent/watchdog safety interlocks**, and a deterministic state machine for the **6.5:1 QDD-5010** actuator (`12T/27T/66T`, `m = 1.25 mm`).

---

## Verified MB1419 Rev B-01 Wiring Map (`B-G431B-ESC1` ↔ `MT6701` ↔ `5010 360KV`)

| Subsystem | B-G431B-ESC1 Header / Pad | MCU Pin | Connection / Circuit Notes |
|---|---|---|---|
| **Motor Phases** | `J7` (`OUT1`, `OUT2`, `OUT3`) | `TIM1` 6-PWM (`PA8/PC13`, `PA9/PA12`, `PA10/PB15`) | `5010 360KV` 3 phase leads (any order; FOC auto-detects direction) |
| **DC Bus Power** | `J5` (`V+`), `J6` (`GND`) | `PA0` (`A_VBUS`, `169k/18k` divider) | Start on 12V 2–3A bench PSU → 24V SMPS (+ 4700 µF 35V cap) or 4S–6S LiPo (max 25.2V; `D20` TVS = 26V) |
| **MT6701 Power** | **`J8.4`** (`5V_ESC`), **`J8.5`** (`GND`) | — | Powers `MT6701` (`XJX-134`) in **1024 PPR ABZ mode** (`C70 = 0.1 µF`) |
| **MT6701 A/B/Z** | **`J8.1`** (`A+/H1`), **`J8.2`** (`B+/H2`), **`J8.3`** (`Z+/H3`) | **`PB6` (`TIM4_CH1`), `PB7` (`TIM4_CH2`), `PB8`** | MB1419 has `1.8 kΩ` series (`R74/75/77`), `10 kΩ` pull-up to 3.3V (`R71/72/73`), `10 pF` (`C67/68/69`), and `BAT30KFILM` clamps — safe for 5V push-pull ABZ up to >4 MHz. **Use ABZ, not I2C** (the `1.8 kΩ` series resistors degrade open-drain I2C `V_OL`). |
| **CAN Bus** | `J1` (`CANH`, `CANL`, `GND`) | `PA11` (`CAN_RX`), `PB9` (`CAN_TX`), `PC11` (`CAN_SHDN`), `PC14` (`CAN_TERM`) | Onboard `TCAN330DCNT` transceiver + software-controlled `120 Ω` switch (`QDD_CAN_ENABLE_TERM=1` on bus endpoints, `0` on intermediate nodes) |
| **Debug / Serial** | Detachable ST-LINK/V2-1 USB | `PB3` (`USART2_TX`), `PB4` (`USART2_RX`) | 115200 baud ST-LINK VCP (MCU has no native USB wiring; `PA11/PA12` are `CAN_RX`/`PHASE_VL`) |

---

## Safety State Machine & Hardware Interlocks

States: **`DISABLED` → `CALIBRATING` → `DISABLED` (Hi-Z coasting) → `ARMED` ↔ `DISABLED`**, with immediate latch to **`FAULT`** (MOSFETs forced Hi-Z via `motor.disable()`) on any trip:

| Fault Bit | Mask | Trigger Condition | Recovery |
|---|---:|---|---|
| `FAULT_VBUS_LOW` | `0x01` | `VBUS < 9.0 V` (DMA `A_VBUS`) | `EXIT_MOTOR_MODE` (`0xFF..FD`) or Serial `C` once `VBUS` in range |
| `FAULT_VBUS_HIGH` | `0x02` | `VBUS > 27.5 V` (protects 26V TVS `D20`) | Same once `VBUS` in range |
| `FAULT_OVERTEMP` | `0x04` | Board NTC `> 80.0 °C` (DMA `A_TEMPERATURE`) | Same once cooled below `80 °C` |
| `FAULT_OVERCURRENT` | `0x08` | `|Iq| > 1.5 × CURRENT_LIMIT_A` for 5 consecutive 1 ms samples | Same |
| `FAULT_WATCHDOG` | `0x10` | No CAN command for `> 250 ms` while CAN-armed | Same |
| `FAULT_ENCODER` | `0x20` | `TIM4` encoder init failure | Non-recoverable (power cycle / fix wiring) |
| `FAULT_FOC_INIT` | `0x40` | Driver / current-sense / `initFOC()` failure | Non-recoverable (power cycle / check magnet gap) |

**Status LED (`PC6` Red LED):**
- `DISABLED`: 1 Hz slow heartbeat (100 ms pulse)
- `CALIBRATING`: 10 Hz fast blink
- `ARMED`: Solid ON
- `FAULT`: Double-flash pattern every 1 s

---

## CAN Protocol (1 Mbps Classic CAN, MIT Cheetah Compatible)

- **Host → Actuator (`ID = QDD_CAN_NODE_ID`, 8 bytes):**
  - Impedance frame: `p_des` (16b, `[-12.5, +12.5] rad`), `v_des` (12b, `[-30, +30] rad/s`), `kp` (12b, `[0, 500] N·m/rad`), `kd` (12b, `[0, 5] N·m·s/rad`), `t_ff` (12b, `[-12, +12] N·m`).
  - Special frames (checked before impedance decode):
    - `FF FF FF FF FF FF FF FC` — **Enter Motor Mode (Arm with 250 ms watchdog)**
    - `FF FF FF FF FF FF FF FD` — **Exit Motor Mode (Disarm Hi-Z & clear recoverable faults)**
    - `FF FF FF FF FF FF FF FE` — **Zero Output Shaft Position**
- **Actuator → Host Reply (`ID = QDD_CAN_MASTER_ID`, default `0x00`, 6 bytes):**
  - Sent immediately on every valid RX frame: `[node_id (8b), p_meas (16b), v_meas (12b), t_meas (12b)]`.
- **Diagnostic Telemetry (`ID = 0x100 + QDD_CAN_NODE_ID`, 8 bytes, 10 Hz + on state change):**
  - `[state (u8), fault_flags (u8), vbus_mV (u16 LE), temp_dC (i16 LE), iq_mA (i16 LE)]`.
- Host Python codec: [`host/mit_can_codec.py`](host/mit_can_codec.py) (verified bit-exact against `include/mit_protocol.hpp` in CI via `tests/test_mit_protocol.py`).

---

## Safe Bench Bring-Up Sequence

1. **Keep the detachable ST-LINK/V2-1 daughterboard attached** during bring-up.
2. Build & flash with PlatformIO:
   ```bash
   cd firmware/qdd_5010
   pio run -t upload
   pio device monitor -b 115200
   ```
3. **Unloaded motor test first (outside gearbox):**
   - Power from a **12 V, 2–3 A current-limited bench PSU** (`voltage_sensor_align = 0.4 V` draws ~1.6–2.5 A safely).
   - Verify serial boot log prints healthy `VBUS`, `Board NTC`, `FDCAN1 ready @ 1 Mbps`, and `FOC calibration complete -> DISABLED (Hi-Z)`.
   - Send `S` to inspect live telemetry (`IDX=<count>@<raw_cnt>` verifies `PB8` MT6701 Z-index pulses once per motor revolution).
   - Send `W` while disarmed to persist FOC alignment (`sensor_direction`, `zero_electric_angle`, `gear_ratio`, limits) with IEEE CRC-32 into STM32G431CB **Flash Page 63 (`0x0801F800`)** — subsequent boots arm instantly without re-spinning! Send `R` to erase saved calibration.
   - Send `E1` to arm in bench mode (watchdog disabled for typing), twist bell to feel virtual spring (`Kp = 1.5`), send `P1.57` for a 90° move, send `E0` to release to Hi-Z.
4. **Install into 6.5:1 QDD-5010 planetary gearbox:**
   - Bus voltage tracks `A_VBUS` automatically (12 V → 24 V SMPS / 6S LiPo). Raise `CURRENT_LIMIT_A` gradually from `4.0 A` → `12–15 A` while monitoring board NTC temperature via `S` or CAN diagnostic frame `0x100 + node_id`.

---

## Host Controller & Automated Engineering Datasheet CLI

Run full characterization sweeps (hardware `socketcan`/`slcan` or built-in deterministic physics simulator `--backend sim`) and generate a 4-panel engineering datasheet PNG + JSON metrics:

```bash
# 1. Dry-run physics loopback characterization (zero hardware needed)
python firmware/qdd_5010/host/qdd_host.py --backend sim --mode characterize --output telemetry.csv

# 2. Generate 4-panel Actuator Engineering Datasheet PNG + JSON summary
python firmware/qdd_5010/host/generate_datasheet.py --csv telemetry.csv --png datasheet.png --json metrics.json
```

