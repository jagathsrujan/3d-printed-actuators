# India Hardware Sourcing & Budget Guide (QDD-5010 & DIY Actuators)

This guide documents verified Indian domestic sourcing (INR incl. GST, zero customs surprises) for our locked flagship build — **QDD-5010** (`5010 360KV` + `ST B-G431B-ESC1` + `MT6701` + `6808ZZ`) — along with lower- and higher-budget alternatives.

> **Critical Motor vs. Driver Rule:**
> - **Low-resistance pancake drone outrunners** (`5010 360KV`, $R_{\text{phase}} \approx 0.15\text{–}0.25\,\Omega$) deliver high QDD torque but **require a current-sensing high-current FOC driver** (`B-G431B-ESC1` or `ODESC V4.2`). Never drive a `5010 360KV` under load on a 2.5 A `SimpleFOCmini` (`DRV8313`).
> - **High-resistance gimbal motors** (`2805 140KV`, `2208 80KV`, $R_{\text{phase}} \approx 5\text{–}15\,\Omega$) are safe on `SimpleFOCmini` or `MKS Dual FOC V3.3`, suited for light wrists/haptics.

---

## Locked Flagship BOM: `QDD-5010` (~₹4,850–₹5,920 / joint excl. PSU)

| Subsystem | Exact Part | Key Spec | Qty | Indian Vendors | Est. Price (INR) |
|---|---|---|---:|---|---:|
| **Motor** | **5010 360KV Pancake BLDC** | 12N14P (7 pole pairs), Ø50 mm, 4 mm shaft, 16×19 mm M3 mount | 1 | Robu.in, FlyRobo, Zbotic | ₹1,066 – ₹1,499 |
| **FOC Driver + MCU + CAN** | **ST B-G431B-ESC1 Discovery** | STM32G431CB (170 MHz + CORDIC), 40A MOSFETs, 3-shunt current sense, onboard CAN, detachable ST-LINK | 1 | Evelta.com (Mumbai) | ₹2,791 – ₹3,802 |
| **Motor Encoder** | **MT6701 Module (`XJX-134`)** | 14-bit (16,384 CPR), ABZ / SSI / I2C, includes Ø6×2.5 mm N35 diametric magnet | 1 | Robu.in, DNA Solutions | ₹269 |
| **Output Bearing** | **6808-2RS / 6808ZZ** | Thin-section deep-groove ball bearing (40 mm ID × 52 mm OD × 7 mm W) | 1 | Local bearing market / Robu | ₹120 – ₹350 |
| **Planet Axles & Fasteners** | M5×20 mm dowel/shoulder pins (×3), M3 SHCS assortment | ISO 4762 + M3 heat-set/hex nuts | 1 set | Local hardware / Robu | ~₹150 |

### Bench & Multi-Joint Accessories (One-Time Purchases)

| Item | Spec | Indian Vendors | Est. Price (INR) |
|---|---|---|---:|
| **Power Supply** | 24V 10A (240W) SMPS (+ 4700 µF 35V electrolytic cap across DC bus for regen spikes) or 4S–6S LiPo | Robodo, Robu.in | ₹1,250 |
| **PC-to-CAN Adapter** | USB-to-CAN (CANable/SLCANN) or ESP32 DevKit (₹350) + SN65HVD230 CAN transceiver (₹139) | Probots, Robu.in | ₹490 – ₹1,500 |
| **Phase 2 Dyno Kit** | HX711 + 10 kg load cell + second MT6701 (for output torque/backlash curves) | Robu.in, Robocraze | ~₹550 |

---

## Verified Domestic Indian Vendors (No Customs Delays)

- **Robu.in** (Pune) — `5010 360KV`, `MT6701 (XJX-134)`, `INA240`, `SN65HVD230`, `2805`/`2208` gimbal motors, fasteners.
- **Evelta.com** (Mumbai) — Authorized ST distributor (`B-G431B-ESC1`, `SimpleFOCmini`, `DFRobot 4015 BLDC`).
- **Probots.co.in** (Bengaluru) — `MKS Dual FOC V3.3` (₹3,099), `ODESC V4.2` (₹7,399), `MKS SERVO42C` (₹2,999), `SN65HVD230` (₹139).
- **Robosap.in** — `MKS ESP32 FOC Mega` (₹2,714), `MKS ESP32 FOC V2.0` (₹3,953), `SimpleFOCmini` (₹696).
- **FlyRobo.in** (Ahmedabad) & **Robocraze.com** (Bengaluru) — `5010 360KV`, Tarot `4008`, `MCP2515`, SMPS.
- **Local Bearing Markets** (SP Road Bengaluru, Lamington Road Mumbai, Chawri Bazar/Kashmere Gate Delhi, Ritchie Street Chennai) — best pricing for `6808-2RS` and `608ZZ` bearings (₹40–₹180).

---

## Why `MT6701` + `B-G431B-ESC1` Works So Cleanly Together

The `B-G431B-ESC1` exposes its sensor pads (**`J8`** — note `J5`/`J6` are `VBUS+`/`GND`) on **`PB6 (A+/H1)`**, **`PB7 (B+/H2)`**, and **`PB8 (Z+/H3)`** — it does **not** break out a dedicated SPI header. Because the `MT6701` outputs **1024 PPR (4096 CPR) ABZ quadrature** natively, it plugs straight into `J8` (`PB6/PB7/PB8`) and runs in **STM32 TIM4 hardware quadrature mode** with zero bus latency, leaving the onboard **`CANH`/`CANL`** transceiver (`PA11`/`PB9`) completely free for 1 Mbps MIT-protocol CAN bus control.
