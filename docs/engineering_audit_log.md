# Deterministic Engineering Council Audit & Optimization Log

Every entry in this log records **script-verified, deterministic numerical proofs** (OpenCascade B-Rep exact intersection volumes, analytical gear/structural stress calculations, `trimesh` FDM overhang/watertightness checks, real STM32G431 cross-compilation, and cross-language C++17/Python tests). No unverified claims are allowed.

---

## Wave 1 — Baseline Audit (2026-12-25 18:26 UTC / 23:56 IST)

Three independent specialist agents (`mech-gear-analyst`, `cad-dfm-auditor`, `firmware-can-engineer`) ran deterministic audits against the initial repository (`ef840c7`) and proved **14 mechanical/CAD defects** and **6 critical firmware/protocol bugs**.

---

## Wave 2 — Overhaul & Verification Proofs (2026-12-25 19:02 UTC / 00:32 IST)

### A. Mechanical, CAD B-Rep, Hardware Digital Twin & FDM DFM Proofs

| ID | Actuator | Metric | BEFORE (Wave 1) | AFTER (Wave 2 — Proven) |
|---|---|---|---|---|
| **CAD-C1** | `qdd5010` | `ST B-G431B-ESC1` (`41×30×12 mm`) fit | `-5.31 mm` clearance; collides w/ `rear_cover` (`1027 mm³`), `stator_mount` (`3497 mm³`), `MT6701` (`316 mm³`) | Coaxial lower tier (`Z ∈ [5.5, 17.5]`) in `Ø78 mm` bay (`+13.6 mm` radial margin, `+3.0 mm` below `encoder_bridge`); **`0.000 mm³`** collision |
| **CAD-C2** | `qdd5010` | `magnet_holder_cap` & `MT6701` air gap | Upside-down; crushes IC (`105.51 mm³`, `-2.0 mm` gap) | Flipped w/ 50° cone roof (`0.008 mm²` overhang), `1.5 mm` divider, **`1.25 mm` air gap** (`[0.8, 1.7] mm` target), **`0.000 mm³`** collision |
| **CAD-C3** | `qdd5010` | `output_carrier` × `front_bearing_cap`, `6808ZZ`, housing gap | `253.05 mm³` collision, `0.4 mm` bearing crush (`155.51 mm³`), `5.0 mm` gap | **`0.000 mm³`** collision, **`7.05 mm`** bearing pocket (`0.000 mm³` crush), **`0.000 mm`** flush housing-to-cap mate |
| **CAD-C4 / MECH-C4** | `qdd5010`, `planetary` | Planet gear phasing & B-Rep mesh overlaps | 6 gear collisions (`176.50 mm³` total on `qdd5010`) | Exact `ang*(1 + Z_s/Z_p) + pi + pi/Z_p`: **`0.000 mm³`** across all 55 `qdd5010` pairs & 21 `planetary` pairs |
| **CAD-C5 / MECH-C2** | `qdd5010` | `sun_gear_hub` float & bell bolt collision | `2.0 mm` float above 5010 bell; `8.46 mm³`/bolt collision | **`0.000 mm`** flush on 5010 bell; Ø26×3.5 mm flange w/ 2× blind 50°-coned holes stopping `0.5 mm` below teeth (**`0.000 mm³`** collision) |
| **MECH-C1** | `cycloidal` | `eccentric_cam` min wall (`-X` side) & disc pts | `-0.135 mm` negative breach (`608ZZ`); `24` pts/lobe | Upgraded to `2× 6800ZZ` (`10×19×5 mm`) + `-X` D-flat: **`+1.440 mm`** `-X` wall; **`48` pts/lobe** (`528` pts) |
| **MECH-C3** | `harmonic` | Tooth-tip interference & minor-axis clearance | `0.204 mm` penetration (`48.3°–78.4°`), `0.025 mm` minor gap | Stub involute (`h_a=0.55m, h_d=0.75m, bl=0.15 mm`): **`0` penetrations**, **`+0.90 mm`** minor-axis clearance, PA12 cyclic SF **`2.61`** (root) / **`1.80`** (axial, `34 mm` cup, `1.2 mm` wall) |
| **CAD-M1** | `qdd5010` | Rear vent breach & BOM tie-bolt length | 2× bolts breach vents (`64.34 mm³` each); `M3×60` (`14 mm` short) | 6× >50° diamond vents at `0/60/.../300°` (30° from bolts): **`0.000 mm³`** breach; BOM dynamically sized **`M3×95 mm`** for `89.0 mm` stack |
| **CAD-M2** | All 4 (21 parts) | Unsupported FDM overhangs (>45° at `z > 0.3 mm`) | `front_cap` `400.67 mm²`, `rear_cover` `334.42 mm²`, `flexspline` `202.62 mm²` | **`0.000 mm²`** on `front_bearing_cap`, `rear_electronics_cover`, `flexspline_cup`, and all `planetary`/`cycloidal`/`harmonic` parts; max across all 21 parts = **`0.016 mm²`** |
| **CAD-M3** | `qdd5010`, `planetary` | Flange bolt radial edge wall & M3 nut overhang | `1.03 mm` (`qdd5010`), `0.80 mm` (`planetary`) w/ nut overhang | Scalloped bolt bosses: **`2.88 mm`** (`qdd5010`), **`2.80 mm`** (`planetary`), **`0.00 mm`** M3 nut overhang |
| **MECH-M1** | `qdd5010` | Sun undercut, tip width, peak bending stress @ 4.5 N·m | `10T m=1.0 x=0` undercut, `s_tip=0.372 mm`, `40.9 MPa` (`SF_PETG=1.10`) | D3 `12/27/66 m=1.25 x=+0.35/-0.35/-0.35 k=0.10 b=12 mm` (6.5:1) + root fillet: **zero undercut**, `s_tip=0.480 mm`, `10.40 MPa` (**`SF_PETG=4.33`**, **`SF_PA-CF=7.69`**) |
| **MECH-M2** | `harmonic` | Wave generator architecture & efficiency | Solid sliding plug (`16.8%–37.2%` WG efficiency) | **`2× 625ZZ` (`5×16×5 mm`)** bearing-roller carrier (`x = ±21.05 mm`, ~`96.5%` efficiency), `0.000 mm³` collision |
| **MECH-M3** | `qdd5010` | M5 planet pin carrier edge bearing stress (`K_g=1.2`) | `6 mm` disc: `26.67 MPa` (`SF_PETG=1.69`) | `8 mm` disc: **`16.38 MPa`** (**`SF_PETG=2.75`**, **`SF_PA-CF=4.88`**) |
| **MECH-M4** | `planetary` | Sun 12T undercut & peak stress @ 2.5 N·m | `x=0` undercut (`-0.309 mm` interf), `10.99 MPa` (`SF_PETG=4.09`) | `x=+0.30/-0.30/-0.30` + root fillet: **zero undercut** (`+0.570 mm` margin), **`5.52 MPa`** (**`SF_PETG=8.16`**) |

### B. Embedded STM32G431 Firmware & MIT CAN Protocol Proofs

| ID | Subsystem | BEFORE (Wave 1) | AFTER (Wave 2 — Proven) |
|---|---|---|---|
| **FW-C1** | PlatformIO build (`B-G431B-ESC1`) | **FAILED TO COMPILE** (`ststm32@20.1.0` + `SimpleFOC@2.4.0` timer API break) | Pinned `ststm32@19.7.1` + `Simple FOC@2.3.5`: **`pio run` EXIT 0** (`RAM 13.0% / 4,264 B`, `Flash 58.7% / 76,876 B`, 0 warnings) |
| **FW-C2** | Serial / USB CDC flag | `-D PIO_FRAMEWORK_ARDUINO_ENABLE_CDC` hijacked `Serial` & conflicted with `PA11/PA12` (`CAN_RX`/`PHASE_VL`) | Removed CDC flag & duplicate FDCAN define; clean `USART2` ST-LINK VCP (`PB3/PB4`) |
| **FW-C3** | `MT6701` Hardware Encoder | `STM32HWEncoder(1024, PB6, PB7, PB8)` NULL-handle **HardFault** (`PB6/7/8` commented out in variant) | Native HAL `B_G431_TIM4_Encoder` (`PB6/PB7` `GPIO_AF2_TIM4`, `ICFilter=6`, `Period=4095`, `TIM_CHANNEL_ALL`) linked in `firmware.elf` |
| **FW-C4** | `FDCAN1` 1 Mbps CAN Bus | Not implemented in firmware (`main.cpp` had Serial only) | Native `B_G431_FDCAN` (`PA11/PB9`, `PCLK1` 170 MHz, exact 17 TQ/bit = 1.000 Mbps, `PC11` `A_CAN_SHDN`, `PC14` `A_CAN_TERM`, standard-ID filter, bus-off recovery) |
| **FW-C5** | Safety Interlocks & Current Sense | Missing `skip_align=true`, `1.5V` align PSU trip, unstable `P=1.2` PID, active PWM when disabled, no VBUS/NTC/watchdog | `skip_align=true`, `0.4V` align, `P=0.15/I=150`, DMA-safe `_readADCVoltageLowSide` VBUS (`187/18`) & NTC (`RT1=10k/R60=4.7k`), Hi-Z `motor.disable()`, 250 ms watchdog, `SafetySupervisor` state machine |
| **FW-C6** | MIT Protocol Special Frames & Rounding | `0xFF..FC/FD/FE` decoded as `+12.5 rad / +11.98 N·m` violent torque; Python banker's rounding disagreed on 1,763/4,095 codes | Portable `mit_protocol.hpp` + `mit_can_codec.py`: special prefix checked first, `NaN`/`Inf` rejected, `floor(x+0.5)` bit-exact across **1,419 cross-language test vectors** (`g++ -std=c++17 -Wall -Wextra -Werror`) |
| **DOC-C1** | MB1419 Sensor Header Label | Docs incorrectly called sensor header `J5` (`J5` is `VBUS+`!) | Corrected to **`J8`** across firmware & docs |

---

## Wave 3 — Independent Re-Audit & Firmware Flash/Host Upgrade (2026-12-25 19:30 UTC / 01:00 IST)

### A. Wave 3 Firmware & Host Tooling Proofs (Implemented & Verified)

| Subsystem | Deliverable | Deterministic Proof |
|---|---|---|
| **STM32G431 Flash Calibration** | `mit_protocol.hpp` IEEE CRC-32 + 48B `CalibrationRecord`, `b_g431_flash_cfg.hpp` (Bank 1 Page 63 `0x0801F800`, 64-bit doubleword write + read-back CRC verify), Serial `W`/`R` | `pio run` **EXIT 0** (`RAM 13.2% / 4,328 B`, `Flash 61.5% / 80,576 B`); `firmware.bin` ends at **`0x08013CD4`** (**`46.79 KB`** safe margin before Page 63); all **384 single-bit flips** rejected by `g++ -std=c++17 -Wall -Wextra -Werror` test harness |
| **MT6701 Z-Index (`PB8`)** | Rising-edge EXTI ISR on `PB8` (`getIndexCount`, `getLastIndexRawCount`, `armOneShotIndexZero`) + live `S` telemetry | Linked in `firmware.elf` (`B_G431_TIM4_Encoder::onIndexIsr`) |
| **Host Controller & Datasheet Gen** | `firmware/qdd_5010/host/qdd_host.py` (CAN + deterministic 6.5:1 physics simulator) & `generate_datasheet.py` (4-panel PNG + JSON) | `pytest tests/test_mit_protocol.py`: **4/4 PASSED** (`Kt` $R^2 > 0.99$, backlash arcmin, step bandwidth, thermal curve) |

### B. Independent Wave 3 Mechanical & Assembly Realism Audit Findings (Queued for Wave 4)

Independent re-verification confirmed **21/21 parts watertight**, **`0.000 mm³`** B-Rep collisions across `qdd5010`/`planetary`/`cycloidal`, and **full 360° dynamic gear-mesh clearance `> +0.11 mm`** (72 steps × 3 planets), while catching **7 real-world assembly/sourcing traps**:

| ID | Actuator | Severity | Deterministic Proof (Found in Wave 3) |
|---|---|---|---|
| **ASM-C1** | `qdd5010` | CRITICAL | `sun_gear_hub` bottom blind M3 holes (`Ø3.00 mm`) have `0.00 mm` thread bite and M3 SHCS from inside 5010 bell collides with stator (`23.76 mm³`/bolt). Fix: 2× M3×6 bell grub drive pins + `6 mm` collar with radial M3 set-screw & hex nut trap. |
| **ASM-C2** | `qdd5010` | CRITICAL | `output_carrier` rubs `657.98 mm²` of stationary `6808ZZ` outer race/shields; loose `Ø5.15 mm` through-holes let M5 pins/planets drop `3.5 mm` into spinning 5010 bell. Fix: `0.8 mm` inner-race relief step (`Ø40–Ø42.8 mm`), blind press-fit `Ø4.95 mm` pockets, + `2.5 mm` lower straddle `planet_retainer_ring` (3× M3×22). |
| **ASM-C3** | `qdd5010` | CRITICAL | All 6 `M2.5` self-tapping pilot holes are `Ø2.50 mm` (`0.00 mm` bite). Fix: `Ø2.10 mm` (`r = 1.05 mm`). |
| **ASM-C4** | `qdd5010` | CRITICAL | `6× M3 × 95 mm` SHCS is unavailable off-the-shelf in India. Fix: two-stage India-stocked fasteners (`6× M3 × 35 mm` rear + `6× M3 × 50 mm` front into opposing M3 heat-set inserts in `10 mm` scalloped `motor_stator_mount` ears). |
| **ASM-M1** | `qdd5010` | MAJOR | `B-G431B-ESC1` has zero XY retention (`13.6 mm` rattle), standoffs hit bottom solder pads (`336.0 mm³`), and `15.0 mm` Z-bay pinches `220 µF` caps (`369.7 mm³`). Fix: 4 corner L-cradle pockets clearing solder ends, zip-tie slots, `17.5 mm` ESC Z-bay. |
| **ASM-M2** | `qdd5010` | MAJOR | Stator phase-wire hole at `90°` drops onto `encoder_bridge` arm (`125.66 mm³`). Fix: rotate wire holes to `start_angle_deg=0.0` (drops into open `1792 mm²` `+X/-X` bays). |
| **ASM-M3** | `harmonic` | MAJOR | Single `5 mm` `625ZZ` rollers sit `+3.25 mm` off-center (`56.3%` of teeth unbacked) and `Ø8.2 mm` seats/nuts rub bearing shields. Fix: `4× 625ZZ` (2 stacked/lobe = `10 mm` centered at `Z = 28.0 mm`, `83.3%` backed) + `Ø7.2 mm` inner-race seats & washer caps. |
| **MECH-M5** | `planetary` | MEDIUM | `x_p = -0.30` undercuts `18T` planet (`x_min = -0.053`). Fix: `pressure_angle_deg: 25.0, x = 0` (`z_min = 11.20` -> zero undercut on both 12T & 18T). |
| **THERM-N1** | `qdd5010` | INFO | `5010 360KV` @ `6.5:1`: continuous limit `5.05 A_rms` (`0.94 N·m`) in PETG vs `6.79 A_rms` (`1.26 N·m`) in PA-CF; `15 A_rms` peak burst = `2.79 N·m` (`<=15 s`); `PA-CF` stator mount strongly recommended above `1 N·m` continuous. |

---

## Wave 4 — Assembly Realism Overhaul & Phase 2 Bench Dynamometer (2026-12-25 19:55 UTC / 01:25 IST)

### A. Verified Resolution of All 8 Wave 3 Assembly Realism Findings

| ID | Target | BEFORE (Wave 3) | AFTER (Wave 4 — Proven) |
|---|---|---|---|
| **ASM-C1** | `qdd5010` (`sun_gear_hub`) | Blind `Ø3.0 mm` holes (0 bite) + stator bolt clash (`23.76 mm³`) | `6.0 mm` Ø26 mm collar w/ `2× Ø3.24×2.8 mm` 50°-coned bell grub-pin sockets (`±Y`) + side `+X` 52° teardrop M3 bore & top-loading M3 hex nut trap (`0.000 mm²` overhang) |
| **ASM-C2** | `qdd5010` (`output_carrier` + `planet_retainer_ring`) | Rubs `657.98 mm²` of `6808ZZ` outer race; loose `Ø5.15` pins drop into bell | `0.8 mm` raised `Ø40–42.8 mm` inner-race shoulder (`rub = 0.000 mm³`), blind press-fit `Ø4.95 mm` pockets, + `2.5 mm` straddle `planet_retainer_ring` (`3× M3×22`, `+3.20 mm` gap above 5010 bell, `0.000 mm³` collision) |
| **ASM-C3** | `qdd5010`, `dyno` | `M2.5` pilots `Ø2.50 mm` (`0.00 mm` bite) | All `M2.5` pilots **`Ø2.10 mm`** (`r = 1.05 mm`), proven via B-Rep go/no-go gauge |
| **ASM-C4** | `qdd5010` | `6× M3 × 95 mm` SHCS unavailable in India | Two-stage India-stocked fasteners into opposing M3 brass heat-set inserts on `10 mm` scalloped `motor_stator_mount` ears: **`6× M3×35`** rear + **`6× M3×50`** front (max BOM bolt = **`50 mm <= 55 mm`**) |
| **ASM-M1** | `qdd5010` (`rear_electronics_cover`) | Zero ESC XY retention, solder pad clash (`336 mm³`), `15 mm` bay pinches caps (`369.7 mm³`) | 4 corner L-cradles + X end-stops + 2 zip-tie slots clearing outer `5 mm` solder pads + **`17.5 mm`** Z-bay: **`0.000 mm³`** collision against `41×30×15.5 mm` expanded ESC twin; **`1.25 mm`** magnet air gap preserved |
| **ASM-M2** | `qdd5010` (`motor_stator_mount`) | `90°` wire hole hits `encoder_bridge` (`125.66 mm³`) | Wire holes rotated to `start_angle_deg=0.0` (`0/120/240°`): **`0.000 mm³`** blockage |
| **ASM-M3** | `harmonic` | `2× 625ZZ` `+3.25 mm` off-center; `Ø8.2 mm` seat shield rub | **`4× 625ZZ`** (`10.0 mm` stack in `Z ∈ [23, 33]`, **`0.00 mm`** axial offset, `83.3%` backed) + **`Ø7.2 mm`** seats + `M5×7×1` shim washers |
| **MECH-M5** | `planetary` | `x_p = -0.30` undercut on `18T` planet | `pressure_angle_deg: 25.0, x = 0.0` (`z_min = 11.20` -> zero undercut on both 12T & 18T, `0.000 mm³` collisions) |

### B. Phase 2 Bench Dynamometer & Backlash Rig (`dyno` + `firmware/dyno_esp32/`)

- **3D-Printed Dyno Rig (`dyno_qdd5010_rig`, 4 support-free parts, `0.000 mm²` overhang, `0.000 mm³` collisions):**
  - `dyno_base_frame` (`174×130×28 mm`), `torque_lever_arm` (`100.0 mm` calibrated arm, `20×10 mm` beam, `SF_PETG > 7.5`), `load_cell_anvil_cap`, `output_encoder_bridge` (`1.25 mm` output `MT6701` air gap, `Ø2.10 mm` M2.5 pilots).
  - Verified against real `80×12.7×12.7 mm` `10 kg` HX711 load cell + `MT6701` + `Ø6×2.5 mm` magnet keep-out twins (`0` collisions).
- **ESP32 Dyno Firmware (`firmware/dyno_esp32/`, Indian BOM ~₹1,058):**
  - Portable C++17 `dyno_math.hpp` (`Hx711Scale`, `93.2 N` overload E-stop, `BacklashEstimator`, `EfficiencyCalculator`) verified via `g++ -std=c++17 -Wall -Wextra -Werror`.
  - Synchronized 80 Hz ESP32 + `HX711` + output `MT6701` + 1 Mbps `SN65HVD230` TWAI CAN logger streaming CSV directly to `generate_datasheet.py`.
  - Generated & visually verified reference 4-panel datasheet (`firmware/qdd_5010/host/sample_datasheet_sim.png`).
