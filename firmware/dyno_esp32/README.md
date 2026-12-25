# QDD-5010 Phase 2 Bench Dynamometer (`ESP32` + `HX711` + `MT6701` + `SN65HVD230`)

Low-cost synchronized **80 Hz bench dynamometer** that commands the `QDD-5010` actuator over **1 Mbps MIT Cheetah CAN** while measuring true output torque (10 kg load cell on a **100 mm 3D-printed torque arm**) and true output shaft angle (second `MT6701` magnetic encoder) to quantify effective $K_t$, gearbox backlash in arcminutes, step response, and thermal rise.

---

## Indian Budget Electronics BOM (~₹1,058 Total)

| Part | Spec | Qty | Indian Vendors | Est. Price (INR) |
|---|---|---:|---|---:|
| **ESP32 DevKit V1** | Dual-core 240 MHz + native TWAI CAN | 1 | Robu.in, Probots | ₹350 |
| **HX711 + 10 kg Load Cell** | 24-bit bridge ADC + straight bar load cell | 1 | Robu.in, Robocraze | ₹300 |
| **MT6701 (`XJX-134`)** | 14-bit I2C output shaft encoder + Ø6×2.5 mm magnet | 1 | Robu.in, DNA Solutions | ₹269 |
| **SN65HVD230 Module** | 3.3 V CAN bus transceiver (120 Ω onboard) | 1 | Probots, Robu.in | ₹139 |
| **Total** | — | — | Domestic India (incl. GST) | **~₹1,058** |

---

## Pinout & Wiring (`ESP32 DevKit`)

| Subsystem | ESP32 GPIO | Connected Module Pin | Notes |
|---|---|---|---|
| **HX711 Torque Cell** | `GPIO 32` | `DOUT` (`DT`) | Powered from `3V3` (clean logic match for ESP32) |
| **HX711 Clock** | `GPIO 33` | `SCK` | **Set `RATE` jumper on HX711 PCB to `VCC` for 80 SPS!** (Default GND = 10 SPS) |
| **Output MT6701 I2C** | `GPIO 21` / `GPIO 22` | `SDA` / `SCL` (`0x06`) | 400 kHz I2C; mount Ø6×2.5 mm diametric magnet on output shaft hub |
| **CAN Bus (TWAI 1 Mbps)** | `GPIO 5` (`TX`) / `GPIO 4` (`RX`) | `CTX` / `CRX` on `SN65HVD230` | Connect `CANH`/`CANL` twisted pair + shared `GND` to `B-G431B-ESC1` `J1` |

> **Load Cell Safety Guard:** `dyno_math.hpp` monitors `HX711` continuously and triggers an immediate `EXIT_MOTOR_MODE (0xFF..FD)` E-stop if load exceeds **9.5 kgf (93.2 N)** (`9.32 N·m` on the 100 mm arm) to protect the 10 kg bar cell from plastic yielding.

---

## 2-Point Dead-Weight Calibration (No Lab Weights Needed!)

1. Flash the ESP32 dyno controller:
   ```bash
   cd firmware/dyno_esp32
   pio run -t upload
   pio device monitor -b 115200
   ```
2. **Zero-load Tare:** Ensure the 100 mm torque arm is unloaded and horizontal, then send **`T`**.
3. **Known-mass Calibration:** Fill a 1 L water bottle and weigh it on a kitchen scale (e.g., `1.045 kg`). Hang it from the **100 mm notch** on the 3D-printed torque arm and send **`C1.045`**.
   - Firmware computes exact `counts_per_newton = (raw_loaded - tare) / (1.045 * 9.80665)` and confirms over Serial.
4. **Zero Encoders:** Send **`Z`** to zero both the QDD-5010 motor encoder (over MIT CAN `0xFF..FE`) and the output `MT6701`.

---

## Capturing Telemetry & Generating the 4-Panel Engineering Datasheet

Capture an automated 4-phase dyno sweep directly to CSV and generate the engineering datasheet PNG + JSON metrics:

```bash
# Capture CSV from ESP32 Serial (send 'R' to trigger the automated 4-phase sweep)
python -c "
import serial
with serial.Serial('/dev/ttyUSB0', 115200, timeout=1) as ser, open('bench_dyno.csv', 'w') as f:
    ser.write(b'R\n')
    while True:
        line = ser.readline().decode(errors='ignore')
        if not line:
            continue
        if line.startswith('# Sweep complete'):
            print(line.strip())
            break
        if not line.startswith('#'):
            f.write(line)
"

# Generate 4-panel Actuator Engineering Datasheet PNG & JSON summary
python firmware/qdd_5010/host/generate_datasheet.py \
  --csv bench_dyno.csv \
  --png bench_datasheet.png \
  --json bench_metrics.json
```
