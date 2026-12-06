# KOTTA-mini — Wiring, Single-Buck Power Protection & Pinouts

## 1. Golden Benchtop Checklist Before First Power-On

> [!CAUTION]
> **Tune Your Buck Converter Unloaded First!**
> Many adjustable buck modules (`LM2596`, `XL4015`) ship from the factory set to `12V` or pass-through voltage—which will **instantly destroy SG90s (`6.0V` max) and the ESP32**!
> 1. Disconnect the ESP32 and 12-channel servo controller completely.
> 2. Insert charged cells into the battery holder (`7.4V – 8.4V`), flip the switch ON, and probe the buck `OUT+` / `OUT-` with a multimeter.
> 3. Turn the brass trimmer pot (usually 10–20 turns counter-clockwise on multi-turn pots) until the meter reads **`5.20V`** (`±0.05V`).
> 4. Put a drop of nail polish or hot glue on the trimmer screw so robot vibrations never shift the voltage.

---

## 2. Single-Buck Anti-Brownout Protection Schematic

When `4 × MG996R` hip servos accelerate simultaneously, current briefly spikes to `4A–7A`, causing a `0.5V–1.2V` dip on a single buck converter. Without isolation, that dip resets the ESP32. Adding **1 diode + 2 capacitors** acts as a one-way electrical reservoir for the ESP32:

```mermaid
flowchart LR
    BAT["2x 18650 Battery Holder (7.4V - 8.4V)"] --> FUSE["10A Fuse + Rocker Switch"]
    FUSE --> VDIV["Optional ADC Divider: 100k to +BAT, 47k to GND -> GPIO34"]
    FUSE --> BUCK_IN["Buck Converter IN+ / IN-"]

    BUCK_IN --> BUCK_OUT["Buck OUT+ Set to 5.20V"]

    BUCK_OUT --> C_SERVO["1000uF 16V Electrolytic Cap (Across Servo V+ & GND)"]
    C_SERVO --> CTRL_V["12-Ch Servo Controller V+ Terminal"]
    CTRL_V --> S_HIP["Ch 0..3: 4x MG996R Hips"]
    CTRL_V --> S_KNEE["Ch 4..7: 4x SG90 Knees"]

    BUCK_OUT --> D1["1N5819 Schottky Diode (Anode to Buck, Cathode to ESP32)"]
    D1 --> C_ESP["470uF 10V Hold-Up Cap + 100nF Ceramic (Across ESP32 5V & GND)"]
    C_ESP --> ESP_VIN["ESP32 5V / VIN Pin (~4.90V Protected!)"]
```

- **Why `1N5819` Schottky?** Only drops `~0.25V` (`5.20V -> 4.95V` into ESP32's onboard `3.3V` AMS1117 regulator), and blocks the servos from sucking charge backward out of the `470 µF` ESP32 hold-up capacitor during heavy steps!
- **Common Ground:** Connect Battery `-`, Buck `OUT-`, Servo Controller `GND`, and ESP32 `GND` together at a solid star-ground point.

---

## 3. Servo Channel Mapping (12-Channel Controller)

| Servo Channel | Leg Quadrant | Joint Role | Actuator | Neutral Pulse (`90°`) |
| :---: | :--- | :--- | :--- | :---: |
| **Ch 0** | `FL` (Front-Left) | Hip Yaw (`+45°` X-corner) | `MG996R` | `1500 µs` |
| **Ch 1** | `FR` (Front-Right) | Hip Yaw (`-45°` X-corner) | `MG996R` | `1500 µs` |
| **Ch 2** | `RL` (Rear-Left) | Hip Yaw (`+135°` X-corner) | `MG996R` | `1500 µs` |
| **Ch 3** | `RR` (Rear-Right) | Hip Yaw (`-135°` X-corner) | `MG996R` | `1500 µs` |
| **Ch 4** | `FL` (Front-Left) | Knee `2:1` Crank | `SG90` | `1500 µs` |
| **Ch 5** | `FR` (Front-Right) | Knee `2:1` Crank | `SG90` | `1500 µs` |
| **Ch 6** | `RL` (Rear-Left) | Knee `2:1` Crank | `SG90` | `1500 µs` |
| **Ch 7** | `RR` (Rear-Right) | Knee `2:1` Crank | `SG90` | `1500 µs` |
| **Ch 8–11** | *Spare Expansion* | Camera Pan/Tilt / Tail / Gripper | *Unused in Stage 1* | — |

---

## 4. ESP32 Pinout Table (Supports Both I2C & TTL 12-Ch Controllers + Optional IMU + RasPi 3)

Our ESP32 firmware (`firmware/esp32_brainstem/include/config.h`) supports **both** I2C-based 12/16-ch controllers *and* TTL-serial 12-ch controllers (like Pololu Mini Maestro):

| ESP32 Pin | Connected Signal | Purpose |
| :---: | :--- | :--- |
| `5V / VIN` | Cathode of `1N5819` + `+` of `470 µF` cap | Brownout-filtered logic power |
| `GND` | Common Star Ground | Shared reference with Buck, 12-Ch Controller, IMU, RasPi 3 |
| `GPIO 21` | `I2C SDA` -> 12-Ch Controller (if I2C) + **Optional IMU `SDA`** | Shared `400 kHz` I2C bus (IMU auto-detected at `0x68` / `0x69`) |
| `GPIO 22` | `I2C SCL` -> 12-Ch Controller (if I2C) + **Optional IMU `SCL`** | Shared `400 kHz` I2C bus |
| `GPIO 17 (TX2)` | `TTL RX` on 12-Ch Controller *(only if using Serial Maestro)* | `115200 bps` Pololu Compact Protocol servo output |
| `GPIO 16 (RX2)` | `TTL TX` on 12-Ch Controller *(optional feedback)* | Servo controller telemetry |
| `GPIO 19 (TX1)` | **Stage 2 RasPi 3 `GPIO 15 (RXD)`** *(3.3V native!)* | High-speed `115200 bps` telemetry to Raspberry Pi 3 |
| `GPIO 18 (RX1)` | **Stage 2 RasPi 3 `GPIO 14 (TXD)`** *(3.3V native!)* | Gait / RL / Gemini-ER commands from Raspberry Pi 3 |
| `GPIO 34` | Battery Voltage Divider (`100 kΩ` top / `47 kΩ` bottom) | Low-battery protection cutoff at `< 6.8V` |
| `GPIO 2` | Onboard Status LED | Blinks fast on low battery; steady heartbeat when active |

> [!TIP]
> **3.3V Logic Safety:** Both ESP32 and Raspberry Pi 3 use **`3.3V` GPIO logic**, so `GPIO 18/19 <-> RasPi GPIO 14/15` connect directly with **zero level shifter needed**! If your 12-channel controller has a separate logic `VCC` pin (distinct from servo `V+`), wire `VCC` to ESP32 **`3.3V`**.
