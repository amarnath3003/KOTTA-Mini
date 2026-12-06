# KOTTA-mini V4 — ESP32 Unified Residual PPO, Drone Dual-Joystick UI & Calibration Firmware

Ready-to-flash embedded brainstem running **50 Hz Closed-Loop Residual PPO Neural Network Inference** directly on the **ESP32 DevKit V1 (`240 MHz` Xtensa LX6 FPU)**, paired with a **Mobile Multi-Touch Drone Dual-Joystick Web Deck (`http://192.168.4.1`)**, benchtop `1500 µs` horn zero-calibration, and NVS sub-degree servo trim storage.

---

## 1. Safety First Before Powering On
1. **Disconnect ESP32 & PCA9685** from the `LM2596` buck converter first.
2. Insert charged `2 × 18650` cells via the bottom `09_Ventral_Battery_SkidDoor`, flip the rear `KCD11` switch ON, and tune the `LM2596` trimmer screw with a multimeter to **`5.20 V` (`±0.05 V`)**.
3. Power OFF, connect the single-buck anti-brownout filter (`1000 µF` across PCA9685 `V+/GND`; `1N5819` Schottky + `470 µF` to ESP32 `VIN/GND`), and wire I2C (`GPIO 21 = SDA`, `GPIO 22 = SCL`).

---

## 2. On-Chip Residual PPO Neural Architecture (`src/kotta_rl_policy.h`)
- **Network Topology:** `50 -> 128 -> 128 -> 64 -> 8` (`tanhf` activations, `31,916` float32 parameters stored in `PROGMEM` Flash `~124.7 KB`, **`0 B` heap allocation**).
- **Compute Budget:** **`~450 µs` (`0.45 ms`)** per `20 ms` (`50 Hz`) control frame (`~2.2%` of one ESP32 core).
- **Action Parameterization:** Outputs 4 individual MG996R hip yaw residuals (`±22°`) + 4 orthogonal Walsh-Hadamard SG90 knee synergies (`Heave ±28°`, `Pitch ±15°`, `Roll ±15°`, `Diagonal ±16°`) added onto the continuous 4-skill base gait prior (`src/kotta_rl_policy.h`).
- **With or Without IMU:** Auto-detects `MPU6050 (GY-521)` at `0x68` on boot (`44 Hz` hardware DLPF + stationary gyro bias calibration + 50 Hz complementary gravity/dynamic-accel filter). If no IMU is installed, `imuPresent = false` cleanly zeros inertial deltas and runs open-loop + residual gait shaping with zero hardware changes.

---

## 3. Drone Mode-2 Dual-Joystick Phone Controller (`http://192.168.4.1`)
Connect your phone to Wi-Fi SSID **`KOTTA-mini`** (password: **`kottamini`**) and open **`http://192.168.4.1`**:

| Control | Axis / Function | Physical Mapping |
| :--- | :--- | :--- |
| **Left Thumbstick X** | Yaw Rate (`wz`) | Spin CCW (`+Z`) / CW (`-Z`) in place or curve smoothly while trotting |
| **Left Thumbstick Y** | Body Height (`height`) | Push up to stand tall (`+Z`), pull down to crouch/squat (`-Z`) |
| **Right Thumbstick Y** | Forward / Reverse (`vx`) | Continuous forward/backward trot or crawl speed |
| **Right Thumbstick X** | Lateral Crab (`vy`) | Sideways crab strafing powered by radial in/out `2.01:1` 4-bar knees |
| **Operating Modes** | `0..5` | `Calibrate 90°` (boot default), `RL Omni Walk`, `RL Spring Stand`, `RL 4-Beat Crawl`, `RL Dance`, `Open-Loop A/B` |
| **Deadman Watchdog** | `650 ms` timeout | Smoothly zeroes walking velocities if Wi-Fi/UART packets stop |

---

## 4. Stage 2 Raspberry Pi 3 / Gemini Robotics-ER UART Protocol (`Serial1`)
Send ASCII lines at `115200 bps` (`8N1`) to ESP32 `GPIO 18 (RX1)` / `GPIO 19 (TX1)`:
```text
J <vx> <vy> <wz> <height> <mode> <rlGain>\n
# Example: forward trot at 80% speed with gentle left curve and 100% RL assist:
J 0.80 0.00 0.25 0.00 1 1.00
```

---

## 5. Flashing (PlatformIO or Arduino IDE)
- **PlatformIO (Recommended):**
  ```powershell
  pio run -t upload -t monitor
  ```
- **Arduino IDE 2.x:**
  1. Install *ESP32 by Espressif Systems* and *Adafruit PWM Servo Driver Library*.
  2. Open `esp32_kotta_v4.ino` (which automatically compiles `src/main.cpp` and `src/kotta_rl_policy.h`), select **ESP32 Dev Module**, and click **Upload**.
