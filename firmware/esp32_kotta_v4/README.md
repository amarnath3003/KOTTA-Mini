# KOTTA-mini V4 — ESP32 Zero-Calibration & 50 Hz Gait Firmware

Ready-to-flash firmware for **Stage 1 benchtop servo zeroing (`1500 µs` / `90°`), sub-degree NVS trim calibration, and untethered Wi-Fi walking**.

## 1. Safety First Before Powering On
1. **Disconnect ESP32 & PCA9685** from the `LM2596` buck converter first.
2. Insert charged `2 × 18650` cells via the bottom `09_Ventral_Battery_SkidDoor`, flip the rear `KCD11` switch ON, and tune the `LM2596` trimmer screw with a multimeter to **`5.20 V` (`±0.05 V`)**.
3. Power OFF, connect the single-buck anti-brownout filter (`1000 µF` across PCA9685 `V+/GND`; `1N5819` Schottky + `470 µF` to ESP32 `VIN/GND`), and wire I2C (`GPIO 21 = SDA`, `GPIO 22 = SCL`).

## 2. Flashing (PlatformIO or Arduino IDE)
- **PlatformIO (Recommended):**
  ```powershell
  pio run -t upload -t monitor
  ```
- **Arduino IDE:**
  1. Install *ESP32 by Espressif Systems* in Boards Manager and *Adafruit PWM Servo Driver Library* in Library Manager.
  2. Copy `src/main.cpp` into an Arduino sketch `esp32_kotta_v4.ino`, select **ESP32 Dev Module**, and click **Upload**.

## 3. Benchtop Horn Mounting & Wi-Fi Calibration (`http://192.168.4.1`)
1. On every power-up, the ESP32 **automatically boots into `MODE_CALIBRATE_ZERO` (`1500 µs`)** so servos lock gently at `0.0°` without jumping.
2. Place KOTTA-mini onto the printed **`10_Leg_ZeroCalibration_Jig`**, press on the `4 × MG996R` circular horns (`45°` X-stance) and `4 × SG90` single-arm cranks (pointing straight `+Z` UP), and fasten center screws + `07_Parallel_TieRod_Dogbone` links.
3. Connect your phone/laptop to Wi-Fi **`KOTTA-mini`** (password: **`kottamini`**) and open **`http://192.168.4.1`**.
4. Adjust the 8 trim sliders (`±0.5°` steps) until all 4 legs sit symmetrically, click **Save Trims to NVS**, and tap **Trot Walk**!
