---
description: Persistent engineering rules, tolerances, and hardware constraints for KOTTA-mini 8-DOF Quadruped
---

# KOTTA-mini Project Rules & Non-Negotiable Constraints

Always consult `PROJECT_CONTEXT.md` and `cad/parameters.json` before modifying CAD, firmware, simulation, or AI scripts in this repository.

## 1. Fixed Hardware Inventory
- **Actuators:** Strictly `4 × MG996R` (vertical hip yaw inside Main Hub at ±45° corners) + `4 × SG90` (horizontal knee lift on Hip C-Bracket). Never assume stronger or additional servos.
- **Electronics in Compact Main Hub (`128 × 94 × 54 mm`):**
  - `ESP32 DevKit`
  - `12-Channel Servo Controller` (universal adjustable tray `64 × 36 mm`; Ch 0–3 = MG996R hips, Ch 4–7 = SG90 knees, Ch 8–11 = spare)
  - `Single Buck Converter` (set to `5.20V`, decoupled with `1000 µF` servo cap + `1N5819` Schottky diode & `470 µF` hold-up cap on ESP32 `5V/VIN`)
  - `Battery Holder` in belly bay (`79 × 43 × 22.5 mm` universal pocket with strap slots)
  - **No Display** (front nose uses lightweight removable blanking plate, swappable for Stage 3/4 camera bracket)
  - **Optional IMU (`w/ or w/o IMU`):** Central CoG pocket (`22 × 17 mm`) for `MPU6050`/`BMI160`. Firmware and CAD must always work cleanly both **with** and **without** an IMU installed.
  - **Stage 2 Top Cover:** Includes `58.0 × 49.0 mm` (`4 × M2.5`) mounting bosses for a **Raspberry Pi 3** connected to ESP32 over `115200 bps` UART.

## 2. Mandatory Mechanical Weight & SG90 Protection Rules
1. **`2.0 : 1` 4-Bar Crank-Rocker Knee:** Drive the `22.0 mm` tibia rocker input from the `11.0 mm` SG90 horn hole (`1.8 kg·cm -> 3.6 kg·cm` effective knee torque).
2. **Stance Toggle Geometry:** Neutral foot contact horizontal offset `d_x <= 10.5 mm` from knee pivot so static standing torque on the SG90 is `< 0.20 kg·cm`.
3. **Passive Gravity Assist:** Maintain molded O-ring / silicone band hooks across every Hip Bracket and Tibia (`~135–150 g` preload per leg).
4. **Double-Shear Pivots:** Every MG996R hip and SG90 knee MUST retain its opposite coaxial 3D-printed/M3 double-shear support journal.
5. **Truss Lightening:** Total 3D-printed structural plastic mass must stay `< 105 g` (`0.25 mm` per-side pocket clearance, `3.0 mm` structural ribs).

## 3. Coordinate Frame & Leg Indexing Convention
- **Robot Frame:** `+X` Forward (Nose), `+Y` Left, `+Z` Up (Right-Hand Rule, matching ROS & MuJoCo).
- **Leg Indexing (0–3):**
  - `0 = FL` (Front-Left: Hip Ch `0`, Knee Ch `4`, neutral yaw `+45°`)
  - `1 = FR` (Front-Right: Hip Ch `1`, Knee Ch `5`, neutral yaw `-45°`)
  - `2 = RL` (Rear-Left: Hip Ch `2`, Knee Ch `6`, neutral yaw `+135°`)
  - `3 = RR` (Rear-Right: Hip Ch `3`, Knee Ch `7`, neutral yaw `-135°`)
