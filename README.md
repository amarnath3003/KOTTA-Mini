# KOTTA-mini 🐾 (V3 Kinematic Master)

**Sculpted 8-DOF 3D-Printable Hybrid-Servo Quadruped (`4× MG996R` + `4× SG90`) — Live Fusion 360 Kinematic CAD, ESP32 Brainstem, MuJoCo Sim2Real RL & Raspberry Pi 3 + Gemini Robotics-ER**

Inspired by **KAME32** (*JavierIH*), **Sesame Bot** (*Dorian Todd*), and **RealAnt**, **KOTTA-mini** is an agile, real-world-ready quadruped engineered around **4 standard MG996R hip servos** (with circular horns) and **4 micro 9 g SG90 knee servos** (with `2.01 : 1` closed-loop 4-bar torque-multiplying linkages) inside a sculpted wasp-waist exoskeleton hub (`136 × 110.6 mm`).

---

## Key V3 CAD Engineering Highlights

- **Full 8-DOF + Closed-Loop 4-Bar Live Kinematics (`40` Assembly Joints, `0` Errors):**
  - Bilateral mirror symmetry (`Type A` for `FL`/`RR`, `Type B` for `FR`/`RL`) so all 4 legs sit identically left-to-right.
  - Inverted `-Z` MG996R hip splines at `(±44.2, ±42.5) mm` bolted to `Ø24 mm` circular horns + coaxial upper `M3` double-shear idler pins (`[-45°, +45°]` yaw).
  - Closed-loop `2.01 : 1` 4-bar knees (`L_0 = 23.0 mm`, SG90 Hole #4 `L_1 = 10.45 mm`, coupler `L_2 = 25.304 mm`, rocker `L_3 = 21.0 mm`) driving outward-angled curved Raptor Tibias (`dx = +38 mm`, revolved `Ø16.4 mm` 3D spherical ball feet) with **`25.7 – 29.6 mm` verified vertical foot travel** and **`0.00 mm³` interference across all extreme poses**.
- **Datasheet-Accurate Internal Electronics & Real Fastener Mounts:**
  - **Ventral Belly Battery Pod (`Z = -14.40 mm`):** `2×18650` battery holder with locator rim, Velcro strap slots, and countersunk `M3` mounts (`71.4 mm` & `40.0 mm` pitch).
  - **Tier 1 Deck (`Z = +11.85 mm`):** `LM2596` buck converter (`2 × M3` diagonal standoffs, screwdriver-accessible trimmer pot) + **optional `MPU6050 (GY-521)` IMU** at CoG (`2 × M2.5` standoffs — works identically w/ or w/o IMU).
  - **Tier 2 Deck (`Z = +19.90 .. +21.85 mm`):** `ESP32 DevKit V1` in a pin-header relief cradle clamped by a 1-screw **`04_ESP32_Retainer_Clip`**, alongside a **`12/16-Ch PCA9685` / `Pololu Maestro 12`** servo controller bay (`4 × M2.5` + `M2` standoffs), rear `KCD11` snap-in rocker switch, and pinch-free spline-end MG996R wire bend alcoves.
  - **Stage 2 Ready (`Z = +41.05 mm`):** `58.0 × 49.0 mm` (`4 × M2.5`) dorsal armor standoffs on `02_TopCanopy_RPi3Ready` for **Raspberry Pi 3 Model B** + modular `03_FrontVisor_Nose` for camera upgrades.

---

## Repository Map

| Directory / File | Description |
| :--- | :--- |
| [`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md) | Master architectural, mechanical, electrical, and V4 PLA dimensional specification |
| [`docs/pla_printing_and_preassembly_checklist.md`](docs/pla_printing_and_preassembly_checklist.md) | **START HERE FOR 3D PRINTING:** Exact PLA slicer profiles, 13-part manifest & fit-test guide |
| [`cad/parameters.json`](cad/parameters.json) | V4.0.0 single-source parametric tolerances, joint coordinates & PCB screw grids |
| [`cad/exports/stl_pla_print_ready/`](cad/exports/stl_pla_print_ready/) | **13 Watertight, Bed-Oriented Slicer-Ready `.stl` Meshes (`00` through `10`)** |
| [`cad/exports/stl/`](cad/exports/stl/) | Native CAD local-frame `.stl` exports (used by URDF generator) |
| [`cad/exports/step/`](cad/exports/step/) | Individual component `.step` files + `KOTTA_Mini_V4_PLA_Master_Assembly.step` |
| [`firmware/esp32_kotta_v4/`](firmware/esp32_kotta_v4/) | **ESP32 `1500 µs` Horn Zero-Calibration, Wi-Fi NVS Trim UI (`192.168.4.1`) & 50 Hz Gait Engine** |
| [`urdf/`](urdf/) | `639.5 g` real-world URDF + meter-scale meshes (`generate_urdf.py`, `validate_urdf.py`) |
| [`sim/`](sim/) | Live MuJoCo Studio 4-bar + O-ring tendon digital twin (`sim_plugin.py`, `viewer_plugin.py`) |
| [`docs/bom_and_fasteners.md`](docs/bom_and_fasteners.md) | Complete BOM, `M3/M2.5/M2` fastener map, O-ring specs & print manifest |
| [`docs/kinematics_and_4bar.md`](docs/kinematics_and_4bar.md) | Bilateral X-stance geometry, `2.01:1` 4-bar closed-form IK & SG90 torque proof |
| [`docs/wiring_and_power.md`](docs/wiring_and_power.md) | 12-ch servo mapping, single-buck brownout filter & ESP32/RasPi 3 pinouts |
| [`docs/assembly_and_calibration.md`](docs/assembly_and_calibration.md) | Step-by-step electronics mounting, `5.20 V` buck setup & `90°` servo zeroing guide |
| [`urdf/`](urdf/) | Real-world-calibrated V3 URDF (`kotta_mini_v3.urdf`), meter-scale local-origin meshes & MuJoCo 4-bar validator |
| [`sim/`](sim/) | Interactive MuJoCo Studio closed-loop 4-bar physics testbed, 3D foot-arc trails & 50 Hz walking gaits |
