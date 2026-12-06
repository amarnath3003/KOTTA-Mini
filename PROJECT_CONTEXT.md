# KOTTA-mini — Master Project Context & V3 Engineering Reference

> [!IMPORTANT]
> **Single Source of Truth:** Every CAD model, future ESP32 firmware module, MuJoCo physics twin, and Raspberry Pi 3 + Gemini Robotics-ER planner derives its coordinates, channel mappings, and joint limits from this document and [`cad/parameters.json`](cad/parameters.json).

---

## 1. Project Identity & Hardware Inventory

**KOTTA-mini** is a sculpted, **3D-printable 8-DOF quadruped robot** modeled natively in **Autodesk Fusion 360**, inspired by **KAME32**, **Sesame Bot**, and **RealAnt**, engineered strictly around the user's real hardware inventory:

| Subsystem | Exact Hardware Inventory | V3 Mechanical & Kinematic Implementation |
| :--- | :--- | :--- |
| **Hip Servos (`×4`)** | **4 × MG996R** + **`Ø24 mm` Circular Horns** | Inverted `-Z` splines at `(±44.20, ±42.50) mm`, `16 × M3` captive hex-nut traps, coaxial upper `M3` double-shear idler pins, open-top `13 mm` spline-end cable bend alcoves |
| **Knee Servos (`×4`)** | **4 × SG90** + **Single-Arm Horns (Hole #4)** | Nested in bilateral `TypeA` (`FL`/`RR`) & `TypeB` (`FR`/`RL`) Shoulder Yokes; `2.01 : 1` closed-loop 4-bar linkage (`1.8 -> 3.62 kg·cm`), `11.5 × 6.0 mm` Dupont cable ports |
| **Servo Controller** | **12/16-Ch PCA9685** or **Pololu Maestro 12** | Tier 2 Right Bay (`(-31.5, -16.2, +21.85) mm`) with `55.88 × 19.05 mm` (`4 × M2.5`) standoffs + `29.2 × 22.8 mm` (`M2`) Maestro bosses |
| **Main MCU (Stage 1)** | **ESP32 DevKit V1 (30-Pin)** (`52.0 × 28.4 mm`) | Tier 2 Left pin-header relief cradle (`(-32.0, +14.2, +19.90) mm`, no stock PCB holes required!) clamped by 1-screw `04_ESP32_Retainer_Clip` + rear USB boot tunnel |
| **Power System** | **2×18650 Holder + LM2596 Buck + KCD11 Switch** | Ventral belly pod (`Z = -14.40 mm`, countersunk `M3` at `71.4 mm` & `40.0 mm` pitch + Velcro slots); Tier 1 front `LM2596` (`2 × M3` diagonal standoffs, `5.20 V`); rear `13.8 × 9.2 mm` snap-in switch |
| **Optional IMU** | **MPU6050 (`GY-521`)** (`w/ or w/o IMU`) | Tier 1 CoG mount (`(+10.0, 0.0, +11.85) mm`, `2 × M2.5` at `15.24 mm` pitch); zero mechanical changes whether installed or omitted |
| **Display** | **None** *(omitted per spec)* | Replaced by modular `03_FrontVisor_Nose` (`2 × M3`), swappable for a Stage 3/4 camera bracket |
| **Edge Brain (Stage 2+)** | **Raspberry Pi 3 Model B** + **Gemini Robotics-ER** | Pre-molded `58.0 × 49.0 mm` (`4 × M2.5`) dorsal armor standoffs on `02_TopCanopy_RPi3Ready` (`Z = +41.05 mm`) + central ribbon pass-through |

---

## 2. V3 Sculpted Exoskeleton & Kinematic Architecture

1. **Non-Boxy Wasp-Waist Exoskeleton (`136.0 × 110.6 mm`, `~445 g` Stage 1 Total Mass):**
   - Uses a **downward-inset lofted ventral belly skid pod** (`Z = -17.50 mm` keel) for low-CoG `2×18650` battery packaging and an **upward-inset faceted dorsal carapace** (`Z = +23.50 .. +41.00 mm`) for electronics headroom without boxy bulk.
   - Total solid volume across all printed structural parts is **`275.93 cm³`** (`~166 g` sliced at `3` walls / `25%` gyroid infill).
2. **Full 40-Joint Live Fusion 360 Kinematics (`0` Unhealthy Features, `0.00 mm³` Collisions):**
   - **8 Active Servo Revolute Joints:** `Hip_Yaw_{FL,FR,RL,RR}` (`[-45°, +45°]`) and `Knee_SG90_Crank_{FL,FR,RL,RR}` (`[-40°, +50°]`).
   - **12 Coupled 4-Bar Revolute Joints:** `Knee_Tibia_PivotD_*`, `Link_CrankPinB_*` (`r = 10.45 mm`), and `Link_RockerPinC_*` (`r = 21.00 mm`), driving curved Raptor Tibias (`dx = +38.0 mm, dz = -52.0 mm` to revolved `R = 8.2 mm` 3D spherical ball feet) through **`25.7 – 29.6 mm` of vertical foot travel** (`36.70 mm` neutral belly ground clearance; `4.3×` SG90 trot torque safety margin).

---

## 3. Staged Project Roadmap

```mermaid
flowchart LR
    CAD["Phase 1 (COMPLETE): Fusion 360 V3 Kinematic CAD + Printable STLs"] --> FW["Phase 2 (COMPLETE): ESP32 50 Hz Gait Engine + Drone Dual-Joystick Web UI"]
    FW --> RL["Phase 3 (COMPLETE): Multi-Center Residual PPO + Active Spring/Push Recovery on ESP32"]
    RL --> GER["Phase 4 (Next): Raspberry Pi 3 + Camera + Gemini Robotics-ER Brain"]
```
