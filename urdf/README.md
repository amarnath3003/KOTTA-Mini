# KOTTA-mini V3 — Real-World URDF Package (`urdf/`)

This directory contains the real-world-calibrated **URDF** and **meter-scale local-origin STL meshes** for **KOTTA-mini V3 (`3.0.0-kinematic-master`)**, generated deterministically from [`cad/parameters.json`](../cad/parameters.json) and the V3 Fusion 360 B-Rep exports.

## 1. Files

| File | Description |
| :--- | :--- |
| [`kotta_mini_v3.urdf`](kotta_mini_v3.urdf) | Complete V3 URDF (`base_link`, `imu_link`, and 4 bilateral 4-bar legs with `<inertial>`, `<visual>`, `<collision>`, `<mimic>`, and `<mujoco>` tags) |
| [`meshes/`](meshes/) | Meter-scale (`scale="1 1 1"`) binary STLs shifted to exact joint pivots (`A`, `B`, `D`, and Hub `(0,0,0)`) |
| [`generate_urdf.py`](generate_urdf.py) | Reproducible generator computing signed-tetrahedron mesh inertias + Parallel-Axis-Theorem hardware composites |
| [`validate_urdf.py`](validate_urdf.py) | Automated MuJoCo physics & closed-loop 4-bar kinematic verification script |

---

## 2. Real-World Mass & Inertia Breakdown (`633.6 g` Full Stage 1 Hardware)

Every link's `<inertial>` block combines exact 3D-printed PLA+ mass (`1.24 g/cm³ × 0.48` effective 3-wall/25%-gyroid fill = `595.2 kg/m³`, `1240 kg/m³` solid on tie-rods/horns/clips) with real internal hardware at exact V3 CAD coordinates:

| URDF Link | Qty | Mass (each) | Subtotal | Real Components Included |
| :--- | :---: | :---: | :---: | :--- |
| `base_link` | 1 | `497.85 g` | `497.85 g` | `01_MainHub` (`68.2 g`) + `02_TopCanopy` (`32.8 g`) + `03_FrontVisor` (`2.6 g`) + `04_Clip` (`0.3 g`) + `4 × MG996R` (`220.0 g`) + `2×18650 Pack & Holder` (`104.0 g` at `Z = -4.6 mm`) + `ESP32` (`10.5 g`) + `PCA9685` (`11.5 g`) + `LM2596 + Caps` (`14.0 g`) + `MPU6050` (`2.0 g`) + `KCD11 + Fuse/Wires` (`14.0 g`) + `M3/M2.5 Fasteners` (`18.0 g`) |
| `hip_yoke_{fl,fr,rl,rr}` | 4 | `24.66 g` | `98.65 g` | `05A/05B_ShoulderYoke` (`9.80 g`) + `06_Circular_Horn` (`1.86 g`) + `SG90 Servo` (`9.00 g`) + `M3/M2 Fasteners` (`4.00 g`) |
| `sg90_crank_{fl,fr,rl,rr}` | 4 | `0.85 g` | `3.40 g` | Standard SG90 single-arm horn (`Hole #4`, `r = 10.45 mm`) + `M2` center/pin screw |
| `tie_rod_{fl,fr,rl,rr}` | 4 | `1.25 g` | `4.99 g` | Solid `07_Parallel_TieRod_Dogbone` (`0.75 g`) + `M2/M3` pin share (`0.50 g`) |
| `tibia_{fl,fr,rl,rr}` | 4 | `7.16 g` | `28.63 g` | `08A/08B_Raptor_Tibia_BallFoot` (`4.96 g`) + silicone grip cap (`0.80 g`) + Rocker C `M3` bolt/nyloc (`1.40 g`) |
| **Total Robot** | — | — | **`633.62 g`** | CoM centered low (`Z = +7.9 mm` in hub frame; `36.70 mm` standing belly clearance) |

---

## 3. Joint Convention, Sim2Real Servo Mapping & Inside/Outside Knee Kinematics

- **Robot Frame:** `+X` Forward (Nose), `+Y` Left, `+Z` Up.
- **Why KOTTA-mini V3 Moves Differently From MiniKame:**
  - In MiniKame, the knee servo shaft points *radially* along the femur, swinging the foot tangentially up/down.
  - In **KOTTA-mini V3**, the 4-bar knee pivots around the **horizontal tangential axis (`+Y_leg`)** in the `45°` X-stance radial plane `(X_leg, Z_leg)` with neutral foot offset `(dx = +38.0 mm, dz = -52.0 mm)` from Pivot `D`.
  - Consequently, driving `knee_crank_*` negative (`-40°`) lifts the foot **`+16.38 mm` UP** while flaring it **`+15.66 mm` RADIALLY OUTWARD**, and driving `knee_crank_*` positive (`+45°`) pushes the foot **`-9.02 mm` DOWN** while pulling it **`-17.38 mm` RADIALLY INWARD**.

| URDF Joint | PCA9685 Ch | Actuator (`5.20 V`) | URDF Limits | Axis | Sim-to-Real ESP32 PWM Sign |
| :--- | :---: | :--- | :---: | :---: | :--- |
| `hip_yaw_fl` | `Ch 0` | `MG996R` (`0.961 N·m`, `6.16 rad/s`) | `[-45°, +45°]` | `+Z` | `θ_pwm = -q_urdf` *(inverted `-Z` spline)* |
| `hip_yaw_fr` | `Ch 1` | `MG996R` (`0.961 N·m`, `6.16 rad/s`) | `[-45°, +45°]` | `+Z` | `θ_pwm = -q_urdf` *(inverted `-Z` spline)* |
| `hip_yaw_rl` | `Ch 2` | `MG996R` (`0.961 N·m`, `6.16 rad/s`) | `[-45°, +45°]` | `+Z` | `θ_pwm = -q_urdf` *(inverted `-Z` spline)* |
| `hip_yaw_rr` | `Ch 3` | `MG996R` (`0.961 N·m`, `6.16 rad/s`) | `[-45°, +45°]` | `+Z` | `θ_pwm = -q_urdf` *(inverted `-Z` spline)* |
| `knee_crank_fl` | `Ch 4` | `SG90` (`0.181 N·m -> 0.364 N·m` @ tibia) | `[-40°, +50°]` | `+Y_leg` | `θ_pwm = +q_urdf` *(Type A `+Y_leg` spline)* |
| `knee_crank_fr` | `Ch 5` | `SG90` (`0.181 N·m -> 0.364 N·m` @ tibia) | `[-40°, +50°]` | `+Y_leg` | `θ_pwm = -q_urdf` *(Type B `-Y_leg` spline)* |
| `knee_crank_rl` | `Ch 6` | `SG90` (`0.181 N·m -> 0.364 N·m` @ tibia) | `[-40°, +50°]` | `+Y_leg` | `θ_pwm = -q_urdf` *(Type B `-Y_leg` spline)* |
| `knee_crank_rr` | `Ch 7` | `SG90` (`0.181 N·m -> 0.364 N·m` @ tibia) | `[-40°, +50°]` | `+Y_leg` | `θ_pwm = +q_urdf` *(Type A `+Y_leg` spline)* |
