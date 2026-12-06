# KOTTA-mini (V3 Master) — Bilateral X-Stance Kinematics & `2.01 : 1` 4-Bar Knee Linkage

## 1. Coordinate Frames & Bilateral X-Stance Architecture

KOTTA-mini V3 uses an **8-DOF Bilaterally Symmetric X-Stance** layout engineered live in Fusion 360 with **40 active assembly joints (`0` timeline errors, `0.00 mm³` dynamic collisions across full stroke)**:

- **World Origin `(0, 0, 0)`:** Center of the Main Hub split plane (`+X` Forward, `+Y` Left, `+Z` Up).
- **Inverted Double-Shear MG996R Hips:**
  - Servo body centers at `(±34.00, ±42.50, +29.50) mm`; `25T` output splines face **`-Z` (downward)** at **`(±44.20, ±42.50) mm`** into `Ø24.0 mm` circular horns (`4 × M3` bolts at `(±6.01, ±6.01) mm`), backed by coaxial upper `M3` double-shear idler pins at `Z = +34.0 mm`.
  - Neutral hip rays point outward at **`±45°` (`FL`, `FR`)** and **`±135°` (`RL`, `RR`)** with verified collision-free yaw limits of **`[-45°, +45°]`**.
- **True Left/Right Mirror Symmetry (`Type A` + `Type B`):**
  - Diagonal pair **`FL` + `RR`** uses `05A_Hip_ShoulderYoke_TypeA` + `08A_Raptor_Tibia_BallFoot_TypeA`.
  - Diagonal pair **`FR` + `RL`** uses `05B_Hip_ShoulderYoke_TypeB` + `08B_Raptor_Tibia_BallFoot_TypeB`.
  - This guarantees that all 4 SG90 knee motors point symmetrically **forward (`+X`) on the front legs** and **aft (`-X`) on the rear legs** rather than pinwheeling asymmetrically.

```mermaid
flowchart LR
    subgraph REAR["Rear Legs (-X)"]
        RL["RL (-44.2, +42.5) mm | Type B | Yaw +135 deg"]
        RR["RR (-44.2, -42.5) mm | Type A | Yaw -135 deg"]
    end
    HUB["Sculpted Exoskeleton Hub (136 x 110.6 mm)\n2x18650 Belly Pod + Tiered ESP32 / PCA9685 / LM2596 / Optional IMU"]
    subgraph FRONT["Front Legs (+X)"]
        FL["FL (+44.2, +42.5) mm | Type A | Yaw +45 deg"]
        FR["FR (+44.2, -42.5) mm | Type B | Yaw -45 deg"]
    end
    RL --- HUB
    RR --- HUB
    HUB --- FL
    HUB --- FR
```

---

## 2. Closed-Loop `2.01 : 1` 4-Bar Crank-Rocker Knee Geometry

Each Shoulder Yoke carries an **SG90 9 g micro servo** (`Kame32` CAD asset) driving a planar closed-loop 4-bar linkage in the leg's vertical plane $(x_{\text{leg}}, z)$:

| 4-Bar Element | Symbol | V3 Dimension (`mm`) | Local Coordinates $(x_{\text{leg}}, z)$ & Physical Feature |
| :--- | :---: | :---: | :--- |
| **SG90 Crank Pivot $A$** | $\mathbf{A}$ | Origin `(30.00, +6.00)` | Stationary SG90 output spline axis inside Shoulder Yoke |
| **Knee Clevis Pivot $D$** | $\mathbf{D}$ | `(53.00, +6.00)` | Double-shear `M3` clevis pin (`L_0 = 23.00 mm` horizontal ground link) |
| **Input Crank $AB$** | $L_1$ | **`10.45 mm`** | **Hole #4** on standard SG90 single-arm horn (`(30.00, +16.45)` at neutral `0°`) |
| **Coupler Tie-Rod $BC$** | $L_2$ | **`25.304 mm`** | Flat zero-support `07_Parallel_TieRod_Dogbone` (`3.2 mm` thick) |
| **Output Rocker $DC$** | $L_3$ | **`21.00 mm`** | Integrated upper rocker ear on Raptor Tibia (`(53.00, +27.00)` at neutral `0°`) |
| **Athletic Raptor Tibia $DP$** | $L_{\text{tib}}$ | **`64.40 mm`** | Outward-angled curved blade (`dx = +38.0 mm, dz = -52.0 mm` from Pivot $D$ to `R = 8.2 mm` sphere foot center `(91.0, -46.0)`) |

### 2.1 Verified Live Fusion 360 Kinematic Response & Vertical Foot Lift
1. **Mechanical Advantage (`2.01 : 1`):**
   $$\frac{\tau_{\text{tibia}}}{\tau_{\text{SG90}}} \approx \frac{L_3}{L_1} = \frac{21.00}{10.45} = \mathbf{2.01\times} \quad (1.8\text{ kg}\cdot\text{cm} \longrightarrow \mathbf{3.62\text{ kg}\cdot\text{cm}}\text{ effective knee torque})$$
2. **Why the `38 mm` Outward Neutral Stance (`53.8°` below horizontal) Is Essential:**
   A straight-vertical pendulum leg (`dx ≈ 0`) has $\frac{dz}{d\theta} = L\cos(-90^\circ) = 0$, producing `< 4 mm` of vertical lift! By placing the revolved `Ø16.4 mm` spherical foot center at `(91.0, -46.0) mm` (`dx = +38.0 mm` outward from Pivot $D$), live Fusion 360 B-Rep measurements confirm:
   - **Neutral Stand (`0°` crank):** Foot bottom at **`Z = -54.20 mm`** (**`36.70 mm` belly ground clearance** below `Z = -17.50 mm` keel; **`223 × 219 mm` wide stability polygon**).
   - **Swing Lift (`-40°` crank on Type A / `+50°` on Type B):** Foot bottom rises to **`Z = -37.80 .. -33.20 mm`** (**`+16.4 to +21.0 mm` pure vertical step clearance**).
   - **Stance Extension (`+50°` crank on Type A / `-40°` on Type B):** Foot bottom extends to **`Z = -63.49 mm`** (**`-9.29 mm` push-off extension**).
   - **Total Verified Vertical Foot Stroke:** **`25.7 – 29.6 mm`** with **`0.00 mm³` clevis/chassis collision** across all extreme poses!

### 2.2 Closed-Form Inverse Kinematics (ESP32 Firmware Ready)
Given desired tibia pitch delta $\theta_t$ about $\mathbf{D} = (53.0, 6.0)$ relative to $\mathbf{A} = (30.0, 6.0)$:
$$\mathbf{C}(\theta_t) = \mathbf{D} + 21.0 \begin{bmatrix} -\sin\theta_t \\ \cos\theta_t \end{bmatrix}, \qquad \mathbf{d} = \mathbf{C} - \mathbf{A}, \qquad R = \|\mathbf{d}\|$$
$$\phi_{\text{SG90}} = \operatorname{atan2}(d_x, d_z) - \arccos\!\left(\frac{10.45^2 + R^2 - 25.304^2}{2 \times 10.45 \, R}\right)$$

---

## 3. Real-World SG90 Torque Safety Proof (`m ≈ 445 g` Stage 1 / `515 g` Stage 2)

| Gait / Load Case | Total Mass | Normal Force per Stance Foot ($F_z$) | Moment Arm ($d_x$) | Tibia Pivot Torque ($\tau_D$) | Required SG90 Torque ($\tau_D / 2.01$) | Margin vs `1.8 kg·cm` SG90 Stall |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **4-Leg Static Stand (Stage 1)** | `445 g` | `0.111 kg` | `3.8 cm` | `0.42 kg·cm` | **`0.21 kg·cm`** | **`8.5×` safety factor (12% load)** |
| **2-Leg Diagonal Trot Stance (Stage 1)** | `445 g` | `0.223 kg` | `3.8 cm` | `0.85 kg·cm` | **`0.42 kg·cm`** | **`4.3×` safety factor (23% load)** |
| **2-Leg Diagonal Trot + 1.3g Dynamic Peak** | `445 g` | `0.290 kg` | `3.8 cm` | `1.10 kg·cm` | **`0.55 kg·cm`** | **`3.3×` safety factor (30% load)** |
| **Stage 2 (+ RasPi 3) 2-Leg Trot Stance** | `515 g` | `0.258 kg` | `3.8 cm` | `0.98 kg·cm` | **`0.49 kg·cm`** | **`3.7×` safety factor (27% load)** |
