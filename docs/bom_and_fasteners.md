# KOTTA-mini (V3 Master) — Bill of Materials, Fasteners & 3D Print Manifest

## 1. Core Hardware Inventory (Stage 1: Standalone ESP32 Quadruped)

| Category | Item | Qty | CAD Verification & Mounting Spec |
| :--- | :--- | :---: | :--- |
| **Hip Servos** | **MG996R** Metal-Gear Servo + **Circular Horn** | 4 | Inverted `-Z` spline at `(±44.2, ±42.5) mm`; `4 × M3` captive hex-nut traps per servo + open-top spline-end cable bend alcoves |
| **Knee Servos** | **SG90** 9 g Micro Servo + **Single-Arm Horn** | 4 | Nested in bilateral `TypeA`/`TypeB` Shoulder Yokes; pinned at **Hole #4 (`r = 10.45 mm`)** for `2.01:1` 4-bar leverage |
| **Main MCU** | **ESP32 DevKit V1 (30-Pin)** (`52.0 × 28.4 mm`) | 1 | Tier 2 Left pin-header relief cradle (zero stock PCB holes required!) locked by 1-screw `04_ESP32_Retainer_Clip` |
| **Servo Driver** | **12/16-Ch PCA9685** (`62.5 × 25.4 mm`) or **Maestro 12** | 1 | Tier 2 Right bay: `55.88 × 19.05 mm` (`4 × M2.5`) standoffs + secondary `29.2 × 22.8 mm` (`M2`) Maestro bosses |
| **Power Buck** | **LM2596 DC-DC Buck Converter** (`43.2 × 21.0 mm`) | 1 | Tier 1 Front bay (`X = +36.5 mm`): `2 × M3` diagonal standoffs (`15.0 × 31.0 mm`), tuned to **`5.20 V`** |
| **Battery** | **2×18650 Battery Holder** (`76.5 × 40.8 × 18.2 mm`) + Cells | 1 | Ventral belly pod (`Z = -14.40 mm`): locator rim, Velcro strap slots + countersunk `M3` holes (`71.4 mm` & `40.0 mm` pitch) |
| **Power Switch** | **KCD11 Mini Rocker Switch** (`15 × 10.5 mm` bezel) | 1 | Snap-fits into rear `-X` wall `13.8 × 9.2 mm` panel cutout + `10 A` inline fuse |
| **Brownout Filter** | `1000 µF 16V` Cap + `1N5819` Schottky + `470 µF 10V` Cap | 1 set | Isolates ESP32 `VIN` from peak servo current transients on single-buck builds |
| **Optional IMU** | **MPU6050 (`GY-521`)** (`21.2 × 16.4 mm`) | 0 or 1 | Tier 1 CoG mount (`X = +10.0, Y = 0.0 mm`) on `2 × M2.5` standoffs (`15.24 mm` pitch); chassis works identically with or without IMU |

---

## 2. Future Stage Upgrades (Pre-Engineered Into V3 CAD)

| Stage | Component | Qty | Built-In V3 Mechanical Accommodation |
| :--- | :--- | :---: | :--- |
| **Stage 2 (Edge Compute)** | **Raspberry Pi 3 Model B / B+** (`85 × 56 mm`) | 1 | `58.0 × 49.0 mm` (`4 × M2.5`) raised armor standoffs integrated into `02_TopCanopy_RPi3Ready` (`Z = +41.05 mm`) + central CSI/GPIO ribbon pass-through slot |
| **Stage 2 Power** | Dedicated `5.1 V 3A` Mini Buck (`MP1584` / `TPS5430`) | 1 | Recommended when adding Raspberry Pi 3 so compute rail is isolated from servo rail |
| **Stage 3/4 (Gemini-ER)** | **Pi Camera v2** or Wide-Angle USB Camera | 1 | Swaps directly onto the modular `03_FrontVisor_Nose` (`2 × M3` bolts) without reprinting the Main Hub |

---

## 3. Complete Metric Fastener Map (`M3`, `M2.5`, `M2`)

| Fastener | Spec / Length | Qty | Exact Assembly Location |
| :--- | :--- | :---: | :--- |
| **M3 Socket / Pan Screw** | `M3 × 10 mm` | 22 | `16×` MG996R flange mounts (`4 per servo`) + `4×` Top Canopy corner bolts + `2×` LM2596 Buck diagonal standoffs |
| **M3 Socket / Pan Screw** | `M3 × 12 mm` | 10 | `4×` Upper Hip C-bracket coaxial idler pins + `4×` Knee Tibia Pivot D pins + `2×` Front Visor Nose bolts |
| **M3 Flat-Head (CSK)** | `M3 × 8 mm` | 2 | Ventral belly `2×18650` battery holder countersunk bottom mount (`71.4 mm` or `40.0 mm` pitch) |
| **M3 Pan / Button Screw** | `M3 × 10–12 mm` | 20 | `16×` Circular MG996R horn face bolts (`4 per horn` at `(±6.01, ±6.01) mm`) + `4×` Rocker Pin C 4-bar joints |
| **M3 Hex / Nyloc Nuts** | Standard `5.5 mm` AF | 28 | `16×` Captive hex traps under MG996R ears + `4×` Canopy nut traps + `8×` Nyloc locknuts on Knee Pivot D & Rocker Pin C |
| **M2.5 Machine / Self-Tap** | `M2.5 × 6 mm` | 7 (+4) | `4×` PCA9685 Servo Driver + `1×` `04_ESP32_Retainer_Clip` + `2×` Optional MPU6050 IMU (+ `4×` Stage 2 Raspberry Pi 3) |
| **M2 Self-Tap / Machine** | `M2 × 8 mm` | 12 | `8×` SG90 mounting ears (`2 per knee` into `Ø2.04 mm` pilot bores) + `4×` Crank Pin B (`SG90` Hole #4 to `Dogbone` link + M2 nut) |
| **Included Servo Screws** | Stock | 8 | `4× M3` MG996R center spline screws + `4× M2×4` SG90 center spline screws |

---

## 4. V3 3D Print Manifest (`cad/exports/stl/`)

| STL Filename | Print Qty | Solid Volume (per part) | Recommended Orientation & Supports |
| :--- | :---: | :---: | :--- |
| `01_MainHub_Exoskeleton_x1.stl` | **1** | `114.55 cm³` | Upright on ventral belly keel; tree supports touching buildplate under outrigger pods |
| `02_TopCanopy_RPi3Ready_x1.stl` | **1** | `55.18 cm³` | Upside-down on dorsal flat deck or upright with minimal buildplate supports |
| `03_FrontVisor_Nose_x1.stl` | **1** | `4.30 cm³` | Flat on rear mating face (**zero supports**) |
| `04_ESP32_Retainer_Clip_x1.stl` | **1** | `0.22 cm³` | Flat on side/top (**zero supports**, 2-minute print) |
| `05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl` | **2** | `16.47 cm³` | Used on **Front-Left (`FL`)** & **Rear-Right (`RR`)** legs; minimal buildplate supports |
| `05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl` | **2** | `16.47 cm³` | Bilateral mirror for **Front-Right (`FR`)** & **Rear-Left (`RL`)** legs |
| `06_MG996R_Circular_Horn_OptionalPrint_x4.stl` | *4 (opt)* | `1.50 cm³` | Optional press-fit circular horn (`KameMg` asset) if not using stock/aluminum `25T` round horns |
| `07_Parallel_TieRod_Dogbone_x4.stl` | **4** | `0.60 cm³` | Flat `3.2 mm` face on bed (**zero supports**, `100%` concentric walls) |
| `08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl` | **2** | `8.35 cm³` | Used on **`FL` & `RR`**; print flat on inboard side (`R = 8.2 mm` 3D sphere foot) |
| `08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl` | **2** | `8.35 cm³` | Bilateral mirror for **`FR` & `RL`**; print flat on inboard side |

- **Slicer Profile:** `PLA+` or `PETG`, `0.4 mm` nozzle, `0.20 mm` layers, `3–4` perimeters, `25%` Gyroid infill (`~166 g` total printed structure; **`~445 g` total Stage 1 robot mass**).
