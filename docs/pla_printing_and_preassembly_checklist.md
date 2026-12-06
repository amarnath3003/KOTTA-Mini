# KOTTA-mini V4 — Complete PLA 3D Printing, Slicer Engineering & Pre-Assembly Checklist

> [!IMPORTANT]
> **Always slice from `cad/exports/stl_pla_print_ready/`!**
> Every `.stl` in [`cad/exports/stl_pla_print_ready/`](../cad/exports/stl_pla_print_ready/) is verified **`100% watertight` (`0` open edges, `0` non-manifold edges)** and **pre-rotated onto its strongest PLA layer-grain bed plane at `Z = 0.000 mm`** so continuous XY filament strands carry all bending and pin-bearing loads instead of brittle Z-layer bonds.

---

## 1. Why Standard PLA Needs Specific Slicer Profiles on a Quadruped

Standard **PLA** has high tensile stiffness (`E ≈ 3.5 GPa`, stiffer than PETG or ABS—great for zero-slop 4-bar linkages!), **but** three material caveats that V4 CAD + these slicer settings specifically engineer around:

1. **Anisotropic Z-Layer Delamination (`σ_z ≈ 18 MPa` vs `σ_xy ≈ 52 MPa`):**
   - Printing `07_Parallel_TieRod_Dogbone` or `08A/08B_Raptor_Tibia_BallFoot` standing upright causes horizontal layer seams across thin necks that snap on impact.
   - `stl_pla_print_ready/` lays the Tie-Rods, Raptor Tibias, Visor, and Retainer Clip **flat on XY** (`4×` higher bending strength), and adds **`45°` PLA gussets** inside the `05A/05B_Hip_ShoulderYoke` C-bracket throats.
2. **Low Glass-Transition Temperature (`Tg ≈ 55 – 60 °C`):**
   - Enclosed servos and linear/buck regulators can warm stagnant air above `55 °C`, causing PLA creep under bolt tension.
   - V4 adds **8 direct side-pod convective louvers** across the 4 `MG996R` motor cans, **2 thermal vents** beneath the `LM2596` D2PAK regulator, and **4 battery vents** in `09_Ventral_Battery_SkidDoor`.
3. **Low Friction (`μ ≈ 0.30`) & Creep Under Constant Bending:**
   - Bare PLA spheres skate on tile/hardwood; V4 machines **equatorial O-ring retention grooves** into all 4 `Ø16.4 mm` ball feet for standard **`ID 12 × CS 2.5 mm` nitrile O-rings** (`μ ≈ 0.90`).
   - `04_ESP32_Retainer_Clip` uses a rigid `3.6 mm` thick spine + **anti-rotation key tab** (clamping via axial M2.5 screw compression rather than continuous plastic flexing).

---

## 2. Exact Slicer Settings for Standard `PLA` / `PLA+` (`0.4 mm` Nozzle)

### Profile A — Structural Chassis & Brackets (`01`, `02`, `03`, `05A`, `05B`, `09`, `10`)
- **Layer Height:** `0.20 mm` (`0.20 mm` first layer)
- **Wall Loops / Perimeters:** **`4 walls`** (`1.68 mm` shell thickness — **do not use 2 walls!** Perimeter count dominates PLA strength 3× more than infill!)
- **Top / Bottom Solid Layers:** `5 top / 4 bottom` (`1.0 mm / 0.8 mm`)
- **Infill:** **`25% Gyroid` or `Cross-Hatch`** (isotropic 3D shear strength)
- **Nozzle / Bed Temp:** Print **`5 °C` hotter than your normal cosmetic PLA temp** (e.g. **`215 °C`** nozzle / `60 °C` bed) with part-cooling fan at **`70–80%`** (instead of `100%` on structural yokes) to maximize interlayer polymer diffusion!
- **Supports:** **Tree (Auto) — Touching Buildplate Only**, Threshold Angle `35°`, Top Z-distance `0.20 mm`. *(Never enable "Supports Everywhere"—that fills captive M3 hex-nut pockets and zip-tie tunnels!)*

### Profile B — High-Precision Pin-Bearing Parts (`00`, `04`, `06`, `07`, `08A`, `08B`)
- **Layer Height:** **`0.16 mm`** (gives ultra-smooth spherical ball feet and crisp `Ø3.16 mm` 4-bar pin bores)
- **Wall Loops / Perimeters:** **`5 walls`** (`100%` concentric solid around all 4-bar pin eyes and clevis ears!)
- **Infill:** **`40% Gyroid`** (`100% Rectilinear` on `04_ESP32_Retainer_Clip` & `07_Parallel_TieRod_Dogbone`)
- **Supports:**
  - `00`, `03`, `04`, `06`, `07`, `09`, `10`: **NONE (`0` supports!)**
  - `08A`, `08B` (laid flat on XY): **Tree — Touching Buildplate Only** (supports only the underside of the revolved `Ø16.4 mm` ball foot & upper rocker spacer boss).

---

## 3. Complete 13-File Print Manifest (`cad/exports/stl_pla_print_ready/`)

| Order | File in `stl_pla_print_ready/` | Print Qty | Solid Vol | Est. PLA (`g`) | Support Mode | Purpose |
| :---: | :--- | :---: | :---: | :---: | :--- | :--- |
| **STEP 0** | `00_PLA_FitTest_Coupon_x1.stl` | **1** | `9.25 cm³` | `~5.5 g` | **None** | **PRINT FIRST (`~18 min`)!** Verifies SG90 slot, round horn, M3 hex nut, M2.5 standoff & `Ø3.16 mm` 4-bar pin fit before big prints! |
| 1 | `01_MainHub_Exoskeleton_x1.stl` | **1** | `102.30 cm³` | `~61.0 g` | Tree (Buildplate) | Flipped flat on split rim; houses 4× MG996R, ESP32, PCA9685, LM2596, optional IMU, KCD11, brownout caps & fuse |
| 2 | `02_TopCanopy_RPi3Ready_x1.stl` | **1** | `55.17 cm³` | `~32.8 g` | Tree (Buildplate) | Flipped flat on dorsal deck (`-30%` less support); includes Stage 2 Raspberry Pi 3 `58×49 mm` M2.5 bosses |
| 3 | `09_Ventral_Battery_SkidDoor_x1.stl` | **1** | `12.14 cm³` | `~7.2 g` | **None** | Bottom-removable `2× M3` battery cartridge door (`15-sec` `18650` cell swaps without opening canopy!) |
| 4 | `03_FrontVisor_Nose_x1.stl` | **1** | `4.30 cm³` | `~2.6 g` | **None** | Flat on rear face; modular nose armor (swappable for Stage 3/4 camera bracket) |
| 5 | `04_ESP32_Retainer_Clip_x1.stl` | **1** | `0.30 cm³` | `~0.4 g` | **None** | Keyed anti-rotation 1-screw clamp for 30-pin ESP32 DevKit V1 |
| 6 | `05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl` | **2** | `16.66 cm³` | `~19.8 g` *(pair)* | Tree (Buildplate) | **Front-Left (`FL`) & Rear-Right (`RR`)** yokes w/ `45°` PLA gussets + O-ring post |
| 7 | `05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl` | **2** | `16.66 cm³` | `~19.8 g` *(pair)* | Tree (Buildplate) | **Front-Right (`FR`) & Rear-Left (`RL`)** mirrored yokes w/ `45°` PLA gussets + O-ring post |
| 8 | `07_Parallel_TieRod_Dogbone_x4.stl` | **4** | `0.60 cm³` | `~3.0 g` *(set)* | **None** | Flat `25.30 mm` 4-bar coupler links (`5` walls = solid PLA!) |
| 9 | `08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl` | **2** | `8.29 cm³` | `~9.9 g` *(pair)* | Tree (Buildplate) | **`FL` & `RR`** flat-printed Raptor Tibias w/ equatorial O-ring tire groove + O-ring post |
| 10 | `08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl` | **2** | `8.29 cm³` | `~9.9 g` *(pair)* | Tree (Buildplate) | **`FR` & `RL`** mirrored Raptor Tibias w/ equatorial O-ring tire groove + O-ring post |
| 11 | `06_MG996R_Circular_Horn_OptionalPrint_x4.stl` | *4 (opt)* | `1.50 cm³` | `~7.4 g` | **None** | Optional press-fit circular horn *(prefer included metal/nylon `25T` round horns if available!)* |
| 12 | `10_Leg_ZeroCalibration_Jig_x1.stl` | **1** | `35.55 cm³` | `~18.0 g` | **None** | Benchtop `36.70 mm` belly stand + `91 mm` foot target socket for exact `0.0°` horn zeroing |

---

## 4. End-to-End Pre-Print & Real-World Build Checklist

- [ ] **1. Print `00_PLA_FitTest_Coupon_x1.stl` First (`18 min`):**
  - Test-fit 1× `SG90` body, 1× `M3` hex nut (`5.80 mm` AF pocket), 1× `Ø24 mm` round MG996R horn, 1× `M3` screw through the `Ø3.16 mm` 4-bar pin hole (should spin freely with zero wobble!), and 1× `M2.5` screw into the standoff.
  - *If tight:* Set **X-Y Hole Compensation = `+0.08 mm`** in Bambu Studio / OrcaSlicer / PrusaSlicer before slicing the remaining plates!
- [ ] **2. Print Full Set (`~170 g` filament total, fits in 2–3 build plates on a `220×220 mm` printer):**
  - Clean support interfaces and run a `3.2 mm` (`1/8"`) drill bit **by hand** (fingers only, never high-speed power drill—friction melts PLA!) through the 4-bar pivot bores (`Pivot D` & `Rocker C`) for silky-smooth bearing surfaces.
- [ ] **3. Snap On Rubber Tires & Optional Knee O-Rings:**
  - Stretch **`4 × ID 12 mm × CS 2.5 mm` nitrile O-rings** into the equatorial grooves on the 4 spherical ball feet (instant `μ ≈ 0.90` floor grip!).
  - Optionally loop **`4 × ID 22 mm × CS 2.0 mm` nitrile O-rings** across the molded Yoke-to-Tibia posts on the non-linkage side of each leg.
- [ ] **4. Tune `LM2596` Buck to `5.20 V` Unloaded & Install Brownout Capacitors:**
  - Adjust `LM2596` to **`5.20 V` DC** on a multimeter *before* connecting ESP32 or servos!
  - Zip-tie the `1000 µF 16V` cap into the Right Tier-1 cradle and the `470 µF 10V` cap + `1N5819` Schottky diode + `10A` mini fuse into the Left Tier-1 cradle.
- [ ] **5. Flash `firmware/esp32_kotta_v4` & Zero All 8 Horns on `10_Leg_ZeroCalibration_Jig`:**
  - Flash the ESP32; it boots safely into `MODE_CALIBRATE_ZERO` (`1500 µs`).
  - Rest the hub on `10_Leg_ZeroCalibration_Jig`, bolt on the 4 circular MG996R horns (`45°` X-stance) and 4 SG90 cranks (`+Z` vertical), fine-tune sub-degree trims at `http://192.168.4.1`, click **Save Trims to NVS**, and tap **Trot Walk**!
