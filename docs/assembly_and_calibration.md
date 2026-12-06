# KOTTA-mini (V3 Master) — 3D Print, Electronics Mounting & Calibration Guide

## Step 1: Print & Dry-Fit Verification (`cad/exports/stl/`)

1. Slice all V3 STL parts using **`PLA+` or `PETG`**, `0.20 mm` layer height, `3–4` wall loops, and `25%` Gyroid infill:
   - **Exoskeleton Hub & Carapace:** `01_MainHub_Exoskeleton_x1.stl` (`×1`), `02_TopCanopy_RPi3Ready_x1.stl` (`×1`), `03_FrontVisor_Nose_x1.stl` (`×1`), `04_ESP32_Retainer_Clip_x1.stl` (`×1`).
   - **Diagonal Pair A (`FL` Front-Left & `RR` Rear-Right):** `05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl` (`×2`) + `08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl` (`×2`).
   - **Diagonal Pair B (`FR` Front-Right & `RL` Rear-Left):** `05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl` (`×2`) + `08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl` (`×2`).
   - **4-Bar Couplers & Optional Horns:** `07_Parallel_TieRod_Dogbone_x4.stl` (`×4`, print flat on bed with zero supports) + `06_MG996R_Circular_Horn_OptionalPrint_x4.stl` (`×4` if not using stock/aluminum `Ø24 mm` circular horns).
2. **Captive Nut Insertion:** Press `16 × M3` standard hex nuts into the underside `5.80 mm` AF hex-nut pockets under the 4 corner MG996R mounting shelves, plus `4 × M3` hex nuts into the Main Hub canopy pillars.

---

## Step 2: Internal Electronics Assembly (Datasheet-Verified Mounts)

1. **Ventral Belly Battery Pod (`Z = -14.40 mm`):**
   - Drop the **`2×18650` battery holder** into the ventral belly locator rim from inside the hub before installing Tier 2 boards, feed its leads upward through the central pass-through slot, and secure with **`2 × M3×8 mm` countersunk flat-head screws** from underneath (`71.4 mm` or `40.0 mm` hole pitch) + optional Velcro strap through the side slots.
2. **Rear Power Switch (`-X` Wall):**
   - Snap the **`KCD11` (`15 × 10.5 mm`) mini rocker switch** directly into the `13.8 × 9.2 mm` rear panel cutout (`Y = -14.0 mm`). Wire battery `+` through a `10 A` inline fuse and the switch to `LM2596 IN+`.
3. **Tier 1 Lower Deck (`Z = +11.85 mm`):**
   - **LM2596 Buck Converter:** Mount onto the front diagonal M3 standoffs (`(+29.0, +15.5)` & `(+44.0, -15.5) mm`) using `2 × M3×8 mm` screws. **CRITICAL:** Before connecting the ESP32 or servos, power the battery and turn the blue Bourns trimmer screw until a multimeter reads **`5.20 V` DC** cleanly on `OUT+ / OUT-`.
   - **Optional MPU6050 (`GY-521`) IMU:** If installing now (or later for RL), fasten at the center-of-gravity standoff pair (`(+4.80, ±7.62) mm`) with `2 × M2.5×6 mm` screws. Leaving it out requires zero mechanical changes.
4. **Tier 2 Upper Deck (`Z = +19.90 .. +21.85 mm`):**
   - **12/16-Ch PCA9685 Servo Controller (or Pololu Maestro 12):** Fasten onto the right-bay `55.88 × 19.05 mm` standoff grid using `4 × M2.5×6 mm` screws (or inner `29.2 × 22.8 mm` M2 bosses for Maestro).
   - **ESP32 DevKit V1 (30-Pin):** Seat the ESP32 into the left-bay pin-header relief cradle (USB port facing `-X` aligned with the rear programming/USB tunnel) and lock its front edge down with **`04_ESP32_Retainer_Clip`** + **`1 × M2.5×6 mm` screw** at `(-2.20, +14.20) mm`.

---

## Step 3: Benchtop `90°` Servo Zeroing & Kinematic Leg Assembly

> [!IMPORTANT]
> **Center all 8 servos electrically to `1500 µs` (`90°`) BEFORE bolting on circular horns or SG90 single-arm cranks!**

1. **Mount `4 × MG996R` Hip Servos (Inverted `-Z` Spline):**
   - Insert each MG996R into its corner pod with the **`25T` spline facing DOWNWARD (`-Z`)** and the **spline-end 3-wire boot curving smoothly upward through the `13 mm` wide open-top cable bend alcove** (`X = ±49..±63 mm`) and under the front canopy wire arch into the PCA9685 header.
   - Fasten with `16 × M3×10 mm` screws into the captive underside hex nuts.
2. **Attach Bilateral Shoulder Yokes (`Type A` = `FL/RR`, `Type B` = `FR/RL`):**
   - Bolt a **`Ø24 mm` circular horn** into the recessed underside pocket of each Shoulder Yoke (`4 × M3` bolts on `(±6.01, ±6.01) mm` circle).
   - With all 4 MG996Rs powered at `1500 µs`, press each Shoulder Yoke onto its `-Z` MG996R spline pointing outward along the **`45°` corner diagonal**, fasten the bottom `M3` center spline screw, and thread in the **upper coaxial `M3×12 mm` double-shear idler pin** through the top C-bracket ear into the Main Hub boss.
3. **Assemble `2.01 : 1` Closed-Loop 4-Bar Knees (`4 × SG90`):**
   - Slide each **SG90** into its Shoulder Yoke pocket, feeding its 3-pin Dupont plug inward through the `11.5 × 6.0 mm` cable window, and secure with `2 × M2×8 mm` self-tapping screws.
   - Pivot the matching **Raptor Tibia (`08A` on `FL/RR`, `08B` on `FR/RL`)** inside the clevis fork at **Pivot D** using an `M3×12 mm` screw + Nyloc nut (snug with zero axial play, free rotation).
   - With the SG90 powered at `1500 µs`, press the **SG90 single-arm horn** pointing straight UP (`+Z`, so **Hole #4 at `r = 10.45 mm`** sits at `(30.0, +16.45) mm`), install the `M2×4` center screw, and link **Hole #4 (Crank Pin B)** to the **Tibia upper ear (Rocker Pin C)** using **`07_Parallel_TieRod_Dogbone`** (`M2×8` at Pin B, `M3×10` + Nyloc across the integrated Rocker C spacer boss).
4. **Close Carapace & Nose Visor:**
   - Fasten `02_TopCanopy_RPi3Ready` (`4 × M3×10 mm` corner screws) and `03_FrontVisor_Nose` (`2 × M3×10 mm` front screws).
   - Dip or coat the 4 revolved `Ø16.4 mm` spherical ball feet in PlastiDip / silicone or stretch small nitrile grip caps over them for high-traction floor grip.
