# KOTTA-mini (V4 PLA Master) — 3D Print, Electronics Mounting & Calibration Guide

## Step 1: Print `00_PLA_FitTest_Coupon` First, Then Slice from `stl_pla_print_ready/`

1. **18-Minute Fit Check:** Slice and print [`cad/exports/stl_pla_print_ready/00_PLA_FitTest_Coupon_x1.stl`](../cad/exports/stl_pla_print_ready/00_PLA_FitTest_Coupon_x1.stl) (`0.20 mm` layers, `4` walls, zero supports). Verify your `SG90` body, `M3` hex nut, `Ø24 mm` circular horn, `M2.5` standoff, and `Ø3.16 mm` 4-bar pin fit cleanly before printing the remaining 12 files in `cad/exports/stl_pla_print_ready/` (see [`docs/pla_printing_and_preassembly_checklist.md`](pla_printing_and_preassembly_checklist.md)).
2. **Captive Nut Insertion:** Press `16 × M3` standard hex nuts into the underside `5.85 mm` AF hex-nut pockets under the 4 corner MG996R shelves, `2 × M3` hex nuts into the front/rear ventral battery bay end-beams (`X = ±43.2, Y = 0.0 mm`), and `4 × M3` hex nuts into the Main Hub canopy pillars.

---

## Step 2: Internal Electronics Assembly (Datasheet-Verified Mounts)

1. **Bottom-Removable Ventral Battery Cartridge (`09_Ventral_Battery_SkidDoor`):**
   - Bolt your **`2×18650` battery holder** onto `09_Ventral_Battery_SkidDoor` using `2 × M3×8 mm` countersunk flat-head screws (`71.4 mm` or `40.0 mm` pitch) with a `100 mm` pluggable XT30/JST battery lead. Whenever you need to recharge `18650` cells, simply undo the **2 bottom M3 screws** (`X = ±43.2 mm`) and pull the battery door straight out from underneath in 15 seconds—zero top boards or servo wires are ever disturbed!
2. **Rear Power Switch & Molded Tier-1 Brownout Filter Cradles:**
   - Snap the **`KCD11` (`15 × 10.5 mm`) mini rocker switch** into the rear `-X` wall cutout (`13.8 × 9.2 mm`).
   - Zip-tie the **`1000 µF 16V` bulk servo capacitor** into the **Right Tier-1 cradle** (`Y = -18.0 mm`) and the **`470 µF 10V` ESP32 hold-up capacitor + `1N5819` Schottky diode + `10A` mini inline fuse** into the **Left Tier-1 cradle** (`Y = +16.0..+20.9 mm`) using the built-in `3.6 mm` zip-tie under-tunnels!
3. **Tier 1 Lower Deck (`Z = +11.85 mm`):**
   - **LM2596 Buck Converter:** Mount onto the front diagonal M3 standoffs (`(+29.0, +15.5)` & `(+44.0, -15.5) mm`) using `2 × M3×8 mm` screws. **CRITICAL:** Before connecting the ESP32 or servos, power the battery and turn the blue Bourns trimmer screw until a multimeter reads **`5.20 V` DC** cleanly on `OUT+ / OUT-`.
   - **Optional MPU6050 (`GY-521`) IMU:** If installing now (or later for RL), fasten at the center-of-gravity standoff pair (`(+4.80, ±7.62) mm`) with `2 × M2.5×6 mm` screws. Leaving it out requires zero mechanical changes.
4. **Tier 2 Upper Deck (`Z = +19.90 .. +21.85 mm`):**
   - **12/16-Ch PCA9685 Servo Controller (or Pololu Maestro 12):** Fasten onto the right-bay `55.88 × 19.05 mm` standoff grid using `4 × M2.5×6 mm` screws (or inner `29.2 × 22.8 mm` M2 bosses for Maestro).
   - **ESP32 DevKit V1 (30-Pin):** Seat the ESP32 into the left-bay pin-header relief cradle (USB port facing `-X` aligned with the rear programming/USB tunnel) and lock its front edge down with **`04_ESP32_Retainer_Clip`** + **`1 × M2.5×6 mm` screw** at `(-2.20, +14.20) mm`.

---

## Step 3: Benchtop `90°` Servo Zeroing & Kinematic Leg Assembly

> [!IMPORTANT]
> **Flash [`firmware/esp32_kotta_v4`](../firmware/esp32_kotta_v4/) first!** It boots safely into `MODE_CALIBRATE_ZERO` (`1500 µs` / `0.0°`) so all 8 servos lock at electrical center before you press on a single horn, and use the printed **`10_Leg_ZeroCalibration_Jig`** (`36.70 mm` belly stand + `91 mm` foot socket) to align every leg mechanically!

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
4. **Close Carapace, Snap On O-Rings & Fine-Tune Wi-Fi Trims:**
   - Fasten `02_TopCanopy_RPi3Ready` (`4 × M3×10 mm` corner screws) and `03_FrontVisor_Nose` (`2 × M3×10 mm` front screws).
   - Snap **`4 × ID 12 × CS 2.5 mm` nitrile O-rings** into the equatorial grooves on the 4 spherical ball feet for non-slip floor grip, plus optional **`4 × ID 22 × CS 2.0 mm` nitrile O-rings** across the molded Yoke-to-Tibia posts.
   - Connect to Wi-Fi **`KOTTA-mini`** (`kottamini`), open `http://192.168.4.1`, dial in sub-degree servo trims, click **Save Trims to NVS**, and tap **Trot Walk**!
