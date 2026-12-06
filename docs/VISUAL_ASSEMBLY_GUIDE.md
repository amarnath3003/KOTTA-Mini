# KOTTA-mini V4 — Visual Step-by-Step Assembly Guide

Follow these 6 visual stages once your PLA parts come off the printer!

---

## Stage 0: Identify Your Printed Parts & Hardware

![All 14 Printed Parts Catalog](images/00_stl_parts_catalog.png)

- **Clean Support Touchpoints:** Gently peel off buildplate tree supports from `01`, `02`, `05A/B`, and `08A/B`. Twist a `3.2 mm` (`1/8"`) drill bit **by hand with your fingers** through the `07` Dogbone and `08A/B` Tibia pivot holes so `M3` screws spin freely with zero friction.
- **Press in `22 × M3` Captive Hex Nuts into `01_MainHub`:**
  - `16 × M3` nuts under the 4 corner MG996R mounting shelves (`4` per corner).
  - `2 × M3` nuts inside the front & rear ventral battery bay end-beams (`X = ±43.2 mm`).
  - `4 × M3` nuts inside the 4 top canopy mounting pillars.

---

## Stage 1: Internal Electronics, Brownout Filter & 4× MG996R Hip Servos

![Interior Electronics, Molded Brownout Cradles & MG996R Wire Routing](images/01_electronics_and_brownout_bay.png)

1. **Snap in the Rear Power Switch:** Push the `KCD11` (`15 × 10.5 mm`) mini rocker switch into the rectangular rear `-X` wall cutout until it clicks.
2. **Mount & Pre-Tune the `LM2596` Buck Converter (`5.20 V` CRITICAL!):**
   - Fasten the `LM2596` onto the **2 front diagonal M3 standoffs** (`2 × M3×8 mm`).
   - **Before connecting the ESP32 or servos**, connect your `2×18650` battery pack and turn the brass trimmer screw until a multimeter on `OUT+ / OUT-` reads **`5.20 V` DC** (`±0.05 V`).
3. **Zip-Tie the Brownout Capacitors & Fuse into the Molded Tier-1 Cradles:**
   - **Right Cradle (Silver Cylinder in photo):** Seat the `1000 µF 16V` capacitor across servo `V+ / GND` and secure with a mini zip-tie through the under-tunnel.
   - **Left Cradle:** Seat the `470 µF 10V` capacitor + `1N5819` Schottky diode (feeding ESP32 `VIN`) + `10 A` inline fuse and zip-tie down.
   - **Optional `MPU6050` IMU:** If using an IMU, fasten at the center `2 × M2.5×6 mm` standoffs *(leave empty if building without IMU)*.
4. **Install Tier-2 Boards (`PCA9685` + `ESP32`):**
   - Bolt the `12/16-Ch PCA9685` servo driver onto the right `4 × M2.5×6 mm` standoffs.
   - Drop the `ESP32 DevKit V1` into the left pin-header relief cradle (USB port facing the rear window) and lock its front edge with the orange **`04_ESP32_Retainer_Clip`** (`1 × M2.5×6 mm` screw — the key tab prevents spinning!).
5. **Drop in `4 × MG996R` Hip Servos (`-Z` Spline Facing DOWN):**
   - Point each MG996R's brass `25T` spline **DOWNWARD** toward the floor, curve its 3-wire cable smoothly up through the `13 mm` corner wire alcove into `PCA9685 Ch 0..3` (`FL=0, FR=1, RL=2, RR=3`), and bolt down with `16 × M3×10 mm` screws.

---

## Stage 2: Bottom-Removable Battery Skid-Door (`09`)

![Underside View — Flush Ventral Battery SkidDoor & Circular Hip Horns](images/02_bottom_battery_skiddoor_and_horns.png)

1. Bolt your `2×18650` battery holder onto the inside face of the orange **`09_Ventral_Battery_SkidDoor`** using **`2 × M3×8 mm` countersunk flat-head screws** (`71.4 mm` or `40.0 mm` hole spacing), using a `100 mm` pluggable JST/XT30 lead to the switch/buck.
2. Close the belly bay flush using **`2 × M3×10 mm` screws** at the front & rear ends of `09_Ventral_Battery_SkidDoor`. *(To swap/charge batteries later, just undo these 2 bottom screws in 15 seconds!)*

---

## Stage 3: Build the 4 Bilateral `2.01 : 1` 4-Bar Legs (`Type A` vs `Type B`)

![Single Leg 4-Bar Subassembly Close-Up](images/03_single_leg_4bar_assembly.png)

> [!IMPORTANT]
> **Keep Left/Right Symmetry Correct!**
> - **Diagonal Pair A (`FL` Front-Left & `RR` Rear-Right):** Use **`05A` Shoulder Yoke** + **`08A` Raptor Tibia**.
> - **Diagonal Pair B (`FR` Front-Right & `RL` Rear-Left):** Use **`05B` Shoulder Yoke** + **`08B` Raptor Tibia**.

For each of the 4 legs (as shown in the close-up above):
1. **Circular Hip Horn (`06` or stock round horn):** Seat the `Ø24 mm` circular horn into the bottom pocket of `05A/05B` (`25T` teeth facing UP inside the C-bracket) and bolt through from underneath with `4 × M3×10 mm` screws.
2. **Knee `SG90` Micro Servo:** Slide the `SG90` into the rectangular pocket, feed its 3-pin wire through the upper rectangular slot (`PCA9685 Ch 4..7`: `FL=4, FR=5, RL=6, RR=7`), and fasten with `2 × M2×8 mm` screws.
3. **Raptor Tibia (`08A/08B`) at Main Knee Pivot:** Slide the black Raptor Tibia tongue into the shoulder clevis fork and insert `1 × M3×12 mm` screw + `M3` Nyloc nut (snug so there is zero wobble, but swings freely!).
4. **Snap On Foot Tire & Optional Knee O-Ring:**
   - Stretch **`1 × ID 12 × CS 2.5 mm` rubber O-ring** into the groove around the round ball foot (prevents slipping on tile/wood!).
   - Optionally loop **`1 × ID 22 × CS 2.0 mm` rubber O-ring** across the two round side posts (Shoulder Yoke post <-> Tibia post on the side opposite the linkage).

---

## Stage 4: Top Canopy, 4× Coaxial Hip Bosses + Top Retainer Washers (`11`) & Zero Calibration (`10`)

![Top Canopy Coaxial Hip Bearing Bosses & Front Visor](images/04_top_canopy_4_coaxial_hip_bosses.png)

1. **Bolt On Top Canopy & Front Visor:**
   - Seat **`02_TopCanopy_RPi3Ready`** on top of the Main Hub (`4 × M3×10 mm` corner screws) and **`03_FrontVisor_Nose`** on the front (`2 × M3×10 mm` screws). Notice all **4 dark cylindrical coaxial hip bearing bosses** sticking up cleanly at the 4 corners!
2. **Power On ESP32 to `1500 µs` (`90°` Center) BEFORE Pressing On Horns:**
   - Flash `firmware/esp32_kotta_v4` to your ESP32 and flip power ON — all 8 servos automatically hold exact **`0.0°` (`1500 µs`)**.
   - Rest the robot's belly onto the printed **`10_Leg_ZeroCalibration_Jig`** (`36.7 mm` stand).
3. **Mount the 4 Legs + `11_Hip_Top_Retainer_Washer_x4`:**
   - Slide each leg's upper ear over its **Top Canopy coaxial boss** and press its bottom circular horn onto the **MG996R `-Z` spline** angled at **`45°` outward** (forming a symmetric `X` from above).
   - Fasten the bottom `M3` MG996R center spline screw, and on top place **`1 × 11_Hip_Top_Retainer_Washer` (`Ø14 mm` printed cap washer)** + **`1 × M3×10 mm` screw** into each of the 4 Top Canopy coaxial bosses so every hip is locked in rock-solid double shear!
4. **Link the `SG90` Single-Arm Crank + `07_Parallel_TieRod_Dogbone`:**
   - With the `SG90` held powered at `1500 µs` and the ball foot resting in the `10_Leg_ZeroCalibration_Jig` socket, press the white **SG90 single-arm horn** pointing straight **UP (`+Z`)**, tighten its `M2×4` center screw, and bolt **`07_Parallel_TieRod_Dogbone`** from **SG90 Hole #4 (`10.45 mm` from shaft)** to the **Tibia upper rocker ear** (`M2×8` screw + nut at horn, `M3×10` + Nyloc at tibia).

---

## Stage 5: Final Visual Check & First Walk!

![Completed 4-Angle Robot Check](images/05_completed_robot_4view_check.png)

1. Connect your phone or laptop to Wi-Fi **`KOTTA-mini`** (password: **`kottamini`**) and open **`http://192.168.4.1`**.
2. Nudge the 8 trim sliders (`±0.5°`) until all 4 feet kiss a flat table evenly, tap **Save Trims to NVS**, and hit **Trot Walk**!
