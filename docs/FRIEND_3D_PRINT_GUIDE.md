# Easy 3D Printing Guide (For the Printer Operator)

Hi! Thanks for printing **KOTTA-mini**! Everything in the `stl_files/` folder is **100% ready to drop straight into your slicer** (Bambu Studio, OrcaSlicer, PrusaSlicer, or Cura).

![Visual Catalog of All 14 STL Parts](images/00_stl_parts_catalog.png)

---

## 1. Quick Summary Before You Start

- **Material:** Standard **PLA** or **PLA+** (`1.75 mm`)
- **Total Filament Needed:** **`~195 g` total** *(including supports & test piece — less than 1/5th of a 1 kg spool!)*
- **DO NOT Rotate the Files:** Every `.stl` in `stl_files/` is **already pre-rotated flat onto the bed** so the layer lines run in the strongest direction. Just import and slice!
- **Optional 2-Color Split (Looks Awesome!):**
  - **Color A (Dark Grey / Black — `~115 g`):** `01`, `02`, `08A`, `08B`
  - **Color B (Orange / Accent — `~80 g`):** `00`, `03`, `04`, `05A`, `05B`, `07`, `09`, `10`, `11` *(plus `06` if needed)*

---

## 2. Print Settings (Use for Everything)

| Setting | Value to Use | Why It Matters |
| :--- | :--- | :--- |
| **Nozzle** | `0.4 mm` | Standard nozzle |
| **Layer Height** | **`0.20 mm`** *(or `0.16 mm` on small parts `04, 07, 08, 11`)* | Clean pin holes & smooth ball feet |
| **Wall Loops / Perimeters** | **`4 walls`** *(use `5 walls` on `07` & `08`)* | **Very important!** Walls give PLA robot legs strength |
| **Top / Bottom Layers** | `5 top / 4 bottom` | Stiff flat surfaces |
| **Infill** | **`25% Gyroid`** *(or `Cubic`)* | Strong in all directions |
| **Nozzle / Bed Temp** | **`215 °C` nozzle / `60 °C` bed** | Slightly warm PLA bonds layers much stronger |
| **Supports** | **OFF** on 9 files; **Tree (Touching Buildplate Only)** on 5 files *(see table below!)* | **Never** use "Supports Everywhere" (it clogs nut slots!) |

---

## 3. Step 1: Print the 18-Minute Test Piece First!

Before starting the big plates, please print **`00_PLA_FitTest_Coupon_x1.stl`** (`~5 g`, **Supports: OFF**, `~18 mins`).
- Try pushing an **M3 hex nut** into the hex pocket and sliding an **M3 screw** through the round `3.16 mm` test hole:
  - If the M3 screw spins smoothly and the hex nut presses in snugly -> **slice the rest as-is!**
  - If holes feel super tight -> set **X-Y Hole Compensation = `+0.08 mm`** in your slicer for the rest of the prints.

---

## 4. Print Checklist & Exact Quantities (`22` Pieces Total)

Check off each row as you plate them (**pay attention to the `Qty` column** — some files need `×2` or `×4` copies!):

| Done | File Name in `stl_files/` | **Qty to Print** | **Supports?** | Notes |
| :---: | :--- | :---: | :---: | :--- |
| [ ] | `00_PLA_FitTest_Coupon_x1.stl` | **1** | **NO Supports** | Print first (`18 min` tolerance check) |
| [ ] | `01_MainHub_Exoskeleton_x1.stl` | **1** | **YES — Tree (Buildplate Only)** | Main robot body (`~61 g`) |
| [ ] | `02_TopCanopy_RPi3Ready_x1.stl` | **1** | **YES — Tree (Buildplate Only)** | Top lid w/ 4 hip bearing bosses (`~33 g`) |
| [ ] | `03_FrontVisor_Nose_x1.stl` | **1** | **NO Supports** | Front nose armor (`~3 g`) |
| [ ] | `04_ESP32_Retainer_Clip_x1.stl` | **1** | **NO Supports** | Tiny keyed board clamp (`< 1 g`) |
| [ ] | `05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl` | **2 copies** | **YES — Tree (Buildplate Only)** | Front-Left & Rear-Right shoulders |
| [ ] | `05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl` | **2 copies** | **YES — Tree (Buildplate Only)** | Front-Right & Rear-Left shoulders |
| [ ] | `07_Parallel_TieRod_Dogbone_x4.stl` | **4 copies** | **NO Supports** | Flat 4-bar knee links (use `5 walls`) |
| [ ] | `08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl` | **2 copies** | **YES — Tree (Buildplate Only)** | Front-Left & Rear-Right lower legs |
| [ ] | `08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl` | **2 copies** | **YES — Tree (Buildplate Only)** | Front-Right & Rear-Left lower legs |
| [ ] | `09_Ventral_Battery_SkidDoor_x1.stl` | **1** | **NO Supports** | Bottom battery door (`~7 g`) |
| [ ] | `10_Leg_ZeroCalibration_Jig_x1.stl` | **1** | **NO Supports** | Assembly alignment stand (`~18 g`) |
| [ ] | `11_Hip_Top_Retainer_Washer_x4.stl` | **4 copies** | **NO Supports** | `Ø14 mm` top hip retaining washers (`~1 g`) |
| *(opt)* | `06_MG996R_Circular_Horn_OptionalPrint_x4.stl` | *4 (only if needed)* | **NO Supports** | Skip if servos already came with round horns! |

---

## 5. Suggested Grouping on a Standard `220 × 220 mm` Printer (3 Easy Plates)

1. **Plate 1 (Zero-Support Flat Parts — `~1.5 hrs`):** `03 (×1)`, `04 (×1)`, `07 (×4)`, `09 (×1)`, `10 (×1)`, `11 (×4)` — **Supports: OFF**.
2. **Plate 2 (4 Legs & Shoulders — `~3.5 hrs`):** `05A (×2)`, `05B (×2)`, `08A (×2)`, `08B (×2)` — **Supports: Tree (Auto), Touching Buildplate Only**.
3. **Plate 3 (Main Chassis & Canopy — `~4.5 hrs`):** `01 (×1)` + `02 (×1)` — **Supports: Tree (Auto), Touching Buildplate Only**.
