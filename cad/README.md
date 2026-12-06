# KOTTA-mini V4 — Fusion 360 Parametric CAD, STEP & Print-Ready STLs (`cad/`)

All mechanical geometry in this directory is driven by [`parameters.json`](parameters.json) (`4.0.0-pla-print-ready-master`) with **40 live Fusion 360 assembly joints, 0 timeline errors, and `0.00 mm³` collision interference across full servo travel**.

## Folder Layout

| Path | Contents |
| :--- | :--- |
| [`exports/stl_pla_print_ready/`](exports/stl_pla_print_ready/) | **START HERE FOR 3D PRINTING:** 14 watertight, pre-bed-oriented `.stl` files ready to slice as-is (`~195 g` total PLA/PLA+) |
| [`exports/step/`](exports/step/) | Individual B-Rep `.step` parts + full `KOTTA_Mini_V4_PLA_Master_Assembly.step` for CAD remixes |
| [`exports/stl/`](exports/stl/) | Native CAD local-frame `.stl` exports consumed by [`urdf/generate_urdf.py`](../urdf/generate_urdf.py) |
| [`fusion360_add_in/KOTTA_Mini_Generator/`](fusion360_add_in/KOTTA_Mini_Generator/) | Native Fusion 360 Python generator add-in ([install notes](fusion360_add_in/README_FUSION360.md)) |
| [`orient_stls_for_pla.py`](orient_stls_for_pla.py) | Reproducible bed-orientation script aligning layer lines with bending loads |
| [`parameters.json`](parameters.json) | Single source of truth for joint coordinates, PCB mounting grids, tolerances & 4-bar linkage dimensions |

## Quick Print Guide
1. Print **`00_PLA_FitTest_Coupon_x1.stl`** first (`~18 min`, zero supports) to confirm M3 nut trap & pin clearances.
2. Follow [`docs/FRIEND_3D_PRINT_GUIDE.md`](../docs/FRIEND_3D_PRINT_GUIDE.md) or [`docs/pla_printing_and_preassembly_checklist.md`](../docs/pla_printing_and_preassembly_checklist.md) for 3-plate slicing (`0.4 mm` nozzle, `0.20 mm` layers, `4–5` walls, `25%` Gyroid).
3. Or download the pre-bundled [`KOTTA_Mini_3D_Print_Pack_For_Friend.zip`](../KOTTA_Mini_3D_Print_Pack_For_Friend.zip) (`3.5 MB`) directly!
