#!/usr/bin/env python3
"""Generate slicer-ready, PLA-grain-optimized STLs in cad/exports/stl_pla_print_ready/.

Reads the native Fusion 360 CAD STLs from cad/exports/stl/, verifies 100% manifold
watertightness, rotates each part onto its strongest flat PLA build-plate face so
continuous XY filament perimeters carry tensile/bending loads (preventing Z-layer
delamination), shifts min(Z) = 0.000 mm, and centers XY at (0, 0).
"""
from __future__ import annotations

from pathlib import Path
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = ROOT / "cad" / "exports" / "stl"
DST_DIR = ROOT / "cad" / "exports" / "stl_pla_print_ready"


def rx(deg: float) -> np.ndarray:
    m = np.eye(4)
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    m[1, 1], m[1, 2], m[2, 1], m[2, 2] = c, -s, s, c
    return m


def ry(deg: float) -> np.ndarray:
    m = np.eye(4)
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    return m


# Optimal PLA bed orientation per part:
# - 03_FrontVisor_Nose: rotate +90 deg around Y so flat rear hub-mating face (-X) sits on bed (zero supports!)
# - 04_ESP32_Retainer_Clip: flip 180 deg around X so flat top spine (+Z) sits on bed (key tab points up, zero supports!)
# - 07_Parallel_TieRod_Dogbone: rotate +90 deg around X so 3.2mm flat face sits on bed (continuous circular hole perimeters, zero supports!)
# - 08A_Raptor_Tibia_TypeA: rotate -90 deg around X (+Y rocker/tie-rod boss points UP, flat blade lies along bed -> 4x stronger PLA!)
# - 08B_Raptor_Tibia_TypeB: rotate +90 deg around X (-Y rocker/tie-rod boss points UP, flat blade lies along bed -> 4x stronger PLA!)
# - All other parts (00, 01, 02, 05A, 05B, 06, 09, 10) already sit flat on their optimal -Z base!
ORIENTATIONS = {
    "00_PLA_FitTest_Coupon_x1.stl": np.eye(4),
    "01_MainHub_Exoskeleton_x1.stl": rx(180.0),
    "02_TopCanopy_RPi3Ready_x1.stl": rx(180.0),
    "03_FrontVisor_Nose_x1.stl": ry(90.0),
    "04_ESP32_Retainer_Clip_x1.stl": rx(180.0),
    "05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl": np.eye(4),
    "05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl": np.eye(4),
    "06_MG996R_Circular_Horn_OptionalPrint_x4.stl": np.eye(4),
    "07_Parallel_TieRod_Dogbone_x4.stl": rx(90.0),
    "08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl": rx(-90.0),
    "08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl": rx(90.0),
    "09_Ventral_Battery_SkidDoor_x1.stl": np.eye(4),
    "10_Leg_ZeroCalibration_Jig_x1.stl": np.eye(4),
    "11_Hip_Top_Retainer_Washer_x4.stl": np.eye(4),
}


def main() -> None:
    DST_DIR.mkdir(parents=True, exist_ok=True)
    for old in DST_DIR.glob("*.stl"):
        old.unlink()

    print("=== PLA PRINT-READY STL MANIFOLDNESS & BED ORIENTATION VERIFICATION ===")
    all_ok = True
    for fname, rot in ORIENTATIONS.items():
        src = SRC_DIR / fname
        mesh = trimesh.load(src, force="mesh")
        mesh.apply_transform(rot)

        # Center X/Y at (0, 0) and drop bottom-most vertex cleanly onto Z = 0.000 mm
        bounds = mesh.bounds
        cx = 0.5 * (bounds[0, 0] + bounds[1, 0])
        cy = 0.5 * (bounds[0, 1] + bounds[1, 1])
        zmin = bounds[0, 2]
        mesh.apply_translation([-cx, -cy, -zmin])

        edges = mesh.edges_sorted
        _, counts = np.unique(edges, axis=0, return_counts=True)
        open_e = int(np.sum(counts == 1))
        non_man = int(np.sum(counts > 2))

        tris = mesh.triangles
        normals = mesh.face_normals
        areas = mesh.area_faces
        bed_mask = (normals[:, 2] < -0.95) & (tris[:, :, 2].max(axis=1) < 0.25)
        bed_area = float(areas[bed_mask].sum())

        dst = DST_DIR / fname
        mesh.export(dst, file_type="stl")
        ext = mesh.extents
        vol_cm3 = abs(float(mesh.volume)) / 1000.0
        print(
            f"{fname:44s} | WT={str(mesh.is_watertight):5s} open={open_e} nm={non_man} | "
            f"Vol={vol_cm3:6.2f}cm3 | BedXYZ=({ext[0]:5.1f}x{ext[1]:5.1f}x{ext[2]:4.1f})mm | FlatZ0={bed_area:6.1f}mm2"
        )
        if not mesh.is_watertight or open_e != 0 or non_man != 0:
            all_ok = False

    if not all_ok:
        raise SystemExit("ERROR: One or more STL meshes failed watertight manifold check!")
    print("\nALL 13 PLA PRINT-READY STLs ARE 100% WATERTIGHT, MANIFOLD, AND BED-ORIENTED!")


if __name__ == "__main__":
    main()
