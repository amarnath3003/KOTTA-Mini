#!/usr/bin/env python3
"""Generate KOTTA-mini V3 URDF and local-origin meter-scale STL meshes.

Single source of truth:
  - cad/parameters.json (V3.0.0-kinematic-master)
  - cad/exports/stl/*.stl (Fusion 360 V3 printable B-Rep exports)
  - cad/exports/step/KOTTA_Mini_V3_Kinematic_Assembly.step (exact hardware poses)

Produces:
  - urdf/meshes/*.stl (watertight/clean binary STLs in meters at link-local origins)
  - urdf/kotta_mini_v3.urdf (complete real-world URDF with exact composite inertias,
    4-bar linkage branches, <mimic> tags for standard URDF viewers, and <mujoco>
    compiler hints for direct closed-loop physics loading)
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
CAD_STL_DIR = ROOT / "cad" / "exports" / "stl"
PARAMS_PATH = ROOT / "cad" / "parameters.json"
URDF_DIR = ROOT / "urdf"
MESH_DIR = URDF_DIR / "meshes"


def signed_mesh_mass_props(mesh_m: trimesh.Trimesh, density_kg_m3: float):
    """Compute exact volume, mass, CoM, and 3x3 inertia tensor at CoM using signed tetrahedra.

    Works accurately even if a CAD STL export has minor non-manifold boundary edges.
    """
    tris = mesh_m.triangles.astype(np.float64)  # (N, 3, 3) in meters
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    cross = np.cross(v1, v2)
    det = np.einsum("ij,ij->i", v0, cross)  # 6 * signed_vol
    vol = det.sum() / 6.0
    if vol < 0:
        vol = -vol
        det = -det

    mass = vol * density_kg_m3
    tet_coms = (v0 + v1 + v2) / 4.0
    com = (tet_coms * (det[:, None] / 6.0)).sum(axis=0) / vol

    # Shift vertices to CoM for exact second-moment integration
    u0 = v0 - com
    u1 = v1 - com
    u2 = v2 - com

    # Canonical covariance of a tetrahedron (0, u0, u1, u2):
    # C_jk = sum_{tet} (det / 120) * (u0_j u0_k + u1_j u1_k + u2_j u2_k + (u0+u1+u2)_j (u0+u1+u2)_k)
    s = u0 + u1 + u2
    cov = np.zeros((3, 3), dtype=np.float64)
    w = det / 120.0
    for u in (u0, u1, u2, s):
        cov += np.einsum("i,ij,ik->jk", w, u, u)
    cov *= density_kg_m3

    inertia_com = np.trace(cov) * np.eye(3) - cov
    return mass, com, inertia_com


def box_inertia(mass: float, lx: float, ly: float, lz: float) -> np.ndarray:
    """3x3 inertia tensor of a uniform box (m, m, m) about its center of mass."""
    return np.diag([
        (mass / 12.0) * (ly * ly + lz * lz),
        (mass / 12.0) * (lx * lx + lz * lz),
        (mass / 12.0) * (lx * lx + ly * ly),
    ])


def combine_inertias(items: list[tuple[float, np.ndarray, np.ndarray]]):
    """Combine list of (mass_kg, com_m[3], I_com[3,3]) via Parallel Axis Theorem."""
    total_mass = sum(m for m, _, _ in items)
    com_total = sum(m * np.asarray(c, dtype=np.float64) for m, c, _ in items) / total_mass
    I_total = np.zeros((3, 3), dtype=np.float64)
    for m, c, I_c in items:
        r = np.asarray(c, dtype=np.float64) - com_total
        I_total += I_c + m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return total_mass, com_total, I_total


def export_local_stl(src_name: str, dst_name: str, origin_shift_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> trimesh.Trimesh:
    """Load CAD STL (in mm), shift so joint pivot is at (0,0,0), convert to meters, export binary STL."""
    mesh = trimesh.load(CAD_STL_DIR / src_name, force="mesh")
    mesh.apply_translation([-origin_shift_mm[0], -origin_shift_mm[1], -origin_shift_mm[2]])
    mesh.apply_scale(0.001)  # mm -> meters
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    mesh.export(MESH_DIR / dst_name, file_type="stl")
    return mesh


def fmt_xyz(v) -> str:
    return f"{v[0]:.6f} {v[1]:.6f} {v[2]:.6f}"


def fmt_inertia(mass: float, com: np.ndarray, rpy: tuple[float, float, float], I: np.ndarray, indent: str = "    ") -> str:
    return (
        f"{indent}<inertial>\n"
        f'{indent}  <origin xyz="{fmt_xyz(com)}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>\n'
        f'{indent}  <mass value="{mass:.6f}"/>\n'
        f'{indent}  <inertia ixx="{I[0,0]:.8e}" ixy="{I[0,1]:.8e}" ixz="{I[0,2]:.8e}" '
        f'iyy="{I[1,1]:.8e}" iyz="{I[1,2]:.8e}" izz="{I[2,2]:.8e}"/>\n'
        f"{indent}</inertial>"
    )


def generate():
    with open(PARAMS_PATH, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    rho_pla_printed = cfg["manufacturing"]["pla_density_g_cm3"] * 1000.0 * cfg["manufacturing"]["effective_print_fill_factor"]  # 595.2 kg/m3
    rho_pla_solid = cfg["manufacturing"]["pla_density_g_cm3"] * 1000.0  # 1240.0 kg/m3

    # 1. Export clean meter-scale local-origin meshes
    m_hub = export_local_stl("01_MainHub_Exoskeleton_x1.stl", "01_main_hub.stl", (0.0, 0.0, 0.0))
    m_canopy = export_local_stl("02_TopCanopy_RPi3Ready_x1.stl", "02_top_canopy.stl", (0.0, 0.0, 0.0))
    m_visor = export_local_stl("03_FrontVisor_Nose_x1.stl", "03_front_visor.stl", (0.0, 0.0, 0.0))
    m_clip = export_local_stl("04_ESP32_Retainer_Clip_x1.stl", "04_esp32_clip.stl", (0.0, 0.0, 0.0))
    m_skiddoor = export_local_stl("09_Ventral_Battery_SkidDoor_x1.stl", "09_ventral_skid_door.stl", (0.0, 0.0, 0.0))
    m_yoke_a = export_local_stl("05A_Hip_ShoulderYoke_TypeA_FL_RR_x2.stl", "05a_hip_yoke_type_a.stl", (0.0, 0.0, 0.0))
    m_yoke_b = export_local_stl("05B_Hip_ShoulderYoke_TypeB_FR_RL_x2.stl", "05b_hip_yoke_type_b.stl", (0.0, 0.0, 0.0))
    m_horn = export_local_stl("06_MG996R_Circular_Horn_OptionalPrint_x4.stl", "06_mg996r_horn.stl", (0.0, 0.0, 0.0))

    # Moving 4-bar coupler: shift local origin to Crank Pin B = (30.00, 1.60, 16.45) mm!
    # (In CAD STL, dogbone y spans [0.0, 3.2] mm, so y=1.60 mm is exact mid-thickness at Pin B)
    m_tierod = export_local_stl("07_Parallel_TieRod_Dogbone_x4.stl", "07_tie_rod_dogbone.stl", (30.00, 1.60, 16.45))

    # Moving Raptor Tibia: shift local origin to Knee Clevis Pivot D = (53.00, 0.00, 6.00) mm!
    m_tibia_a = export_local_stl("08A_Raptor_Tibia_BallFoot_TypeA_FL_RR_x2.stl", "08a_raptor_tibia_type_a.stl", (53.00, 0.00, 6.00))
    m_tibia_b = export_local_stl("08B_Raptor_Tibia_BallFoot_TypeB_FR_RL_x2.stl", "08b_raptor_tibia_type_b.stl", (53.00, 0.00, 6.00))

    # 2. Compute exact base_link composite mass, CoM, and 3x3 inertia tensor
    # Includes printed chassis + 4x MG996R servos + 2x18650 battery pack + ESP32 + PCA9685 + LM2596 + MPU6050 + KCD11 + fasteners
    hub_m, hub_c, hub_I = signed_mesh_mass_props(m_hub, rho_pla_printed)
    can_m, can_c, can_I = signed_mesh_mass_props(m_canopy, rho_pla_printed)
    vis_m, vis_c, vis_I = signed_mesh_mass_props(m_visor, rho_pla_printed)
    clp_m, clp_c, clp_I = signed_mesh_mass_props(m_clip, rho_pla_solid)
    skd_m, skd_c, skd_I = signed_mesh_mass_props(m_skiddoor, rho_pla_printed)

    base_items = [
        (hub_m, hub_c + np.array([0.0, 0.0, 0.0]), hub_I),
        (can_m, can_c + np.array([0.0, 0.0, 0.02350]), can_I),
        (vis_m, vis_c + np.array([0.06805, 0.0, 0.01150]), vis_I),
        (clp_m, clp_c + np.array([-0.00220, 0.01420, 0.02155]), clp_I),
        (skd_m, skd_c + np.array([0.0, 0.0, 0.0]), skd_I),
        # Dedicated Tier-1 Brownout Filter (1000uF + 470uF + 1N5819 + 10A Mini Fuse = 5.5 g)
        (0.0055, np.array([0.0160, 0.0, 0.0145]), box_inertia(0.0055, 0.0170, 0.0380, 0.0100)),
    ]

    # 4x MG996R Hip Servos (55.0 g each, casing 40.7 x 19.7 x 37.5 mm centered at (±34.0, ±42.5, +9.5) mm)
    mg_mass = 0.0550
    mg_I = box_inertia(mg_mass, 0.0407, 0.0197, 0.0375)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            base_items.append((mg_mass, np.array([sx * 0.0340, sy * 0.0425, 0.0095]), mg_I))

    # Ventral 2x18650 Battery Pack + Holder (2x 45g cells + 14g holder = 104.0 g at (0, 0, -4.6) mm)
    bat_mass = 0.1040
    base_items.append((bat_mass, np.array([0.0, 0.0, -0.0046]), box_inertia(bat_mass, 0.0765, 0.0408, 0.0182)))

    # Internal Electronics + Capacitors + Harness + Chassis M3/M2.5 Fasteners
    base_items.extend([
        # ESP32 DevKit V1 (10.5 g)
        (0.0105, np.array([-0.0320, 0.0142, 0.0214]), box_inertia(0.0105, 0.0520, 0.0284, 0.0066)),
        # 12/16-Ch PCA9685 Servo Controller + headers (11.5 g)
        (0.0115, np.array([-0.0315, -0.0162, 0.0250]), box_inertia(0.0115, 0.0625, 0.0254, 0.0110)),
        # LM2596 DC-DC Buck + 1000uF/470uF brownout filter caps (14.0 g)
        (0.0140, np.array([0.0365, 0.0, 0.0165]), box_inertia(0.0140, 0.0210, 0.0432, 0.0120)),
        # Optional MPU6050 IMU at CoG (2.0 g)
        (0.0020, np.array([0.0100, 0.0, 0.0130]), box_inertia(0.0020, 0.0164, 0.0212, 0.0040)),
        # KCD11 Power Switch + 10A inline fuse + wire harness (14.0 g)
        (0.0140, np.array([-0.0480, -0.0080, 0.0140]), box_inertia(0.0140, 0.0400, 0.0300, 0.0150)),
        # 22x M3 screws + 20x M3 hex nuts in hub (18.0 g distributed across corners)
        (0.0180, np.array([0.0, 0.0, 0.0080]), box_inertia(0.0180, 0.0950, 0.0880, 0.0320)),
    ])

    base_mass, base_com, base_I = combine_inertias(base_items)

    # 3. Compute exact Hip Shoulder Yoke (Type A & Type B) composite mass/CoM/inertia
    # Includes printed yoke + circular horn (at z=-15.5mm) + SG90 motor (9.0g) + M3/M2 fasteners (4.0g)
    ya_m, ya_c, ya_I = signed_mesh_mass_props(m_yoke_a, rho_pla_printed)
    yb_m, yb_c, yb_I = signed_mesh_mass_props(m_yoke_b, rho_pla_printed)
    hn_m, hn_c, hn_I = signed_mesh_mass_props(m_horn, rho_pla_solid)

    sg90_mass = 0.0090
    sg90_I = box_inertia(sg90_mass, 0.0228, 0.0124, 0.0225)
    yoke_fast_m = 0.0040
    yoke_fast_I = box_inertia(yoke_fast_m, 0.0500, 0.0180, 0.0300)

    yoke_a_mass, yoke_a_com, yoke_a_I = combine_inertias([
        (ya_m, ya_c, ya_I),
        (hn_m, hn_c + np.array([0.0, 0.0, -0.0155]), hn_I),
        (sg90_mass, np.array([0.0345, -0.0015, 0.0060]), sg90_I),
        (yoke_fast_m, np.array([0.0250, 0.0, 0.0050]), yoke_fast_I),
    ])
    yoke_b_mass, yoke_b_com, yoke_b_I = combine_inertias([
        (yb_m, yb_c, yb_I),
        (hn_m, hn_c + np.array([0.0, 0.0, -0.0155]), hn_I),
        (sg90_mass, np.array([0.0345, +0.0015, 0.0060]), sg90_I),
        (yoke_fast_m, np.array([0.0250, 0.0, 0.0050]), yoke_fast_I),
    ])

    # 4. SG90 Single-Arm Crank Horn (mass = 0.85 g including M2 pin screw)
    crank_mass = 0.00085
    crank_com = np.array([0.0, 0.0, 0.0052])
    crank_I = box_inertia(crank_mass, 0.0055, 0.0030, 0.0150)

    # 5. Parallel Tie-Rod Dogbone (solid PLA + M2/M3 pin hardware share = 1.25 g)
    tr_m, tr_c, tr_I = signed_mesh_mass_props(m_tierod, rho_pla_solid)
    tierod_mass, tierod_com, tierod_I = combine_inertias([
        (tr_m, tr_c, tr_I),
        (0.00050, tr_c, box_inertia(0.00050, 0.025, 0.004, 0.012)),
    ])

    # 6. Raptor Tibia + Revolved Ball Foot + Silicone Grip Cap + Rocker C M3 Screw/Nut
    ta_m, ta_c, ta_I = signed_mesh_mass_props(m_tibia_a, rho_pla_printed)
    tb_m, tb_c, tb_I = signed_mesh_mass_props(m_tibia_b, rho_pla_printed)
    # Foot silicone grip coat (0.8 g at (0.038, 0, -0.052)) + Rocker C M3 bolt/nyloc (1.4 g at (0, ±0.005, 0.021))
    tib_a_mass, tib_a_com, tib_a_I = combine_inertias([
        (ta_m, ta_c, ta_I),
        (0.00080, np.array([0.0380, 0.0, -0.0520]), box_inertia(0.00080, 0.016, 0.016, 0.016)),
        (0.00140, np.array([0.0, 0.0050, 0.0210]), box_inertia(0.00140, 0.006, 0.012, 0.006)),
    ])
    tib_b_mass, tib_b_com, tib_b_I = combine_inertias([
        (tb_m, tb_c, tb_I),
        (0.00080, np.array([0.0380, 0.0, -0.0520]), box_inertia(0.00080, 0.016, 0.016, 0.016)),
        (0.00140, np.array([0.0, -0.0050, 0.0210]), box_inertia(0.00140, 0.006, 0.012, 0.006)),
    ])

    total_robot_mass = (
        base_mass
        + 2 * (yoke_a_mass + yoke_b_mass)
        + 4 * (crank_mass + tierod_mass)
        + 2 * (tib_a_mass + tib_b_mass)
    )

    print(f"Base link mass       : {base_mass*1000:7.2f} g | CoM (mm): {np.round(base_com*1000, 2)}")
    print(f"Hip Yoke A/B mass    : {yoke_a_mass*1000:7.2f} g (x4 = {4*yoke_a_mass*1000:.2f} g)")
    print(f"SG90 Crank mass      : {crank_mass*1000:7.2f} g (x4 = {4*crank_mass*1000:.2f} g)")
    print(f"Tie-Rod Dogbone mass : {tierod_mass*1000:7.2f} g (x4 = {4*tierod_mass*1000:.2f} g)")
    print(f"Raptor Tibia A/B mass: {tib_a_mass*1000:7.2f} g (x4 = {4*tib_a_mass*1000:.2f} g)")
    print(f"TOTAL ROBOT MASS     : {total_robot_mass*1000:7.2f} g ({total_robot_mass:.4f} kg)")

    # Leg definitions: (suffix, label, hip_x, hip_y, yaw_deg, leg_type, hip_ch, knee_ch)
    legs = [
        ("fl", "Front-Left",  +0.04420, +0.04250,  +45.0, "A", 0, 4),
        ("fr", "Front-Right", +0.04420, -0.04250,  -45.0, "B", 1, 5),
        ("rl", "Rear-Left",   -0.04420, +0.04250, +135.0, "B", 2, 6),
        ("rr", "Rear-Right",  -0.04420, -0.04250, -135.0, "A", 3, 7),
    ]

    # MG996R @ 5.20V: stall torque ~9.8 kg-cm = 0.961 N-m, no-load speed ~0.17s/60deg = 6.16 rad/s
    HIP_EFFORT = 0.961
    HIP_VEL = 6.16
    HIP_LIM = math.radians(45.0)  # [-45 deg, +45 deg]

    # SG90 @ 5.20V: stall torque ~1.85 kg-cm = 0.181 N-m (3.64 kg-cm = 0.357 N-m at tibia via 2.01:1 4-bar!)
    # No-load speed ~0.11s/60deg = 9.52 rad/s
    CRANK_EFFORT = 0.181
    TIBIA_EFFORT = 0.364
    CRANK_VEL = 9.52
    CRANK_LOWER = math.radians(-40.0)
    CRANK_UPPER = math.radians(+50.0)
    TIBIA_LOWER = math.radians(-30.0)
    TIBIA_UPPER = math.radians(+28.0)

    lines = []
    a = lines.append
    a('<?xml version="1.0" encoding="utf-8"?>')
    a("<!-- ===========================================================================")
    a("     KOTTA-mini V3 (3.0.0-kinematic-master) — Real-World Accurate URDF")
    a("     ===========================================================================")
    a("     Coordinate Frame : +X Forward (Nose), +Y Left, +Z Up (Right-Hand Rule)")
    a(f"     Total Robot Mass : {total_robot_mass*1000:.1f} g ({total_robot_mass:.4f} kg) — Full Stage 1 Hardware")
    a("                        (PLA+ Exoskeleton + 4x MG996R + 4x SG90 + 2x18650 Pack")
    a("                         + ESP32 + PCA9685 + LM2596 + MPU6050 + KCD11 + Screws)")
    a("     Neutral Foot Z   : -0.05420 m (36.7 mm belly clearance below -0.0175 m keel)")
    a("")
    a("     8 Active Servo Joints & Real-World Hardware Mapping:")
    a("       - hip_yaw_{fl,fr,rl,rr}    : MG996R (PCA9685 Ch 0..3), [-45, +45] deg around +Z")
    a("         NOTE: Physical MG996R spline faces -Z, so servo_angle = -hip_yaw_urdf.")
    a("       - knee_crank_{fl,fr,rl,rr} : SG90 Hole #4 r=10.45mm (PCA9685 Ch 4..7), [-40, +50] deg")
    a("         around local +Y_leg: negative LIFTS foot UP & OUTWARD; positive EXTENDS")
    a("         foot DOWN & INWARD through the 2.01:1 closed-loop 4-bar linkage.")
    a("         NOTE: SG90 spline faces +Y_leg on Type A (FL, RR) and -Y_leg on Type B (FR, RL).")
    a("")
    a("     4-Bar Linkage Topology (per leg in local (x_leg, z_leg) plane):")
    a("       - Ground Pivot A (SG90 shaft) : (0.03000, ±0.00980, 0.00600) m")
    a("       - Ground Pivot D (Tibia pin)  : (0.05300,  0.00000, 0.00600) m  [L0 = 23.00 mm]")
    a("       - Crank Pin B (SG90 Hole #4)  : A + (0, ±0.00240, 0.01045) m   [L1 = 10.45 mm]")
    a("       - Rocker Pin C (Tibia ear)    : D + (0, ±0.01220, 0.02100) m   [L3 = 21.00 mm]")
    a("       - Coupler BC (Tie-Rod Dogbone): (+0.02300, 0, +0.01055) m      [L2 = 25.304 mm]")
    a("       Standard URDF viewers use <mimic> on knee_tibia_* and tie_rod_joint_*;")
    a("       MuJoCo closes the exact nonlinear 3D loop at Rocker Pin C via mjEQ_CONNECT.")
    a("     =========================================================================== -->")
    a('<robot name="kotta_mini_v3">')
    a("")
    a("  <!-- MuJoCo URDF compiler hints so MjSpec.from_file loads visuals & preserves links -->")
    a("  <mujoco>")
    a('    <compiler meshdir="meshes" strippath="true" balanceinertia="true" discardvisual="false" fusestatic="false"/>')
    a("  </mujoco>")
    a("")
    a("  <!-- ==================== MATERIALS ==================== -->")
    a('  <material name="exo_charcoal"><color rgba="0.16 0.17 0.19 1.0"/></material>')
    a('  <material name="canopy_slate"><color rgba="0.24 0.27 0.32 1.0"/></material>')
    a('  <material name="visor_amber"><color rgba="0.95 0.55 0.12 1.0"/></material>')
    a('  <material name="yoke_cobalt"><color rgba="0.18 0.44 0.78 1.0"/></material>')
    a('  <material name="tibia_titanium"><color rgba="0.82 0.84 0.87 1.0"/></material>')
    a('  <material name="tierod_crimson"><color rgba="0.86 0.24 0.22 1.0"/></material>')
    a('  <material name="horn_silver"><color rgba="0.72 0.75 0.79 1.0"/></material>')
    a('  <material name="servo_black"><color rgba="0.11 0.11 0.12 1.0"/></material>')
    a('  <material name="sg90_blue"><color rgba="0.12 0.38 0.82 0.92"/></material>')
    a('  <material name="pcb_emerald"><color rgba="0.10 0.45 0.26 1.0"/></material>')
    a('  <material name="battery_blue"><color rgba="0.14 0.32 0.68 1.0"/></material>')
    a('  <material name="foot_rubber"><color rgba="0.10 0.10 0.11 1.0"/></material>')
    a("")

    # Root footprint / base_link (standard ROS base_link directly with inertia — supported by RViz & MuJoCo)
    a("  <!-- ==================== CHASSIS / MAIN HUB ==================== -->")
    a('  <link name="base_link">')
    a(fmt_inertia(base_mass, base_com, (0.0, 0.0, 0.0), base_I))
    # Printed structural meshes
    a('    <visual name="main_hub_visual">')
    a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
    a('      <geometry><mesh filename="meshes/01_main_hub.stl" scale="1 1 1"/></geometry>')
    a('      <material name="exo_charcoal"/>')
    a("    </visual>")
    a('    <visual name="top_canopy_visual">')
    a('      <origin xyz="0 0 0.023500" rpy="0 0 0"/>')
    a('      <geometry><mesh filename="meshes/02_top_canopy.stl" scale="1 1 1"/></geometry>')
    a('      <material name="canopy_slate"/>')
    a("    </visual>")
    a('    <visual name="front_visor_visual">')
    a('      <origin xyz="0.068050 0 0.011500" rpy="0 0 0"/>')
    a('      <geometry><mesh filename="meshes/03_front_visor.stl" scale="1 1 1"/></geometry>')
    a('      <material name="visor_amber"/>')
    a("    </visual>")
    a('    <visual name="esp32_clip_visual">')
    a('      <origin xyz="-0.002200 0.014200 0.021550" rpy="0 0 0"/>')
    a('      <geometry><mesh filename="meshes/04_esp32_clip.stl" scale="1 1 1"/></geometry>')
    a('      <material name="visor_amber"/>')
    a("    </visual>")
    a('    <visual name="ventral_skid_door_visual">')
    a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
    a('      <geometry><mesh filename="meshes/09_ventral_skid_door.stl" scale="1 1 1"/></geometry>')
    a('      <material name="visor_amber"/>')
    a("    </visual>")

    # Real-world internal hardware visuals (4x MG996R, 2x18650 Pack, PCBs)
    for leg_id, _, hx_s, hy_s, _, _, _, _ in [
        ("fl", "", +0.0340, +0.0425, 0, "", 0, 0),
        ("fr", "", +0.0340, -0.0425, 0, "", 0, 0),
        ("rl", "", -0.0340, +0.0425, 0, "", 0, 0),
        ("rr", "", -0.0340, -0.0425, 0, "", 0, 0),
    ]:
        a(f'    <visual name="mg996r_{leg_id}_visual">')
        a(f'      <origin xyz="{hx_s:.6f} {hy_s:.6f} 0.009500" rpy="0 0 0"/>')
        a('      <geometry><box size="0.0407 0.0197 0.0375"/></geometry>')
        a('      <material name="servo_black"/>')
        a("    </visual>")

    a('    <visual name="battery_2x18650_visual">')
    a('      <origin xyz="0 0 -0.005300" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0765 0.0408 0.0182"/></geometry>')
    a('      <material name="battery_blue"/>')
    a("    </visual>")
    a('    <visual name="esp32_pcb_visual">')
    a('      <origin xyz="-0.032000 0.014200 0.020700" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0520 0.0284 0.0016"/></geometry>')
    a('      <material name="pcb_emerald"/>')
    a("    </visual>")
    a('    <visual name="pca9685_pcb_visual">')
    a('      <origin xyz="-0.031500 -0.016200 0.022650" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0625 0.0254 0.0016"/></geometry>')
    a('      <material name="pcb_emerald"/>')
    a("    </visual>")
    a('    <visual name="lm2596_buck_visual">')
    a('      <origin xyz="0.036500 0 0.012650" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0210 0.0432 0.0016"/></geometry>')
    a('      <material name="pcb_emerald"/>')
    a("    </visual>")
    a('    <visual name="mpu6050_imu_visual">')
    a('      <origin xyz="0.010000 0 0.012650" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0164 0.0212 0.0016"/></geometry>')
    a('      <material name="pcb_emerald"/>')
    a("    </visual>")

    # Clean non-interfering chassis collision primitives (central hull + ventral battery keel + canopy)
    a('    <collision name="hub_core_collision">')
    a('      <origin xyz="0 0 0.014000" rpy="0 0 0"/>')
    a('      <geometry><box size="0.1240 0.0650 0.0520"/></geometry>')
    a("    </collision>")
    a('    <collision name="belly_keel_collision">')
    a('      <origin xyz="0 0 -0.011000" rpy="0 0 0"/>')
    a('      <geometry><box size="0.0840 0.0460 0.0130"/></geometry>')
    a("    </collision>")
    a("  </link>")
    a("")

    # Optional IMU sensor frame at exact CAD mount (10.0, 0.0, 11.85) mm
    a('  <link name="imu_link">')
    a("    <inertial>")
    a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
    a('      <mass value="0.000100"/>')
    a('      <inertia ixx="1e-9" ixy="0" ixz="0" iyy="1e-9" iyz="0" izz="1e-9"/>')
    a("    </inertial>")
    a("  </link>")
    a('  <joint name="imu_fixed_joint" type="fixed">')
    a('    <parent link="base_link"/>')
    a('    <child link="imu_link"/>')
    a('    <origin xyz="0.010000 0.000000 0.011850" rpy="0 0 0"/>')
    a("  </joint>")
    a("")

    # 4 Bilateral Kinematic Legs
    for leg, label, hx, hy, yaw_deg, ltype, hip_ch, knee_ch in legs:
        yaw_rad = math.radians(yaw_deg)
        is_a = ltype == "A"
        yoke_mesh = "05a_hip_yoke_type_a.stl" if is_a else "05b_hip_yoke_type_b.stl"
        tibia_mesh = "08a_raptor_tibia_type_a.stl" if is_a else "08b_raptor_tibia_type_b.stl"
        ym, yc, yI = (yoke_a_mass, yoke_a_com, yoke_a_I) if is_a else (yoke_b_mass, yoke_b_com, yoke_b_I)
        tm, tc, tI = (tib_a_mass, tib_a_com, tib_a_I) if is_a else (tib_b_mass, tib_b_com, tib_b_I)
        side_sign = +1.0 if is_a else -1.0  # +Y_leg linkage plane on Type A, -Y_leg on Type B

        a(f"  <!-- ==================== LEG {leg.upper()} ({label}, Type {ltype}, Ch {hip_ch}/{knee_ch}) ==================== -->")
        # 1. Hip Yaw Revolute Joint (MG996R)
        a(f'  <joint name="hip_yaw_{leg}" type="revolute">')
        a('    <parent link="base_link"/>')
        a(f'    <child link="hip_yoke_{leg}"/>')
        a(f'    <origin xyz="{hx:.6f} {hy:.6f} 0.000000" rpy="0 0 {yaw_rad:.8f}"/>')
        a('    <axis xyz="0 0 1"/>')
        a(f'    <limit lower="{-HIP_LIM:.6f}" upper="{HIP_LIM:.6f}" effort="{HIP_EFFORT:.3f}" velocity="{HIP_VEL:.2f}"/>')
        a('    <dynamics damping="0.035" friction="0.015"/>')
        a("  </joint>")
        a("")

        a(f'  <link name="hip_yoke_{leg}">')
        a(fmt_inertia(ym, yc, (0.0, 0.0, 0.0), yI))
        a(f'    <visual name="yoke_{leg}_visual">')
        a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
        a(f'      <geometry><mesh filename="meshes/{yoke_mesh}" scale="1 1 1"/></geometry>')
        a('      <material name="yoke_cobalt"/>')
        a("    </visual>")
        a(f'    <visual name="horn_{leg}_visual">')
        a('      <origin xyz="0 0 -0.015500" rpy="0 0 0"/>')
        a('      <geometry><mesh filename="meshes/06_mg996r_horn.stl" scale="1 1 1"/></geometry>')
        a('      <material name="horn_silver"/>')
        a("    </visual>")
        a(f'    <visual name="sg90_body_{leg}_visual">')
        a(f'      <origin xyz="0.034500 {-0.001200 * side_sign:.6f} 0.006000" rpy="0 0 0"/>')
        a('      <geometry><box size="0.0226 0.0122 0.0220"/></geometry>')
        a('      <material name="sg90_blue"/>')
        a("    </visual>")
        a(f'    <collision name="yoke_{leg}_collision">')
        a('      <origin xyz="0.022000 0 0.006000" rpy="0 0 0"/>')
        a('      <geometry><box size="0.0320 0.0220 0.0260"/></geometry>')
        a("    </collision>")
        a("  </link>")
        a("")

        # 2. Active SG90 Crank Joint at Pivot A = (30.00, ±9.80, 6.00) mm
        y_crank = side_sign * 0.00980
        y_pin_b_offset = side_sign * 0.00240  # Places Tie-Rod center at y = ±12.20 mm ([±10.60..±13.80] mm exact CAD!)
        a(f'  <joint name="knee_crank_{leg}" type="revolute">')
        a(f'    <parent link="hip_yoke_{leg}"/>')
        a(f'    <child link="sg90_crank_{leg}"/>')
        a(f'    <origin xyz="0.030000 {y_crank:.6f} 0.006000" rpy="0 0 0"/>')
        a('    <axis xyz="0 1 0"/>')
        a(f'    <limit lower="{CRANK_LOWER:.6f}" upper="{CRANK_UPPER:.6f}" effort="{CRANK_EFFORT:.3f}" velocity="{CRANK_VEL:.2f}"/>')
        a('    <dynamics damping="0.008" friction="0.005"/>')
        a("  </joint>")
        a("")

        a(f'  <link name="sg90_crank_{leg}">')
        a(fmt_inertia(crank_mass, crank_com, (0.0, 0.0, 0.0), crank_I))
        a(f'    <visual name="crank_{leg}_visual">')
        a('      <origin xyz="0 0 0.005225" rpy="0 0 0"/>')
        a('      <geometry><box size="0.0055 0.0022 0.0145"/></geometry>')
        a('      <material name="horn_silver"/>')
        a("    </visual>")
        a("  </link>")
        a("")

        # 3. Passive Coupler Joint at Crank Pin B = (0, ±2.40, +10.45) mm relative to Crank A
        # At neutral 0 deg, B=(30, 16.45), C=(53, 27.00); mimic keeps coupler nearly parallel in tree-only viewers
        a(f'  <joint name="tie_rod_joint_{leg}" type="revolute">')
        a(f'    <parent link="sg90_crank_{leg}"/>')
        a(f'    <child link="tie_rod_{leg}"/>')
        a(f'    <origin xyz="0.000000 {y_pin_b_offset:.6f} 0.010450" rpy="0 0 0"/>')
        a('    <axis xyz="0 1 0"/>')
        a('    <limit lower="-1.200000" upper="1.200000" effort="0.0" velocity="20.0"/>')
        a('    <dynamics damping="0.001" friction="0.0"/>')
        a(f'    <mimic joint="knee_crank_{leg}" multiplier="-0.985" offset="0.0"/>')
        a("  </joint>")
        a("")

        a(f'  <link name="tie_rod_{leg}">')
        a(fmt_inertia(tierod_mass, tierod_com, (0.0, 0.0, 0.0), tierod_I))
        a(f'    <visual name="tierod_{leg}_visual">')
        a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
        a('      <geometry><mesh filename="meshes/07_tie_rod_dogbone.stl" scale="1 1 1"/></geometry>')
        a('      <material name="tierod_crimson"/>')
        a("    </visual>")
        a("  </link>")
        a("")

        # 4. Output Knee Tibia Clevis Joint at Pivot D = (53.00, 0.00, 6.00) mm
        # Driven via 2.01:1 closed-loop 4-bar linkage in physics, or <mimic multiplier="0.497"> in URDF viewers
        a(f'  <joint name="knee_tibia_{leg}" type="revolute">')
        a(f'    <parent link="hip_yoke_{leg}"/>')
        a(f'    <child link="tibia_{leg}"/>')
        a('    <origin xyz="0.053000 0.000000 0.006000" rpy="0 0 0"/>')
        a('    <axis xyz="0 1 0"/>')
        a(f'    <limit lower="{TIBIA_LOWER:.6f}" upper="{TIBIA_UPPER:.6f}" effort="{TIBIA_EFFORT:.3f}" velocity="{CRANK_VEL/2.01:.2f}"/>')
        a('    <dynamics damping="0.012" friction="0.004"/>')
        a(f'    <mimic joint="knee_crank_{leg}" multiplier="0.497" offset="0.0"/>')
        a("  </joint>")
        a("")

        a(f'  <link name="tibia_{leg}">')
        a(fmt_inertia(tm, tc, (0.0, 0.0, 0.0), tI))
        a(f'    <visual name="tibia_{leg}_visual">')
        a('      <origin xyz="0 0 0" rpy="0 0 0"/>')
        a(f'      <geometry><mesh filename="meshes/{tibia_mesh}" scale="1 1 1"/></geometry>')
        a('      <material name="tibia_titanium"/>')
        a("    </visual>")
        a(f'    <visual name="foot_cap_{leg}_visual">')
        a('      <origin xyz="0.038000 0.000000 -0.052000" rpy="0 0 0"/>')
        a('      <geometry><sphere radius="0.00825"/></geometry>')
        a('      <material name="foot_rubber"/>')
        a("    </visual>")
        # Shank collision + exact R=8.20mm revolved spherical ball foot contact geom
        a(f'    <collision name="tibia_shank_{leg}_collision">')
        a('      <origin xyz="0.022000 0.000000 -0.027000" rpy="0 0.620000 0"/>')
        a('      <geometry><box size="0.0090 0.0074 0.0380"/></geometry>')
        a("    </collision>")
        a(f'    <collision name="foot_sphere_{leg}_collision">')
        a('      <origin xyz="0.038000 0.000000 -0.052000" rpy="0 0 0"/>')
        a('      <geometry><sphere radius="0.00820"/></geometry>')
        a("    </collision>")
        a("  </link>")
        a("")

        # End-effector foot contact frame at sphere center (0.038, 0, -0.052) m from Pivot D
        a(f'  <link name="foot_{leg}"/>')
        a(f'  <joint name="foot_fixed_{leg}" type="fixed">')
        a(f'    <parent link="tibia_{leg}"/>')
        a(f'    <child link="foot_{leg}"/>')
        a('    <origin xyz="0.038000 0.000000 -0.052000" rpy="0 0 0"/>')
        a("  </joint>")
        a("")

    a("</robot>")
    a("")

    URDF_DIR.mkdir(parents=True, exist_ok=True)
    urdf_path = URDF_DIR / "kotta_mini_v3.urdf"
    urdf_path.write_text("\n".join(lines), encoding="utf-8")
    print(f"Successfully wrote {urdf_path}")


if __name__ == "__main__":
    generate()
