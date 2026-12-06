# -*- coding: utf-8 -*-
"""
KOTTA_Mini_Generator.py — Native Autodesk Fusion 360 Parametric Script
======================================================================
Builds the complete 3D-printable KOTTA-mini 8-DOF Quadruped inside Fusion 360:
  - Registers live User Parameters (Modify -> Change Parameters) from cad/parameters.json
  - 01_MainHub_CompactBox (truss-lightened box, 4x MG996R pockets, belly battery bay,
    optional CoG IMU bosses, buck + ESP32 + 12-ch servo controller trays)
  - 02_TopCover_RPi3Ready (ventilated truss lid + 58x49mm M2.5 Raspberry Pi 3 bosses)
  - 03_FrontNose_Plate (removable nose plate, camera-ready)
  - 04_Hip_C_Bracket (x4 at +/-45, +/-135 deg, SG90 pocket + coaxial boss + O-ring hook)
  - 05_Knee_Crank_11mm, 06_Parallel_TieRod_26mm, 07_Tibia_Foot (2:1 4-bar knee linkage)
  - 99_Reference_Hardware (semi-transparent MG996R, SG90, ESP32, 12-Ch, Buck, Battery, IMU)
  - Live As-Built Revolute Joints on all 4 Hip axes

NOTE: Fusion 360 internal API length unit is CENTIMETERS (1 mm = 0.1 cm).
"""

import json
import math
import os
import traceback

import adsk.core
import adsk.fusion


def cm(mm_val: float) -> float:
    """Convert millimeters to Fusion 360 internal centimeters."""
    return float(mm_val) * 0.1


def load_parameters() -> dict:
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.normpath(os.path.join(here, "..", "..", "parameters.json")),
        os.path.normpath(os.path.join(here, "..", "parameters.json")),
    ]
    for path in candidates:
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
    raise FileNotFoundError("Could not locate cad/parameters.json relative to script.")


def register_user_parameters(design: adsk.fusion.Design, cfg: dict):
    up = design.userParameters
    flat_params = [
        ("print_clearance", cfg["manufacturing"]["print_clearance_mm"], "Per-side 3D print pocket clearance"),
        ("wall_thickness", cfg["manufacturing"]["wall_thickness_mm"], "Structural wall thickness"),
        ("hub_length", cfg["hub"]["outer_length_mm"], "Main Hub outer X length"),
        ("hub_width", cfg["hub"]["outer_width_mm"], "Main Hub outer Y width"),
        ("hub_height", cfg["hub"]["box_height_mm"], "Main Hub box height"),
        ("belly_bay_l", cfg["hub"]["belly_bay_length_mm"], "Battery holder bay length"),
        ("belly_bay_w", cfg["hub"]["belly_bay_width_mm"], "Battery holder bay width"),
        ("mg996r_l", cfg["mg996r"]["body_length_mm"], "MG996R casing length"),
        ("mg996r_w", cfg["mg996r"]["body_width_mm"], "MG996R casing width"),
        ("sg90_l", cfg["sg90"]["body_length_mm"], "SG90 casing length"),
        ("sg90_w", cfg["sg90"]["body_width_mm"], "SG90 casing width"),
        ("crank_L1", cfg["leg_4bar"]["crank_L1_mm"], "SG90 input crank radius (11mm for 2:1 gain)"),
        ("rocker_L3", cfg["leg_4bar"]["rocker_L3_mm"], "Tibia rocker arm radius (22mm for 2:1 gain)"),
        ("tibia_len", cfg["leg_4bar"]["tibia_length_mm"], "Lower leg compression length"),
        ("rpi3_hole_l", cfg["electronics"]["rpi3_hole_l_mm"], "Raspberry Pi 3 M2.5 hole length"),
        ("rpi3_hole_w", cfg["electronics"]["rpi3_hole_w_mm"], "Raspberry Pi 3 M2.5 hole width"),
    ]
    for name, val, comment in flat_params:
        existing = up.itemByName(name)
        expr = f"{val} mm"
        if existing:
            existing.expression = expr
        else:
            up.add(name, adsk.core.ValueInput.createByString(expr), "mm", comment)


def add_box_sketch_extrude(
    comp: adsk.fusion.Component,
    plane,
    cx_mm: float,
    cy_mm: float,
    lx_mm: float,
    ly_mm: float,
    z_start_mm: float,
    dz_mm: float,
    operation: int,
    body_name: str = None,
):
    sketches = comp.sketches
    sk = sketches.add(plane)
    lines = sk.sketchCurves.sketchLines
    p1 = adsk.core.Point3D.create(cm(cx_mm - lx_mm / 2.0), cm(cy_mm - ly_mm / 2.0), 0)
    p2 = adsk.core.Point3D.create(cm(cx_mm + lx_mm / 2.0), cm(cy_mm + ly_mm / 2.0), 0)
    lines.addTwoPointRectangle(p1, p2)
    prof = sk.profiles.item(0)

    extrudes = comp.features.extrudeFeatures
    ext_in = extrudes.createInput(prof, operation)
    if abs(z_start_mm) > 1e-6:
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(cm(z_start_mm))
        )
    ext_in.setOneSideExtent(
        adsk.fusion.DistanceExtentDefinition.create(
            adsk.core.ValueInput.createByReal(cm(dz_mm))
        ),
        adsk.fusion.ExtentDirections.PositiveExtentDirection,
    )
    feat = extrudes.add(ext_in)
    if body_name and feat.bodies.count > 0:
        feat.bodies.item(0).name = body_name
    return feat


def add_cylinder_extrude(
    comp: adsk.fusion.Component,
    plane,
    cx_mm: float,
    cy_mm: float,
    radius_mm: float,
    z_start_mm: float,
    dz_mm: float,
    operation: int,
    body_name: str = None,
):
    sk = comp.sketches.add(plane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(cm(cx_mm), cm(cy_mm), 0), cm(radius_mm)
    )
    prof = sk.profiles.item(0)
    extrudes = comp.features.extrudeFeatures
    ext_in = extrudes.createInput(prof, operation)
    if abs(z_start_mm) > 1e-6:
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(cm(z_start_mm))
        )
    ext_in.setOneSideExtent(
        adsk.fusion.DistanceExtentDefinition.create(
            adsk.core.ValueInput.createByReal(cm(dz_mm))
        ),
        adsk.fusion.ExtentDirections.PositiveExtentDirection,
    )
    feat = extrudes.add(ext_in)
    if body_name and feat.bodies.count > 0:
        feat.bodies.item(0).name = body_name
    return feat


def build_main_hub(root: adsk.fusion.Component, cfg: dict) -> adsk.fusion.Occurrence:
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "01_MainHub_CompactBox"
    xy = comp.xYConstructionPlane
    xz = comp.xZConstructionPlane
    yz = comp.yZConstructionPlane

    clr = cfg["manufacturing"]["print_clearance_mm"]
    wall = cfg["manufacturing"]["wall_thickness_mm"]
    floor_t = cfg["manufacturing"]["floor_thickness_mm"]
    L = cfg["hub"]["outer_length_mm"]
    W = cfg["hub"]["outer_width_mm"]
    H = cfg["hub"]["box_height_mm"]
    z_bot = -H / 2.0

    JoinOp = adsk.fusion.FeatureOperations.JoinFeatureOperation
    CutOp = adsk.fusion.FeatureOperations.CutFeatureOperation
    NewOp = adsk.fusion.FeatureOperations.NewBodyFeatureOperation

    # 1. Outer structural shell block
    add_box_sketch_extrude(comp, xy, 0, 0, L, W, z_bot, H, NewOp, "MainHub_Body")

    # 2. Hollow central electronics + battery corridor (52 x 126 mm)
    chan_w = cfg["hub"]["center_channel_width_mm"]
    add_box_sketch_extrude(
        comp, xy, 0, 0, L - 2 * wall, chan_w, z_bot + floor_t, H - floor_t + 1.0, CutOp
    )

    # 3. Belly battery swap cutout + strap slots (bottom access for 2x18650 holder)
    b_l = cfg["hub"]["belly_bay_length_mm"]
    b_w = cfg["hub"]["belly_bay_width_mm"]
    add_box_sketch_extrude(comp, xy, 0, 0, b_l - 12.0, b_w - 8.0, z_bot - 1.0, floor_t + 2.0, CutOp)
    for sx in (-22.0, 22.0):
        for sy in (-b_w / 2.0 - 2.5, b_w / 2.0 + 2.5):
            add_box_sketch_extrude(comp, xy, sx, sy, 14.0, 3.0, z_bot - 1.0, floor_t + 2.0, CutOp)

    # 4. Mid-spine bridge shelf (z = +1.5mm) for Optional CoG IMU + Buck Converter
    add_box_sketch_extrude(comp, xy, 0, 0, 74.0, chan_w + 2.0, 0.0, 2.8, JoinOp)
    # Optional IMU M2.5 mounting bosses right at (0, 0) CoG
    imu_pitch = cfg["electronics"]["imu_hole_pitch_mm"]
    for iy in (-imu_pitch / 2.0, imu_pitch / 2.0):
        add_cylinder_extrude(comp, xy, 0.0, iy, 2.8, 2.8, 3.5, JoinOp)
        add_cylinder_extrude(comp, xy, 0.0, iy, 1.15, 0.0, 7.0, CutOp)

    # 5. Four corner MG996R hip pockets + flange seats + M3 holes + bottom double-shear pin
    hx = cfg["hub"]["hip_body_center_x_mm"]
    hy = cfg["hub"]["hip_body_center_y_mm"]
    sx_pos = cfg["hub"]["hip_spline_x_mm"]
    sy_pos = cfg["hub"]["hip_spline_y_mm"]
    mg_l = cfg["mg996r"]["body_length_mm"] + 2 * clr
    mg_w = cfg["mg996r"]["body_width_mm"] + 2 * clr
    fl_span = cfg["mg996r"]["flange_span_mm"] + 2 * clr
    hole_lp = cfg["mg996r"]["mount_hole_length_pitch_mm"]
    hole_wp = cfg["mg996r"]["mount_hole_width_pitch_mm"]

    for sign_x in (1.0, -1.0):
        for sign_y in (1.0, -1.0):
            cx = sign_x * hx
            cy = sign_y * hy
            # Main MG996R body cavity
            add_box_sketch_extrude(comp, xy, cx, cy, mg_l, mg_w, z_bot + 4.0, H, CutOp)
            # Upper flange recess
            add_box_sketch_extrude(comp, xy, cx, cy, fl_span, mg_w, z_bot + 4.0 + 26.5, H, CutOp)
            # Corner C-bracket swing clearance Relief
            add_cylinder_extrude(comp, xy, sign_x * sx_pos, sign_y * sy_pos, 18.0, H / 2.0 - 9.0, 12.0, CutOp)
            # 4x M3 mounting screw holes
            for dx in (-hole_lp / 2.0, hole_lp / 2.0):
                for dy in (-hole_wp / 2.0, hole_wp / 2.0):
                    add_cylinder_extrude(comp, xy, cx + dx, cy + dy, 1.6, z_bot + 16.0, 20.0, CutOp)
            # Bottom coaxial M3 double-shear idler hole aligned to MG996R spline
            add_cylinder_extrude(comp, xy, sign_x * sx_pos, sign_y * sy_pos, 1.6, z_bot - 1.0, 8.0, CutOp)
            # Wire pass-through slot into center spine
            add_box_sketch_extrude(comp, xy, cx, sign_y * (chan_w / 2.0), 12.0, 14.0, z_bot + 8.0, 18.0, CutOp)

    # 6. Upper electronics rails (z = +13mm) for ESP32 & universal 12-Ch Servo Controller
    for rail_y in (-chan_w / 2.0 + 2.5, chan_w / 2.0 - 2.5):
        add_box_sketch_extrude(comp, xy, 0.0, rail_y, L - 2 * wall - 16.0, 5.0, 12.5, 3.0, JoinOp)

    # 7. Truss lightening cutouts on side walls & rear USB/Switch ports
    for tx in (-34.0, 0.0, 34.0):
        add_cylinder_extrude(comp, xz, tx, 0.0, 7.5, -W / 2.0 - 2.0, W + 4.0, CutOp)
    # Rear power switch (15x10mm) & ESP32 USB port (12x8mm) cutouts
    add_box_sketch_extrude(comp, yz, 0.0, 16.0, 12.0, 8.0, -L / 2.0 - 2.0, wall + 4.0, CutOp)
    add_box_sketch_extrude(comp, yz, 16.0, -6.0, 10.5, 15.2, -L / 2.0 - 2.0, wall + 4.0, CutOp)
    # Front removable nose plate cutout + M3 mount holes
    add_box_sketch_extrude(comp, yz, 0.0, 4.0, 32.0, 22.0, L / 2.0 - wall - 1.0, wall + 3.0, CutOp)
    for ny in (-20.0, 20.0):
        add_cylinder_extrude(comp, yz, ny, 4.0, 1.5, L / 2.0 - wall - 2.0, wall + 4.0, CutOp)

    # 8. Top lid corner M3 mounting bosses inside center corridor
    for lx in (-L / 2.0 + 8.0, L / 2.0 - 8.0):
        for ly in (-chan_w / 2.0 + 4.0, chan_w / 2.0 - 4.0):
            add_cylinder_extrude(comp, xy, lx, ly, 4.0, H / 2.0 - 12.0, 12.0, JoinOp)
            add_cylinder_extrude(comp, xy, lx, ly, 1.5, H / 2.0 - 13.0, 14.0, CutOp)

    return occ


def build_top_cover(root: adsk.fusion.Component, cfg: dict) -> adsk.fusion.Occurrence:
    mat = adsk.core.Matrix3D.create()
    H = cfg["hub"]["box_height_mm"]
    mat.translation = adsk.core.Vector3D.create(0, 0, cm(H / 2.0 + 0.2))
    occ = root.occurrences.addNewComponent(mat)
    comp = occ.component
    comp.name = "02_TopCover_RPi3Ready"
    xy = comp.xYConstructionPlane

    L = cfg["hub"]["outer_length_mm"] - 16.0
    W = cfg["hub"]["center_channel_width_mm"] + 8.0
    lid_t = cfg["hub"]["lid_thickness_mm"]

    NewOp = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    JoinOp = adsk.fusion.FeatureOperations.JoinFeatureOperation
    CutOp = adsk.fusion.FeatureOperations.CutFeatureOperation

    add_box_sketch_extrude(comp, xy, 0, 0, L, W, 0, lid_t, NewOp, "TopCover_Body")

    # Stage 2 Raspberry Pi 3 M2.5 mounting outriggers & standoffs (58.0 x 49.0 mm)
    rpi_l = cfg["electronics"]["rpi3_hole_l_mm"]
    rpi_w = cfg["electronics"]["rpi3_hole_w_mm"]
    for rx in (-rpi_l / 2.0, rpi_l / 2.0):
        add_box_sketch_extrude(comp, xy, rx, 0, 10.0, rpi_w + 9.0, 0, lid_t, JoinOp)
        for ry in (-rpi_w / 2.0, rpi_w / 2.0):
            add_cylinder_extrude(comp, xy, rx, ry, 3.6, lid_t, 5.0, JoinOp)
            add_cylinder_extrude(comp, xy, rx, ry, 1.25, -0.5, lid_t + 6.5, CutOp)

    # Central UART cable slot & weight-saving truss ventilation slots
    add_box_sketch_extrude(comp, xy, 0, 0, 20.0, 10.0, -0.5, lid_t + 1.0, CutOp)
    for vx in (-38.0, -18.0, 18.0, 38.0):
        add_box_sketch_extrude(comp, xy, vx, 0, 10.0, W - 16.0, -0.5, lid_t + 1.0, CutOp)

    return occ


def build_front_nose(root: adsk.fusion.Component, cfg: dict) -> adsk.fusion.Occurrence:
    mat = adsk.core.Matrix3D.create()
    L = cfg["hub"]["outer_length_mm"]
    mat.translation = adsk.core.Vector3D.create(cm(L / 2.0 + 0.2), 0, cm(4.0))
    occ = root.occurrences.addNewComponent(mat)
    comp = occ.component
    comp.name = "03_FrontNose_Plate"
    yz = comp.yZConstructionPlane

    NewOp = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    CutOp = adsk.fusion.FeatureOperations.CutFeatureOperation

    add_box_sketch_extrude(comp, yz, 0, 0, 48.0, 26.0, 0, 2.8, NewOp, "FrontNose_Blank")
    for ny in (-20.0, 20.0):
        add_cylinder_extrude(comp, yz, ny, 0, 1.65, -0.5, 4.0, CutOp)
    # Pre-spotted M2 camera module upgrade pilot dimples (21 x 12.5 mm Pi Cam pattern)
    for cy in (-10.5, 10.5):
        for cz in (-6.25, 6.25):
            add_cylinder_extrude(comp, yz, cy, cz, 1.05, -0.5, 1.4, CutOp)
    return occ


def build_leg_subassembly(
    root: adsk.fusion.Component,
    cfg: dict,
    leg_name: str,
    hip_x_mm: float,
    hip_y_mm: float,
    yaw_deg: float,
):
    yaw_rad = math.radians(yaw_deg)
    mat = adsk.core.Matrix3D.create()
    mat.setToRotation(yaw_rad, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    mat.translation = adsk.core.Vector3D.create(cm(hip_x_mm), cm(hip_y_mm), 0)

    leg_occ = root.occurrences.addNewComponent(mat)
    leg_comp = leg_occ.component
    leg_comp.name = leg_name

    xy = leg_comp.xYConstructionPlane
    xz = leg_comp.xZConstructionPlane
    clr = cfg["manufacturing"]["print_clearance_mm"]
    H = cfg["hub"]["box_height_mm"]

    NewOp = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    JoinOp = adsk.fusion.FeatureOperations.JoinFeatureOperation
    CutOp = adsk.fusion.FeatureOperations.CutFeatureOperation

    # --- A. 04_Hip_C_Bracket (Connects MG996R top spline + bottom M3 pin to SG90 + Pivot D) ---
    sg_x = cfg["leg_4bar"]["hip_to_sg90_offset_mm"]
    L0 = cfg["leg_4bar"]["ground_link_L0_mm"]
    piv_d_x = sg_x + L0

    # Top & bottom C-bracket arms spanning Main Hub height
    add_box_sketch_extrude(leg_comp, xy, 12.0, 0, 32.0, 22.0, H / 2.0 + 1.0, 4.0, NewOp, "Hip_C_Bracket")
    add_box_sketch_extrude(leg_comp, xy, 12.0, 0, 32.0, 18.0, -H / 2.0 - 4.5, 3.8, JoinOp)
    # Outer vertical spine + SG90 cradle block
    add_box_sketch_extrude(leg_comp, xy, sg_x + 4.0, 0, 28.0, 19.0, -H / 2.0 - 4.5, H + 9.5, JoinOp)
    # Tibia main pivot D carrier wing + coaxial double-shear ear
    add_box_sketch_extrude(leg_comp, xy, sg_x + L0 / 2.0 + 6.0, 0, L0 + 10.0, 19.0, -8.0, 16.0, JoinOp)
    # Hollow central fork slot for Tibia & Coupler
    add_box_sketch_extrude(leg_comp, xy, piv_d_x, 0, 18.0, 8.5, -9.0, 18.0, CutOp)

    # MG996R 25T horn recess & center screw hole + bottom M3 coaxial hole
    add_cylinder_extrude(leg_comp, xy, 0, 0, 10.4, H / 2.0 + 0.8, 2.0, CutOp)
    add_cylinder_extrude(leg_comp, xy, 0, 0, 1.65, -H / 2.0 - 6.0, H + 14.0, CutOp)

    # Horizontal SG90 pocket (shaft along +Y at x = sg_x, z = 0)
    sg_l = cfg["sg90"]["body_length_mm"] + 2 * clr
    sg_h = cfg["sg90"]["body_width_mm"] + 2 * clr
    add_box_sketch_extrude(leg_comp, xz, sg_x + 5.2, 0, sg_l, sg_h, -10.0, 20.0, CutOp)
    # Pivot D M3 double-shear bore
    add_cylinder_extrude(leg_comp, xz, piv_d_x, 0, 1.6, -12.0, 24.0, CutOp)
    # Upper molded O-ring gravity-assist hook
    add_cylinder_extrude(leg_comp, xy, piv_d_x - 3.0, 0, 2.5, 8.0, 5.0, JoinOp)

    # --- B. 05_Knee_Crank_11mm (11mm pitch SG90 horn crank) ---
    L1 = cfg["leg_4bar"]["crank_L1_mm"]
    add_box_sketch_extrude(leg_comp, xz, sg_x + L1 / 2.0, 0, L1 + 7.0, 7.0, 9.8, 3.0, NewOp, "Knee_Crank_11mm")
    add_cylinder_extrude(leg_comp, xz, sg_x + L1, 0, 1.55, 9.0, 5.0, CutOp)

    # --- C. 06_Parallel_TieRod_26mm (Coupler link B -> C) ---
    L2 = cfg["leg_4bar"]["coupler_L2_mm"]
    add_box_sketch_extrude(
        leg_comp, xz, sg_x + L1 + L2 / 2.0, 0, L2 + 6.0, 6.0, 6.4, 3.0, NewOp, "Parallel_TieRod_26mm"
    )

    # --- D. 07_Tibia_Foot (22mm rocker arm + 54mm compression tibia + dx=10mm foot) ---
    L3 = cfg["leg_4bar"]["rocker_L3_mm"]
    tib_l = cfg["leg_4bar"]["tibia_length_mm"]
    dx = cfg["leg_4bar"]["stance_foot_dx_mm"]
    # Vertical tibia + upper 22mm rocker lever
    add_box_sketch_extrude(leg_comp, xz, piv_d_x + dx / 2.0, -tib_l / 2.0 + 6.0, 12.0, tib_l + L3, -3.5, 7.0, NewOp, "Tibia_Foot")
    # Truss lightening slot in tibia
    add_box_sketch_extrude(leg_comp, xz, piv_d_x + dx / 2.0, -tib_l / 2.0, 4.5, tib_l - 22.0, -4.5, 9.0, CutOp)
    # Hemispherical / rounded cylindrical foot pad
    add_cylinder_extrude(leg_comp, xz, piv_d_x + dx, -tib_l, 7.5, -3.5, 7.0, JoinOp)

    return leg_occ


def build_reference_electronics(root: adsk.fusion.Component, cfg: dict):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "99_Reference_Hardware"
    xy = comp.xYConstructionPlane
    NewOp = adsk.fusion.FeatureOperations.NewBodyFeatureOperation

    H = cfg["hub"]["box_height_mm"]
    z_bot = -H / 2.0
    hx = cfg["hub"]["hip_body_center_x_mm"]
    hy = cfg["hub"]["hip_body_center_y_mm"]

    # 4x MG996R dummy bodies
    for idx, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        add_box_sketch_extrude(
            comp, xy, sx * hx, sy * hy, 40.7, 19.7, z_bot + 4.2, 37.5, NewOp, f"Ref_MG996R_{idx}"
        )

    # Belly 2x18650 Battery Holder
    add_box_sketch_extrude(comp, xy, 0, 0, 77.0, 41.0, z_bot + 3.0, 20.5, NewOp, "Ref_BatteryHolder_2x18650")
    # Optional CoG IMU (MPU6050)
    add_box_sketch_extrude(comp, xy, 0, 0, 21.2, 16.4, 3.0, 3.0, NewOp, "Ref_Optional_IMU_MPU6050")
    # Buck Converter
    add_box_sketch_extrude(comp, xy, -24.0, 0, 43.0, 21.0, 3.0, 11.0, NewOp, "Ref_Buck_5V2")
    # ESP32 & 12-Ch Servo Controller
    add_box_sketch_extrude(comp, xy, -28.0, 0, 51.5, 28.3, 15.8, 8.0, NewOp, "Ref_ESP32_DevKit")
    add_box_sketch_extrude(comp, xy, 28.0, 0, 52.0, 24.0, 15.8, 8.0, NewOp, "Ref_12Ch_Servo_Controller")
    # Stage 2 Raspberry Pi 3 preview above lid
    add_box_sketch_extrude(comp, xy, 0, 0, 85.0, 56.0, H / 2.0 + 9.5, 1.6, NewOp, "Ref_Stage2_RaspberryPi3")

    occ.isLightBulbOn = True


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        cfg = load_parameters()
        register_user_parameters(design, cfg)

        root = design.rootComponent
        hub_occ = build_main_hub(root, cfg)
        build_top_cover(root, cfg)
        build_front_nose(root, cfg)

        sx = cfg["hub"]["hip_spline_x_mm"]
        sy = cfg["hub"]["hip_spline_y_mm"]
        yaw = cfg["hub"]["hip_neutral_yaw_deg"]
        legs = [
            ("Leg0_FL", +sx, +sy, +yaw),
            ("Leg1_FR", +sx, -sy, -yaw),
            ("Leg2_RL", -sx, +sy, 180.0 - yaw),
            ("Leg3_RR", -sx, -sy, -(180.0 - yaw)),
        ]
        joints = root.asBuiltJoints
        for name, lx, ly, lyaw in legs:
            locc = build_leg_subassembly(root, cfg, name, lx, ly, lyaw)
            # Create Revolute Joint around Hip Z-Axis
            geo = adsk.fusion.JointGeometry.createByPoint(
                locc.component.originConstructionPoint.createForAssemblyContext(locc)
            )
            ji = joints.createInput(locc, hub_occ, geo)
            ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
            joints.add(ji)

        build_reference_electronics(root, cfg)
        app.activeViewport.fit()

        if ui:
            ui.messageBox(
                "KOTTA-mini 8-DOF Quadruped generated!\n\n"
                "• Inspect live variables in Modify -> Change Parameters\n"
                "• Toggle '99_Reference_Hardware' to inspect internal fit\n"
                "• Drag any leg to exercise the Hip Revolute Joints",
                "KOTTA-mini Generator",
            )
    except Exception:
        if ui:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
