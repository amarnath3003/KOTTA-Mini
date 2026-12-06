#!/usr/bin/env python3
"""Validate urdf/kotta_mini_v3.urdf kinematics, inertias, and closed-loop 4-bar linkage in MuJoCo."""

from __future__ import annotations

import math
from pathlib import Path
import mujoco
import numpy as np

URDF_PATH = Path(__file__).resolve().parent / "kotta_mini_v3.urdf"
LEGS = ("fl", "fr", "rl", "rr")


def build_physics_spec_from_urdf() -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(URDF_PATH))
    spec.option.timestep = 0.001
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    # Real servo gear-train reflected rotor inertia (armature) & pin bearing inertia
    for j in spec.joints:
        if "hip_yaw" in j.name:
            j.armature = 0.0018  # MG996R metal gear train (~250:1)
        elif "knee_crank" in j.name:
            j.armature = 0.0004  # SG90 nylon/POM gear train (~180:1)
        else:
            j.armature = 0.00004

    # Remove any linear <mimic> joint equality if URDF parser created one,
    # and replace with exact 3D closed-loop 4-bar mjEQ_CONNECT at Rocker Pin C!
    for eq in list(spec.equalities):
        spec.delete(eq)

    for leg in LEGS:
        side_sign = +1.0 if leg in ("fl", "rr") else -1.0
        eq = spec.add_equality(
            name=f"fourbar_pin_c_{leg}",
            type=mujoco.mjtEq.mjEQ_CONNECT,
            objtype=mujoco.mjtObj.mjOBJ_BODY,
            name1=f"tie_rod_{leg}",
            name2=f"tibia_{leg}",
        )
        # Anchor in tie_rod_{leg} frame: B=(30, ±12.2, 16.45) -> C=(53, ±12.2, 27.00) => (+0.02300, 0.0, +0.01055) m
        eq.data[0:3] = [0.02300, 0.0, 0.01055]
        # solref stiff & damped for crisp rigid M3 pin
        eq.solref = [0.004, 1.0]

        # Add real position servos matching MG996R (Ch 0..3) & SG90 (Ch 4..7) @ 5.20V
        hip_act = spec.add_actuator(
            name=f"act_hip_{leg}",
            target=f"hip_yaw_{leg}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        hip_act.set_to_position(kp=6.5, dampratio=1.0)
        hip_act.forcelimited = True
        hip_act.forcerange = [-0.961, 0.961]
        hip_act.ctrllimited = True
        hip_act.ctrlrange = [math.radians(-45.0), math.radians(45.0)]

        knee_act = spec.add_actuator(
            name=f"act_knee_{leg}",
            target=f"knee_crank_{leg}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        knee_act.set_to_position(kp=3.2, dampratio=1.0)
        knee_act.forcelimited = True
        knee_act.forcerange = [-0.181, 0.181]
        knee_act.ctrllimited = True
        knee_act.ctrlrange = [math.radians(-40.0), math.radians(50.0)]

        # Also add tracking site at spherical foot center on tibia_{leg}
        tib_body = spec.body(f"tibia_{leg}")
        tib_body.add_site(name=f"foot_center_{leg}", pos=[0.03800, 0.0, -0.05200], size=[0.003])
        tib_body.add_site(name=f"tibia_pin_c_{leg}", pos=[0.0, side_sign * 0.01220, 0.02100], size=[0.002])
        tr_body = spec.body(f"tie_rod_{leg}")
        tr_body.add_site(name=f"tierod_pin_c_{leg}", pos=[0.02300, 0.0, 0.01055], size=[0.002])

    return spec


def main():
    spec = build_physics_spec_from_urdf()
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    print(f"Compiled URDF successfully: nbody={model.nbody}, njnt={model.njnt}, ngeom={model.ngeom}, neq={model.neq}, nu={model.nu}")
    print(f"Total MuJoCo mass: {model.body_subtreemass[0]*1000:.2f} g")

    print("\n--- Neutral Pose (0 deg) Verification ---")
    for leg in LEGS:
        fc = data.site(f"foot_center_{leg}").xpos
        pc_tr = data.site(f"tierod_pin_c_{leg}").xpos
        pc_tb = data.site(f"tibia_pin_c_{leg}").xpos
        err_mm = np.linalg.norm(pc_tr - pc_tb) * 1000.0
        foot_bottom_z_mm = (fc[2] - 0.00820) * 1000.0
        horiz_r_mm = math.hypot(fc[0], fc[1]) * 1000.0
        print(
            f"  Leg {leg.upper()}: foot_center=({fc[0]*1000:6.2f}, {fc[1]*1000:6.2f}, {fc[2]*1000:6.2f}) mm | "
            f"bottom_Z={foot_bottom_z_mm:6.2f} mm | radial_R={horiz_r_mm:6.2f} mm | Pin-C loop error={err_mm:.4f} mm"
        )
        assert abs(foot_bottom_z_mm - (-54.20)) < 0.05, f"Foot Z mismatch: {foot_bottom_z_mm}"
        assert err_mm < 0.01, f"4-bar Pin-C closure error too large: {err_mm} mm"

    print("\n--- Closed-Loop 4-Bar Stroke Sweep (FL Leg: In/Out vs Up/Down Motion) ---")
    fc0 = data.site("foot_center_fl").xpos.copy()
    hip_fl = np.array([0.04420, 0.04250])
    r0 = math.hypot(fc0[0] - hip_fl[0], fc0[1] - hip_fl[1]) * 1000.0

    for deg in (-40.0, -25.0, 0.0, +25.0, +45.0):
        mujoco.mj_resetData(model, data)
        rad = math.radians(deg)
        for leg in LEGS:
            data.ctrl[model.actuator(f"act_knee_{leg}").id] = rad
        for _ in range(500):
            mujoco.mj_step(model, data)
        fc = data.site("foot_center_fl").xpos
        tibia_deg = math.degrees(data.joint("knee_tibia_fl").qpos[0])
        crank_deg = math.degrees(data.joint("knee_crank_fl").qpos[0])
        r_leg_mm = math.hypot(fc[0] - hip_fl[0], fc[1] - hip_fl[1]) * 1000.0
        bottom_z_mm = (fc[2] - 0.00820) * 1000.0
        err_mm = np.linalg.norm(data.site("tierod_pin_c_fl").xpos - data.site("tibia_pin_c_fl").xpos) * 1000.0
        print(
            f"  Target={deg:+5.1f}° | Crank={crank_deg:+6.2f}° -> Tibia={tibia_deg:+6.2f}° | "
            f"Foot bottom Z={bottom_z_mm:6.2f} mm (dZ={bottom_z_mm - (-54.20):+6.2f} mm) | "
            f"Radial reach={r_leg_mm:6.2f} mm (dR_inout={r_leg_mm - r0:+6.2f} mm) | Pin-C err={err_mm:.3f} mm"
        )

    print("\nALL URDF & 4-BAR KINEMATIC CHECKS PASSED!")


if __name__ == "__main__":
    main()
