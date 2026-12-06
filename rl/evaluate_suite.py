"""Comprehensive Multi-Scenario Benchmark & Diagnostic Plotter for KOTTA-mini V4 RL.

Evaluates Open-Loop Base Gait vs Specialist Policies vs Unified Final Residual PPO
across 8 physical robotics test suites (including 1000 Hz exact studio-parity physics,
slippery PLA mu=0.30, Stage 2 RasPi3 +55g, 8-angle shove recovery, downward-press
suspension spring curves, 4-bar dance choreography, and IMU-unplugged fallback).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

from rl.env import (
    KottaQuadrupedBatchEnv,
    map_residual_action_batch,
    CTRL_MIN_RAD,
    CTRL_MAX_RAD,
    MAX_SERVO_VEL,
    MAX_LIN_VEL_X,
    MAX_LIN_VEL_Y,
    MAX_ANG_VEL_Z,
    NOMINAL_Z_M,
    VIRTUAL_SPRING_K,
    quat_rotate_inverse_batch,
)
from rl.gait_prior import (
    SKILL_OMNI_TROT,
    SKILL_STAND_SPRING,
    SKILL_CRAWL,
    SKILL_DANCE,
    compute_prior_targets_batch,
    compute_step_frequency_batch,
)
from rl.networks import NumpyResidualPolicy


def _step_controlled(
    env: KottaQuadrupedBatchEnv,
    a_obs: np.ndarray,
    policy: NumpyResidualPolicy | None,
    ext_wrench: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Execute one 50 Hz control step without random command/perturbation overrides."""
    env.step_count += 1
    if ext_wrench is not None:
        env.ext_force_target[:] = ext_wrench
    else:
        env.ext_force_target[:] = 0.0
    env.ext_force_cur += 0.45 * (env.ext_force_target - env.ext_force_cur)
    env.xfrc[:, env.base_body_id, :] = env.ext_force_cur

    if policy is None:
        act = np.zeros((env.nsim, 8), dtype=np.float32)
    else:
        act = policy.infer_batch(a_obs)

    freq = compute_step_frequency_batch(env.cmd, env.skill_id)
    env.q_base = compute_prior_targets_batch(env.gait_phase, env.cmd, env.skill_id)
    env.gait_phase = np.mod(env.gait_phase + freq * env.control_dt, 4.0)

    cmd_target = np.clip(
        env.q_base + map_residual_action_batch(act),
        CTRL_MIN_RAD[None, :],
        CTRL_MAX_RAD[None, :],
    )
    alpha = min(1.0, env.sim_dt / 0.010)
    max_d = MAX_SERVO_VEL[None, :] * env.sim_dt
    for _ in range(env.decimation):
        env.smooth_target += alpha * (cmd_target - env.smooth_target)
        env.slew_ctrl += np.clip(env.smooth_target - env.slew_ctrl, -max_d, max_d)
        env.ctrl[:] = env.slew_ctrl
        env.batch.step()

    env.prev2_action[:] = env.prev_action
    env.prev_action[:] = act
    next_obs, _ = env._compute_observations()
    return next_obs, act


def benchmark_policy(
    policy: NumpyResidualPolicy | None,
    sim_dt: float = 0.001,  # Default 1000 Hz exact Studio physics parity!
    imu_enabled: bool = True,
) -> dict[str, Any]:
    """Run all quantitative tests on `policy` (`None` = Open-Loop Base Gait)."""
    results: dict[str, Any] = {}

    # -------------------------------------------------------------------------
    # 1. Drone-Joystick Omni Tracking Matrix (Fwd, Rev, Crab L/R, Spin CCW/CW, Diag)
    # -------------------------------------------------------------------------
    cmds_test = np.array(
        [
            [+0.90,  0.00,  0.00,  0.00],  # Fast Fwd
            [-0.85,  0.00,  0.00,  0.00],  # Fast Rev
            [ 0.00, +0.90,  0.00,  0.00],  # Crab Left
            [ 0.00, -0.90,  0.00,  0.00],  # Crab Right
            [ 0.00,  0.00, +0.90,  0.00],  # Spin CCW
            [ 0.00,  0.00, -0.90,  0.00],  # Spin CW
            [+0.75, +0.55, +0.45,  0.00],  # 4D Omni Curve
            [ 0.00,  0.00,  0.00,  0.00],  # Zero-drift Stop
        ],
        dtype=np.float64,
    )
    env = KottaQuadrupedBatchEnv(nsim=8, regime="walk_omni", sim_dt=sim_dt, enable_domain_rand=False, seed=11)
    a_obs, _ = env.reset()
    env.qpos[:, 0:2] = 0.0
    env.qpos[:, 3:7] = [1.0, 0.0, 0.0, 0.0]
    env.gait_phase[:] = 0.0
    env.skill_id[:] = SKILL_OMNI_TROT
    env.cmd[:] = cmds_test
    env.imu_present_mask[:] = 1.0 if imu_enabled else 0.0
    a_obs, _ = env._compute_observations()

    vel_errs, wz_errs, tilts, sg_peaks = [], [], [], []
    for st in range(200):  # 4.0 seconds
        a_obs, _ = _step_controlled(env, a_obs, policy)
        if st >= 35:  # After 0.7s acceleration transient
            quat = env.qpos[:, 3:7]
            lv = quat_rotate_inverse_batch(quat, env.qvel[:, 0:3])
            av = env.qvel[:, 3:6]
            pg = quat_rotate_inverse_batch(quat, np.broadcast_to([[0.0, 0.0, -1.0]], (8, 3)))
            tvx = cmds_test[:, 0] * MAX_LIN_VEL_X
            tvy = cmds_test[:, 1] * MAX_LIN_VEL_Y
            twz = cmds_test[:, 2] * MAX_ANG_VEL_Z
            vel_errs.append(np.sqrt((lv[:, 0] - tvx) ** 2 + (lv[:, 1] - tvy) ** 2) * 1000.0)
            wz_errs.append(np.abs(av[:, 2] - twz))
            tilts.append(np.degrees(np.arcsin(np.clip(np.linalg.norm(pg[:, 0:2], axis=1), 0.0, 1.0))))
            sg_peaks.append(np.max(np.abs(env.act_force[:, 4:8]), axis=1) / 0.181 * 100.0)

    vel_err_arr = np.array(vel_errs)
    results["omni_tracking"] = {
        "vel_rmse_mms": round(float(np.mean(vel_err_arr)), 2),
        "fwd_speed_mms": round(float(env.qpos[0, 0] / 4.0 * 1000.0), 1),
        "crab_left_speed_mms": round(float(env.qpos[2, 1] / 4.0 * 1000.0), 1),
        "crab_cross_drift_x_mm": round(float(abs(env.qpos[2, 0]) * 1000.0), 1),
        "wz_mae_rads": round(float(np.mean(wz_errs)), 3),
        "mean_tilt_deg": round(float(np.mean(tilts)), 2),
        "mean_sg90_pct": round(float(np.mean(sg_peaks)), 1),
    }

    # -------------------------------------------------------------------------
    # 2. Slippery Bare-PLA Floor (mu = 0.30) + Stage 2 RasPi3 (+55g) Robustness
    # -------------------------------------------------------------------------
    env_pla = KottaQuadrupedBatchEnv(nsim=4, regime="walk_omni", sim_dt=sim_dt, enable_domain_rand=False, seed=22)
    gf = env_pla.batch.expand("geom_friction")
    gf[:, env_pla.floor_geom_id, 0] = 0.32
    for fgid in env_pla.foot_geom_ids:
        gf[:, fgid, 0] = 0.32
    bm = env_pla.batch.expand("body_mass")
    bm[:, env_pla.base_body_id] = env_pla.default_base_mass + 0.055  # +55g RasPi 3!
    env_pla.batch.set_const()

    a_obs, _ = env_pla.reset()
    env_pla.skill_id[:] = SKILL_OMNI_TROT
    env_pla.cmd[:] = [[0.85, 0.0, 0.0, 0.0], [0.0, 0.85, 0.0, 0.0], [0.0, 0.0, 0.85, 0.0], [0.7, 0.4, 0.4, 0.0]]
    env_pla.imu_present_mask[:] = 1.0 if imu_enabled else 0.0
    a_obs, _ = env_pla._compute_observations()
    pla_errs = []
    for st in range(175):
        a_obs, _ = _step_controlled(env_pla, a_obs, policy)
        if st >= 35:
            quat = env_pla.qpos[:, 3:7]
            lv = quat_rotate_inverse_batch(quat, env_pla.qvel[:, 0:3])
            tvx = env_pla.cmd[:, 0] * MAX_LIN_VEL_X
            tvy = env_pla.cmd[:, 1] * MAX_LIN_VEL_Y
            pla_errs.append(np.sqrt((lv[:, 0] - tvx) ** 2 + (lv[:, 1] - tvy) ** 2) * 1000.0)
    results["slippery_pla_rpi3"] = {
        "vel_rmse_mms": round(float(np.mean(pla_errs)), 2),
        "fwd_pla_mms": round(float(env_pla.qpos[0, 0] / 3.5 * 1000.0), 1),
    }

    # -------------------------------------------------------------------------
    # 3. 8-Direction Heavy Push & Carapace Tipping Recovery (7.2 N impulse)
    # -------------------------------------------------------------------------
    env_push = KottaQuadrupedBatchEnv(nsim=16, regime="push_recovery", sim_dt=sim_dt, enable_domain_rand=False, seed=33)
    a_obs, _ = env_push.reset()
    env_push.skill_id[:8] = SKILL_STAND_SPRING
    env_push.skill_id[8:] = SKILL_OMNI_TROT
    env_push.cmd[:8] = 0.0
    env_push.cmd[8:] = [0.75, 0.0, 0.0, 0.0]
    env_push.imu_present_mask[:] = 1.0 if imu_enabled else 0.0
    a_obs, _ = env_push._compute_observations()

    angles = np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
    angles16 = np.concatenate([angles, angles])
    f_mag = 9.8  # ~1.56x body weight orbital-tipping shove at dorsal carapace (+55mm)!
    shove_wrenches = np.zeros((16, 6), dtype=np.float64)
    shove_wrenches[:, 0] = f_mag * np.cos(angles16)
    shove_wrenches[:, 1] = f_mag * np.sin(angles16)
    shove_wrenches[:, 3] = -0.055 * shove_wrenches[:, 1]
    shove_wrenches[:, 4] = +0.055 * shove_wrenches[:, 0]

    fell = np.zeros(16, dtype=bool)
    peak_tilt = np.zeros(16, dtype=np.float64)
    post_tilt = []
    for st in range(160):
        w = shove_wrenches if (45 <= st < 53) else None  # 0.16s (1.57 Ns) tipping impulse!
        a_obs, _ = _step_controlled(env_push, a_obs, policy, ext_wrench=w)
        quat = env_push.qpos[:, 3:7]
        pg = quat_rotate_inverse_batch(quat, np.broadcast_to([[0.0, 0.0, -1.0]], (16, 3)))
        tilt = np.degrees(np.arcsin(np.clip(np.linalg.norm(pg[:, 0:2], axis=1), 0.0, 1.0)))
        peak_tilt = np.maximum(peak_tilt, tilt)
        fell |= (pg[:, 2] > -0.47) | (env_push.qpos[:, 2] < 0.022)
        if st >= 110:
            post_tilt.append(tilt)

    results["push_recovery_7p2N"] = {
        "survival_pct": round(float(np.mean(~fell) * 100.0), 1),
        "peak_tilt_deg": round(float(np.mean(peak_tilt)), 2),
        "settled_tilt_deg": round(float(np.mean(post_tilt)), 2),
    }

    # -------------------------------------------------------------------------
    # 4. Active Downward-Press Suspension Spring Trajectory (-2.5N, -4.8N, -6.2N)
    # -------------------------------------------------------------------------
    env_sp = KottaQuadrupedBatchEnv(nsim=3, regime="spring_compliance", sim_dt=sim_dt, enable_domain_rand=False, seed=44)
    a_obs, _ = env_sp.reset()
    env_sp.skill_id[:] = SKILL_STAND_SPRING
    env_sp.cmd[:] = 0.0
    env_sp.imu_present_mask[:] = 1.0 if imu_enabled else 0.0
    a_obs, _ = env_sp._compute_observations()

    press_forces = np.array([-2.5, -4.8, -6.2], dtype=np.float64)
    press_wrench = np.zeros((3, 6), dtype=np.float64)
    press_wrench[:, 2] = press_forces
    press_wrench[:, 3] = 0.015 * press_forces  # Off-center press!
    press_wrench[:, 4] = -0.015 * press_forces

    t_trace, z_trace, fz_trace, oring_trace = [], [], [], []
    for st in range(170):  # 3.4s
        t_s = st * 0.020
        w = press_wrench if (0.80 <= t_s < 2.10) else None
        a_obs, _ = _step_controlled(env_sp, a_obs, policy, ext_wrench=w)
        t_trace.append(t_s)
        z_trace.append((env_sp.qpos[:, 2] * 1000.0).tolist())
        fz_trace.append((-env_sp.ext_force_cur[:, 2]).tolist())
        oring_trace.append((np.mean(env_sp.ten_length, axis=1) * 1000.0).tolist())

    z_arr = np.array(z_trace)  # (170, 3)
    z_idle = np.mean(z_arr[20:38], axis=0)
    z_hold = np.mean(z_arr[68:102], axis=0)
    z_reb = np.mean(z_arr[135:168], axis=0)
    ideal_hold = np.clip(NOMINAL_Z_M - np.abs(press_forces) / VIRTUAL_SPRING_K, 0.0385, 0.0620) * 1000.0

    results["spring_compliance"] = {
        "z_idle_mm": [round(float(x), 2) for x in z_idle],
        "z_pressed_mm_at_2p5_4p8_6p2N": [round(float(x), 2) for x in z_hold],
        "ideal_spring_z_mm": [round(float(x), 2) for x in ideal_hold],
        "compression_mm_at_4p8N": round(float(z_idle[1] - z_hold[1]), 2),
        "spring_tracking_mae_mm": round(float(np.mean(np.abs(z_hold - ideal_hold))), 2),
        "rebound_err_mm": round(float(np.mean(np.abs(z_reb - z_idle))), 2),
        "trace": {
            "t_s": t_trace,
            "z_4p8N_mm": z_arr[:, 1].tolist(),
            "fz_4p8N": [x[1] for x in fz_trace],
            "oring_4p8N_mm": [x[1] for x in oring_trace],
        },
    }

    # -------------------------------------------------------------------------
    # 5. Expressive 4-Bar Dance & 4-Beat Crawl Verification
    # -------------------------------------------------------------------------
    env_dc = KottaQuadrupedBatchEnv(nsim=2, regime="dance_agile", sim_dt=sim_dt, enable_domain_rand=False, seed=55)
    a_obs, _ = env_dc.reset()
    env_dc.qpos[:, 0:2] = 0.0
    env_dc.qpos[:, 3:7] = [1.0, 0.0, 0.0, 0.0]
    env_dc.gait_phase[:] = 0.0
    env_dc.skill_id[:] = [SKILL_DANCE, SKILL_CRAWL]
    env_dc.cmd[:] = [[0.6, 0.0, 0.0, 0.2], [0.9, 0.0, 0.0, 0.0]]
    env_dc.imu_present_mask[:] = 1.0 if imu_enabled else 0.0
    a_obs, _ = env_dc._compute_observations()

    max_fr_salute_mm = 0.0
    dance_fell = False
    dance_tilts = []
    for st in range(180):  # Full 3.6s > 4-bar dance cycle!
        a_obs, _ = _step_controlled(env_dc, a_obs, policy)
        fr_z_mm = float(env_dc.site_xpos[0, env_dc.foot_site_ids[1], 2] * 1000.0)
        max_fr_salute_mm = max(max_fr_salute_mm, fr_z_mm)
        pg = quat_rotate_inverse_batch(env_dc.qpos[:, 3:7], np.broadcast_to([[0.0, 0.0, -1.0]], (2, 3)))
        if pg[0, 2] > -0.47 or env_dc.qpos[0, 2] < 0.022:
            dance_fell = True
        dance_tilts.append(float(math.degrees(math.asin(min(1.0, math.hypot(pg[0, 0], pg[0, 1]))))))

    results["dance_and_crawl"] = {
        "dance_survived": not dance_fell,
        "salute_paw_height_mm": round(max_fr_salute_mm, 1),
        "dance_mean_tilt_deg": round(float(np.mean(dance_tilts)), 2),
        "crawl_fwd_speed_mms": round(float(env_dc.qpos[1, 0] / 3.6 * 1000.0), 1),
    }

    return results
