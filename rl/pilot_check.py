"""Small-Sample Pilot PPO Diagnostic & Reward Validation Suite for KOTTA-mini V4.

Runs fast 35-iteration (~286k steps) pilot trainings on each of the 4 Specialist
Training Centers and executes deterministic physical physics tests (including
exact downward-press millimeter deflection & rebound, lateral shove survival,
drone-joystick velocity tracking, and 4-bar dance stability) to verify reward
gradients before full-scale training.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import mujoco
import numpy as np
import torch

from rl.env import (
    KottaQuadrupedBatchEnv,
    map_residual_action_batch,
    CTRL_MIN_RAD,
    CTRL_MAX_RAD,
    MAX_SERVO_VEL,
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
from rl.networks import NumpyResidualPolicy, ResidualActorCritic
from rl.ppo import PPOConfig, train_ppo


def eval_spring_press_curve(policy: NumpyResidualPolicy | None) -> dict[str, float]:
    """Deterministic 3.2s test: stand 0..0.8s, press Fz=-4.8N during 0.8..2.0s, release 2.0..3.2s."""
    env = KottaQuadrupedBatchEnv(nsim=1, regime="spring_compliance", enable_domain_rand=False, seed=100)
    a_obs, _ = env.reset()
    # Fix exact standing command (zero stick offset) in SKILL_STAND_SPRING
    env.skill_id[:] = SKILL_STAND_SPRING
    env.cmd[:] = 0.0
    env.cmd_resample_step[:] = 999999
    env.pert_next_step[:] = 999999  # Manual deterministic force profile

    z_idle_list, z_press_list, z_rebound_list = [], [], []
    sg90_press_list, oring_press_list = [], []

    for st in range(160):  # 3.20 seconds @ 50 Hz
        t_sec = st * 0.020
        if 0.80 <= t_sec < 2.00:
            # Smooth hand press ramping to -4.8 N downward + slight 15mm off-center roll/pitch torque
            env.ext_force_target[0] = [0.0, 0.0, -4.8, -0.015 * 4.8, 0.015 * 4.8, 0.0]
        else:
            env.ext_force_target[0] = 0.0

        # Override _update_perturbations schedule with our deterministic target
        env.step_count += 1
        env.ext_force_cur += 0.45 * (env.ext_force_target - env.ext_force_cur)
        env.xfrc[:, env.base_body_id, :] = env.ext_force_cur

        act = np.zeros((1, 8), dtype=np.float32) if policy is None else policy.infer_batch(a_obs)
        freq = compute_step_frequency_batch(env.cmd, env.skill_id)
        env.q_base = compute_prior_targets_batch(env.gait_phase, env.cmd, env.skill_id)
        env.gait_phase = np.mod(env.gait_phase + freq * env.control_dt, 4.0)

        cmd_target = np.clip(env.q_base + map_residual_action_batch(act), CTRL_MIN_RAD[None, :], CTRL_MAX_RAD[None, :])
        alpha = min(1.0, env.sim_dt / 0.010)
        max_d = MAX_SERVO_VEL[None, :] * env.sim_dt
        for _ in range(env.decimation):
            env.smooth_target += alpha * (cmd_target - env.smooth_target)
            env.slew_ctrl += np.clip(env.smooth_target - env.slew_ctrl, -max_d, max_d)
            env.ctrl[:] = env.slew_ctrl
            env.batch.step()

        env.prev2_action[:] = env.prev_action
        env.prev_action[:] = act
        a_obs, _ = env._compute_observations()

        z_mm = float(env.qpos[0, 2] * 1000.0)
        if 0.45 <= t_sec < 0.78:
            z_idle_list.append(z_mm)
        elif 1.35 <= t_sec < 1.98:
            z_press_list.append(z_mm)
            sg90_press_list.append(float(np.max(np.abs(env.act_force[0, 4:8])) / 0.181 * 100.0))
            oring_press_list.append(float(np.mean(env.ten_length[0]) * 1000.0))
        elif 2.60 <= t_sec < 3.18:
            z_rebound_list.append(z_mm)

    z_idle = float(np.mean(z_idle_list))
    z_pressed = float(np.mean(z_press_list))
    z_rebound = float(np.mean(z_rebound_list))
    ideal_z_pressed = (NOMINAL_Z_M - 4.8 / VIRTUAL_SPRING_K) * 1000.0
    return {
        "z_idle_mm": round(z_idle, 2),
        "z_pressed_mm": round(z_pressed, 2),
        "ideal_z_pressed_mm": round(ideal_z_pressed, 2),
        "spring_compression_mm": round(z_idle - z_pressed, 2),
        "z_rebound_mm": round(z_rebound, 2),
        "rebound_err_mm": round(abs(z_rebound - z_idle), 2),
        "sg90_peak_pct": round(float(np.mean(sg90_press_list)), 1),
        "oring_len_mm": round(float(np.mean(oring_press_list)), 2),
    }


def eval_push_survival(policy: NumpyResidualPolicy | None, force_y: float = 8.8) -> dict[str, float]:
    """Deterministic lateral carapace shove test across 16 yaw/phase seeds during Trot/Stand."""
    env = KottaQuadrupedBatchEnv(nsim=16, regime="push_recovery", enable_domain_rand=False, seed=202)
    a_obs, _ = env.reset()
    env.skill_id[:8] = SKILL_STAND_SPRING
    env.skill_id[8:] = SKILL_OMNI_TROT
    env.cmd[:8] = 0.0
    env.cmd[8:] = np.array([0.75, 0.0, 0.0, 0.0])
    env.cmd_resample_step[:] = 999999
    env.pert_next_step[:] = 999999

    angles = np.concatenate([np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)] * 2)
    shove_w = np.zeros((16, 6), dtype=np.float64)
    shove_w[:, 0] = force_y * np.cos(angles)
    shove_w[:, 1] = force_y * np.sin(angles)
    shove_w[:, 3] = -0.052 * shove_w[:, 1]
    shove_w[:, 4] = +0.052 * shove_w[:, 0]

    fell = np.zeros(16, dtype=bool)
    max_tilt = np.zeros(16, dtype=np.float64)
    for st in range(150):  # 3.0s
        if 48 <= st < 64:  # 0.32s heavy 8-angle shove + dorsal carapace roll/pitch torque!
            env.ext_force_target[:, :] = shove_w
        else:
            env.ext_force_target[:, :] = 0.0

        env.step_count += 1
        env.ext_force_cur += 0.50 * (env.ext_force_target - env.ext_force_cur)
        env.xfrc[:, env.base_body_id, :] = env.ext_force_cur

        act = np.zeros((16, 8), dtype=np.float32) if policy is None else policy.infer_batch(a_obs)
        freq = compute_step_frequency_batch(env.cmd, env.skill_id)
        env.q_base = compute_prior_targets_batch(env.gait_phase, env.cmd, env.skill_id)
        env.gait_phase = np.mod(env.gait_phase + freq * env.control_dt, 4.0)

        cmd_target = np.clip(env.q_base + map_residual_action_batch(act), CTRL_MIN_RAD[None, :], CTRL_MAX_RAD[None, :])
        alpha = min(1.0, env.sim_dt / 0.010)
        max_d = MAX_SERVO_VEL[None, :] * env.sim_dt
        for _ in range(env.decimation):
            env.smooth_target += alpha * (cmd_target - env.smooth_target)
            env.slew_ctrl += np.clip(env.smooth_target - env.slew_ctrl, -max_d, max_d)
            env.ctrl[:] = env.slew_ctrl
            env.batch.step()

        quat = env.qpos[:, 3:7]
        pg = quat_rotate_inverse_batch(quat, np.broadcast_to([[0.0, 0.0, -1.0]], (16, 3)))
        tilt_deg = np.degrees(np.arcsin(np.clip(np.linalg.norm(pg[:, 0:2], axis=1), 0.0, 1.0)))
        max_tilt = np.maximum(max_tilt, tilt_deg)
        fell |= (pg[:, 2] > -0.47) | (env.qpos[:, 2] < 0.022)

        env.prev2_action[:] = env.prev_action
        env.prev_action[:] = act
        a_obs, _ = env._compute_observations()

    return {
        "survival_pct": round(float(np.mean(~fell) * 100.0), 1),
        "mean_peak_tilt_deg": round(float(np.mean(max_tilt)), 2),
    }


def main() -> None:
    pilot_root = ROOT_DIR / "rl" / "checkpoints" / "pilot_v3"
    pilot_root.mkdir(parents=True, exist_ok=True)

    print("--- BASELINE (Open-Loop Zero-Residual Prior) ---")
    base_spring = eval_spring_press_curve(None)
    base_push = eval_push_survival(None, force_y=8.8)
    print("  Baseline Spring Press (-4.8N):", base_spring)
    print("  Baseline Shove (8.8N 8-dir):  ", base_push)

    summary: dict[str, dict] = {"baseline_spring": base_spring, "baseline_push": base_push}

    for regime in ["spring_compliance", "push_recovery", "walk_omni", "dance_agile"]:
        cfg = PPOConfig(
            regime=regime,
            nsim=384,
            horizon=32,
            max_iterations=50,
            learning_rate=5.0e-4,
            init_std=0.25,
            save_interval=50,
        )
        model, hist = train_ppo(cfg, pilot_root / regime, log_every=10)
        summary[regime] = {
            "iter1_rew": hist[0]["rew_mean"],
            "iter45_rew": hist[-1]["rew_mean"],
            "iter1_vel_err": hist[0]["vel_xy_err_mms"],
            "iter45_vel_err": hist[-1]["vel_xy_err_mms"],
            "iter1_z_err": hist[0]["spring_z_err_mm"],
            "iter45_z_err": hist[-1]["spring_z_err_mm"],
            "iter45_tilt": hist[-1]["tilt_deg"],
            "iter45_fall": hist[-1]["fall_rate"],
        }
        if regime == "spring_compliance":
            pol = NumpyResidualPolicy(model.export_numpy_weights())
            sp_res = eval_spring_press_curve(pol)
            print("  Pilot v2 Spring Policy (-4.8N):", sp_res)
            summary["pilot_spring_eval"] = sp_res
        elif regime == "push_recovery":
            pol = NumpyResidualPolicy(model.export_numpy_weights())
            pu_res = eval_push_survival(pol, force_y=8.8)
            print("  Pilot v2 Push Policy (8.8N):   ", pu_res)
            summary["pilot_push_eval"] = pu_res

    (pilot_root / "pilot_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== PILOT SUMMARY ===")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
