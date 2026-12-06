"""Zero-dependency pure-NumPy Residual PPO Runtime for MuJoCo Studio (`sim_plugin.py`).

Runs inside `mujoco-studio` venv without requiring PyTorch, executing the exact
same 50-D observation filter, continuous 4-skill base gait prior, and `[50->128->128->64->8]`
tanh MLP weights exported to `firmware/esp32_kotta_v4/src/kotta_rl_policy.h`.
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np

WEIGHTS_PATH = Path(__file__).resolve().parent / "kotta_rl_policy_weights.npz"

SKILL_OMNI_TROT = 0
SKILL_STAND_SPRING = 1
SKILL_CRAWL = 2
SKILL_DANCE = 3

SKILL_LABELS = (
    "Omni Walk / Trot (Drone Joysticks)",
    "Active Spring & Push-Recovery Stand",
    "4-Beat Rough-Ground Crawl",
    "Expressive 4-Bar Quadruped Dance",
)

_SH = math.radians(22.0)
_KH = math.radians(28.0)
_KP = math.radians(15.0)
_KR = math.radians(15.0)
_KD = math.radians(16.0)
ACTION_BASIS_RAD = np.array([
    [_SH, 0.0, 0.0, 0.0,  0.0,  0.0,  0.0,  0.0],
    [0.0, _SH, 0.0, 0.0,  0.0,  0.0,  0.0,  0.0],
    [0.0, 0.0, _SH, 0.0,  0.0,  0.0,  0.0,  0.0],
    [0.0, 0.0, 0.0, _SH,  0.0,  0.0,  0.0,  0.0],
    [0.0, 0.0, 0.0, 0.0, +_KH, +_KP, +_KR, +_KD],
    [0.0, 0.0, 0.0, 0.0, +_KH, +_KP, -_KR, -_KD],
    [0.0, 0.0, 0.0, 0.0, +_KH, -_KP, +_KR, -_KD],
    [0.0, 0.0, 0.0, 0.0, +_KH, -_KP, -_KR, +_KD],
], dtype=np.float64)
MIN_RAD = np.array([math.radians(-45.0)] * 4 + [math.radians(-40.0)] * 4, dtype=np.float64)
MAX_RAD = np.array([math.radians(+45.0)] * 4 + [math.radians(+50.0)] * 4, dtype=np.float64)

FWD_SIGN = np.array([-1.0, +1.0, -1.0, +1.0], dtype=np.float64)
TURN_SIGN = np.array([+1.0, +1.0, +1.0, +1.0], dtype=np.float64)
LAT_ALIGN = np.array([+24.0, -24.0, -24.0, +24.0], dtype=np.float64)
LEFT_SIGN = np.array([+1.0, -1.0, +1.0, -1.0], dtype=np.float64)
FRONT_SIGN = np.array([+1.0, +1.0, -1.0, -1.0], dtype=np.float64)
DIAG_SIGN = np.array([+1.0, -1.0, -1.0, +1.0], dtype=np.float64)
TROT_OFF = np.array([0.0, 0.5, 0.5, 0.0], dtype=np.float64)
CRAWL_OFF = np.array([0.75, 0.25, 0.0, 0.50], dtype=np.float64)


def _swing_stance(phase_arr: np.ndarray, duty: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    p = np.mod(phase_arr, 1.0)
    st = p < duty
    u_st = np.where(st, p / duty, 0.0)
    u_sw = np.where(st, 0.0, (p - duty) / (1.0 - duty))
    hn = np.where(st, 1.0 - 2.0 * u_st, -np.cos(np.pi * u_sw))
    lf = np.where(st, 0.0, np.sin(np.pi * u_sw) ** 2)
    sc = np.where(st, 2.0 * u_st - 1.0, np.cos(np.pi * u_sw))
    return hn, lf, sc


def compute_step_freq_hz(vx: float, vy: float, wz: float, skill_id: int) -> float:
    m = min(1.0, math.sqrt(vx * vx + vy * vy + wz * wz))
    if skill_id == SKILL_STAND_SPRING:
        return 1.50
    if skill_id == SKILL_CRAWL:
        return 1.05 + 0.45 * m
    if skill_id == SKILL_DANCE:
        return 1.75 + 0.45 * max(-0.5, min(1.0, vx))
    return 1.65 + 0.60 * m


def compute_base_prior_rad(
    gait_phase: float, vx: float, vy: float, wz: float, h_cmd: float, skill_id: int
) -> np.ndarray:
    vx = float(np.clip(vx, -1.0, 1.0))
    vy = float(np.clip(vy, -1.0, 1.0))
    wz = float(np.clip(wz, -1.0, 1.0))
    h_cmd = float(np.clip(h_cmd, -1.0, 1.0))

    if skill_id == SKILL_STAND_SPRING:
        hips_deg = -TURN_SIGN * (16.0 * wz)
        knees_deg = 4.0 + 15.0 * h_cmd - FRONT_SIGN * (7.0 * vx) - LEFT_SIGN * (7.0 * vy)
    elif skill_id == SKILL_CRAWL:
        mc = min(1.0, math.hypot(vx, wz))
        gc = float(np.clip((mc - 0.05) / 0.12, 0.0, 1.0))
        hn, lf, _ = _swing_stance(gait_phase + CRAWL_OFF, 0.76)
        lean_r = math.sin(2.0 * math.pi * (gait_phase - 0.12))
        hips_deg = gc * (FWD_SIGN * 18.0 * vx + TURN_SIGN * 15.0 * wz) * hn
        knees_deg = (4.0 + 11.0 * h_cmd) + (-LEFT_SIGN * 5.5) * lean_r * (1.0 - lf) * gc - 33.0 * gc * lf
    elif skill_id == SKILL_DANCE:
        p4 = gait_phase % 4.0
        amp = 0.85 + 0.30 * float(np.clip(h_cmd, -0.5, 1.0))
        b_sin = math.sin(2.0 * math.pi * p4)
        b_cos = math.cos(2.0 * math.pi * p4)
        f_sin = math.sin(4.0 * math.pi * p4)
        if p4 < 1.0:
            hips_deg = np.full(4, 16.0 * amp * b_sin) + TURN_SIGN * (8.0 * wz)
            knees_deg = 4.0 + 15.0 * amp * b_cos - LEFT_SIGN * (6.0 * b_sin)
        elif p4 < 2.0:
            u = float(np.clip(p4 - 1.0, 0.0, 1.0))
            env = math.sin(math.pi * u) ** 2
            hips_deg = np.array([-8.0 * env, 28.0 * env * f_sin, 0.0, 0.0])
            knees_deg = np.array([4.0 + 6.0 * env, 4.0 - 40.0 * env, 4.0 + 10.0 * env, 4.0 + 6.0 * env])
        elif p4 < 3.0:
            hips_deg = np.full(4, 20.0 * amp * b_sin)
            knees_deg = 5.0 - 28.0 * amp * np.maximum(0.0, DIAG_SIGN * b_sin)
        else:
            u = float(np.clip(p4 - 3.0, 0.0, 1.0))
            bw = math.sin(2.0 * math.pi * u)
            pb, nb = max(0.0, bw), max(0.0, -bw)
            hips_deg = FWD_SIGN * (12.0 * pb)
            knees_deg = np.where(FRONT_SIGN > 0.0, 4.0 - 24.0 * pb + 14.0 * nb, 4.0 + 14.0 * pb + 14.0 * nb)
    else:
        m = min(1.0, math.sqrt(vx * vx + vy * vy + wz * wz))
        gate = float(np.clip((m - 0.05) / 0.12, 0.0, 1.0))
        crab_r = abs(vy) / (abs(vx) + abs(vy) + 0.40 * abs(wz) + 1e-4)
        hn, lf, sc = _swing_stance(gait_phase + TROT_OFF, 0.54)
        hips_deg = gate * ((FWD_SIGN * 20.0 * vx + TURN_SIGN * 18.0 * wz) * hn + LAT_ALIGN * crab_r * abs(vy))
        knees_deg = (4.0 + 13.0 * h_cmd) + gate * (LEFT_SIGN * 15.0 * vy * sc) - (14.0 + 20.0 * m) * gate * lf

    raw_rad = np.radians(np.concatenate([hips_deg, knees_deg]))
    return np.clip(raw_rad, MIN_RAD, MAX_RAD)


class StudioResidualController:
    """Stateful 50 Hz Residual PPO Controller for MuJoCo Studio."""

    def __init__(self, weights_path: Path = WEIGHTS_PATH) -> None:
        self.loaded = False
        self.obs_mean = np.zeros(50, dtype=np.float32)
        self.obs_inv_std = np.ones(50, dtype=np.float32)
        self.layers: list[tuple[np.ndarray, np.ndarray]] = []
        self.reset()
        self.reload_weights(weights_path)

    def reload_weights(self, weights_path: Path = WEIGHTS_PATH) -> bool:
        if not weights_path.exists():
            self.loaded = False
            return False
        data = np.load(str(weights_path))
        self.obs_mean = data["obs_mean"].astype(np.float32)
        self.obs_inv_std = data["obs_inv_std"].astype(np.float32)
        n_l = int(data["num_layers"][0])
        self.layers = [(data[f"w{i}"].astype(np.float32), data[f"b{i}"].astype(np.float32)) for i in range(n_l)]
        self.loaded = True
        return True

    def reset(self) -> None:
        self.ema_grav_xy = np.zeros(2, dtype=np.float64)
        self.ema_az_dyn = 0.0
        self.ema_down_load_n = 0.0
        self.prev_action = np.zeros(8, dtype=np.float32)

    def step(
        self,
        cmd_4: tuple[float, float, float, float],
        skill_id: int,
        gait_phase: float,
        quat_wxyz: np.ndarray,
        gyro_rads: np.ndarray,
        accel_proper: np.ndarray,
        foot_touch_n: np.ndarray,
        slew_ctrl_rad: np.ndarray,
        rl_gain: float = 1.0,
        imu_enabled: bool = True,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return `(target_ctrl_rad[8], residual_action[8])`."""
        vx, vy, wz, h_cmd = cmd_4
        q_base = compute_base_prior_rad(gait_phase, vx, vy, wz, h_cmd, skill_id)

        if not self.loaded or rl_gain <= 1e-4:
            self.prev_action[:] = 0.0
            return q_base, np.zeros(8, dtype=np.float32)

        # Rotate world [0,0,-1] into body frame via conjugate of quat_wxyz
        w, x, y, z = float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3])
        q_xyz = np.array([x, y, z], dtype=np.float64)
        down = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        t_v = 2.0 * np.cross(q_xyz, down)
        proj_grav = down - w * t_v + np.cross(q_xyz, t_v)

        accel_dyn = np.clip(accel_proper + 9.81 * proj_grav, -25.0, 25.0)

        if imu_enabled:
            obs_grav = np.array([proj_grav[0] * 2.5, proj_grav[1] * 2.5, (proj_grav[2] + 1.0) * 2.5])
            obs_gyro = gyro_rads * 0.35
            obs_acc = accel_dyn * 0.15
        else:
            obs_grav = np.zeros(3)
            obs_gyro = np.zeros(3)
            obs_acc = np.zeros(3)

        self.ema_grav_xy = 0.85 * self.ema_grav_xy + 0.15 * obs_grav[0:2]
        self.ema_az_dyn = 0.80 * self.ema_az_dyn + 0.20 * float(obs_acc[2])

        f_down_raw = float(np.sum(foot_touch_n)) - 0.640 * float(np.clip(accel_proper[2], 0.0, 25.0))
        self.ema_down_load_n = 0.65 * self.ema_down_load_n + 0.35 * f_down_raw
        knee_excess = float(np.clip(self.ema_down_load_n / 5.0, -0.5, 2.0))

        skill_oh = np.zeros(4, dtype=np.float32)
        skill_oh[int(skill_id) % 4] = 1.0
        p1 = 2.0 * math.pi * gait_phase
        p4 = 0.5 * math.pi * gait_phase

        obs = np.concatenate([
            np.array([vx, vy, wz, h_cmd], dtype=np.float32),
            skill_oh,
            np.array([math.sin(p1), math.cos(p1), math.sin(p4), math.cos(p4)], dtype=np.float32),
            obs_grav.astype(np.float32),
            obs_gyro.astype(np.float32),
            obs_acc.astype(np.float32),
            self.ema_grav_xy.astype(np.float32),
            np.array([self.ema_az_dyn, knee_excess, 1.0 if imu_enabled else 0.0], dtype=np.float32),
            (slew_ctrl_rad / 0.80).astype(np.float32),
            (q_base / 0.80).astype(np.float32),
            self.prev_action,
        ])

        h = np.clip((obs - self.obs_mean) * self.obs_inv_std, -5.0, 5.0)
        for w_mat, b_vec in self.layers:
            h = np.tanh(w_mat @ h + b_vec)

        self.prev_action = h.copy()
        q_target = np.clip(q_base + float(rl_gain) * (ACTION_BASIS_RAD @ h.astype(np.float64)), MIN_RAD, MAX_RAD)
        return q_target, h
