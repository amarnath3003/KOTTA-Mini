"""Continuous Drone-Joystick Omnidirectional & Multi-Skill Base Gait Prior for KOTTA-mini V4.

Designed for 100% mathematical parity between:
  1. Vectorized NumPy batch RL rollouts (`compute_prior_targets_batch`, `(N, 8)` float32/float64)
  2. Single-robot MuJoCo Studio live testbed (`compute_prior_targets_single`)
  3. On-chip ESP32 240 MHz C++ 50 Hz controller (`firmware/esp32_kotta_v4/src/kotta_rl_policy.h`)

Coordinate & Channel Conventions (matching `urdf/kotta_mini_v3.urdf` & `sim/kotta_gaits.py`):
  - Channels 0..3: Hip Yaw (FL, FR, RL, RR) in radians, hardware range [-45, +45] deg
      FORWARD_HIP_SIGN = (-1, +1, -1, +1) swings foot toward +X (Forward)
      CCW_TURN_HIP_SIGN = (-1, -1, -1, -1) during stance (+1 -> -1) spins chassis +Z (CCW)
  - Channels 4..7: Knee SG90 Crank (FL, FR, RL, RR) in radians, hardware range [-40, +50] deg
      Negative crank angle LIFTS foot UP & flares RADIALLY OUTWARD;
      Positive crank angle EXTENDS foot DOWN & pulls RADIALLY INWARD via 2.01:1 4-bar linkage.

Drone Dual-Joystick Input Convention (`cmd` in [-1, +1]^4):
  - cmd[0] = vx_cmd     (Right Stick Y: +1 = Forward +X, -1 = Reverse -X)
  - cmd[1] = vy_cmd     (Right Stick X: +1 = Strafe Left +Y, -1 = Strafe Right -Y)
  - cmd[2] = wz_cmd     (Left Stick X : +1 = Turn Left CCW +Z, -1 = Turn Right CW -Z)
  - cmd[3] = height_cmd (Left Stick Y : +1 = Stand Tall, 0 = Neutral, -1 = Crouch/Squat)
"""

from __future__ import annotations

import math
import numpy as np

SKILL_OMNI_TROT = 0
SKILL_STAND_SPRING = 1
SKILL_CRAWL = 2
SKILL_DANCE = 3

SKILL_NAMES = (
    "Omni Walk / Trot (Drone Stick)",
    "Active Spring & Recovery Stand",
    "4-Beat Rough-Ground Crawl",
    "Expressive Quadruped Dance",
)

# Kinematic sign tables (legs: 0=FL, 1=FR, 2=RL, 3=RR)
FWD_HIP_SIGN = np.array([-1.0, +1.0, -1.0, +1.0], dtype=np.float64)
# Verified in MuJoCo via instantaneous qvel[5] (wz): during stance hip_norm sweeps +1 -> -1,
# so TURN_HIP_SIGN = +1 sweeps planted legs -Z relative to body => spins body +Z (CCW, wz > +1.2 rad/s)!
TURN_HIP_SIGN = np.array([+1.0, +1.0, +1.0, +1.0], dtype=np.float64)
LATERAL_HIP_ALIGN_DEG = np.array([+24.0, -24.0, -24.0, +24.0], dtype=np.float64)
LEFT_LEG_SIGN = np.array([+1.0, -1.0, +1.0, -1.0], dtype=np.float64)  # +1 for FL,RL (+Y), -1 for FR,RR (-Y)
FRONT_LEG_SIGN = np.array([+1.0, +1.0, -1.0, -1.0], dtype=np.float64)  # +1 for FL,FR (+X), -1 for RL,RR (-X)
DIAG_PAIR_SIGN = np.array([+1.0, -1.0, -1.0, +1.0], dtype=np.float64)  # +1 for FL+RR, -1 for FR+RL

TROT_OFFSETS = np.array([0.0, 0.5, 0.5, 0.0], dtype=np.float64)
CRAWL_OFFSETS = np.array([0.75, 0.25, 0.0, 0.50], dtype=np.float64)

HIP_MIN_RAD = math.radians(-45.0)
HIP_MAX_RAD = math.radians(+45.0)
KNEE_MIN_RAD = math.radians(-40.0)
KNEE_MAX_RAD = math.radians(+50.0)


def _swing_stance_batch(phase: np.ndarray, duty: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized swing/stance generator for arbitrary shape `phase`.

    Returns:
      hip_norm: [-1, +1] (+1 -> -1 linear in stance, -1 -> +1 cosine in swing)
      lift:     [0, +1]  (0 in stance, sin^2 bell curve in swing)
      scull:    [-1, +1] (-1 -> +1 linear in stance, +1 -> -1 cosine in swing for radial crab)
    """
    p = np.mod(phase, 1.0)
    in_stance = p < duty
    u_st = np.where(in_stance, p / max(duty, 1e-6), 0.0)
    u_sw = np.where(in_stance, 0.0, (p - duty) / max(1.0 - duty, 1e-6))

    hip_norm = np.where(in_stance, 1.0 - 2.0 * u_st, -np.cos(np.pi * u_sw))
    lift = np.where(in_stance, 0.0, np.sin(np.pi * u_sw) ** 2)
    scull = np.where(in_stance, 2.0 * u_st - 1.0, np.cos(np.pi * u_sw))
    return hip_norm, lift, scull


def compute_step_frequency_batch(cmd: np.ndarray, skill_id: np.ndarray) -> np.ndarray:
    """Compute step clock frequency (Hz) for batch `(N,)` given `cmd (N, 4)` and `skill_id (N,)`."""
    vx = cmd[:, 0]
    vy = cmd[:, 1]
    wz = cmd[:, 2]
    mot_mag = np.clip(np.sqrt(vx * vx + vy * vy + wz * wz), 0.0, 1.0)

    freq_omni = 1.65 + 0.60 * mot_mag  # 1.65 Hz -> 2.25 Hz
    freq_stand = np.full_like(mot_mag, 1.50)
    freq_crawl = 1.05 + 0.45 * mot_mag  # 1.05 Hz -> 1.50 Hz steady 4-beat crawl
    freq_dance = 1.75 + 0.45 * np.clip(vx, -0.5, 1.0)  # Dance tempo ~105..132 BPM

    out = np.where(skill_id == SKILL_STAND_SPRING, freq_stand, freq_omni)
    out = np.where(skill_id == SKILL_CRAWL, freq_crawl, out)
    out = np.where(skill_id == SKILL_DANCE, freq_dance, out)
    return out


def compute_step_frequency_single(
    vx_cmd: float, vy_cmd: float, wz_cmd: float, height_cmd: float, skill_id: int
) -> float:
    cmd = np.array([[vx_cmd, vy_cmd, wz_cmd, height_cmd]], dtype=np.float64)
    sid = np.array([skill_id], dtype=np.int32)
    return float(compute_step_frequency_batch(cmd, sid)[0])


def compute_prior_targets_batch(
    gait_phase: np.ndarray,
    cmd: np.ndarray,
    skill_id: np.ndarray,
) -> np.ndarray:
    """Compute `(N, 8)` base joint angle targets in radians `[hips_rad(4), knees_rad(4)]`.

    Args:
      gait_phase: `(N,)` phase accumulator in `[0, 4.0)`.
      cmd:        `(N, 4)` normalized drone joystick `[vx, vy, wz, height]` in `[-1, +1]`.
      skill_id:   `(N,)` int skill index in `{0, 1, 2, 3}`.
    """
    n = gait_phase.shape[0]
    vx = np.clip(cmd[:, 0], -1.0, 1.0)[:, None]      # (N, 1)
    vy = np.clip(cmd[:, 1], -1.0, 1.0)[:, None]      # (N, 1)
    wz = np.clip(cmd[:, 2], -1.0, 1.0)[:, None]      # (N, 1)
    h_cmd = np.clip(cmd[:, 3], -1.0, 1.0)[:, None]   # (N, 1)
    phase = gait_phase[:, None]                      # (N, 1)

    # -------------------------------------------------------------------------
    # Skill 0: Continuous Omnidirectional Drone-Joystick Trot + Crab + Spin
    # -------------------------------------------------------------------------
    mot_mag = np.clip(np.sqrt(vx * vx + vy * vy + wz * wz), 0.0, 1.0)
    move_gate = np.clip((mot_mag - 0.05) / 0.12, 0.0, 1.0)

    hn_trot, lf_trot, sc_trot = _swing_stance_batch(phase + TROT_OFFSETS[None, :], duty=0.54)
    crab_ratio = np.abs(vy) / (np.abs(vx) + np.abs(vy) + 0.40 * np.abs(wz) + 1e-4)

    hip_sweep_omni = (
        FWD_HIP_SIGN[None, :] * (20.0 * vx)
        + TURN_HIP_SIGN[None, :] * (18.0 * wz)
    ) * hn_trot
    hip_lat_omni = LATERAL_HIP_ALIGN_DEG[None, :] * crab_ratio * np.abs(vy)
    hips_omni = move_gate * (hip_sweep_omni + hip_lat_omni)

    stance_omni = 4.0 + 13.0 * h_cmd
    knee_scull_omni = LEFT_LEG_SIGN[None, :] * (15.0 * vy) * sc_trot
    lift_amp_omni = (14.0 + 20.0 * mot_mag) * move_gate
    knees_omni = stance_omni + move_gate * knee_scull_omni - lift_amp_omni * lf_trot

    # -------------------------------------------------------------------------
    # Skill 1: Active Spring & Recovery Stand (with 6-DOF Drone Stick Body Pose)
    # -------------------------------------------------------------------------
    # Joysticks lean/twist/squat the body smoothly while standing on all 4 feet:
    #   h_cmd -> body height (-14 deg squat to +18 deg tall)
    #   vx    -> pitch lean (nose up/down)
    #   vy    -> roll lean (tilt left/right)
    #   wz    -> body yaw twist in place
    hips_stand = -TURN_HIP_SIGN[None, :] * (16.0 * wz)
    knees_stand = (
        4.0
        + 15.0 * h_cmd
        - FRONT_LEG_SIGN[None, :] * (7.0 * vx)
        - LEFT_LEG_SIGN[None, :] * (7.0 * vy)
    )

    # -------------------------------------------------------------------------
    # Skill 2: 4-Beat CoM-Shifted Crawl (RL -> FL -> RR -> FR)
    # -------------------------------------------------------------------------
    mot_crawl = np.clip(np.sqrt(vx * vx + wz * wz), 0.0, 1.0)
    gate_crawl = np.clip((mot_crawl - 0.05) / 0.12, 0.0, 1.0)
    hn_crawl, lf_crawl, _ = _swing_stance_batch(phase + CRAWL_OFFSETS[None, :], duty=0.76)
    lean_right = np.sin(2.0 * np.pi * (phase - 0.12))  # (N, 1)

    hips_crawl = gate_crawl * (
        FWD_HIP_SIGN[None, :] * (18.0 * vx) + TURN_HIP_SIGN[None, :] * (15.0 * wz)
    ) * hn_crawl
    side_shift = (-LEFT_LEG_SIGN[None, :] * 5.5) * lean_right * (1.0 - lf_crawl) * gate_crawl
    knees_crawl = (4.0 + 11.0 * h_cmd) + side_shift - (33.0 * gate_crawl) * lf_crawl

    # -------------------------------------------------------------------------
    # Skill 3: 4-Bar Expressive Quadruped Dance Routine (gait_phase in [0, 4))
    # -------------------------------------------------------------------------
    p4 = np.mod(phase, 4.0)  # (N, 1)
    amp_dance = 0.85 + 0.30 * np.clip(h_cmd, -0.5, 1.0)
    beat_sin = np.sin(2.0 * np.pi * p4)
    beat_cos = np.cos(2.0 * np.pi * p4)
    fast_sin = np.sin(4.0 * np.pi * p4)

    # Bar 0 [0..1): Groove Bounce + Hip Sway
    hips_b0 = np.full((n, 4), 1.0) * (16.0 * amp_dance * beat_sin) + TURN_HIP_SIGN[None, :] * (8.0 * wz)
    knees_b0 = 4.0 + 15.0 * amp_dance * beat_cos - LEFT_LEG_SIGN[None, :] * (6.0 * beat_sin)

    # Bar 1 [1..2): Tripod Front-Right Paw Wave ("Hello Salute!")
    # Shift CoM toward Rear-Left (+Y, -X): FL(+8), RL(+14), RR(+10) hold firm while FR(-36) lifts & waves!
    u_b1 = np.clip(p4 - 1.0, 0.0, 1.0)
    env_b1 = np.sin(np.pi * u_b1) ** 2  # Smooth entry & exit envelope!
    hips_b1 = np.zeros((n, 4), dtype=np.float64)
    hips_b1[:, 1:2] = 28.0 * env_b1 * fast_sin  # FR waves briskly!
    hips_b1[:, 0:1] = -8.0 * env_b1             # FL braces slightly forward
    knees_b1 = np.full((n, 4), 4.0, dtype=np.float64)
    knees_b1[:, 0:1] = 4.0 + 6.0 * env_b1       # FL firm
    knees_b1[:, 1:2] = 4.0 - 40.0 * env_b1      # FR lifted high (-36 deg)!
    knees_b1[:, 2:3] = 4.0 + 10.0 * env_b1      # RL strong counter-support
    knees_b1[:, 3:4] = 4.0 + 6.0 * env_b1       # RR firm

    # Bar 2 [2..3): Diagonal Trot-Pop + Body Yaw Shimmy
    hips_b2 = (20.0 * amp_dance * beat_sin) * np.ones((n, 4), dtype=np.float64)
    diag_lift_pos = np.maximum(0.0, DIAG_PAIR_SIGN[None, :] * beat_sin)
    knees_b2 = 5.0 - 28.0 * amp_dance * diag_lift_pos

    # Bar 3 [3..4): Playful Puppy Play-Bow -> Athletic Tall Pop
    u_b3 = np.clip(p4 - 3.0, 0.0, 1.0)
    bow_wave = np.sin(2.0 * np.pi * u_b3)  # +1 first half (bow down), -1 second half (proud pop)
    hips_b3 = FWD_HIP_SIGN[None, :] * (12.0 * np.maximum(0.0, bow_wave))
    knees_b3 = np.where(
        FRONT_LEG_SIGN[None, :] > 0.0,
        4.0 - 24.0 * np.maximum(0.0, bow_wave) + 14.0 * np.maximum(0.0, -bow_wave),
        4.0 + 14.0 * np.maximum(0.0, bow_wave) + 14.0 * np.maximum(0.0, -bow_wave),
    )

    in_b0 = p4 < 1.0
    in_b1 = (p4 >= 1.0) & (p4 < 2.0)
    in_b2 = (p4 >= 2.0) & (p4 < 3.0)
    hips_dance = np.where(in_b0, hips_b0, np.where(in_b1, hips_b1, np.where(in_b2, hips_b2, hips_b3)))
    knees_dance = np.where(in_b0, knees_b0, np.where(in_b1, knees_b1, np.where(in_b2, knees_b2, knees_b3)))

    # -------------------------------------------------------------------------
    # Select by skill_id
    # -------------------------------------------------------------------------
    sid = skill_id[:, None]
    hips_deg = np.where(
        sid == SKILL_STAND_SPRING,
        hips_stand,
        np.where(sid == SKILL_CRAWL, hips_crawl, np.where(sid == SKILL_DANCE, hips_dance, hips_omni)),
    )
    knees_deg = np.where(
        sid == SKILL_STAND_SPRING,
        knees_stand,
        np.where(sid == SKILL_CRAWL, knees_crawl, np.where(sid == SKILL_DANCE, knees_dance, knees_omni)),
    )

    hips_rad = np.clip(np.radians(hips_deg), HIP_MIN_RAD, HIP_MAX_RAD)
    knees_rad = np.clip(np.radians(knees_deg), KNEE_MIN_RAD, KNEE_MAX_RAD)
    return np.concatenate([hips_rad, knees_rad], axis=1)


def compute_prior_targets_single(
    gait_phase: float,
    vx_cmd: float,
    vy_cmd: float,
    wz_cmd: float,
    height_cmd: float,
    skill_id: int = SKILL_OMNI_TROT,
) -> np.ndarray:
    """Single-instance wrapper returning `(8,)` float64 radians."""
    ph = np.array([gait_phase], dtype=np.float64)
    cmd = np.array([[vx_cmd, vy_cmd, wz_cmd, height_cmd]], dtype=np.float64)
    sid = np.array([skill_id], dtype=np.int32)
    return compute_prior_targets_batch(ph, cmd, sid)[0]
