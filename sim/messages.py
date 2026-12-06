"""Shared message definitions between sim/sim_plugin.py and sim/viewer_plugin.py."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class GaitConfig(messages.Snapshot):
    """UI -> sim: live Residual RL + classic gait & servo controller parameters."""

    running: bool = True
    use_rl_policy: bool = True
    rl_skill_id: int = 0
    joy_vx: float = 0.0
    joy_vy: float = 0.0
    joy_wz: float = 0.0
    joy_height: float = 0.0
    rl_gain: float = 1.0
    imu_connected: bool = True
    held_press_n: float = 0.0

    # Classic Open-Loop Gait Lab parameters (preserved 100% intact)
    mode_idx: int = 0
    freq_hz: float = 1.85
    stride_deg: float = 18.0
    lift_deg: float = 34.0
    stance_trim_deg: float = 4.0
    direction: float = 1.0
    turn_bias: float = 0.0
    manual_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@dataclasses.dataclass(frozen=True)
class PerturbPulseEvent(messages.Event):
    """UI -> sim: apply a timed 3D external shove/pull/press impulse on `base_link`."""

    fx: float = 0.0
    fy: float = 0.0
    fz: float = 0.0
    duration_s: float = 0.16
    z_arm_m: float = 0.052


@dataclasses.dataclass(frozen=True)
class TestbedConfig(messages.Snapshot):
    """UI -> sim: structural testbed toggles (rebuilds scene cleanly)."""

    suspend_on_rack: bool = False
    add_rpi3_stage2: bool = False
    use_oring_assist: bool = True
    floor_friction: float = 0.90


@dataclasses.dataclass(frozen=True)
class ResetRobotEvent(messages.Event):
    """UI -> sim: reset robot to neutral standing pose at world origin."""


@dataclasses.dataclass(frozen=True)
class BakeSceneEvent(messages.Event):
    """UI -> sim: bake current MjSpec into sim/scene.xml."""


@dataclasses.dataclass(frozen=True)
class RobotTelemetry(messages.Snapshot):
    """sim -> UI: latest-wins physics, RL residual & joint telemetry for HUD and 3D overlays."""

    sim_time: float = 0.0
    total_mass_g: float = 639.7
    base_xyz_mm: tuple[float, float, float] = (0.0, 0.0, 54.7)
    base_vel_mms: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    hip_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    crank_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    tibia_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    peak_sg90_nm: float = 0.0
    peak_mg996r_nm: float = 0.0
    pin_c_max_err_mm: float = 0.0
    oring_mean_mm: float = 26.6
    rl_loaded: bool = True
    rl_heave_deg: float = 0.0
    rl_pitch_deg: float = 0.0
    rl_roll_deg: float = 0.0
    active_force_xyz_n: tuple[float, float, float] = (0.0, 0.0, 0.0)
    foot_pos_m: tuple[tuple[float, float, float], ...] = (
        (0.1085, 0.1068, 0.0082),
        (0.1085, -0.1068, 0.0082),
        (-0.1085, 0.1068, 0.0082),
        (-0.1085, -0.1068, 0.0082),
    )
