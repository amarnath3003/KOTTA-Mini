"""Shared message definitions between sim/sim_plugin.py and sim/viewer_plugin.py."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class GaitConfig(messages.Snapshot):
    """UI -> sim: live gait & servo controller parameters."""

    running: bool = True
    mode_idx: int = 0
    freq_hz: float = 1.85
    stride_deg: float = 18.0
    lift_deg: float = 34.0
    stance_trim_deg: float = 4.0
    direction: float = 1.0
    turn_bias: float = 0.0
    manual_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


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
    """sim -> UI: latest-wins physics & joint telemetry for HUD and foot trails."""

    sim_time: float = 0.0
    total_mass_g: float = 633.6
    base_xyz_mm: tuple[float, float, float] = (0.0, 0.0, 54.2)
    base_vel_mms: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    hip_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    crank_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    tibia_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    peak_sg90_nm: float = 0.0
    peak_mg996r_nm: float = 0.0
    pin_c_max_err_mm: float = 0.0
    # Flattened 4x3 world coordinates (m) of spherical foot centers for 3D arc trail rendering
    foot_pos_m: tuple[tuple[float, float, float], ...] = (
        (0.1085, 0.1068, 0.0082),
        (0.1085, -0.1068, 0.0082),
        (-0.1085, 0.1068, 0.0082),
        (-0.1085, -0.1068, 0.0082),
    )
