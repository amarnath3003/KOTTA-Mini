"""High-Throughput Batched MuJoCo 4.1 RL Environment for KOTTA-mini V4.

Simulates `nsim` parallel closed-loop 2.01:1 4-bar (`mjEQ_CONNECT`) + Nitrile O-ring
tendon (`oring_assist_*`) quadrupeds on `mujoco.batch.Batch` across all CPU threads
(~45,000+ env steps/sec at `50 Hz` control / `500 Hz` physics).

Supports all 4 Specialist Training Centers AND the Unified Multi-Center Joint Regime:
  - `"walk_omni"`         : Drone dual-joystick omnidirectional trot/crab/turn/height + DR
  - `"push_recovery"`     : Aggressive horizontal shoves, sustained pulls & tipping torques
  - `"spring_compliance"` : Active downward-press virtual suspension spring + O-ring synergy
  - `"dance_agile"`       : 4-bar expressive quadruped dance (groove/wave/shimmy/bow) + crawl
  - `"unified_all"`       : Combined multi-center joint training with cross-mode disturbances
"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any

import mujoco
from mujoco import batch as mj_batch
import numpy as np

from .gait_prior import (
    SKILL_OMNI_TROT,
    SKILL_STAND_SPRING,
    SKILL_CRAWL,
    SKILL_DANCE,
    HIP_MIN_RAD,
    HIP_MAX_RAD,
    KNEE_MIN_RAD,
    KNEE_MAX_RAD,
    compute_prior_targets_batch,
    compute_step_frequency_batch,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
URDF_PATH = ROOT_DIR / "urdf" / "kotta_mini_v3.urdf"
LEGS = ("fl", "fr", "rl", "rr")

# Observation & Action dimensions (shared identically across all specialists & ESP32!)
ACTOR_OBS_DIM = 50
CRITIC_OBS_DIM = 78
ACTION_DIM = 8

# Full-rank Orthogonal Walsh-Hadamard Action Synergy Basis `(8, 8)`:
#   act[0..3] -> Individual Hip Yaw residuals (FL, FR, RL, RR) (±22 deg)
#   act[4]    -> Collective Knee Heave / Squat Synergy (+FL,+FR,+RL,+RR) (±28 deg -> instant 4-leg O-ring suspension!)
#   act[5]    -> Body Pitch Synergy (+FL,+FR,-RL,-RR) (±15 deg)
#   act[6]    -> Body Roll Synergy  (+FL,-FR,+RL,-RR) (±15 deg)
#   act[7]    -> Diagonal Trot / Paw-Salute Synergy (+FL,-FR,-RL,+RR) (±16 deg)
_SH = math.radians(22.0)
_KH = math.radians(28.0)
_KP = math.radians(15.0)
_KR = math.radians(15.0)
_KD = math.radians(16.0)

ACTION_BASIS_RAD = np.array(
    [
        # h_fl  h_fr  h_rl  h_rr   heave  pitch   roll   diag
        [ _SH,  0.0,  0.0,  0.0,   0.0,   0.0,    0.0,   0.0],  # ch0 hip_fl
        [ 0.0,  _SH,  0.0,  0.0,   0.0,   0.0,    0.0,   0.0],  # ch1 hip_fr
        [ 0.0,  0.0,  _SH,  0.0,   0.0,   0.0,    0.0,   0.0],  # ch2 hip_rl
        [ 0.0,  0.0,  0.0,  _SH,   0.0,   0.0,    0.0,   0.0],  # ch3 hip_rr
        [ 0.0,  0.0,  0.0,  0.0,  +_KH,  +_KP,   +_KR,  +_KD],  # ch4 knee_fl
        [ 0.0,  0.0,  0.0,  0.0,  +_KH,  +_KP,   -_KR,  -_KD],  # ch5 knee_fr
        [ 0.0,  0.0,  0.0,  0.0,  +_KH,  -_KP,   +_KR,  -_KD],  # ch6 knee_rl
        [ 0.0,  0.0,  0.0,  0.0,  +_KH,  -_KP,   -_KR,  +_KD],  # ch7 knee_rr
    ],
    dtype=np.float64,
)
# Keep RESIDUAL_SCALE_RAD alias for legacy imports, and provide helper `map_residual_action_to_rad`
RESIDUAL_SCALE_RAD = np.diag(ACTION_BASIS_RAD).copy()


def map_residual_action_batch(act: np.ndarray) -> np.ndarray:
    """Map `(N, 8)` normalized synergy actions in `[-1, 1]` to `(N, 8)` joint radian offsets."""
    return np.asarray(act, dtype=np.float64) @ ACTION_BASIS_RAD.T
CTRL_MIN_RAD = np.array([HIP_MIN_RAD] * 4 + [KNEE_MIN_RAD] * 4, dtype=np.float64)
CTRL_MAX_RAD = np.array([HIP_MAX_RAD] * 4 + [KNEE_MAX_RAD] * 4, dtype=np.float64)

# Real servo slew rates @ 5.20V (rad/s)
MAX_SERVO_VEL = np.array([6.16] * 4 + [9.52] * 4, dtype=np.float64)

# Physical velocity & posture scaling for normalized [-1, +1] drone joysticks
MAX_LIN_VEL_X = 0.20   # m/s (200 mm/s forward/back)
MAX_LIN_VEL_Y = 0.11   # m/s (110 mm/s crab strafe left/right)
MAX_ANG_VEL_Z = 1.75   # rad/s (~100 deg/s yaw spin)
NOMINAL_Z_M = 0.0547   # m neutral base_link height
HEIGHT_CMD_SCALE_M = 0.0075  # ±7.5 mm from joystick stick Y (plus extra squat under press)
VIRTUAL_SPRING_K = 350.0     # N/m virtual suspension stiffness under downward press!


def build_kotta_rl_spec(sim_dt: float = 0.002, use_oring: bool = True, friction: float = 0.90) -> mujoco.MjSpec:
    """Build exact KOTTA-mini V3/V4 physics MjSpec matching `sim/sim_plugin.py` + IMU sensors."""
    scene = mujoco.MjSpec.from_file(str(URDF_PATH))
    scene.modelname = "kotta_mini_v4_rl"
    scene.option.timestep = sim_dt
    scene.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    scene.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    scene.option.impratio = 5.0

    for eq in list(scene.equalities):
        scene.delete(eq)

    for g in scene.geoms:
        if g.name.endswith("_collision"):
            g.group = 3
            if "foot_sphere_" in g.name:
                g.contype = 1
                g.conaffinity = 1
                g.condim = 6
                g.friction = [friction, 0.004, 0.001]
                g.solref = [0.006, 1.0]
            elif "belly_keel" in g.name or "hub_core" in g.name:
                g.contype = 1
                g.conaffinity = 1
                g.friction = [0.35, 0.005, 0.001]
            else:
                g.contype = 0
                g.conaffinity = 0
        else:
            g.contype = 0
            g.conaffinity = 0

    scene.worldbody.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[0.0, 0.0, 0.05],
        friction=[friction, 0.005, 0.001],
        condim=6,
        contype=1,
        conaffinity=1,
    )

    for j in scene.joints:
        if "hip_yaw" in j.name:
            j.armature = 0.0018
        elif "knee_crank" in j.name:
            j.armature = 0.0004
        else:
            j.armature = 0.00004

    base_body = scene.body("base_link")
    base_body.pos = [0.0, 0.0, 0.0550]
    base_body.add_freejoint(name="floating_base")

    # Add MPU6050 IMU sensors at `imu_link` (+10.0, 0.0, +11.85 mm CoG pocket)
    imu_body = scene.body("imu_link")
    imu_body.add_site(name="imu_site", pos=[0.0, 0.0, 0.0], size=[0.002])
    scene.add_sensor(
        name="imu_gyro",
        type=mujoco.mjtSensor.mjSENS_GYRO,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )
    scene.add_sensor(
        name="imu_accel",
        type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )

    for leg in LEGS:
        side_sign = +1.0 if leg in ("fl", "rr") else -1.0
        eq = scene.add_equality(
            name=f"fourbar_pin_c_{leg}",
            type=mujoco.mjtEq.mjEQ_CONNECT,
            objtype=mujoco.mjtObj.mjOBJ_BODY,
            name1=f"tie_rod_{leg}",
            name2=f"tibia_{leg}",
        )
        eq.data[0:3] = [0.02300, 0.0, 0.01055]
        eq.solref = [0.004, 1.0]

        tib_body = scene.body(f"tibia_{leg}")
        tib_body.add_site(name=f"foot_center_{leg}", pos=[0.03800, 0.0, -0.05200], size=[0.0095])
        scene.add_sensor(
            name=f"foot_touch_{leg}",
            type=mujoco.mjtSensor.mjSENS_TOUCH,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=f"foot_center_{leg}",
        )

        out_y = -side_sign
        scene.body(f"hip_yoke_{leg}").add_site(
            name=f"yoke_oring_post_{leg}",
            pos=[0.04250, out_y * 0.01080, -0.01050],
            size=[0.0022],
        )
        tib_body.add_site(
            name=f"tibia_oring_post_{leg}",
            pos=[0.01500, out_y * 0.00520, -0.01000],
            size=[0.0022],
        )
        if use_oring:
            td = scene.add_tendon(
                name=f"oring_assist_{leg}",
                stiffness=120.0,
                damping=0.25,
                springlength=[0.0, 0.0220],
                width=0.0018,
            )
            td.wrap_site(f"yoke_oring_post_{leg}")
            td.wrap_site(f"tibia_oring_post_{leg}")

    # PCA9685 channel order: Ch 0..3 = MG996R Hips, Ch 4..7 = SG90 Knees
    for leg in LEGS:
        hip_act = scene.add_actuator(
            name=f"ch_hip_{leg}",
            target=f"hip_yaw_{leg}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        hip_act.set_to_position(kp=6.5, dampratio=1.0)
        hip_act.forcelimited = True
        hip_act.forcerange = [-0.961, 0.961]
        hip_act.ctrllimited = True
        hip_act.ctrlrange = [HIP_MIN_RAD, HIP_MAX_RAD]

    for leg in LEGS:
        knee_act = scene.add_actuator(
            name=f"ch_knee_{leg}",
            target=f"knee_crank_{leg}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        knee_act.set_to_position(kp=2.2, dampratio=1.0)
        knee_act.forcelimited = True
        knee_act.forcerange = [-0.181, 0.181]
        knee_act.ctrllimited = True
        knee_act.ctrlrange = [KNEE_MIN_RAD, KNEE_MAX_RAD]

    return scene


def quat_rotate_inverse_batch(quat_wxyz: np.ndarray, vec: np.ndarray) -> np.ndarray:
    """Rotate 3D world vector `vec (N, 3)` into body frame by conjugate of `quat_wxyz (N, 4)`."""
    w = quat_wxyz[:, 0:1]
    xyz = quat_wxyz[:, 1:4]
    t = 2.0 * np.cross(xyz, vec)
    return vec - w * t + np.cross(xyz, t)


class KottaQuadrupedBatchEnv:
    """Vectorized 50 Hz Residual RL Environment backed by `mujoco.batch.Batch`."""

    def __init__(
        self,
        nsim: int = 256,
        regime: str = "walk_omni",
        sim_dt: float = 0.002,
        control_dt: float = 0.020,
        episode_length_s: float = 10.0,
        enable_domain_rand: bool = True,
        seed: int = 42,
        nthread: int | None = None,
    ) -> None:
        self.nsim = int(nsim)
        self.regime = regime
        self.sim_dt = float(sim_dt)
        self.control_dt = float(control_dt)
        self.decimation = max(1, int(round(self.control_dt / self.sim_dt)))
        self.max_episode_steps = int(round(episode_length_s / self.control_dt))
        self.enable_domain_rand = enable_domain_rand
        self.rng = np.random.default_rng(seed)

        self.spec = build_kotta_rl_spec(sim_dt=self.sim_dt, use_oring=True)
        self.model = self.spec.compile()
        threads = nthread if nthread is not None else min(32, os.cpu_count() or 8)
        self.batch = mj_batch.Batch(self.model, nsim=self.nsim, nthread=threads)

        # Resolve named element IDs once at init
        self.base_body_id = self.model.body("base_link").id
        self.floor_geom_id = self.model.geom("floor").id
        self.foot_geom_ids = [self.model.geom(f"foot_sphere_{l}_collision").id for l in LEGS]
        self.foot_site_ids = [self.model.site(f"foot_center_{l}").id for l in LEGS]
        self.act_qpos_idx = np.array(
            [self.model.jnt_qposadr[self.model.joint(f"hip_yaw_{l}").id] for l in LEGS]
            + [self.model.jnt_qposadr[self.model.joint(f"knee_crank_{l}").id] for l in LEGS],
            dtype=np.int32,
        )
        self.act_dof_idx = np.array(
            [self.model.jnt_dofadr[self.model.joint(f"hip_yaw_{l}").id] for l in LEGS]
            + [self.model.jnt_dofadr[self.model.joint(f"knee_crank_{l}").id] for l in LEGS],
            dtype=np.int32,
        )

        # Bind persistent Batch views
        self.qpos = self.batch.bind("qpos")                  # (N, 23)
        self.qvel = self.batch.bind("qvel")                  # (N, 22)
        self.ctrl = self.batch.bind("ctrl")                  # (N, 8)
        self.sensordata = self.batch.bind("sensordata")      # (N, 6)
        self.act_force = self.batch.bind("actuator_force")   # (N, 8)
        self.xfrc = self.batch.bind("xfrc_applied")          # (N, nbody, 6)
        self.site_xpos = self.batch.bind("site_xpos")        # (N, nsite, 3)
        self.ten_length = self.batch.bind("ten_length")      # (N, 4)

        # Per-world domain randomization buffers
        self.default_base_mass = float(self.model.body_mass[self.base_body_id])
        self.default_base_ipos = self.model.body_ipos[self.base_body_id].copy()
        self.default_tendon_k = self.model.tendon_stiffness.copy()
        self.world_mu = np.full(self.nsim, 0.90, dtype=np.float64)
        self.servo_trim_err = np.zeros((self.nsim, 8), dtype=np.float64)
        self.imu_present_mask = np.ones(self.nsim, dtype=np.float64)
        self.load_sensor_mask = np.ones(self.nsim, dtype=np.float64)
        self.gyro_bias = np.zeros((self.nsim, 3), dtype=np.float64)

        # Episode & controller state buffers
        self.step_count = np.zeros(self.nsim, dtype=np.int32)
        self.cmd_resample_step = np.zeros(self.nsim, dtype=np.int32)
        self.gait_phase = np.zeros(self.nsim, dtype=np.float64)
        self.cmd = np.zeros((self.nsim, 4), dtype=np.float64)      # [vx, vy, wz, height]
        self.skill_id = np.zeros(self.nsim, dtype=np.int32)
        self.sub_center = np.zeros(self.nsim, dtype=np.int32)      # 0=walk, 1=push, 2=spring, 3=dance
        self.q_base = np.zeros((self.nsim, 8), dtype=np.float64)
        self.smooth_target = np.zeros((self.nsim, 8), dtype=np.float64)
        self.slew_ctrl = np.zeros((self.nsim, 8), dtype=np.float64)
        self.prev_slew_knee = np.zeros(self.nsim, dtype=np.float64)
        self.prev_action = np.zeros((self.nsim, 8), dtype=np.float64)
        self.prev2_action = np.zeros((self.nsim, 8), dtype=np.float64)

        # Temporal EMA sensor state (replicated identically on ESP32!)
        self.ema_grav_xy = np.zeros((self.nsim, 2), dtype=np.float64)
        self.ema_az_dyn = np.zeros(self.nsim, dtype=np.float64)
        self.ema_knee_load = np.full(self.nsim, 0.032, dtype=np.float64)

        # External perturbation wrench schedule (in world frame on base_link)
        self.ext_force_target = np.zeros((self.nsim, 6), dtype=np.float64)
        self.ext_force_cur = np.zeros((self.nsim, 6), dtype=np.float64)
        self.pert_end_step = np.zeros(self.nsim, dtype=np.int32)
        self.pert_next_step = np.zeros(self.nsim, dtype=np.int32)

        if self.enable_domain_rand:
            self._apply_model_domain_randomization()

    def _apply_model_domain_randomization(self) -> None:
        """Expand per-world friction, mass, CoM, and O-ring stiffness on `mujoco.batch.Batch`."""
        geom_fric = self.batch.expand("geom_friction")  # (N, ngeom, 3)
        mu = self.rng.uniform(0.32, 1.25, size=(self.nsim,))
        self.world_mu[:] = mu
        geom_fric[:, self.floor_geom_id, 0] = mu
        for fgid in self.foot_geom_ids:
            geom_fric[:, fgid, 0] = mu

        body_mass = self.batch.expand("body_mass")
        # Covers Stage 1 (0.504 kg hub -> 640g total) through Stage 2 RasPi3 (+55g -> 695g) ± margin
        body_mass[:, self.base_body_id] = self.default_base_mass * self.rng.uniform(0.88, 1.16, size=(self.nsim,))

        body_ipos = self.batch.expand("body_ipos")
        body_ipos[:, self.base_body_id, 0] = self.default_base_ipos[0] + self.rng.uniform(-0.006, 0.006, size=(self.nsim,))
        body_ipos[:, self.base_body_id, 1] = self.default_base_ipos[1] + self.rng.uniform(-0.005, 0.005, size=(self.nsim,))
        body_ipos[:, self.base_body_id, 2] = self.default_base_ipos[2] + self.rng.uniform(-0.004, 0.004, size=(self.nsim,))

        ten_k = self.batch.expand("tendon_stiffness")
        k_scale = self.rng.uniform(0.82, 1.18, size=(self.nsim, 1))
        ten_k[:, :] = self.default_tendon_k[None, :] * k_scale

        self.batch.set_const()

    def _assign_sub_centers(self, idx: np.ndarray) -> None:
        n = idx.shape[0]
        if self.regime == "walk_omni":
            self.sub_center[idx] = 0
        elif self.regime == "push_recovery":
            self.sub_center[idx] = 1
        elif self.regime == "spring_compliance":
            self.sub_center[idx] = 2
        elif self.regime == "dance_agile":
            self.sub_center[idx] = 3
        else:  # "unified_all"
            u = self.rng.random(n)
            sc = np.where(u < 0.34, 0, np.where(u < 0.60, 1, np.where(u < 0.80, 2, 3)))
            self.sub_center[idx] = sc

    def _sample_commands(self, idx: np.ndarray) -> None:
        """Sample drone dual-joystick commands `[vx, vy, wz, height]` & `skill_id` for `idx`."""
        n = idx.shape[0]
        if n == 0:
            return
        sc = self.sub_center[idx]
        new_cmd = np.zeros((n, 4), dtype=np.float64)
        new_skill = np.zeros(n, dtype=np.int32)

        for k, wid in enumerate(idx):
            c = int(sc[k])
            r = self.rng.random()
            if c == 0:  # Omni Walk / Trot Specialist
                new_skill[k] = SKILL_OMNI_TROT
                if r < 0.14:
                    # Clean zero-drift stop
                    new_cmd[k] = [0.0, 0.0, 0.0, self.rng.uniform(-0.6, 0.7)]
                elif r < 0.42:
                    # Pure forward/back + mild steering
                    new_cmd[k] = [
                        self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.35, 1.0),
                        0.0,
                        self.rng.uniform(-0.35, 0.35),
                        self.rng.uniform(-0.5, 0.6),
                    ]
                elif r < 0.64:
                    # Pure or dominant lateral crab strafe
                    new_cmd[k] = [
                        self.rng.uniform(-0.25, 0.25),
                        self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.45, 1.0),
                        0.0,
                        self.rng.uniform(-0.3, 0.4),
                    ]
                elif r < 0.80:
                    # Rapid spin in place
                    new_cmd[k] = [
                        0.0,
                        0.0,
                        self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.45, 1.0),
                        self.rng.uniform(-0.4, 0.5),
                    ]
                else:
                    # Full 4D drone dual-stick omni maneuver!
                    new_cmd[k] = [
                        self.rng.uniform(-1.0, 1.0),
                        self.rng.uniform(-0.9, 0.9),
                        self.rng.uniform(-0.9, 0.9),
                        self.rng.uniform(-0.7, 0.7),
                    ]

            elif c == 1:  # Push / Pull Recovery Specialist (both standing & walking!)
                if r < 0.42:
                    new_skill[k] = SKILL_STAND_SPRING if r < 0.22 else SKILL_OMNI_TROT
                    new_cmd[k] = [0.0, 0.0, 0.0, self.rng.uniform(-0.4, 0.4)]
                else:
                    new_skill[k] = SKILL_OMNI_TROT
                    new_cmd[k] = [
                        self.rng.uniform(-0.9, 1.0),
                        self.rng.uniform(-0.6, 0.6),
                        self.rng.uniform(-0.7, 0.7),
                        self.rng.uniform(-0.4, 0.4),
                    ]

            elif c == 2:  # Active Downward-Press Spring Compliance Specialist
                if r < 0.72:
                    new_skill[k] = SKILL_STAND_SPRING
                    new_cmd[k] = [
                        self.rng.uniform(-0.25, 0.25),
                        self.rng.uniform(-0.25, 0.25),
                        self.rng.uniform(-0.30, 0.30),
                        self.rng.uniform(-0.85, 0.85),
                    ]
                else:
                    # Compliant trot while being pressed downward!
                    new_skill[k] = SKILL_OMNI_TROT
                    new_cmd[k] = [
                        self.rng.uniform(-0.6, 0.8),
                        0.0,
                        self.rng.uniform(-0.4, 0.4),
                        self.rng.uniform(-0.7, 0.5),
                    ]

            else:  # Dance & Agile Crawl Specialist
                if r < 0.65:
                    new_skill[k] = SKILL_DANCE
                    new_cmd[k] = [
                        self.rng.uniform(-0.3, 0.9),   # Tempo control
                        0.0,
                        self.rng.uniform(-0.4, 0.4),   # Optional yaw groove
                        self.rng.uniform(-0.3, 0.7),   # Dance bounce amplitude
                    ]
                else:
                    new_skill[k] = SKILL_CRAWL
                    new_cmd[k] = [
                        self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.4, 1.0),
                        0.0,
                        self.rng.uniform(-0.6, 0.6),
                        self.rng.uniform(-0.3, 0.4),
                    ]

        self.cmd[idx] = new_cmd
        self.skill_id[idx] = new_skill
        self.cmd_resample_step[idx] = self.step_count[idx] + self.rng.integers(140, 230, size=n)

    def _update_perturbations(self) -> None:
        """Update 6D external wrenches `xfrc_applied` for push/pull & downward spring training."""
        # Clear expired perturbations
        expired = self.step_count >= self.pert_end_step
        self.ext_force_target[expired] = 0.0

        # Trigger new perturbations on worlds due for a disturbance
        due = np.flatnonzero(self.step_count >= self.pert_next_step)
        for wid in due:
            sc = int(self.sub_center[wid])
            st = int(self.step_count[wid])
            self.ext_force_target[wid] = 0.0

            if sc == 0:
                # Light occasional bumps in walk_omni for baseline robustness
                if self.rng.random() < 0.30:
                    ang = self.rng.uniform(0.0, 2.0 * math.pi)
                    f_xy = self.rng.uniform(0.8, 2.5)
                    self.ext_force_target[wid, 0] = f_xy * math.cos(ang)
                    self.ext_force_target[wid, 1] = f_xy * math.sin(ang)
                    dur = int(self.rng.integers(6, 16))
                    self.pert_end_step[wid] = st + dur
                    self.pert_next_step[wid] = st + dur + int(self.rng.integers(60, 140))
                else:
                    self.pert_next_step[wid] = st + int(self.rng.integers(80, 160))

            elif sc == 1:
                # Push / Pull Specialist: calibrated to KOTTA-mini's orbital-energy tipping transition (1.1..1.85 Ns)!
                ang = self.rng.uniform(0.0, 2.0 * math.pi)
                if self.rng.random() < 0.72:
                    f_mag = self.rng.uniform(6.5, 11.2)
                    dur = int(self.rng.integers(6, 11))  # 0.12 - 0.22s realistic sharp shove!
                else:
                    f_mag = self.rng.uniform(2.8, 5.4)
                    dur = int(self.rng.integers(25, 55))  # 0.50 - 1.10s sustained tether pull!
                fx = f_mag * math.cos(ang)
                fy = f_mag * math.sin(ang)
                fz = self.rng.uniform(-1.5, 0.8)
                z_arm = self.rng.uniform(0.045, 0.058)
                self.ext_force_target[wid] = [fx, fy, fz, -z_arm * fy, z_arm * fx, self.rng.uniform(-0.08, 0.08)]
                self.pert_end_step[wid] = st + dur
                self.pert_next_step[wid] = st + dur + int(self.rng.integers(22, 48))

            elif sc == 2:
                # Spring Compliance Specialist: downward hand press (-1.2N to -6.8N) + off-center eccentricity!
                if self.rng.random() < 0.80:
                    fz = -self.rng.uniform(1.2, 6.8)
                    fx = self.rng.uniform(-1.0, 1.0)
                    fy = self.rng.uniform(-1.0, 1.0)
                    rx = self.rng.uniform(-0.035, 0.035)
                    ry = self.rng.uniform(-0.030, 0.030)
                    # Torque from pressing downward at offset (rx, ry): tau_x = ry * fz, tau_y = -rx * fz
                    dur = int(self.rng.integers(18, 90))  # 0.36s quick press up to 1.80s sustained hold!
                    self.ext_force_target[wid] = [fx, fy, fz, ry * fz, -rx * fz, 0.0]
                    self.pert_end_step[wid] = st + dur
                    # Always leave a clean rebound recovery window (0.5s - 1.2s) after release!
                    self.pert_next_step[wid] = st + dur + int(self.rng.integers(25, 60))
                else:
                    self.pert_next_step[wid] = st + int(self.rng.integers(25, 50))

            else:
                # Dance / Crawl: moderate realistic nudges so dance stays rock-steady!
                if self.rng.random() < 0.35:
                    ang = self.rng.uniform(0.0, 2.0 * math.pi)
                    f_xy = self.rng.uniform(0.8, 2.8)
                    self.ext_force_target[wid, 0] = f_xy * math.cos(ang)
                    self.ext_force_target[wid, 1] = f_xy * math.sin(ang)
                    dur = int(self.rng.integers(6, 14))
                    self.pert_end_step[wid] = st + dur
                    self.pert_next_step[wid] = st + dur + int(self.rng.integers(55, 120))
                else:
                    self.pert_next_step[wid] = st + int(self.rng.integers(70, 140))

        # Smooth 40ms human-hand force ramp (prevents infinite-jerk numerical artifacts)
        self.ext_force_cur += 0.45 * (self.ext_force_target - self.ext_force_cur)
        self.xfrc[:, self.base_body_id, :] = self.ext_force_cur

    def reset(self, env_ids: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
        """Reset all worlds (or subset `env_ids`) and return `(actor_obs, critic_obs)`."""
        if env_ids is None:
            idx = np.arange(self.nsim, dtype=np.int32)
            self.batch.reset()
        else:
            idx = np.asarray(env_ids, dtype=np.int32)
            if idx.size == 0:
                return self._compute_observations()
            self.batch.reset(ids=idx)

        n = idx.size
        self._assign_sub_centers(idx)
        self.step_count[idx] = 0
        self.gait_phase[idx] = self.rng.uniform(0.0, 4.0, size=n)

        # Randomize initial yaw & tiny pose jitter, set neutral standing height
        yaw0 = self.rng.uniform(-math.pi, math.pi, size=n)
        self.qpos[idx, 0] = self.rng.uniform(-0.02, 0.02, size=n)
        self.qpos[idx, 1] = self.rng.uniform(-0.02, 0.02, size=n)
        self.qpos[idx, 2] = 0.0550
        self.qpos[idx, 3] = np.cos(0.5 * yaw0)
        self.qpos[idx, 4] = self.rng.uniform(-0.03, 0.03, size=n)
        self.qpos[idx, 5] = self.rng.uniform(-0.03, 0.03, size=n)
        self.qpos[idx, 6] = np.sin(0.5 * yaw0)
        norm_q = np.linalg.norm(self.qpos[idx, 3:7], axis=1, keepdims=True)
        self.qpos[idx, 3:7] /= np.maximum(norm_q, 1e-8)

        self._sample_commands(idx)
        q0 = compute_prior_targets_batch(self.gait_phase[idx], self.cmd[idx], self.skill_id[idx])
        # Start near neutral stand so robot settles smoothly without air-drop shock
        q_init = np.zeros_like(q0)
        q_init[:, 4:8] = math.radians(4.0)
        self.q_base[idx] = q0
        self.smooth_target[idx] = q_init
        self.slew_ctrl[idx] = q_init
        self.prev_slew_knee[idx] = math.radians(4.0)
        self.ctrl[idx] = q_init
        self.prev_action[idx] = 0.0
        self.prev2_action[idx] = 0.0

        self.ema_grav_xy[idx] = 0.0
        self.ema_az_dyn[idx] = 0.0
        self.ema_knee_load[idx] = 0.0

        self.ext_force_target[idx] = 0.0
        self.ext_force_cur[idx] = 0.0
        self.xfrc[idx, self.base_body_id, :] = 0.0
        self.pert_end_step[idx] = 0
        self.pert_next_step[idx] = self.rng.integers(5, 18, size=n)

        if self.enable_domain_rand:
            self.servo_trim_err[idx] = self.rng.uniform(
                math.radians(-1.6), math.radians(1.6), size=(n, 8)
            )
            self.gyro_bias[idx] = self.rng.uniform(-0.03, 0.03, size=(n, 3))
            # 12% IMU-absent dropout (except pure push/spring specialists where IMU/load is primary, 5%)
            drop_prob = np.where((self.sub_center[idx] == 1) | (self.sub_center[idx] == 2), 0.05, 0.12)
            self.imu_present_mask[idx] = (self.rng.random(n) >= drop_prob).astype(np.float64)
            self.load_sensor_mask[idx] = (self.rng.random(n) >= 0.06).astype(np.float64)
        else:
            self.servo_trim_err[idx] = 0.0
            self.gyro_bias[idx] = 0.0
            self.imu_present_mask[idx] = 1.0
            self.load_sensor_mask[idx] = 1.0

        # Settle 2 substeps on newly reset worlds so sensordata & actuator_force are populated
        self.batch.step(ids=idx)
        self.batch.step(ids=idx)
        return self._compute_observations()

    def _compute_observations(self) -> tuple[np.ndarray, np.ndarray]:
        """Build `(N, 50)` deployable Actor obs and `(N, 78)` privileged Critic obs."""
        quat = self.qpos[:, 3:7]  # [w, x, y, z]
        down_world = np.broadcast_to(np.array([[0.0, 0.0, -1.0]]), (self.nsim, 3))
        proj_grav_true = quat_rotate_inverse_batch(quat, down_world)  # (N, 3)

        lin_vel_body = quat_rotate_inverse_batch(quat, self.qvel[:, 0:3])  # (N, 3)
        ang_vel_body = self.qvel[:, 3:6]                                   # (N, 3)

        imu_gyro_raw = self.sensordata[:, 0:3]
        imu_accel_raw = self.sensordata[:, 3:6]
        # Proper accel + 9.81 * proj_grav = body dynamic linear accel (0 at any static tilt!)
        accel_dyn_true = np.clip(imu_accel_raw + 9.81 * proj_grav_true, -25.0, 25.0)

        if self.enable_domain_rand:
            noisy_grav = proj_grav_true + self.rng.normal(0.0, 0.015, size=(self.nsim, 3))
            noisy_grav /= np.maximum(np.linalg.norm(noisy_grav, axis=1, keepdims=True), 1e-6)
            noisy_gyro = imu_gyro_raw + self.gyro_bias + self.rng.normal(0.0, 0.04, size=(self.nsim, 3))
            noisy_accel = accel_dyn_true + self.rng.normal(0.0, 0.18, size=(self.nsim, 3))
        else:
            noisy_grav = proj_grav_true
            noisy_gyro = imu_gyro_raw
            noisy_accel = accel_dyn_true

        imu_m = self.imu_present_mask[:, None]
        default_grav = np.broadcast_to(np.array([[0.0, 0.0, -1.0]]), (self.nsim, 3))
        obs_grav_raw = np.where(imu_m > 0.5, noisy_grav, default_grav)
        # Center upright [0, 0, -1] to [0, 0, 0] and scale tilt by 2.5x for crisp MLP sensitivity!
        obs_grav = np.stack(
            [obs_grav_raw[:, 0] * 2.5, obs_grav_raw[:, 1] * 2.5, (obs_grav_raw[:, 2] + 1.0) * 2.5],
            axis=1,
        )
        obs_gyro = np.where(imu_m > 0.5, noisy_gyro * 0.35, 0.0)
        obs_accel = np.where(imu_m > 0.5, noisy_accel * 0.15, 0.0)

        # Update temporal EMA state (exact match with ESP32 50 Hz filter!)
        self.ema_grav_xy = 0.85 * self.ema_grav_xy + 0.15 * obs_grav[:, 0:2]
        self.ema_az_dyn = 0.80 * self.ema_az_dyn + 0.20 * obs_accel[:, 2]

        # Exact inertia-compensated external downward load (Newtons / 5.0):
        # sum(foot_touch_forces) - m_nom * imu_proper_az cancels BOTH gravity (6.28N) AND dynamic squat inertia!
        tot_foot_touch_n = np.sum(self.sensordata[:, 6:10], axis=1)
        f_down_raw_n = tot_foot_touch_n - 0.640 * np.clip(imu_accel_raw[:, 2], 0.0, 25.0)
        if self.enable_domain_rand:
            f_down_raw_n = f_down_raw_n + self.rng.normal(0.0, 0.25, size=self.nsim)
        self.ema_knee_load = 0.65 * self.ema_knee_load + 0.35 * f_down_raw_n
        knee_load_excess = np.clip(self.ema_knee_load / 5.0, -0.5, 2.0) * self.load_sensor_mask

        # Skill one-hot (N, 4)
        skill_oh = np.eye(4, dtype=np.float64)[self.skill_id]

        # Clock harmonics (N, 4): 1x stride beat + 0.25x 4-bar phrase
        p1 = 2.0 * np.pi * self.gait_phase
        p4 = 0.5 * np.pi * self.gait_phase
        clock_obs = np.stack([np.sin(p1), np.cos(p1), np.sin(p4), np.cos(p4)], axis=1)

        actor_obs = np.concatenate(
            [
                self.cmd,                           # [0:4]   (4)
                skill_oh,                           # [4:8]   (4)
                clock_obs,                          # [8:12]  (4)
                obs_grav,                           # [12:15] (3)
                obs_gyro,                           # [15:18] (3)
                obs_accel,                          # [18:21] (3)
                self.ema_grav_xy,                   # [21:23] (2)
                self.ema_az_dyn[:, None],           # [23:24] (1)
                knee_load_excess[:, None],          # [24:25] (1)
                self.imu_present_mask[:, None],     # [25:26] (1)
                self.slew_ctrl / 0.80,              # [26:34] (8)
                self.q_base / 0.80,                 # [34:42] (8)
                self.prev_action,                   # [42:50] (8)
            ],
            axis=1,
        ).astype(np.float32)

        # Privileged Critic features (28 extra dims -> 78 total)
        foot_z = np.stack([self.site_xpos[:, sid, 2] for sid in self.foot_site_ids], axis=1)  # (N, 4)
        true_q = self.qpos[:, self.act_qpos_idx]   # (N, 8)
        true_dq = self.qvel[:, self.act_dof_idx]   # (N, 8)
        priv = np.concatenate(
            [
                lin_vel_body * 4.0,                         # (3)
                (self.qpos[:, 2:3] - NOMINAL_Z_M) * 40.0,   # (1)
                (foot_z - 0.0082) * 30.0,                   # (4)
                true_q / 0.80,                              # (8)
                true_dq * 0.15,                             # (8)
                self.ext_force_cur[:, 0:3] * 0.20,          # (3)
                self.world_mu[:, None],                     # (1)
            ],
            axis=1,
        ).astype(np.float32)

        critic_obs = np.concatenate([actor_obs, priv], axis=1)
        return actor_obs, critic_obs

    def step(self, action: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
        """Advance `nsim` worlds by `control_dt = 20 ms` (`decimation` substeps) and auto-reset done worlds."""
        act_clipped = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.step_count += 1

        # Resample drone joystick commands periodically within episode
        resample_ids = np.flatnonzero(self.step_count >= self.cmd_resample_step)
        if resample_ids.size > 0:
            self._sample_commands(resample_ids)

        # Update external push/pull/downward-press wrenches
        self._update_perturbations()

        # Advance gait clock & compute continuous base prior targets
        freq = compute_step_frequency_batch(self.cmd, self.skill_id)
        self.q_base = compute_prior_targets_batch(self.gait_phase, self.cmd, self.skill_id)
        self.gait_phase = np.mod(self.gait_phase + freq * self.control_dt, 4.0)

        # Residual servo command via Orthogonal Walsh-Hadamard Synergy Basis + base prior
        cmd_target = np.clip(
            self.q_base + map_residual_action_batch(act_clipped),
            CTRL_MIN_RAD[None, :],
            CTRL_MAX_RAD[None, :],
        )

        # Physics substeps with realistic 10ms internal servo filter + datasheet slew limit
        alpha = min(1.0, self.sim_dt / 0.010)
        max_delta = MAX_SERVO_VEL[None, :] * self.sim_dt
        for _ in range(self.decimation):
            self.smooth_target += alpha * (cmd_target - self.smooth_target)
            delta = np.clip(self.smooth_target - self.slew_ctrl, -max_delta, max_delta)
            self.slew_ctrl += delta
            self.ctrl[:] = np.clip(
                self.slew_ctrl + self.servo_trim_err,
                CTRL_MIN_RAD[None, :],
                CTRL_MAX_RAD[None, :],
            )
            self.batch.step()

        # Compute rewards & terminations BEFORE overwriting prev_action / resetting done worlds
        rewards, terminated, truncated, metrics = self._compute_rewards_and_dones(act_clipped)
        dones = terminated | truncated

        self.prev2_action[:] = self.prev_action
        self.prev_action[:] = act_clipped

        done_ids = np.flatnonzero(dones)
        if done_ids.size > 0:
            self.reset(done_ids)

        actor_obs, critic_obs = self._compute_observations()
        return (
            actor_obs,
            critic_obs,
            rewards.astype(np.float32),
            dones,
            metrics,
        )

    def _compute_rewards_and_dones(
        self, act_clipped: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
        quat = self.qpos[:, 3:7]
        down_world = np.broadcast_to(np.array([[0.0, 0.0, -1.0]]), (self.nsim, 3))
        proj_grav = quat_rotate_inverse_batch(quat, down_world)
        grav_xy_sq = np.sum(proj_grav[:, 0:2] ** 2, axis=1)

        lin_vel = quat_rotate_inverse_batch(quat, self.qvel[:, 0:3])
        ang_vel = self.qvel[:, 3:6]
        base_z = self.qpos[:, 2]

        # Guard against any numerical NaN
        bad_state = ~np.isfinite(base_z) | ~np.isfinite(grav_xy_sq)
        base_z = np.nan_to_num(base_z, nan=0.0)
        grav_xy_sq = np.nan_to_num(grav_xy_sq, nan=1.0)
        lin_vel = np.nan_to_num(lin_vel, nan=0.0)
        ang_vel = np.nan_to_num(ang_vel, nan=0.0)

        # Target physical velocities & virtual suspension spring height
        is_loco = (self.skill_id == SKILL_OMNI_TROT) | (self.skill_id == SKILL_CRAWL)
        crawl_scale = np.where(self.skill_id == SKILL_CRAWL, 0.55, 1.0)
        target_vx = np.where(is_loco, self.cmd[:, 0] * MAX_LIN_VEL_X * crawl_scale, 0.0)
        target_vy = np.where(self.skill_id == SKILL_OMNI_TROT, self.cmd[:, 1] * MAX_LIN_VEL_Y, 0.0)
        target_wz = np.where(is_loco, self.cmd[:, 2] * MAX_ANG_VEL_Z * crawl_scale, 0.0)

        # Virtual Spring + Athletic Shove-Brace Height Target:
        #   1) Compresses smoothly with downward press (-Fz / 350 N/m)
        #   2) Drops CoG & flares Raptor feet outward when shoved horizontally (f_horiz > 2.5N)!
        fz_down = np.maximum(0.0, -self.ext_force_cur[:, 2])
        f_horiz = np.hypot(self.ext_force_cur[:, 0], self.ext_force_cur[:, 1])
        brace_drop = 0.0016 * np.maximum(0.0, f_horiz - 2.5)
        z_spring_target = np.clip(
            NOMINAL_Z_M + HEIGHT_CMD_SCALE_M * self.cmd[:, 3] - (fz_down / VIRTUAL_SPRING_K) - brace_drop,
            0.0385,
            0.0620,
        )

        # Velocity tracking terms
        err_vxy_sq = (lin_vel[:, 0] - target_vx) ** 2 + (lin_vel[:, 1] - target_vy) ** 2
        err_wz_sq = (ang_vel[:, 2] - target_wz) ** 2
        rew_lin_vel = np.exp(-err_vxy_sq / (0.065 ** 2))
        rew_ang_vel = np.exp(-err_wz_sq / (0.45 ** 2))

        # Height / Active Spring Compliance tracking (multi-scale wide + sharp potential + L1 slope!)
        err_z = np.abs(base_z - z_spring_target)
        rew_spring_z = (
            0.55 * np.exp(-((base_z - z_spring_target) ** 2) / (0.015 ** 2))
            + 0.45 * np.exp(-((base_z - z_spring_target) ** 2) / (0.0042 ** 2))
            - 16.0 * err_z
        )

        # Attitude & stability terms
        # In SKILL_STAND_SPRING, cmd[:,0]/cmd[:,1] intentionally pitch/roll slightly (~5 deg)
        is_stand = self.skill_id == SKILL_STAND_SPRING
        is_dance = self.skill_id == SKILL_DANCE
        desired_gx = np.where(is_stand, -0.08 * self.cmd[:, 0], 0.0)
        desired_gy = np.where(is_stand, 0.08 * self.cmd[:, 1], 0.0)
        # In Dance Bar 3 [3..4), play-bow intentionally pitches nose down slightly
        p4 = np.mod(self.gait_phase, 4.0)
        bow_gx = np.where(is_dance & (p4 >= 3.0) & (p4 < 3.5), 0.12 * np.sin(2.0 * np.pi * (p4 - 3.0)), 0.0)
        desired_gx = desired_gx + bow_gx
        tilt_err_sq = (proj_grav[:, 0] - desired_gx) ** 2 + (proj_grav[:, 1] - desired_gy) ** 2
        # Multi-scale upright reward: strong gradient even at large 25..55 deg shove tilts!
        rew_upright = (
            0.55 * np.exp(-tilt_err_sq / 0.22)
            + 0.45 * np.exp(-tilt_err_sq / 0.030)
            - 1.8 * tilt_err_sq
        )

        # Dance expressive foot-salute & rhythm bonus
        fr_foot_z = self.site_xpos[:, self.foot_site_ids[1], 2]
        in_salute = is_dance & (p4 >= 1.15) & (p4 <= 1.85)
        salute_clear = np.clip((fr_foot_z - 0.018) / 0.014, 0.0, 1.0)
        rew_dance = np.where(in_salute, 1.2 * salute_clear, np.where(is_dance, 0.6 * rew_upright, 0.0))

        # Smoothness, SG90 gear protection, and residual prior anchor
        act_rate_sq = np.sum((act_clipped - self.prev_action) ** 2, axis=1)
        act_accel_sq = np.sum((act_clipped - 2.0 * self.prev_action + self.prev2_action) ** 2, axis=1)
        act_mag_sq = np.sum(act_clipped ** 2, axis=1)

        sg90_norm_load = np.max(np.abs(self.act_force[:, 4:8]), axis=1) / 0.181
        sg90_overload = np.maximum(0.0, sg90_norm_load - 0.86) ** 2

        # Under active push/press disturbance, relax residual penalty so policy uses full stroke!
        has_disturb = (np.linalg.norm(self.ext_force_cur[:, 0:3], axis=1) > 0.8)
        res_weight = np.where(self.sub_center == 2, 0.001, np.where(has_disturb, 0.004, 0.045))
        rate_weight = np.where(self.sub_center == 2, 0.015, 0.032)

        # Center-specific reward weighting (normalized cleanly per step * control_dt)
        sc = self.sub_center
        w_vel = np.where(sc == 0, 3.8, np.where(sc == 1, 2.4, np.where(sc == 2, 1.2, 2.5)))
        w_wz = np.where(sc == 0, 2.2, np.where(sc == 1, 1.5, np.where(sc == 2, 1.0, 1.6)))
        w_spring = np.where(sc == 2, 6.5, np.where(sc == 1, 1.8, 1.2))
        w_up = np.where(sc == 1, 3.8, np.where(sc == 2, 2.8, 1.8))

        # Extra damping penalty on vertical bounce; allow brisk spring yield when target moves!
        vz_pen = np.where(sc == 2, 0.15 * (lin_vel[:, 2] ** 2), 1.4 * np.where(is_dance, 0.1, 1.0) * (lin_vel[:, 2] ** 2))
        wxy_pen = np.where(is_dance, 0.015, 0.05) * np.sum(ang_vel[:, 0:2] ** 2, axis=1)

        # Belly bottom-out penalty (keel is 17.5mm below base_link -> base_z < 0.030m is near-touch)
        belly_pen = np.where(base_z < 0.031, 4.0, 0.0)

        step_rew = (
            w_vel * rew_lin_vel
            + w_wz * rew_ang_vel
            + w_spring * rew_spring_z
            + w_up * rew_upright
            + rew_dance
            + 0.35  # Alive bonus (kept modest so policy never freezes!)
            - vz_pen
            - wxy_pen
            - rate_weight * act_rate_sq
            - 0.012 * act_accel_sq
            - res_weight * act_mag_sq
            - 1.20 * sg90_overload
            - belly_pen
        ) * self.control_dt

        # Termination: fallen (> 62 deg tilt => proj_grav_z > -0.47) or collapsed (< 22 mm)
        terminated = bad_state | (proj_grav[:, 2] > -0.47) | (base_z < 0.022)
        step_rew = np.where(terminated, step_rew - 5.5, step_rew)
        truncated = self.step_count >= self.max_episode_steps

        metrics: dict[str, float] = {
            "rew_mean": float(np.mean(step_rew) / self.control_dt),
            "vel_xy_err_mms": float(np.mean(np.sqrt(err_vxy_sq)) * 1000.0),
            "wz_err_rads": float(np.mean(np.abs(ang_vel[:, 2] - target_wz))),
            "spring_z_err_mm": float(np.mean(err_z) * 1000.0),
            "tilt_deg": float(np.mean(np.degrees(np.arcsin(np.clip(np.sqrt(grav_xy_sq), 0.0, 1.0))))),
            "sg90_peak_pct": float(np.mean(sg90_norm_load) * 100.0),
            "fall_rate": float(np.mean(terminated.astype(np.float64))),
        }
        return step_rew, terminated, truncated, metrics
