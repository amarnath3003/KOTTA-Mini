"""Simulation-side MuJoCo Studio plugin for KOTTA-mini V3 (hot-reloaded on save).

Loads urdf/kotta_mini_v3.urdf directly via MjSpec.from_file, adds floating-base
physics (or an optional benchtop suspension rack), closes all four 2.01:1 4-bar
linkages at Rocker Pin C via mjEQ_CONNECT, models real MG996R & SG90 @ 5.20V
torque/speed limits at 50 Hz PWM update rate, and streams telemetry to Studio.
"""

from __future__ import annotations

import importlib
import math
import os
from pathlib import Path

import kotta_gaits
import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

SIM_DIR = Path(os.path.abspath(__file__)).parent
ROOT_DIR = SIM_DIR.parent
URDF_PATH = ROOT_DIR / "urdf" / "kotta_mini_v3.urdf"
SCENE_XML = SIM_DIR / "scene.xml"
LEGS = ("fl", "fr", "rl", "rr")

# Real servo slew rates @ 5.20V: MG996R = 0.17s/60deg (6.16 rad/s), SG90 = 0.11s/60deg (9.52 rad/s)
MG996R_MAX_VEL = 6.16
SG90_MAX_VEL = 9.52
PWM_DT = 0.020  # 50 Hz PCA9685 servo refresh period


def _quat_to_rpy_deg(quat_wxyz: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


class SimPlugin(plugin.SimPlugin):
    """KOTTA-mini V3 closed-loop 4-bar physics digital twin & 50 Hz gait controller."""

    # Gait state (class-level defaults survive Studio hot-reload swaps!)
    running: bool = True
    mode_idx: int = 0
    freq_hz: float = 1.85
    stride_deg: float = 18.0
    lift_deg: float = 34.0
    stance_trim_deg: float = 4.0
    direction: float = 1.0
    turn_bias: float = 0.0
    manual_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    # Testbed structural toggles
    suspend_on_rack: bool = False
    add_rpi3_stage2: bool = False
    use_oring_assist: bool = True
    floor_friction: float = 0.90

    # Internal runtime state
    spec: mujoco.MjSpec | None = None
    gait_phase: float = 0.0
    last_pwm_time: float = -1.0
    reset_requested: bool = False
    cmd_target: np.ndarray | None = None
    smooth_target: np.ndarray | None = None
    slew_ctrl: np.ndarray | None = None

    def build_spec(self) -> mujoco.MjSpec:
        """Build complete physics scene directly from urdf/kotta_mini_v3.urdf."""
        scene = mujoco.MjSpec.from_file(str(URDF_PATH))
        scene.modelname = "kotta_mini_v3_scene"
        scene.option.timestep = 0.001
        scene.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        scene.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        scene.option.impratio = 5.0

        # Remove linear URDF <mimic> equalities so exact 3D closed-loop 4-bar mjEQ_CONNECT governs
        for eq in list(scene.equalities):
            scene.delete(eq)

        # Studio lighting, skybox, and metric checker floor (10 cm squares)
        scene.visual.headlight.diffuse = [0.65, 0.65, 0.68]
        scene.visual.headlight.ambient = [0.32, 0.34, 0.38]
        scene.visual.headlight.specular = [0.15, 0.15, 0.15]
        scene.visual.global_.azimuth = 140.0
        scene.visual.global_.elevation = -22.0
        scene.stat.extent = 0.45
        scene.stat.center = [0.05, 0.0, 0.04]

        scene.add_texture(
            type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
            builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
            rgb1=[0.22, 0.30, 0.42],
            rgb2=[0.05, 0.07, 0.10],
            width=512,
            height=3072,
        )
        scene.add_texture(
            name="grid_tex",
            type=mujoco.mjtTexture.mjTEXTURE_2D,
            builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
            mark=mujoco.mjtMark.mjMARK_EDGE,
            rgb1=[0.18, 0.22, 0.27],
            rgb2=[0.13, 0.16, 0.20],
            markrgb=[0.36, 0.42, 0.50],
            width=512,
            height=512,
        )
        mat = scene.add_material(
            name="grid_mat",
            texrepeat=[10, 10],
            texuniform=True,
            reflectance=0.12,
        )
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid_tex"

        world = scene.worldbody
        world.add_light(pos=[0.4, -0.6, 1.8], dir=[-0.2, 0.3, -1.0], diffuse=[0.8, 0.8, 0.8])
        world.add_light(pos=[-0.6, 0.6, 1.5], dir=[0.3, -0.3, -1.0], diffuse=[0.35, 0.38, 0.45])

        # Disable internal self-collision bitmasks except foot spheres & belly keel against floor
        for g in scene.geoms:
            is_collision = g.name.endswith("_collision")
            if is_collision:
                g.group = 3  # Hide simplified collision primitives so sculpted CAD meshes shine
                if "foot_sphere_" in g.name:
                    g.contype = 1
                    g.conaffinity = 1
                    g.condim = 6
                    g.friction = [self.floor_friction, 0.004, 0.001]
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

        # Add floor after filtering robot geoms so floor keeps contype=1, conaffinity=1, group=0
        world.add_geom(
            name="floor",
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            size=[0.0, 0.0, 0.05],
            material="grid_mat",
            friction=[self.floor_friction, 0.005, 0.001],
            condim=6,
            contype=1,
            conaffinity=1,
        )

        # Real servo reflected rotor inertia (armature)
        for j in scene.joints:
            if "hip_yaw" in j.name:
                j.armature = 0.0018
            elif "knee_crank" in j.name:
                j.armature = 0.0004
            else:
                j.armature = 0.00004

        base_body = scene.body("base_link")
        # Optional Stage 2 upgrade: Raspberry Pi 3 Model B (+45g + dedicated mini buck +10g) on dorsal standoffs
        if self.add_rpi3_stage2:
            rpi = base_body.add_body(name="stage2_rpi3", pos=[-0.005, 0.0, 0.0465])
            rpi.mass = 0.0550
            rpi.inertia = [1.5e-5, 3.3e-5, 4.7e-5]
            rpi.add_geom(
                name="rpi3_board_visual",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[0.0425, 0.0280, 0.0080],
                rgba=[0.12, 0.55, 0.28, 0.95],
                contype=0,
                conaffinity=0,
            )

        # Position robot in world: neutral foot bottom is Z=-0.05420 m in base_link
        spawn_z = 0.1250 if self.suspend_on_rack else 0.0550
        base_body.pos = [0.0, 0.0, spawn_z]
        if not self.suspend_on_rack:
            base_body.add_freejoint(name="floating_base")

        # Built-in close-up tracking cameras on base_link (horizon-stabilized TRACKCOM)
        base_body.add_camera(
            name="closeup_iso_follow",
            mode=mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM,
            pos=[0.19, -0.19, 0.11],
            xyaxes=[0.7071, 0.7071, 0.0, -0.32, 0.32, 0.89],
            fovy=42.0,
        )
        base_body.add_camera(
            name="closeup_front_inout",
            mode=mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM,
            pos=[0.24, 0.0, 0.06],
            xyaxes=[0.0, 1.0, 0.0, -0.24, 0.0, 0.97],
            fovy=40.0,
        )
        base_body.add_camera(
            name="closeup_side_4bar",
            mode=mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM,
            pos=[0.02, -0.23, 0.05],
            xyaxes=[1.0, 0.0, 0.0, 0.0, 0.21, 0.98],
            fovy=38.0,
        )

        # Add closed-loop 4-bar mjEQ_CONNECT at Rocker Pin C + tracking sites + 8 real servos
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
            tib_body.add_site(
                name=f"foot_center_{leg}",
                pos=[0.03800, 0.0, -0.05200],
                size=[0.0025],
                rgba=[0.95, 0.55, 0.12, 0.0],
            )
            tib_body.add_site(
                name=f"tibia_pin_c_{leg}",
                pos=[0.0, side_sign * 0.01220, 0.02100],
                size=[0.0015],
                rgba=[1, 0, 0, 0],
            )
            scene.body(f"tie_rod_{leg}").add_site(
                name=f"tierod_pin_c_{leg}",
                pos=[0.02300, 0.0, 0.01055],
                size=[0.0015],
                rgba=[0, 1, 0, 0],
            )

            # Optional V4 Passive Nitrile O-Ring Gravity-Assist Tendon (ID 22mm x CS 2.0mm)
            # Stretched across the molded V4 PLA posts on the non-linkage side (-Y on Type A, +Y on Type B)
            out_y = -side_sign
            scene.body(f"hip_yoke_{leg}").add_site(
                name=f"yoke_oring_post_{leg}",
                pos=[0.04250, out_y * 0.01080, -0.01050],
                size=[0.0022],
                rgba=[0.95, 0.50, 0.12, 0.95 if self.use_oring_assist else 0.0],
            )
            tib_body.add_site(
                name=f"tibia_oring_post_{leg}",
                pos=[0.01500, out_y * 0.00520, -0.01000],
                size=[0.0022],
                rgba=[0.95, 0.50, 0.12, 0.95 if self.use_oring_assist else 0.0],
            )
            if self.use_oring_assist:
                td = scene.add_tendon(
                    name=f"oring_assist_{leg}",
                    stiffness=120.0,
                    damping=0.25,
                    springlength=[0.0, 0.0220],
                    width=0.0018,
                    rgba=[0.96, 0.46, 0.10, 0.92],
                )
                td.wrap_site(f"yoke_oring_post_{leg}")
                td.wrap_site(f"tibia_oring_post_{leg}")

        # Add actuators in exact PCA9685 channel order: Ch 0..3 = Hips, Ch 4..7 = SG90 Knees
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
            hip_act.ctrlrange = [math.radians(-45.0), math.radians(45.0)]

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
            knee_act.ctrlrange = [math.radians(-40.0), math.radians(50.0)]

        return scene

    def _reset_controller_buffers(self) -> None:
        self.gait_phase = 0.0
        self.last_pwm_time = -1.0
        self.cmd_target = np.zeros(8, dtype=np.float64)
        self.smooth_target = np.zeros(8, dtype=np.float64)
        self.slew_ctrl = np.zeros(8, dtype=np.float64)

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        importlib.reload(kotta_gaits)
        self.spec = self.build_spec()
        self.handle.set_model(self.spec, watch=[str(URDF_PATH), str(SIM_DIR / "kotta_gaits.py")])
        return True

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        if self.reset_requested or self.slew_ctrl is None:
            self.reset_requested = False
            mujoco.mj_resetData(event.model, event.data)
            mujoco.mj_forward(event.model, event.data)
            self._reset_controller_buffers()

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @messages.handler
    def on_gait_config(self, snapshot: user_messages.GaitConfig) -> None:
        self.running = snapshot.running
        self.mode_idx = snapshot.mode_idx
        self.freq_hz = snapshot.freq_hz
        self.stride_deg = snapshot.stride_deg
        self.lift_deg = snapshot.lift_deg
        self.stance_trim_deg = snapshot.stance_trim_deg
        self.direction = snapshot.direction
        self.turn_bias = snapshot.turn_bias
        self.manual_deg = snapshot.manual_deg

    @messages.handler
    def on_testbed_config(self, snapshot: user_messages.TestbedConfig) -> None:
        self.suspend_on_rack = snapshot.suspend_on_rack
        self.add_rpi3_stage2 = snapshot.add_rpi3_stage2
        self.use_oring_assist = snapshot.use_oring_assist
        self.floor_friction = snapshot.floor_friction
        self.reset_requested = True
        self.handle.reload()

    @messages.handler
    def on_reset_robot(self, event: user_messages.ResetRobotEvent) -> None:
        del event
        if self.handle.model is not None and self.handle.data is not None:
            mujoco.mj_resetData(self.handle.model, self.handle.data)
            mujoco.mj_forward(self.handle.model, self.handle.data)
            self._reset_controller_buffers()

    @messages.handler
    def on_bake_scene(self, event: user_messages.BakeSceneEvent) -> None:
        del event
        if self.spec is None:
            return
        SCENE_XML.write_text(self.spec.to_xml(), encoding="utf-8")
        self.handle.dispatch(messages.LoadModelEvent(path=str(SCENE_XML)))

    @messages.handler
    def on_pre_step(self, event: messages.PreStepEvent) -> None:
        model, data = event.model, event.data
        if model.nu < 8:
            return
        if self.cmd_target is None or self.smooth_target is None or self.slew_ctrl is None or data.time < self.last_pwm_time:
            self._reset_controller_buffers()

        dt = float(model.opt.timestep)
        # Soft start over first 0.25s so robot settles gently on floor before stepping
        warmup = min(1.0, float(data.time) / 0.25)

        if self.running:
            self.gait_phase = (self.gait_phase + self.freq_hz * dt) % 4.0

        # Sample new servo targets at 50 Hz (matching real ESP32 -> PCA9685 I2C bus!)
        if self.last_pwm_time < 0.0 or (data.time - self.last_pwm_time) >= PWM_DT - 1e-6:
            self.last_pwm_time = float(data.time)
            hips_rad, knees_rad = kotta_gaits.compute_servo_targets(
                mode_idx=self.mode_idx,
                gait_phase=self.gait_phase,
                freq_hz=self.freq_hz,
                stride_deg=self.stride_deg * warmup,
                lift_deg=self.lift_deg * warmup,
                stance_trim_deg=self.stance_trim_deg * warmup,
                direction=self.direction,
                turn_bias=self.turn_bias,
                manual_deg=self.manual_deg,
            )
            self.cmd_target[0:4] = hips_rad
            self.cmd_target[4:8] = knees_rad

        # Realistic internal servo control-loop smoothing (tau = 10ms) + datasheet angular slew limit
        alpha = min(1.0, dt / 0.010)
        self.smooth_target = self.smooth_target + alpha * (self.cmd_target - self.smooth_target)
        max_step = np.array([MG996R_MAX_VEL] * 4 + [SG90_MAX_VEL] * 4) * dt
        delta = np.clip(self.smooth_target - self.slew_ctrl, -max_step, max_step)
        self.slew_ctrl = self.slew_ctrl + delta
        data.ctrl[0:8] = self.slew_ctrl

    @messages.handler
    def on_post_step(self, event: messages.PostStepEvent) -> None:
        model, data = event.model, event.data
        if model.nu < 8:
            return

        base_body = data.body("base_link")
        pos_mm = tuple(float(v * 1000.0) for v in base_body.xpos)
        vel_mms = tuple(float(v * 1000.0) for v in base_body.cvel[3:6])
        rpy_deg = _quat_to_rpy_deg(base_body.xquat)

        hip_deg = tuple(float(math.degrees(data.joint(f"hip_yaw_{l}").qpos[0])) for l in LEGS)
        crank_deg = tuple(float(math.degrees(data.joint(f"knee_crank_{l}").qpos[0])) for l in LEGS)
        tibia_deg = tuple(float(math.degrees(data.joint(f"knee_tibia_{l}").qpos[0])) for l in LEGS)

        act_frc = np.abs(data.actuator_force[0:8])
        peak_mg = float(act_frc[0:4].max())
        peak_sg = float(act_frc[4:8].max())

        pin_errs = [
            float(np.linalg.norm(data.site(f"tierod_pin_c_{l}").xpos - data.site(f"tibia_pin_c_{l}").xpos) * 1000.0)
            for l in LEGS
        ]
        foot_pos = tuple(
            tuple(float(c) for c in data.site(f"foot_center_{l}").xpos.copy())
            for l in LEGS
        )

        self.handle.send_to_viewer(
            user_messages.RobotTelemetry(
                sim_time=float(data.time),
                total_mass_g=float(model.body_subtreemass[0] * 1000.0),
                base_xyz_mm=pos_mm,
                base_vel_mms=vel_mms,
                rpy_deg=rpy_deg,
                hip_deg=hip_deg,
                crank_deg=crank_deg,
                tibia_deg=tibia_deg,
                peak_sg90_nm=peak_sg,
                peak_mg996r_nm=peak_mg,
                pin_c_max_err_mm=max(pin_errs),
                foot_pos_m=foot_pos,
            )
        )
