"""Viewer-side Dear ImGui Studio plugin for KOTTA-mini V4 (Interactive Drone Deck & RL Lab).

Provides:
  1. Two interactive 2D circular Drone Thumbstick pads (Left Stick: Turn/Height,
     Right Stick: Fwd/Crab) draggable directly with the mouse!
  2. Live Keyboard Flight Controls (`W/S` Fwd/Rev, `A/D` Crab L/R, `Q/E` Turn CCW/CW,
     `Up/Down` Height, `1..4` Skills, hold `P` to press downward `-4.8 N` & watch O-ring
     spring rebound on release, `K` for `8.5 N` lateral shove, `X` to zero sticks).
  3. Instant A/B switching between Unified Residual PPO (`kotta_rl_policy_weights.npz`)
     and Classic V3 Open-Loop Gaits, plus 3D foot-arc trails and 3D force arrows.
"""

from __future__ import annotations

import collections
import importlib
import math
import os
import pathlib

import kotta_gaits
import kotta_rl_runtime
import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins
import numpy as np

imgui = app_plugins.imgui

WORKSPACE_DIR = pathlib.Path(os.path.abspath(__file__)).parent
LEG_LABELS = ("FL (Ch 0/4)", "FR (Ch 1/5)", "RL (Ch 2/6)", "RR (Ch 3/7)")
TRAIL_COLORS = (
    (0.20, 0.85, 0.98, 0.85),  # FL: Cyan
    (0.98, 0.58, 0.16, 0.85),  # FR: Amber
    (0.32, 0.92, 0.48, 0.85),  # RL: Green
    (0.95, 0.35, 0.85, 0.85),  # RR: Magenta
)
MAX_TRAIL_PTS = 55


def build_thumbstick_pad_gui(
    widget_id: str,
    val_x: float,
    val_y: float,
    auto_spring_center: bool,
    pad_size: float = 108.0,
) -> tuple[bool, float, float]:
    """Stateless immediate-mode 2D circular drone thumbstick widget.

    Convention:
      `val_x` in [-1, +1] (+1 = stick pushed LEFT / +CCW or +Y Left; screen X = -val_x)
      `val_y` in [-1, +1] (+1 = stick pushed UP / +Fwd or +Tall; screen Y = -val_y)
    """
    p0 = imgui.GetCursorScreenPos()
    imgui.InvisibleButton(widget_id, imgui.Vec2(pad_size, pad_size))
    active = imgui.IsItemActive()
    hovered = imgui.IsItemHovered()

    cx = float(p0.x) + pad_size * 0.5
    cy = float(p0.y) + pad_size * 0.5
    radius = pad_size * 0.41
    changed = False

    if active:
        mp = imgui.GetMousePos()
        nx = (float(mp.x) - cx) / max(radius, 1.0)
        ny = -(float(mp.y) - cy) / max(radius, 1.0)
        mag = math.hypot(nx, ny)
        if mag > 1.0:
            nx /= mag
            ny /= mag
        new_vx, new_vy = -nx, ny
        if abs(new_vx - val_x) > 1e-3 or abs(new_vy - val_y) > 1e-3:
            val_x, val_y = new_vx, new_vy
            changed = True
    elif auto_spring_center and (abs(val_x) > 1e-3 or abs(val_y) > 1e-3):
        val_x *= 0.72
        val_y *= 0.72
        if abs(val_x) < 0.015:
            val_x = 0.0
        if abs(val_y) < 0.015:
            val_y = 0.0
        changed = True

    dl = imgui.GetWindowDrawList()
    col_bg = imgui.GetColorU32(imgui.Col.FrameBg, 1.0)
    col_ring = imgui.GetColorU32(imgui.Col.Border, 1.0)
    col_grid = imgui.GetColorU32(imgui.Col.TextDisabled, 0.45)
    col_knob = imgui.GetColorU32(
        imgui.Col.SliderGrabActive if (active or hovered) else imgui.Col.SliderGrab, 1.0
    )

    center_v = imgui.Vec2(cx, cy)
    dl.AddCircleFilled(center_v, radius + 7.0, col_bg, 36)
    dl.AddCircle(center_v, radius + 7.0, col_ring, 36, 1.6)
    dl.AddCircle(center_v, radius * 0.5, col_grid, 28, 1.0)
    dl.AddLine(imgui.Vec2(cx - radius, cy), imgui.Vec2(cx + radius, cy), col_grid, 1.0)
    dl.AddLine(imgui.Vec2(cx, cy - radius), imgui.Vec2(cx, cy + radius), col_grid, 1.0)

    kx = cx - float(val_x) * radius
    ky = cy - float(val_y) * radius
    knob_v = imgui.Vec2(kx, ky)
    dl.AddLine(center_v, knob_v, col_ring, 2.2)
    dl.AddCircleFilled(knob_v, 11.5, col_knob, 24)

    return changed, float(val_x), float(val_y)


class ViewerPlugin(plugin.ViewerPlugin):
    """KOTTA-mini V4 Interactive Drone Dual-Joystick, Keyboard & Perturbation Lab UI."""

    window_open: bool = True
    running: bool = True
    use_rl_policy: bool = True
    rl_skill_id: int = 0
    joy_vx: float = 0.0
    joy_vy: float = 0.0
    joy_wz: float = 0.0
    joy_height: float = 0.0
    auto_center_sticks: bool = False
    enable_wasd_keys: bool = True
    key_p_was_down: bool = False
    rl_gain: float = 1.0
    imu_connected: bool = True
    held_press_n: float = 0.0

    # Classic Open-Loop Gait Lab state
    mode_idx: int = 0
    freq_hz: float = 1.85
    stride_deg: float = 18.0
    lift_deg: float = 34.0
    stance_trim_deg: float = 4.0
    direction: float = 1.0
    turn_bias: float = 0.0
    manual_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    suspend_on_rack: bool = False
    add_rpi3_stage2: bool = False
    use_oring_assist: bool = True
    floor_friction: float = 0.90
    show_foot_trails: bool = True

    follow_cam: bool = True
    cam_distance: float = 0.25
    cam_azimuth: float = 135.0
    cam_elevation: float = -20.0
    cam_initialized: bool = False

    telemetry: user_messages.RobotTelemetry = user_messages.RobotTelemetry()
    trails: tuple[collections.deque, ...] | None = None
    last_trail_time: float = -1.0

    def _ensure_trails(self) -> tuple[collections.deque, ...]:
        if self.trails is None:
            self.trails = tuple(collections.deque(maxlen=MAX_TRAIL_PTS) for _ in range(4))
        return self.trails

    def _send_gait(self) -> None:
        self.viewer.send_to_sim(
            user_messages.GaitConfig(
                running=self.running,
                use_rl_policy=self.use_rl_policy,
                rl_skill_id=self.rl_skill_id,
                joy_vx=self.joy_vx,
                joy_vy=self.joy_vy,
                joy_wz=self.joy_wz,
                joy_height=self.joy_height,
                rl_gain=self.rl_gain,
                imu_connected=self.imu_connected,
                held_press_n=self.held_press_n,
                mode_idx=self.mode_idx,
                freq_hz=self.freq_hz,
                stride_deg=self.stride_deg,
                lift_deg=self.lift_deg,
                stance_trim_deg=self.stance_trim_deg,
                direction=self.direction,
                turn_bias=self.turn_bias,
                manual_deg=self.manual_deg,
            )
        )

    def _send_testbed(self) -> None:
        if self.trails is not None:
            for q in self.trails:
                q.clear()
        self.viewer.send_to_sim(
            user_messages.TestbedConfig(
                suspend_on_rack=self.suspend_on_rack,
                add_rpi3_stage2=self.add_rpi3_stage2,
                use_oring_assist=self.use_oring_assist,
                floor_friction=self.floor_friction,
            )
        )

    @messages.handler
    def on_telemetry(self, snapshot: user_messages.RobotTelemetry) -> None:
        if snapshot.sim_time < self.last_trail_time:
            for q in self._ensure_trails():
                q.clear()
            self.last_trail_time = -1.0
        self.telemetry = snapshot
        if self.show_foot_trails and (snapshot.sim_time - self.last_trail_time) >= 0.018:
            self.last_trail_time = snapshot.sim_time
            trails = self._ensure_trails()
            for i in range(4):
                trails[i].append(snapshot.foot_pos_m[i])

    def _apply_follow_camera(self, set_angles: bool = True) -> None:
        model = getattr(self.viewer, "model", None)
        if model is None or model.nbody < 2:
            return
        cam = self.viewer.camera
        if self.follow_cam:
            base_id = model.body("base_link").id
            cam.type = int(mujoco.mjtCamera.mjCAMERA_TRACKING)
            cam.trackbodyid = int(base_id)
            cam.fixedcamid = -1
            if set_angles:
                cam.distance = float(self.cam_distance)
                cam.azimuth = float(self.cam_azimuth)
                cam.elevation = float(self.cam_elevation)
            self.viewer.camera_index = app_plugins.ux.TRACKING_CAMERA_IDX
        else:
            cam.type = int(mujoco.mjtCamera.mjCAMERA_FREE)
            cam.trackbodyid = -1
            cam.fixedcamid = -1
            self.viewer.camera_index = app_plugins.ux.TUMBLE_CAMERA_IDX

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        del event
        if self.follow_cam:
            self._apply_follow_camera(set_angles=not self.cam_initialized)
            self.cam_initialized = True
        self._send_gait()

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            importlib.reload(kotta_rl_runtime)
            self.telemetry = user_messages.RobotTelemetry()
            self.cam_initialized = False
            self._apply_follow_camera(set_angles=True)
            self.cam_initialized = True
            self._send_gait()

    @messages.handler
    def on_update(self, event: messages.UpdateEvent) -> None:
        del event
        if not self.cam_initialized and self.follow_cam:
            self._apply_follow_camera(set_angles=True)
            self.cam_initialized = True

        extra = self.viewer.extra_geoms
        ident = np.eye(3, dtype=np.float64).flatten()

        if self.show_foot_trails and self.trails is not None:
            for leg_idx, q in enumerate(self.trails):
                pts = list(q)
                n = len(pts)
                r, g, b, base_a = TRAIL_COLORS[leg_idx]
                for k, pt in enumerate(pts):
                    frac = (k + 1) / max(1, n)
                    geom = mujoco.MjvGeom()
                    mujoco.mjv_initGeom(
                        geom,
                        mujoco.mjtGeom.mjGEOM_SPHERE,
                        np.array([0.0016 + 0.0014 * frac, 0.0, 0.0], dtype=np.float64),
                        np.array(pt, dtype=np.float64),
                        ident,
                        np.array([r, g, b, base_a * frac], dtype=np.float32),
                    )
                    extra.append(geom)

        f_xyz = getattr(self.telemetry, "active_force_xyz_n", (0.0, 0.0, 0.0))
        f_vec = np.array(f_xyz, dtype=np.float64)
        f_mag = float(np.linalg.norm(f_vec))
        if f_mag > 0.25:
            b_pos = np.array(self.telemetry.base_xyz_mm, dtype=np.float64) * 0.001
            tip = b_pos + np.array([0.0, 0.0, 0.038])
            arrow_len = min(0.14, 0.025 + 0.012 * f_mag)
            tail = tip - (f_vec / f_mag) * arrow_len
            arrow = mujoco.MjvGeom()
            mujoco.mjv_initGeom(
                arrow,
                mujoco.mjtGeom.mjGEOM_ARROW,
                np.zeros(3, dtype=np.float64),
                np.zeros(3, dtype=np.float64),
                ident,
                np.array([1.0, 0.28, 0.18, 0.92], dtype=np.float32),
            )
            mujoco.mjv_connector(arrow, mujoco.mjtGeom.mjGEOM_ARROW, 0.0045, tail, tip)
            extra.append(arrow)

    def _poll_keyboard_drone_controls(self) -> bool:
        """Poll WASD / Q-E / Up-Down / P / K / X keys when no text widget captures keyboard."""
        if not self.enable_wasd_keys or not self.use_rl_policy:
            return False
        if imgui.GetIO().WantCaptureKeyboard:
            return False

        changed = False
        K = imgui.Key

        def _down(name: str) -> bool:
            k = getattr(K, name, None)
            return bool(imgui.IsKeyDown(k)) if k is not None else False

        def _pressed(name: str) -> bool:
            k = getattr(K, name, None)
            return bool(imgui.IsKeyPressed(k, False)) if k is not None else False

        # Skill hotkeys 1..4
        for idx, kname in enumerate(("N1", "N2", "N3", "N4")):
            if _pressed(kname) and self.rl_skill_id != idx:
                self.rl_skill_id = idx
                changed = True

        # X = Stop / Zero all joysticks immediately
        if _pressed("X"):
            self.joy_vx = self.joy_vy = self.joy_wz = self.joy_height = 0.0
            self.held_press_n = 0.0
            changed = True

        # K = Instant 8.5 N lateral shove test
        if _pressed("K"):
            self.viewer.send_to_sim(
                user_messages.PerturbPulseEvent(fx=0.0, fy=8.5, fz=0.0, duration_s=0.16)
            )

        # Hold P = Press downward -4.8 N; release P = release hand & watch O-ring spring rebound!
        p_down = _down("P")
        if p_down:
            if abs(self.held_press_n - 4.8) > 1e-2:
                self.held_press_n = 4.8
                changed = True
            self.key_p_was_down = True
        elif self.key_p_was_down:
            self.held_press_n = 0.0
            self.key_p_was_down = False
            changed = True

        # Continuous WASD + Q/E + Up/Down flight nudges
        step_rate = 0.06
        if _down("W"):
            self.joy_vx = min(1.0, self.joy_vx + step_rate)
            changed = True
        elif _down("S"):
            self.joy_vx = max(-1.0, self.joy_vx - step_rate)
            changed = True

        if _down("A"):
            self.joy_vy = min(1.0, self.joy_vy + step_rate)
            changed = True
        elif _down("D"):
            self.joy_vy = max(-1.0, self.joy_vy - step_rate)
            changed = True

        if _down("Q"):
            self.joy_wz = min(1.0, self.joy_wz + step_rate)
            changed = True
        elif _down("E"):
            self.joy_wz = max(-1.0, self.joy_wz - step_rate)
            changed = True

        if _down("UpArrow"):
            self.joy_height = min(1.0, self.joy_height + step_rate)
            changed = True
        elif _down("DownArrow"):
            self.joy_height = max(-1.0, self.joy_height - step_rate)
            changed = True

        return changed

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        if self.viewer.camera.type == int(mujoco.mjtCamera.mjCAMERA_TRACKING):
            self.follow_cam = True
            self.viewer.camera_index = app_plugins.ux.TRACKING_CAMERA_IDX
        else:
            self.follow_cam = False

        if self._poll_keyboard_drone_controls():
            self._send_gait()

        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            "KOTTA-mini V4 — Drone Joysticks & Residual PPO Lab###KottaMiniGaitLab", self.window_open
        )
        try:
            if not expanded:
                return
            self._build_controls_gui()
            imgui.Separator()
            self._build_perturbation_gui()
            imgui.Separator()
            self._build_telemetry_gui()
        finally:
            imgui.End()

    def _build_controls_gui(self) -> None:
        gait_changed = False
        tb_changed = False

        run_label = "Pause###ToggleGaitBtn" if self.running else "Resume###ToggleGaitBtn"
        if imgui.Button(run_label):
            self.running = not self.running
            gait_changed = True
        imgui.SameLine()
        if imgui.Button("Reset Robot###ResetPoseBtn"):
            self.joy_vx = self.joy_vy = self.joy_wz = self.joy_height = 0.0
            self.held_press_n = 0.0
            for q in self._ensure_trails():
                q.clear()
            self.viewer.send_to_sim(user_messages.ResetRobotEvent())
            gait_changed = True
        imgui.SameLine()
        ch_rl, self.use_rl_policy = imgui.Checkbox("Unified Residual PPO", self.use_rl_policy)
        imgui.SetItemTooltip(
            "Runs the 50 Hz ESP32 policy\n"
            "[50->128->128->64->8]. Uncheck\n"
            "for classic V3 Open-Loop Lab."
        )
        gait_changed = gait_changed or ch_rl
        imgui.SameLine()
        _, self.show_foot_trails = imgui.Checkbox("Trails", self.show_foot_trails)

        # Camera bar
        f_ch, new_follow = imgui.Checkbox("Cam Follow", self.follow_cam)
        if f_ch:
            self.follow_cam = new_follow
            self._apply_follow_camera(set_angles=new_follow)
        imgui.SameLine()
        if imgui.Button("Iso"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.24, 135.0, -20.0
            self._apply_follow_camera(set_angles=True)
        imgui.SameLine()
        if imgui.Button("Front"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.21, 0.0, -14.0
            self._apply_follow_camera(set_angles=True)
        imgui.SameLine()
        if imgui.Button("Side"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.19, -90.0, -12.0
            self._apply_follow_camera(set_angles=True)

        # Hardware & surface toggles
        c1, self.suspend_on_rack = imgui.Checkbox("Air Rack", self.suspend_on_rack)
        imgui.SameLine()
        c2, self.add_rpi3_stage2 = imgui.Checkbox("+RasPi 3", self.add_rpi3_stage2)
        imgui.SameLine()
        c3, self.use_oring_assist = imgui.Checkbox("O-Rings", self.use_oring_assist)
        imgui.SameLine()
        if imgui.Button("Tire 0.90"):
            self.floor_friction = 0.90
            tb_changed = True
        imgui.SameLine()
        if imgui.Button("PLA 0.32"):
            self.floor_friction = 0.32
            tb_changed = True
        if c1 or c2 or c3:
            tb_changed = True

        imgui.Separator()

        tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
        if self.use_rl_policy:
            # 1-Click Action Bar
            if imgui.Button("Stop (X)"):
                self.joy_vx = self.joy_vy = self.joy_wz = self.joy_height = 0.0
                gait_changed = True
            imgui.SameLine()
            if imgui.Button("Trot Fwd"):
                self.rl_skill_id, self.joy_vx, self.joy_vy, self.joy_wz, self.joy_height = 0, 0.85, 0.0, 0.0, 0.0
                gait_changed = True
            imgui.SameLine()
            if imgui.Button("Crab L"):
                self.rl_skill_id, self.joy_vx, self.joy_vy, self.joy_wz, self.joy_height = 0, 0.0, 0.90, 0.0, 0.0
                gait_changed = True
            imgui.SameLine()
            if imgui.Button("Spin CCW"):
                self.rl_skill_id, self.joy_vx, self.joy_vy, self.joy_wz, self.joy_height = 0, 0.0, 0.0, 0.85, 0.0
                gait_changed = True
            imgui.SameLine()
            if imgui.Button("Spring Stand"):
                self.rl_skill_id, self.joy_vx, self.joy_vy, self.joy_wz, self.joy_height = 1, 0.0, 0.0, 0.0, 0.0
                gait_changed = True
            imgui.SameLine()
            if imgui.Button("Dance!"):
                self.rl_skill_id, self.joy_vx, self.joy_vy, self.joy_wz, self.joy_height = 3, 0.60, 0.0, 0.0, 0.25
                gait_changed = True

            # Interactive 2D Drone Dual-Thumbstick Pads!
            _, self.auto_center_sticks = imgui.Checkbox("Spring-Center Sticks", self.auto_center_sticks)
            imgui.SetItemTooltip(
                "When checked, sticks return to 0\n"
                "on mouse release like a drone RC.\n"
                "Uncheck to hold cruise velocity."
            )
            imgui.SameLine()
            _, self.enable_wasd_keys = imgui.Checkbox("WASD + Q/E + P/K Keys", self.enable_wasd_keys)
            imgui.SetItemTooltip(
                "W/S: Fwd/Rev | A/D: Crab L/R\n"
                "Q/E: Turn | Up/Down: Height\n"
                "Hold P: Press -4.8N | K: Shove | X: Stop"
            )

            if imgui.BeginTable("##dual_joy_pads", 2, tbl_flags):
                imgui.TableSetupColumn("LeftPad", int(imgui.TableColumnFlags.WidthStretch))
                imgui.TableSetupColumn("RightPad", int(imgui.TableColumnFlags.WidthStretch))

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.TextUnformatted("L-STICK: Turn / Height")
                ch_l, self.joy_wz, self.joy_height = build_thumbstick_pad_gui(
                    "##left_drone_pad", self.joy_wz, self.joy_height, self.auto_center_sticks, 106.0
                )
                imgui.TextUnformatted(f"Wz:{self.joy_wz:+.2f}  H:{self.joy_height:+.2f}")

                imgui.TableNextColumn()
                imgui.TextUnformatted("R-STICK: Fwd / Crab")
                ch_r, self.joy_vy, self.joy_vx = build_thumbstick_pad_gui(
                    "##right_drone_pad", self.joy_vy, self.joy_vx, self.auto_center_sticks, 106.0
                )
                imgui.TextUnformatted(f"Vx:{self.joy_vx:+.2f}  Vy:{self.joy_vy:+.2f}")
                imgui.EndTable()
                gait_changed = gait_changed or ch_l or ch_r

            if imgui.BeginTable("##rl_drone_table", 2, tbl_flags):
                imgui.TableSetupColumn("Label", int(imgui.TableColumnFlags.WidthFixed))
                imgui.TableSetupColumn("Control", int(imgui.TableColumnFlags.WidthStretch))

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Skill Mode (1-4):")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1)
                ch, self.rl_skill_id = imgui.Combo("##rl_skill", self.rl_skill_id, list(kotta_rl_runtime.SKILL_LABELS))
                gait_changed = gait_changed or ch

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("RL Residual Gain:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1)
                ch, self.rl_gain = imgui.SliderFloat("##rl_gain", self.rl_gain, 0.0, 1.20, "%.2fx (0 = Pure Prior)")
                gait_changed = gait_changed or ch

                imgui.EndTable()

            ch_imu, self.imu_connected = imgui.Checkbox("MPU6050 6-Axis IMU Active", self.imu_connected)
            gait_changed = gait_changed or ch_imu
        else:
            if imgui.BeginTable("##gait_params_table", 2, tbl_flags):
                imgui.TableSetupColumn("Label", int(imgui.TableColumnFlags.WidthFixed))
                imgui.TableSetupColumn("Control", int(imgui.TableColumnFlags.WidthStretch))

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Open-Loop Mode:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1)
                ch, self.mode_idx = imgui.Combo("##mode_combo", self.mode_idx, list(kotta_gaits.GAIT_MODES))
                gait_changed = gait_changed or ch

                if self.mode_idx != 5:
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Step Freq (Hz):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    ch, self.freq_hz = imgui.SliderFloat("##freq_hz", self.freq_hz, 0.4, 3.2, "%.2f Hz")
                    gait_changed = gait_changed or ch

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Hip Stride:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    ch, self.stride_deg = imgui.SliderFloat("##stride_deg", self.stride_deg, 0.0, 32.0, "%.1f deg")
                    gait_changed = gait_changed or ch

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("SG90 Lift (-Out):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    ch, self.lift_deg = imgui.SliderFloat("##lift_deg", self.lift_deg, 5.0, 40.0, "%.1f deg")
                    gait_changed = gait_changed or ch

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Stance Height:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    ch, self.stance_trim_deg = imgui.SliderFloat("##stance_trim", self.stance_trim_deg, -15.0, 28.0, "%+.1f deg")
                    gait_changed = gait_changed or ch

                imgui.EndTable()

            if self.mode_idx == 5:
                manual = list(self.manual_deg)
                if imgui.Button("Zero All 8 Servos (1500 us)"):
                    manual = [0.0] * 8
                    gait_changed = True
                if imgui.BeginTable("##manual_sliders", 3, tbl_flags):
                    imgui.TableSetupColumn("Leg", int(imgui.TableColumnFlags.WidthFixed))
                    imgui.TableSetupColumn("Hip", int(imgui.TableColumnFlags.WidthStretch))
                    imgui.TableSetupColumn("Knee", int(imgui.TableColumnFlags.WidthStretch))
                    for i, lbl in enumerate(LEG_LABELS):
                        imgui.TableNextRow()
                        imgui.TableNextColumn()
                        imgui.AlignTextToFramePadding()
                        imgui.TextUnformatted(lbl)
                        imgui.TableNextColumn()
                        imgui.SetNextItemWidth(-1)
                        ch1, manual[i] = imgui.SliderFloat(f"##mhip_{i}", manual[i], -45.0, 45.0, "Hip %+.0f°")
                        imgui.TableNextColumn()
                        imgui.SetNextItemWidth(-1)
                        ch2, manual[4 + i] = imgui.SliderFloat(f"##mknee_{i}", manual[4 + i], -40.0, 45.0, "Crank %+.0f°")
                        gait_changed = gait_changed or ch1 or ch2
                    imgui.EndTable()
                self.manual_deg = tuple(manual)

        if gait_changed:
            self._send_gait()
        if tb_changed:
            self._send_testbed()

    def _build_perturbation_gui(self) -> None:
        imgui.TextUnformatted("Push / Pull Recovery & Downward Spring Test Lab:")
        if imgui.Button("Shove L (K)"):
            self.viewer.send_to_sim(user_messages.PerturbPulseEvent(fx=0.0, fy=8.5, fz=0.0, duration_s=0.16))
        imgui.SameLine()
        if imgui.Button("Shove R"):
            self.viewer.send_to_sim(user_messages.PerturbPulseEvent(fx=0.0, fy=-8.5, fz=0.0, duration_s=0.16))
        imgui.SameLine()
        if imgui.Button("Pull Back"):
            self.viewer.send_to_sim(user_messages.PerturbPulseEvent(fx=-4.8, fy=0.0, fz=0.0, duration_s=0.90))
        imgui.SameLine()
        if imgui.Button("Press -4.8N (1.4s)"):
            self.viewer.send_to_sim(user_messages.PerturbPulseEvent(fx=0.0, fy=0.0, fz=-4.8, duration_s=1.40))

        tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##press_slider_tbl", 3, tbl_flags):
            imgui.TableSetupColumn("Label", int(imgui.TableColumnFlags.WidthFixed))
            imgui.TableSetupColumn("Slider", int(imgui.TableColumnFlags.WidthStretch))
            imgui.TableSetupColumn("Btn", int(imgui.TableColumnFlags.WidthFixed))

            imgui.TableNextRow()
            imgui.TableNextColumn()
            imgui.AlignTextToFramePadding()
            imgui.TextUnformatted("Hold Press (P):")
            imgui.TableNextColumn()
            imgui.SetNextItemWidth(-1)
            ch_p, self.held_press_n = imgui.SliderFloat("##held_press", self.held_press_n, 0.0, 6.5, "-%.2f N")
            imgui.TableNextColumn()
            if imgui.Button("Release###ReleasePressBtn"):
                self.held_press_n = 0.0
                ch_p = True
            imgui.EndTable()
            if ch_p:
                self._send_gait()

    def _build_telemetry_gui(self) -> None:
        t = self.telemetry
        sg_pct = 100.0 * t.peak_sg90_nm / 0.181
        mg_pct = 100.0 * t.peak_mg996r_nm / 0.961
        oring_mm = getattr(t, "oring_mean_mm", 26.6)
        rl_heave = getattr(t, "rl_heave_deg", 0.0)
        rl_pitch = getattr(t, "rl_pitch_deg", 0.0)
        rl_roll = getattr(t, "rl_roll_deg", 0.0)
        f_xyz = getattr(self.telemetry, "active_force_xyz_n", (0.0, 0.0, 0.0))

        imgui.TextUnformatted(
            f"Mass: {t.total_mass_g:.1f} g  |  t = {t.sim_time:.2f} s  |  Pin-C err: {t.pin_c_max_err_mm:.3f} mm"
        )
        imgui.TextUnformatted(
            f"Pos: ({t.base_xyz_mm[0]:+.0f}, {t.base_xyz_mm[1]:+.0f}, {t.base_xyz_mm[2]:.1f}) mm  |  "
            f"Vel: ({t.base_vel_mms[0]:+.0f}, {t.base_vel_mms[1]:+.0f}) mm/s"
        )
        imgui.TextUnformatted(
            f"RPY: ({t.rpy_deg[0]:+.1f}°, {t.rpy_deg[1]:+.1f}°, {t.rpy_deg[2]:+.1f}°)  |  "
            f"SG90: {sg_pct:.0f}%  |  MG996R: {mg_pct:.0f}%  |  O-Ring: {oring_mm:.1f} mm"
        )
        imgui.TextUnformatted(
            f"RL Synergy (H/P/R): ({rl_heave:+.1f}°, {rl_pitch:+.1f}°, {rl_roll:+.1f}°)  |  "
            f"Ext Wrench: ({f_xyz[0]:+.1f}, {f_xyz[1]:+.1f}, {f_xyz[2]:+.1f}) N"
        )

        tbl_flags = int(imgui.TableFlags.BordersInnerH) | int(imgui.TableFlags.SizingStretchProp)
        if imgui.BeginTable("##leg_telemetry_tbl", 4, tbl_flags):
            imgui.TableSetupColumn("Leg", int(imgui.TableColumnFlags.WidthFixed))
            imgui.TableSetupColumn("Hip Yaw", int(imgui.TableColumnFlags.WidthStretch))
            imgui.TableSetupColumn("SG90 Crank", int(imgui.TableColumnFlags.WidthStretch))
            imgui.TableSetupColumn("Tibia (2.01:1)", int(imgui.TableColumnFlags.WidthStretch))
            imgui.TableHeadersRow()
            for i, name in enumerate(("FL", "FR", "RL", "RR")):
                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.TextUnformatted(name)
                imgui.TableNextColumn()
                imgui.TextUnformatted(f"{t.hip_deg[i]:+6.1f}°")
                imgui.TableNextColumn()
                imgui.TextUnformatted(f"{t.crank_deg[i]:+6.1f}°")
                imgui.TableNextColumn()
                imgui.TextUnformatted(f"{t.tibia_deg[i]:+6.1f}°")
            imgui.EndTable()
