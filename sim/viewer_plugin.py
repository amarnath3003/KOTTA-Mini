"""Viewer-side Dear ImGui Studio plugin for KOTTA-mini V3 (hot-reloaded on save).

Provides interactive gait mode selection, stride/lift/speed tuning, 8-channel
manual servo sliders, Benchtop Air-Rack vs Floor Physics switching, real-time
SG90/MG996R torque & 4-bar kinematics telemetry, and 3D foot-arc trails showing
KOTTA-mini's signature inside/outside + up/down foot motion!
"""

from __future__ import annotations

import collections
import os
import pathlib

import kotta_gaits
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


class ViewerPlugin(plugin.ViewerPlugin):
    """KOTTA-mini V3 Gait & URDF Testbed UI + 3D Foot Arc Trail Visualizer."""

    window_open: bool = True
    running: bool = True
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

    # Close-up Follow Camera state (orbit-track around base_link; mouse orbit/zoom stays free!)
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
            base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
            if base_id < 0:
                base_id = 1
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

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.cam_initialized = False
            self._apply_follow_camera(set_angles=True)
            self.cam_initialized = True

    @messages.handler
    def on_update(self, event: messages.UpdateEvent) -> None:
        del event
        if not self.cam_initialized and self.follow_cam:
            self._apply_follow_camera(set_angles=True)
            self.cam_initialized = True
        if not self.show_foot_trails or self.trails is None:
            return
        extra = self.viewer.extra_geoms
        ident = np.eye(3, dtype=np.float64).flatten()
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

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        # Keep camera_index synchronized with tracking camera after studio_app.App runs
        if self.viewer.camera.type == int(mujoco.mjtCamera.mjCAMERA_TRACKING):
            self.follow_cam = True
            self.viewer.camera_index = app_plugins.ux.TRACKING_CAMERA_IDX
        else:
            self.follow_cam = False

        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            "KOTTA-mini V3 — URDF & Gait Lab###KottaMiniGaitLab", self.window_open
        )
        try:
            if not expanded:
                return
            self._build_controls_gui()
            imgui.Separator()
            self._build_telemetry_gui()
        finally:
            imgui.End()

    def _build_controls_gui(self) -> None:
        # Top transport bar
        run_label = "Pause Gait###ToggleGaitBtn" if self.running else "Resume Gait###ToggleGaitBtn"
        if imgui.Button(run_label):
            self.running = not self.running
            self._send_gait()
        imgui.SameLine()
        if imgui.Button("Reset Pose###ResetPoseBtn"):
            for q in self._ensure_trails():
                q.clear()
            self.viewer.send_to_sim(user_messages.ResetRobotEvent())
        imgui.SameLine()
        _, self.show_foot_trails = imgui.Checkbox("3D Foot Arc Trails", self.show_foot_trails)
        imgui.SetItemTooltip(
            "Draws 3D trajectories at all 4 ball feet\n"
            "so you can see the radial in/out + up/down\n"
            "4-bar knee arc live during walking."
        )

        # Close-up Camera Follow & 1-Click Angle Presets
        f_ch, new_follow = imgui.Checkbox("Cam Follow", self.follow_cam)
        imgui.SetItemTooltip(
            "Locks orbit center onto KOTTA-mini so it stays\n"
            "in close-up view while walking. You can still\n"
            "freely orbit & scroll-zoom with your mouse!"
        )
        if f_ch:
            self.follow_cam = new_follow
            self._apply_follow_camera(set_angles=new_follow)
        imgui.SameLine()
        if imgui.Button("Iso Close-Up"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.24, 135.0, -20.0
            self._apply_follow_camera(set_angles=True)
        imgui.SameLine()
        if imgui.Button("Front (In/Out)"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.21, 0.0, -14.0
            self._apply_follow_camera(set_angles=True)
        imgui.SetItemTooltip(
            "Head-on close-up to clearly see the legs\n"
            "flare OUTWARD during swing and INWARD on plant."
        )
        imgui.SameLine()
        if imgui.Button("Side (4-Bar)"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.19, -90.0, -12.0
            self._apply_follow_camera(set_angles=True)
        imgui.SameLine()
        if imgui.Button("Top"):
            self.follow_cam = True
            self.cam_distance, self.cam_azimuth, self.cam_elevation = 0.30, 90.0, -88.0
            self._apply_follow_camera(set_angles=True)

        if self.follow_cam:
            cur_dist = float(self.viewer.camera.distance) if self.viewer.camera.distance > 0.05 else self.cam_distance
            d_ch, new_dist = imgui.SliderFloat("Close-Up Zoom", cur_dist, 0.11, 0.60, "%.2f m")
            if d_ch:
                self.cam_distance = new_dist
                self.viewer.camera.distance = float(new_dist)

        # Testbed switches (Floor Physics vs Benchtop Rack + Stage 2 RPi3)
        tb_changed = False
        c1, self.suspend_on_rack = imgui.Checkbox("Benchtop Air Rack (Suspend)", self.suspend_on_rack)
        imgui.SetItemTooltip(
            "Hold base_link 12.5 cm in the air to inspect\n"
            "pure 3D inside/outside leg motion unloaded,\n"
            "or uncheck to test full floor contact physics."
        )
        imgui.SameLine()
        c2, self.add_rpi3_stage2 = imgui.Checkbox("+Stage 2 RasPi 3 (+55g)", self.add_rpi3_stage2)
        c3, self.use_oring_assist = imgui.Checkbox("O-Ring Knee Assist (ID 22mm)", self.use_oring_assist)
        imgui.SetItemTooltip(
            "Attaches 4 physical ID 22x2mm nitrile O-ring tendons\n"
            "across the V4 molded PLA posts to offload stance gravity."
        )
        imgui.SameLine()
        if imgui.Button("O-Ring Tire (0.90)"):
            self.floor_friction = 0.90
            tb_changed = True
        imgui.SameLine()
        if imgui.Button("Bare PLA (0.30)"):
            self.floor_friction = 0.30
            tb_changed = True
        if c1 or c2 or c3:
            tb_changed = True

        imgui.Separator()

        # Aligned parameter form using Dear ImGui Tables API
        gait_changed = False
        tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##gait_params_table", 2, tbl_flags):
            imgui.TableSetupColumn("Label", int(imgui.TableColumnFlags.WidthFixed))
            imgui.TableSetupColumn("Control", int(imgui.TableColumnFlags.WidthStretch))

            imgui.TableNextRow()
            imgui.TableNextColumn()
            imgui.AlignTextToFramePadding()
            imgui.TextUnformatted("Animation Mode:")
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
                imgui.SetItemTooltip(
                    "SG90 crank swing lift magnitude:\n"
                    "-34 deg lifts foot +14.5 mm UP and\n"
                    "flares it +13.8 mm RADIALLY OUTWARD."
                )
                gait_changed = gait_changed or ch

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Stance Height:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1)
                ch, self.stance_trim_deg = imgui.SliderFloat("##stance_trim", self.stance_trim_deg, -15.0, 28.0, "%+.1f deg")
                imgui.SetItemTooltip(
                    "Positive extends legs taller & narrower (IN);\n"
                    "Negative squats lower & wider (OUT)."
                )
                gait_changed = gait_changed or ch

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Fwd / Rev Speed:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1)
                ch, self.direction = imgui.SliderFloat("##direction", self.direction, -1.0, 1.0, "%+.2f")
                gait_changed = gait_changed or ch

                if self.mode_idx == 0:
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Steering Bias:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    ch, self.turn_bias = imgui.SliderFloat("##turn_bias", self.turn_bias, -1.0, 1.0, "%+.2f")
                    gait_changed = gait_changed or ch

            imgui.TableNextRow()
            imgui.TableNextColumn()
            imgui.AlignTextToFramePadding()
            imgui.TextUnformatted("Floor Friction:")
            imgui.TableNextColumn()
            imgui.SetNextItemWidth(-1)
            fch, self.floor_friction = imgui.SliderFloat("##floor_mu", self.floor_friction, 0.20, 1.50, "mu = %.2f")
            tb_changed = tb_changed or fch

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

    def _build_telemetry_gui(self) -> None:
        t = self.telemetry
        sg_pct = 100.0 * t.peak_sg90_nm / 0.181
        mg_pct = 100.0 * t.peak_mg996r_nm / 0.961
        imgui.TextUnformatted(
            f"Mass: {t.total_mass_g:.1f} g  |  t = {t.sim_time:.2f} s  |  4-Bar Pin-C err: {t.pin_c_max_err_mm:.3f} mm"
        )
        imgui.TextUnformatted(
            f"Pos: ({t.base_xyz_mm[0]:+.0f}, {t.base_xyz_mm[1]:+.0f}, {t.base_xyz_mm[2]:.1f}) mm  |  "
            f"Vel: ({t.base_vel_mms[0]:+.0f}, {t.base_vel_mms[1]:+.0f}) mm/s"
        )
        imgui.TextUnformatted(
            f"RPY: ({t.rpy_deg[0]:+.1f}°, {t.rpy_deg[1]:+.1f}°, {t.rpy_deg[2]:+.1f}°)  |  "
            f"Peak SG90: {t.peak_sg90_nm:.3f} Nm ({sg_pct:.0f}%)  |  MG996R: {mg_pct:.0f}%"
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
