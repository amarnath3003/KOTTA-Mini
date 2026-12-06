#!/usr/bin/env python3
"""Standalone launcher for KOTTA-mini V3 MuJoCo Studio testbed (native or web)."""

from __future__ import annotations

import argparse
import collections.abc
import os
import sys
from pathlib import Path

# Python 3.11 compatibility shim for mujoco.rendering.filament (collections.abc.Buffer added in 3.12)
if not hasattr(collections.abc, "Buffer"):
    collections.abc.Buffer = memoryview  # type: ignore[attr-defined]

SIM_DIR = Path(os.path.abspath(__file__)).parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from mujoco.studio import app as studio_app
from mujoco.studio import launch_native
from mujoco.studio import launch_web
from mujoco.studio import viewer_protocol
import sim_plugin
import viewer_plugin


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch KOTTA-mini V4 Residual PPO & Gait Lab in MuJoCo Studio.")
    parser.add_argument("--native", action="store_true", help="Open native Filament window instead of WebViewer (http://localhost:8080).")
    parser.add_argument("--web", action="store_true", help="Stream to browser WebViewer (default).")
    args = parser.parse_args()

    cfg = viewer_protocol.ViewerConfig(title="KOTTA-mini V4 — Drone Joysticks & Residual PPO Lab", hot_reload="all")
    plugins = [
        studio_app.App(),
        viewer_plugin.ViewerPlugin(),
        sim_plugin.SimPlugin(),
        *studio_app.SIM_PLUGINS,
    ]
    runner = launch_native if args.native else launch_web
    runner.run(cfg, plugins=plugins)


if __name__ == "__main__":
    main()
