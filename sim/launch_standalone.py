#!/usr/bin/env python3
"""Standalone launcher for KOTTA-mini V3 MuJoCo Studio testbed (native or web)."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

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
    parser = argparse.ArgumentParser(description="Launch KOTTA-mini V3 URDF & Gait Lab in MuJoCo Studio.")
    parser.add_argument("--web", action="store_true", help="Stream to browser WebViewer instead of opening native window.")
    args = parser.parse_args()

    cfg = viewer_protocol.ViewerConfig(title="KOTTA-mini V3 — URDF & Gait Lab", hot_reload="all")
    plugins = [
        studio_app.App(),
        viewer_plugin.ViewerPlugin(),
        sim_plugin.SimPlugin(),
        *studio_app.SIM_PLUGINS,
    ]
    runner = launch_web if args.web else launch_native
    runner.run(cfg, plugins=plugins)


if __name__ == "__main__":
    main()
