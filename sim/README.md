# KOTTA-mini V4 — Interactive MuJoCo Studio Residual PPO & Physics Testbed (`sim/`)

Real-time **closed-loop 4-bar (`mjEQ_CONNECT`) + Nitrile O-ring gravity-assist tendon** physics twin running on **MuJoCo Studio 4.1+** (`50 Hz` PCA9685 PWM control rate, `1000 Hz` physics stepping, datasheet `MG996R` & `SG90` torque/slew limits), executing the exact **`[50 -> 128 -> 128 -> 64 -> 8]` Unified Residual PPO** policy exported to ESP32.

## Quick Launch

```bash
# Create a virtual environment with MuJoCo 4.1+
uv venv .venv --python 3.11
uv pip install --python .venv/Scripts/python.exe "mujoco>=4.1.0" numpy

# Stream to browser WebViewer (http://localhost:8080 — recommended default)
.venv/Scripts/python.exe sim/launch_standalone.py

# Or launch native desktop window
.venv/Scripts/python.exe sim/launch_standalone.py --native
```

## Features Included
- **Unified Residual PPO Brainstem + 2D Drone Dual-Thumbstick Pads:** Drag the Left circular pad (`Turn Wz` / `Height H`) and Right circular pad (`Fwd/Rev Vx` / `Crab Vy`) or use **`WASD` + `Q/E` + `Up/Down` + `1..4`** keyboard flight controls across **Omni Trot**, **Active Spring Stand**, **4-Beat Crawl**, and **4-Bar Expressive Dance** (or uncheck to use the classic 6-mode Open-Loop Gait Lab).
- **Interactive Push/Pull & Active Downward-Press Spring Lab:** Hold **`P`** (or click **`Press -4.8N`** / **`Shove L (K)`** / **`Pull Back`**) to render live 3D force vector arrows and watch KOTTA-mini smoothly compress `~11 mm` into its 4 orange Nitrile O-ring tendons and spring back up on release.
- **3D Foot-Arc Trails & Hardware Toggles:** Color-coded 3D spherical foot trails, **Floor Physics** vs **Benchtop Air Rack**, **`+55 g` Stage 2 Raspberry Pi 3** payload, **Nitrile O-Ring Knee Assist**, **`MPU6050` IMU On/Off**, and **O-Ring Tire (`μ = 0.90`)** vs **Bare PLA (`μ = 0.32`)** floors.
- **Live Telemetry HUD:** Displays mass, `Pin-C` 4-bar loop error, chassis RPY/velocity, `RL Synergy (Heave/Pitch/Roll)`, O-ring stretch length, and `MG996R` / `SG90` torque utilization (`%`).
