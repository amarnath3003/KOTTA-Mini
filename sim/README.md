# KOTTA-mini V4 — Interactive MuJoCo Studio Physics Testbed (`sim/`)

Real-time **closed-loop 4-bar (`mjEQ_CONNECT`) + Nitrile O-ring gravity-assist tendon** physics twin running on **MuJoCo Studio 4.1+** (`50 Hz` PCA9685 PWM control rate, `1000 Hz` physics stepping, datasheet `MG996R` & `SG90` torque/slew limits).

## Quick Launch

```bash
# Create a virtual environment with MuJoCo 4.1+
uv venv .venv --python 3.11
uv pip install --python .venv/Scripts/python.exe "mujoco>=4.1.0" numpy

# Launch native desktop MuJoCo Studio window
.venv/Scripts/python.exe sim/launch_standalone.py

# Or stream to browser WebViewer (zero local GPU/display requirements)
.venv/Scripts/python.exe sim/launch_standalone.py --web
```

## Features Included
- **6 Interactive Control Modes:** Diagonal Trot Walk, 4-Beat CoM-Shifted Crawl, Radial Inside/Outside Crab Scuttle, Turn In Place, Knee Wave/Squat Demo, and 8-Channel Manual Servo Sliders.
- **3D Foot-Arc Trails:** Live color-coded spherical trails at all 4 feet visualizing KOTTA-mini's tangential-axis in/out + up/down 4-bar trajectory.
- **Hardware Testbed Toggles:** Switch between **Floor Physics** vs **Benchtop Air Rack**, toggle **`+55 g` Stage 2 Raspberry Pi 3** payload, toggle **Nitrile O-Ring Knee Assist (`ID 22 mm`)**, and compare **O-Ring Tire (`μ = 0.90`)** vs **Bare PLA (`μ = 0.30`)** floors.
- **Live Telemetry HUD:** Displays total mass, `Pin-C` 4-bar loop closure error (`< 0.05 mm`), chassis RPY/velocity, and real-time `MG996R` & `SG90` torque utilization (`%` of stall).
