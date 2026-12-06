# KOTTA-mini V4 — Residual PPO Reinforcement Learning & ESP32 Deployment (`rl/`)

> **Status:** Active Development — Continuous 4-Skill Drone-Joystick Gait Prior, 32-Thread Batched Closed-Loop 4-Bar MuJoCo Environment, Multi-Center Specialist PPO Trainer, DAgger Policy Fusion, and ESP32 `PROGMEM` C++ Exporter.

## Architecture Overview

Rather than learning locomotion from scratch on hobby servos, **KOTTA-mini RL** uses **Asymmetric Residual PPO** on top of the verified continuous V4 base gait prior:

$$q_{\text{cmd}} = \operatorname{clip}\!\Big(q_{\text{base}}(\phi, v_x, v_y, \omega_z, h, \text{skill}) + \alpha \cdot a_{\text{RL}}(o_t),\; q_{\min},\; q_{\max}\Big)$$

- **Deployable Actor (`50 → 128 → 128 → 64 → 8`, `tanh`):** `~31.8k` parameters (`~124 KB` Flash `PROGMEM`, `0 B` dynamic heap, **`< 0.5 ms` per 50 Hz tick on ESP32 @ 240 MHz**).
- **Privileged Critic (`78 → 256 → 256 → 128 → 1`, `ELU`):** Sees ground-truth base velocity, foot clearances, joint states, external wrenches, and floor friction during training, then discarded at deployment.
- **4 Specialist Training Centers → 1 Unified ESP32 Model:**
  1. `walk_omni`: Drone Mode-2 dual-joystick `(vx, vy, wz, height)` omnidirectional tracking + friction/mass/IMU-dropout domain randomization.
  2. `push_recovery`: 360° horizontal shoves, sustained pulls, and dorsal-carapace tipping torques.
  3. `spring_compliance`: Active downward-press virtual suspension admittance cooperating with KOTTA-mini's 4 physical Nitrile O-ring tendons.
  4. `dance_agile`: 4-bar expressive choreography (Groove Bounce, Tripod FR Paw Wave Salute, Diagonal Shimmy, Puppy Play-Bow) + 4-beat rough-ground crawl.

## Modules

| File | Purpose |
| :--- | :--- |
| [`gait_prior.py`](gait_prior.py) | Vectorized & scalar continuous 4-skill drone-joystick base gait generator |
| [`env.py`](env.py) | Multi-threaded `mujoco.batch.Batch` closed-loop 4-bar + O-ring RL environment |
| [`networks.py`](networks.py) | Asymmetric `ResidualActorCritic` (PyTorch) + bit-exact `NumpyResidualPolicy` |
| [`ppo.py`](ppo.py) | CUDA-accelerated PPO trainer with cosine LR schedule & Welford obs normalization |
| [`pilot_check.py`](pilot_check.py) | Fast small-sample pilot diagnostics for iterative reward tuning |
| [`train_specialists.py`](train_specialists.py) | Full-scale training orchestrator for all 4 specialist centers |
| [`fuse_and_finetune.py`](fuse_and_finetune.py) | Multi-teacher DAgger distillation + Critic warmup + Joint Unified PPO fine-tuning |
| [`evaluate_suite.py`](evaluate_suite.py) | 1000 Hz MuJoCo parity benchmark suite (Omni, Bare PLA + RasPi 3, 8-angle Push, Spring, Dance, No-IMU) |
| [`export_esp32.py`](export_esp32.py) | Exports unified policy to `firmware/esp32_kotta_v4/src/kotta_rl_policy.h` & Studio runtime |

## Quick Start

```bash
# Install RL environment (Python 3.11 + MuJoCo 4.1+ + CUDA PyTorch)
uv venv .venv --python 3.11
uv pip install --python .venv/Scripts/python.exe "mujoco>=4.1.0" numpy scipy matplotlib tensorboard torch

# 1. Run fast small-sample pilot diagnostic across all 4 centers
.venv/Scripts/python.exe rl/pilot_check.py

# 2. Train all 4 specialist policies
.venv/Scripts/python.exe rl/train_specialists.py

# 3. Distill + fine-tune unified ESP32 model & export C++ PROGMEM header
.venv/Scripts/python.exe rl/fuse_and_finetune.py
```
