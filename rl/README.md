# KOTTA-mini V4 — Multi-Center Residual PPO & ESP32 Sim-to-Real Stack (`rl/`)

End-to-end **50 Hz Residual Proximal Policy Optimization (PPO)** pipeline engineered around KOTTA-mini V4's closed-loop `2.01:1` 4-bar linkages (`mjEQ_CONNECT`), physical Nitrile O-ring gravity-assist tendons (`ID 22 × 2 mm`), datasheet `MG996R`/`SG90` slew/torque limits, optional `MPU6050` 6-axis IMU, Drone Mode-2 Dual-Joystick inputs, and `240 MHz` ESP32 `PROGMEM` deployment.

---

## 1. Architecture Overview

1. **Continuous 4-Skill Omnidirectional Base Gait Prior ([`gait_prior.py`](gait_prior.py)):**
   - Smoothly blends Drone Mode-2 Dual-Joystick inputs `(vx, vy, wz, height) ∈ [-1, +1]^4` across:
     - `0 = SKILL_OMNI_TROT`: Omnidirectional trot + lateral crab radial sculling + yaw spin + dynamic body height
     - `1 = SKILL_STAND_SPRING`: Active suspension & push-recovery stand + 6-DOF joystick body pose
     - `2 = SKILL_CRAWL`: 4-beat CoM-shifted high-stability crawl
     - `3 = SKILL_DANCE`: 4-bar expressive choreography (Beat Groove -> Tripod FR Paw Salute -> Diagonal Shimmy -> Play-Bow & Tall Pop)
2. **Orthogonal Walsh-Hadamard Residual Action Basis ([`env.py`](env.py)):**
   - Actor `[50 -> 128 -> 128 -> 64 -> 8]` (`tanh`) outputs 4 hip yaw residuals (`±22°`) + 4 full-rank SG90 knee synergies (`Heave ±28°`, `Pitch ±15°`, `Roll ±15°`, `Diagonal ±16°`), unlocking instant 4-leg collective O-ring suspension compliance while retaining full individual leg control.
   - Privileged Critic `[78 -> 256 -> 256 -> 128 -> 1]` (`ELU`) observes clean 3D linear velocities, foot clearances, joint velocities, external perturbation wrenches, and floor friction $\mu \in [0.32, 1.25]$.
3. **4 Specialist Training Centers -> DAgger Distillation -> Joint Multi-Center PPO ([`train_specialists.py`](train_specialists.py), [`fuse_and_finetune.py`](fuse_and_finetune.py)):**
   - **Center 1 (`walk_omni`):** Drone dual-joystick velocity/yaw tracking + bare PLA (`mu=0.32`) & Stage 2 RasPi 3 (`+55 g`) domain randomization.
   - **Center 2 (`push_recovery`):** 8-direction dorsal-carapace tipping shoves (`6.5..11.2 N`) & sustained tether pulls (`2.8..5.4 N`).
   - **Center 3 (`spring_compliance`):** Inertia-compensated foot-contact downward press balance ($\sum F_{\text{touch}} - m a_z$) tracking a `350 N/m` virtual suspension spring in synergy with the 4 physical Nitrile O-ring tendons.
   - **Center 4 (`dance_agile`):** Expressive 4-bar dance & 4-beat crawl stabilization.
   - **Unified Fusion:** Online multi-teacher DAgger distillation (`5.5×` disturbance importance weighting) + Privileged Critic warmup + Joint Multi-Center Residual PPO polish -> exported to [`../firmware/esp32_kotta_v4/src/kotta_rl_policy.h`](../firmware/esp32_kotta_v4/src/kotta_rl_policy.h) (`124.7 KB` Flash `PROGMEM`, `0 B` heap, `~450 µs` @ `240 MHz`) and [`../sim/kotta_rl_runtime.py`](../sim/kotta_rl_runtime.py).

---

## 2. Quick Commands (`.venv`)

```powershell
# 1. Train all 4 Specialist Centers (~15M closed-loop 4-bar physics steps)
.\.venv\Scripts\python.exe rl\train_specialists.py --nsim 512

# 2. Distill Specialists via DAgger + Joint Multi-Center PPO + Export ESP32 & Studio
.\.venv\Scripts\python.exe rl\fuse_and_finetune.py --nsim 512 --dagger_rounds 12 --ppo_iters 90

# 3. Verify PyTorch <-> Studio <-> Native MSVC C++17 (`cl.exe`) Closed-Loop Parity (< 1.1e-6 rad)
.\.venv\Scripts\python.exe rl\verify_esp32_parity.py
.\.venv\Scripts\python.exe rl\test_esp32_cpp_compile.py
```
