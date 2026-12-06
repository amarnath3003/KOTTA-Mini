# KOTTA-mini — Future Enhancements, Next-Gen AI & Hardware Roadmap

Actionable engineering checklist covering near-term firmware/RL upgrades, high-speed reflexive locomotion, **World Models**, **Vision-Language-Action (VLA)** foundation policies, Stage 2 edge perception, and V4.1 mechanical evolutions for **KOTTA-mini**.

---

## ⚡ 1. High-Speed Agile Locomotion & Sub-10ms Reflexive Reaction

Push KOTTA-mini beyond steady `50 Hz` walking (`~135 mm/s`) into fast, darting quadruped agility and instantaneous disturbance reflexes:

- [ ] **High-Frequency Servo Bus (`100–200 Hz` Digital PWM / Serial Bus):**
  - Upgrade PCA9685 refresh from `50 Hz` (`20 ms` frame latency) to **`100–125 Hz`** for digital servos (or swap to `300 Hz` / `1 Mbps` UART bus servos like `STS3032` / `SCS0009` in V4.2) to cut actuator phase lag by `60–75%`.
- [ ] **Two-Tier Spinal Reflex Arc on ESP32 (`500 Hz` IMU Interrupt Loop + `50–100 Hz` RL Policy):**
  - Run a lightweight **`500 Hz` hardware-timer spinal reflex** on ESP32 Core 1 reading `MPU6050` raw gyro/accel over `1 MHz` Fast-Mode+ I2C (or SPI `ICM-42688-P`) for `< 2 ms` ankle/knee catch reflexes on sudden slips or impacts, layered underneath the `50–100 Hz` Residual PPO policy.
- [ ] **Fast Dynamic Gaits (Flying-Phase Bound, Pronk, & Rapid Pivot):**
  - Train a **`speed_sprint` specialist (`0.35–0.45 m/s`, `3+` body-lengths/sec)** using symmetric front/rear bounding + Nitrile O-ring elastic energy storage & return at touchdown, plus `180°` snap-turn pivots in `< 0.6 s`.
- [ ] **Low-Latency Control Transport (`ESP-NOW` & Raw WebSockets):**
  - Replace HTTP `/joy` polling (`~45 ms`) with **ESP-NOW (`< 2 ms` peer-to-peer RF)** or binary **WebSockets (`< 5 ms`)**, plus native **ESP32 Bluetooth BLE Gamepad** pairing (PS5 DualSense / Xbox controller).

---

## 🌍 2. World Model Approach (Latent Dynamics, Dreamer & Online Adaptation)

Move from purely model-free PPO (millions of steps in sim) to **predictive World Models** that understand KOTTA-mini's physics, predict future states, and adapt online on the real robot in minutes:

- [ ] **Recurrent State-Space World Model (`DreamerV3` / `TD-MPC2` Architecture):**
  - Train a compact latent dynamics model $z_{t+1} = f_\theta(z_t, a_t)$ and reward/contact predictor on MuJoCo + real-robot rollouts to imagine multi-step trajectories (`H = 15–30` steps ahead) in latent space.
- [ ] **Latent Extrinsics & Terrain/Hardware Context Inference (`RMA` + World Model):**
  - Train a causal history encoder $e_t = g_\phi(o_{t-H:t}, a_{t-H:t-1})$ that infers hidden world parameters live at `50 Hz` — floor friction $\mu$, battery voltage sag, servo gear wear/backlash, payload mass, and slope angle — feeding $e_t$ into the ESP32 policy.
- [ ] **Sample-Efficient Real-World Fine-Tuning ("5-Minute Sim-to-Real Residual World Model"):**
  - Collect just `3–5 minutes` of real-world walking logs (`MPU6050` + commands) on tile, carpet, and grass; train a **Residual Dynamics World Model** $\Delta \hat{s}_{t+1}$ capturing the exact sim-to-real gap (PLA flex, servo deadband, O-ring hysteresis) and optimize the policy inside imagined rollouts without risking hardware wear.
- [ ] **Predictive Anomaly & Cliff/Slip Anticipation:**
  - Compare the World Model's predicted next IMU state $\hat{o}_{t+1}$ against actual `MPU6050` readings $o_{t+1}$; a spike in prediction surprise $\|o_{t+1} - \hat{o}_{t+1}\|$ immediately triggers protective crouch or foot-retraction before a fall develops.

---

## 🤖 3. Vision-Language-Action (VLA) Approach

Bridge natural human language + egocentric camera pixels directly to robot actions using **hierarchical and end-to-end VLA architectures**:

- [ ] **Hierarchical VLA (Stage 2 RasPi 3 Camera → VLM/VLA Planner → ESP32 50 Hz RL Brainstem):**
  - Stream compressed front-visor RGB frames + natural-language instructions (*"go to the blue slipper, crouch down, and wave hello"*) from the dorsal **Raspberry Pi 3** to **Gemini Robotics-ER** (or a local quantized VLA server over Wi-Fi), outputting continuous `(vx, vy, wz, height, skill_id)` action chunks at `5–10 Hz` over `Serial1` (`GPIO 18/19 @ 115200 bps` — already wired in `main.cpp`).
- [ ] **Action-Chunking End-to-End VLA (`SmolVLA` / `OpenVLA-OFT` / `π0`-Style Flow Matching):**
  - Collect vision + language + Residual-PPO expert demonstrations in **MuJoCo Studio** using KOTTA-mini's built-in nose camera (`32×32` to `224×224` domain-randomized RGB) across tasks (*follow target, navigate obstacle slalom, approach & bow, dock on charging pad*).
  - Distill into a lightweight **Action-Chunking Transformer / Flow-Matching VLA** predicting `K = 16` future command or joint-residual steps per camera frame, eliminating network jitter.
- [ ] **Voice-Interactive Companion Loop:**
  - Pair a tiny I2S MEMS microphone (`INMP441`) + mini speaker on the Stage 2 deck so KOTTA-mini listens to spoken commands, responds expressively with body posture/dance emotes, and executes visual navigation tasks autonomously.

---

## 🧠 4. Core Software, RL Skills & Embedded Optimization (Zero Hardware Changes)

- [ ] **Autonomous Fall & Self-Righting Policy ("Turtle-Flip" Specialist):**
  - Train Center 5 (`self_righting`) starting from inverted and `90°` side-lying poses (`proj_grav_z >= 0`), using coordinated MG996R hip sweeps + full `2.01:1` 4-bar crank throws to roll back upright automatically.
- [ ] **Rough Terrain, Stairs & Obstacle Heightfields (`mjGEOM_HFIELD`):**
  - Add `10–20 mm` step ledges, uneven rocks, thresholds, and `±18°` ramps in [`rl/env.py`](../rl/env.py) so blind proprioceptive locomotion clears indoor obstacles effortlessly.
- [ ] **Expanded Expressive Emote Bank:**
  - Add *Sit Pretty, Shake Left/Right Paw, Excited Pronk Hop, Curious Head-Tilt Tracking,* and *Sleep/Park Crouch* skills.
- [ ] **`INT8` Symmetric Quantization (`124.7 KB → ~31 KB` Flash, `~180 µs` Inference):**
  - Add `--quantize_int8` to [`rl/export_esp32.py`](../rl/export_esp32.py) using ESP32 Xtensa DSP/FPU dot-products so 4+ complete neural policies can reside simultaneously in ESP32 Flash.

---

## 🔬 5. Real-Robot System Identification (`mujoco.sysid`)

- [ ] **Automated Telemetry Logger:** Add a `/log` CSV/binary stream on the ESP32 recording `50 Hz` `[cmd, slewDeg, projGrav, gyroRadS, accelDyn, batV]` during a 15-second test walk.
- [ ] **MuJoCo 4.1 `mujoco.sysid` Parameter Fit:** Automatically fit real `MG996R`/`SG90` PD gains (`kp`, `dampratio`), transport delay (`ms`), Coulomb joint friction, and Nitrile O-ring modulus (`N/m`) from the hardware log, then re-run [`rl/fuse_and_finetune.py`](../rl/fuse_and_finetune.py) for zero-shot sim-to-real lock.

---

## 📡 6. Low-Cost Stage 1.5 Sensor Additions (`< $5`, Plug-and-Play on Current Hub)

- [ ] **`INA219` High-Side I2C Current/Power Monitor (`0x41` on `GPIO 21/22`):**
  - Direct `100 Hz` servo bus current (`mA`) & power (`W`) sensing for exact physical downward-press force measurement, stall protection, and energy-efficiency RL rewards.
- [ ] **Modular Nose `VL53L5CX` `8×8` Multi-Zone ToF Depth Array:**
  - Drop-in replacement for `03_FrontVisor_Nose` (`2 × M3` screws), giving the standalone ESP32 a `64-pixel` `45°` laser depth map at `15–60 Hz` for fast obstacle dodging, stair/table-edge cliff braking, and hand-gesture pet interaction without needing a Raspberry Pi.
- [ ] **Foot Contact Micro-Switches / Velostat FSR Pads:**
  - Optional binary/analog ground-contact pads under the 4 Raptor ball feet wired to spare ESP32 ADC/GPIO pins for ground-truth stance detection.

---

## 🛠️ 7. Mechanical & Actuation V4.1+ Upgrades

- [ ] **Drop-In Metal-Gear / Coreless Knee Servos (`MG90S` / `DS929MG`):**
  - Direct swap into the V4 SG90 yokes (`2.2–2.5 kg·cm` → **`4.5–5.0 kg·cm` effective tibia torque** via the `2.01:1` 4-bar!) with `0.08 s/60°` high-speed response and zero nylon gear wear during jumps or shoves.
- [ ] **Printed `TPU 95A` High-Grip Foot Boots:**
  - Snap-fit `TPU 95A` treaded boots over the `Ø16.4 mm` ball feet for silent, high-friction (`μ > 1.0`) traction on polished tile and hardwood.
- [ ] **Carbon-Fiber / Laser-Cut Delrin `07_Parallel_TieRod_Dogbone` Links:**
  - Zero-flex `1.5 mm` carbon-fiber coupler rods with brass `M3` bushings for ultra-crisp 4-bar Pin-C repeatability over thousands of walking hours.
- [ ] **Magnetic Pogo-Pin Belly Charging Dock:**
  - Auto-docking `2S` balance-charge contacts integrated into `09_Ventral_Battery_SkidDoor` so KOTTA-mini can visually home onto its pad (via VLA) and squat onto the charger autonomously.
