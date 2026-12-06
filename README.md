<div align="center">

# 🐾 KOTTA-mini

### Open-Source 8-DOF 3D-Printable Quadruped Robot — Fusion 360 Parametric CAD, Closed-Loop 4-Bar O-Ring Legs, ESP32 Firmware, MuJoCo 4.1 Digital Twin & Residual PPO RL

[![Hardware](https://img.shields.io/badge/Actuators-4%C3%97%20MG996R%20%2B%204%C3%97%20SG90-e86a17?style=for-the-badge)](docs/bom_and_fasteners.md)
[![CAD](https://img.shields.io/badge/CAD-Fusion%20360%20V4%20PLA--Ready-1f6feb?style=for-the-badge)](cad/)
[![Sim](https://img.shields.io/badge/Physics-MuJoCo%204.1%20Studio-2ea043?style=for-the-badge)](sim/)
[![Firmware](https://img.shields.io/badge/MCU-ESP32%20%2B%20PCA9685%2050Hz-8957e5?style=for-the-badge)](firmware/esp32_kotta_v4/)
[![RL](https://img.shields.io/badge/AI-Residual%20PPO%20(PyTorch)-d73a49?style=for-the-badge)](rl/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow?style=for-the-badge)](LICENSE)

<br/>

<img src="docs/media/demo_hero_trot.gif" alt="KOTTA-mini V4 50 Hz Diagonal Trot in MuJoCo Studio" width="88%" />

<p>
  <a href="#-live-physics--gait-showcase"><strong>Live Demos</strong></a> •
  <a href="#-engineering-highlights"><strong>Engineering</strong></a> •
  <a href="#-mechanical--internal-anatomy"><strong>CAD Gallery</strong></a> •
  <a href="#-build-your-own-kotta-mini"><strong>Build Guide</strong></a> •
  <a href="#-mujoco-studio-digital-twin"><strong>MuJoCo Sim</strong></a> •
  <a href="#-residual-ppo-reinforcement-learning"><strong>Residual RL</strong></a> •
  <a href="#-repository-structure"><strong>Folder Map</strong></a>
</p>

</div>

---

## 🌟 What Is KOTTA-mini?

**KOTTA-mini** is a sculpted, **low-cost, 3D-printable 8-DOF hybrid-servo quadruped** engineered from the ground up around off-the-shelf hobby parts (**4× MG996R hip servos** + **4× 9 g SG90 knee servos** + **ESP32** + **PCA9685** + **2× 18650 cells**) — inspired by **KAME32**, **Sesame Bot**, and **RealAnt**.

Instead of fragile direct-drive SG90 knees that stall under robot weight, KOTTA-mini pairs **bilaterally mirrored `2.01 : 1` closed-loop 4-bar crank-rocker linkages** with **passive nitrile O-ring gravity-assist tendons** inside a compact wasp-waist exoskeleton (`136 × 110.6 mm`, `~639 g` ready-to-walk, printed from just **`~195 g` of standard PLA**).

<div align="center">
  <img src="docs/media/hero_banner.png" alt="KOTTA-mini V4 Studio Hero Render" width="96%" />
</div>

---

## 🎬 Live Physics & Gait Showcase

All animations below are rendered directly from KOTTA-mini's **real-world-calibrated `633.6 g` URDF** in **MuJoCo 4.1** with exact closed-loop `mjEQ_CONNECT` 4-bar pins, `120 N/m` nitrile O-ring tendons, `50 Hz` PCA9685 PWM control, and datasheet `MG996R`/`SG90` torque and slew-rate limits.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/demo_crab_scuttle.gif" alt="Omnidirectional Radial Crab Scuttle" width="100%" />
      <br/>
      <strong>Radial Inside/Out Crab Scuttle</strong><br/>
      <sub>Tangential-axis 4-bar knees flare outward &amp; scull inward for true sideways locomotion.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/demo_dance_routine.gif" alt="4-Bar Expressive Quadruped Dance" width="100%" />
      <br/>
      <strong>4-Bar Expressive Quadruped Dance</strong><br/>
      <sub>Beat Groove Bounce → Tripod FR Paw Wave Salute → Diagonal Shimmy → Puppy Play-Bow.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/demo_4bar_mechanism.gif" alt="Close-up 2.01:1 Closed-Loop 4-Bar and O-Ring Tendon" width="100%" />
      <br/>
      <strong>2.01 : 1 Closed-Loop 4-Bar + O-Ring Tendon</strong><br/>
      <sub>SG90 Hole #4 drives a crimson dogbone tie-rod &amp; titanium tibia through 25.7–29.6 mm vertical lift while the orange nitrile O-ring offloads gravity.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/05_completed_robot_4view_check.png" alt="KOTTA-mini 4-View Orthographic Inspection" width="100%" />
      <br/>
      <strong>4-View Orthographic Assembly Check</strong><br/>
      <sub>40 live Fusion 360 joints, <code>0.00 mm³</code> dynamic collisions, bilateral Type-A/B symmetry &amp; ventral battery skid-door.</sub>
    </td>
  </tr>
</table>

---

## ⚡ Engineering Highlights

| Spec | KOTTA-mini V4 Value | Engineering Payoff |
| :--- | :--- | :--- |
| **Actuator Hybrid** | `4× MG996R` (Hips) + `4× SG90` (Knees) | Ultra-affordable BOM with metal-gear hips & lightweight micro knees |
| **4-Bar Torque Multiplier** | **`2.01 : 1`** (`L1 = 10.45 mm → L3 = 21.00 mm`) | Doubles SG90 knee output (`1.8 → 3.62 kg·cm`) for a **`4.3×` trot torque safety margin** |
| **Passive Gravity Assist** | `4×` Nitrile O-Rings (`ID 22 × 2.0 mm`) | Offloads stance weight & adds elastic shock compliance across every knee |
| **Foot Traction** | `Ø16.4 mm` Ball Feet + `ID 12 × 2.5 mm` O-Rings | Non-slip `μ ≈ 0.90` rubber tire grip across hardwood, tile, and desk mats |
| **Double-Shear Pivots** | Coaxial upper `M3` idler pins + retainer washers | Eliminates hip servo spline bending loads and plastic fatigue |
| **3D Print Budget** | **`~195 g` standard PLA/PLA+** (`3` plates, `~9.5 hrs`) | Pre-oriented STLs align layer lines with load paths (`00` fit-test coupon prints in 18 min) |
| **Power & Anti-Brownout** | Single `LM2596` (`5.20 V`) + `1N5819` + `1000/470 µF` | Prevents ESP32 resets during 4A–7A MG996R peak bursts; **15-sec bottom battery door** |
| **Modular Expansion** | Optional `MPU6050` CoG bay + `Raspberry Pi 3` dorsal bosses | Works cleanly **with or without IMU**; pre-drilled for Stage 2 RasPi 3 + front camera |

---

## 🔩 Mechanical & Internal Anatomy

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/01_electronics_and_brownout_bay.png" alt="Tiered Electronics and Anti-Brownout Bay" width="100%" />
      <br/>
      <strong>Tiered Internal Electronics &amp; Anti-Brownout Bay</strong><br/>
      <sub>Tier 1: LM2596 buck, 1000 µF + 470 µF + 1N5819 cradles, 10 A fuse, optional MPU6050 CoG pocket. Tier 2: Pin-header relief ESP32 cradle + PCA9685/Maestro 12 deck.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/02_bottom_battery_skiddoor_and_horns.png" alt="Ventral Battery Skid Door and Inverted MG996R Horns" width="100%" />
      <br/>
      <strong>15-Sec Ventral Battery Skid-Door &amp; Inverted Hips</strong><br/>
      <sub>Swap <code>2× 18650</code> cells from underneath via 2 captive M3 screws without opening the carapace. Inverted <code>-Z</code> MG996R splines bolt to <code>Ø24 mm</code> circular horns.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/03_single_leg_4bar_assembly.png" alt="Single Leg Closed-Loop 4-Bar Assembly" width="100%" />
      <br/>
      <strong>Bilateral Mirrored 4-Bar Leg Sub-Assembly</strong><br/>
      <sub>Type A (FL/RR) &amp; Type B (FR/RL) yokes mirror SG90 placement symmetrically, keeping tie-rods &amp; molded O-ring posts collision-free across <code>[-40°, +50°]</code>.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/04_top_canopy_4_coaxial_hip_bosses.png" alt="Top Canopy Coaxial Hip Bosses and RPi3 Standoffs" width="100%" />
      <br/>
      <strong>Dorsal Canopy: Coaxial Hip Journals &amp; RasPi 3 Deck</strong><br/>
      <sub>4 double-shear upper hip bosses tie into the canopy while raised <code>58 × 49 mm</code> M2.5 standoffs stand ready for Stage 2 Raspberry Pi 3 + ribbon pass-through.</sub>
    </td>
  </tr>
</table>

### System Architecture

```mermaid
flowchart LR
    subgraph PHONE["Controller / Edge Brain"]
        UI["Phone Dual-Joystick Web UI<br/>(Wi-Fi AP 192.168.4.1)"]
        RPI["Stage 2 (Optional)<br/>Raspberry Pi 3 + Camera"]
    end

    subgraph MCU["ESP32 DevKit V1 — 50 Hz Control Loop"]
        PRIOR["Continuous 4-Skill Base Gait Prior<br/>(Omni Trot / Spring / Crawl / Dance)"]
        RL["Residual PPO Actor (50→128→128→64→8)<br/>~124 KB PROGMEM • &lt;0.5 ms"]
        TRIM["Slew Limiter + HW Signs + NVS Trims"]
    end

    subgraph HW["KOTTA-mini V4 Hardware"]
        IMU["Optional MPU6050 IMU<br/>(I2C 0x68 — 6-Axis)"]
        PCA["PCA9685 12/16-Ch PWM<br/>(I2C 0x40 @ 50 Hz)"]
        SERVOS["4× MG996R Hips + 4× SG90 4-Bar Knees<br/>+ 4× Nitrile O-Ring Tendons"]
    end

    UI -->|"(vx, vy, wz, height, skill)"| PRIOR
    UI --> RL
    RPI -. "UART1 115200 bps" .-> MCU
    IMU -. "Roll/Pitch, Gyro, Accel" .-> RL
    PRIOR --> TRIM
    RL -->|"Residual Δq"| TRIM
    TRIM --> PCA --> SERVOS
```

---

## 🛠️ Build Your Own KOTTA-mini

Everything needed to print, wire, calibrate, and simulate KOTTA-mini from scratch is included in this repository.

### Step 1 — 3D Print All 14 Parts (`~195 g` PLA)

> 📦 **One-Click Print Pack:** Download [`KOTTA_Mini_3D_Print_Pack_For_Friend.zip`](KOTTA_Mini_3D_Print_Pack_For_Friend.zip) (`3.5 MB`) for all 14 bed-oriented STLs + visual print guide, or grab individual files from [`cad/exports/stl_pla_print_ready/`](cad/exports/stl_pla_print_ready/).

<div align="center">
  <img src="docs/images/00_stl_parts_catalog.png" alt="Visual Catalog of All 14 3D-Printable KOTTA-mini Parts" width="90%" />
</div>

1. **Print [`00_PLA_FitTest_Coupon_x1.stl`](cad/exports/stl_pla_print_ready/00_PLA_FitTest_Coupon_x1.stl) FIRST** (`~18 min`, zero supports) to check M3 nut traps & pin tolerances on your printer.
2. Slice the remaining 3 plates using **`0.4 mm` nozzle, `0.20 mm` layers, `4–5` walls, `25%` Gyroid, `215 °C` PLA/PLA+**, **Tree Supports (Buildplate Only)** on just the 5 parts that need them — **do not rotate the STLs**, they are pre-oriented for peak bending strength!
3. Full slicer checklist & plate layout: [**`docs/FRIEND_3D_PRINT_GUIDE.md`**](docs/FRIEND_3D_PRINT_GUIDE.md) • [**`docs/pla_printing_and_preassembly_checklist.md`**](docs/pla_printing_and_preassembly_checklist.md) • [**`docs/VISUAL_ASSEMBLY_GUIDE.md`**](docs/VISUAL_ASSEMBLY_GUIDE.md).

---

### Step 2 — Bill of Materials & Anti-Brownout Wiring

<details>
<summary><strong>Click to expand Core Hardware BOM (Stage 1 Standalone Robot)</strong></summary>

| Component | Qty | Notes |
| :--- | :---: | :--- |
| **MG996R Metal-Gear Servo** + `Ø24 mm` Circular Horn | 4 | Hip yaw (`Ch 0–3`), inverted `-Z` spline |
| **SG90 9 g Micro Servo** + Single-Arm Horn | 4 | Knee crank (`Ch 4–7`), linked at Horn Hole #4 (`r = 10.45 mm`) |
| **ESP32 DevKit V1 (30-Pin)** | 1 | Snaps into pin-header relief cradle + 1-screw clip |
| **12/16-Ch PCA9685** *(or Pololu Maestro 12)* | 1 | Tier 2 right bay (`I2C @ 0x40`, `GPIO 21/22`) |
| **LM2596 DC-DC Buck Converter** | 1 | **MUST be tuned to `5.20 V` unloaded before wiring!** |
| **2× 18650 Battery Holder + Cells** | 1 | Bottom-loading ventral cartridge (`7.4–8.4 V`) |
| **Brownout Protection Kit** | 1 | `1000 µF 16V` cap + `1N5819` Schottky diode + `470 µF 10V` cap + `10 A` fuse + `KCD11` switch |
| **Nitrile O-Rings (Foot Grip & Knee Assist)** | 4 + 4 | `ID 12 × CS 2.5 mm` (foot tires) + `ID 22 × CS 2.0 mm` (knee gravity assist) |
| **MPU6050 (`GY-521`) 6-Axis IMU** *(Optional)* | 0 or 1 | Central CoG mount (`I2C @ 0x68`) — enables active push/tilt recovery |
| **Metric Fasteners** | Kit | `M3 × 8/10/12 mm`, `M3` hex/nyloc nuts, `M2.5 × 6 mm`, `M2 × 8 mm` — see [`docs/bom_and_fasteners.md`](docs/bom_and_fasteners.md) |

</details>

> [!CAUTION]
> **Tune the `LM2596` Buck Converter to `5.20 V` Unloaded First!** Factory modules can output full battery voltage (`8.4 V`), which instantly destroys `SG90` servos and the ESP32. Follow the step-by-step power & brownout schematic in [**`docs/wiring_and_power.md`**](docs/wiring_and_power.md).

---

### Step 3 — Flash ESP32 & Zero-Calibrate (`http://192.168.4.1`)

```bash
# Using PlatformIO (recommended)
cd firmware/esp32_kotta_v4
pio run -t upload -t monitor
```
*(Or open [`firmware/esp32_kotta_v4/esp32_kotta_v4.ino`](firmware/esp32_kotta_v4/esp32_kotta_v4.ino) directly in Arduino IDE with `Adafruit PWM Servo Driver Library`.)*

1. **Safe Horn-Mounting Boot:** Every power-up defaults safely to **`MODE_CALIBRATE_ZERO` (`1500 µs` / `0.0°`)** so horns never slam on power-on.
2. Rest the chassis on the printed **`10_Leg_ZeroCalibration_Jig`** (`36.70 mm` neutral belly stand) and install all 8 horns + dogbone links cleanly at zero.
3. Connect to Wi-Fi AP **`KOTTA-mini`** (password: **`kottamini`**), open **`http://192.168.4.1`**, fine-tune sub-degree NVS servo trims, click **Save Trims to NVS**, and start walking! Full guide: [**`docs/assembly_and_calibration.md`**](docs/assembly_and_calibration.md).

---

## 🖥️ MuJoCo Studio Digital Twin

Launch the live closed-loop 4-bar + O-ring tendon physics testbed with 3D foot-arc trails, torque telemetry, and benchtop air-rack switching:

```bash
# 1. Install MuJoCo 4.1+ into a clean virtual environment
uv venv .venv --python 3.11
uv pip install --python .venv/Scripts/python.exe "mujoco>=4.1.0" numpy

# 2. Verify URDF inertias & closed-loop 4-bar Pin-C accuracy (< 0.01 mm error)
.venv/Scripts/python.exe urdf/validate_urdf.py

# 3. Launch Interactive MuJoCo Studio Gait Lab (native window or --web browser stream)
.venv/Scripts/python.exe sim/launch_standalone.py
# .venv/Scripts/python.exe sim/launch_standalone.py --web
```

---

## 🧠 Residual PPO Reinforcement Learning

The [`rl/`](rl/) stack upgrades KOTTA-mini's open-loop gaits into an adaptive, closed-loop **Asymmetric Residual PPO** controller exported directly to the **ESP32 at 50 Hz (`124.7 KB` Flash `PROGMEM`, `0 B` heap, `~450 µs` inference)**:

- **Drone Mode-2 Dual-Joystick Control (`http://192.168.4.1` & MuJoCo Studio):** Continuous `(vx, vy, wz, height)` commands across **Omni Trot**, **Active Spring Stand**, **4-Beat Crawl**, and **4-Bar Dance**.
- **32-Thread Vectorized Closed-Loop Physics:** Trained across **18M+ steps** on `mujoco.batch.Batch` using the exact `mjEQ_CONNECT` 4-bar + O-ring tendon model with friction (`μ = 0.32–1.25`), Stage 2 RasPi 3 mass (`+55 g`), servo trim, and IMU-dropout domain randomization.
- **4 Specialist Training Centers → 1 Unified ESP32 Policy (`1000 Hz` Verified):**
  1. `walk_omni` — Cuts drone-joystick velocity RMSE by **`26.9%`** (`73.9 → 54.0 mm/s`), Bare-PLA + RasPi3 RMSE by **`30.9%`** (`76.5 → 52.8 mm/s`), and boosts lateral crab speed **`+59%`** (`46.5 → 74.0 mm/s` with `4.5 mm` cross-drift).
  2. `push_recovery` — Survives 360° dorsal-carapace tipping shoves (`50.0%` vs `43.8%` at extreme `9.8 N` / `1.56×` body weight) and `93.8–100%` sustained `4.8 N` tether pulls.
  3. `spring_compliance` — Achieves **`10.81 mm` active suspension yield** under `-4.8 N` downward press (`33.8×` more compliant than rigid `0.32 mm` open-loop!), cooperating with the 4 Nitrile O-ring tendons and rebounding within **`0.10 mm`** on release.
  4. `dance_agile` — Stabilizes the 4-bar expressive dance (`31.5 mm` FR paw-wave salute, `+48.6%` over open-loop) and `62.3 mm/s` 4-beat crawl with zero falls.
  5. **DAgger Distillation + Joint PPO Fusion** ([`rl/fuse_and_finetune.py`](rl/fuse_and_finetune.py)) → Verified to **`1.05e-6 rad`** closed-loop parity against native C++17 [`firmware/esp32_kotta_v4/src/kotta_rl_policy.h`](firmware/esp32_kotta_v4/src/kotta_rl_policy.h).

<div align="center">
  <img src="docs/media/kotta_rl_verification_report.png" alt="KOTTA-mini V4 Multi-Center Residual PPO 1000 Hz Verification" width="96%" />
</div>

See [**`rl/README.md`**](rl/README.md) for training, benchmarking, and C++ parity commands.

---

## 📂 Repository Structure

```text
KOTTA-Mini/
├── cad/                                  # Fusion 360 parametric V4 CAD & print-ready exports
│   ├── parameters.json                   # Single source of truth (coordinates, tolerances, 4-bar specs)
│   ├── orient_stls_for_pla.py            # Reproducible PLA layer-line bed orientation script
│   ├── fusion360_add_in/                 # Native Fusion 360 Python generator add-in
│   └── exports/
│       ├── stl_pla_print_ready/          # ★ 14 watertight, pre-oriented STLs ready to slice!
│       ├── step/                         # Individual STEP parts + Master V4 Assembly STEP
│       └── stl/                          # Native local-frame STLs for URDF generation
├── docs/                                 # Engineering manuals, BOM, wiring & visual media
│   ├── FRIEND_3D_PRINT_GUIDE.md          # Friendly 3-plate 3D printing checklist (~195 g PLA)
│   ├── VISUAL_ASSEMBLY_GUIDE.md          # Illustrated step-by-step mechanical build guide
│   ├── assembly_and_calibration.md       # Electronics install, 5.20 V setup & 90° horn zeroing
│   ├── bom_and_fasteners.md              # Full hardware BOM + M3/M2.5/M2 screw map
│   ├── future_enhancements.md            # Next-gen AI (World Models, VLA), fast reflex & V4.1 checklist
│   ├── kinematics_and_4bar.md            # Closed-form 2.01:1 4-bar IK & SG90 torque proof
│   ├── pla_printing_and_preassembly_checklist.md
│   ├── wiring_and_power.md               # Single-buck brownout filter schematic & ESP32 pinouts
│   ├── images/                           # Fusion 360 cutaway & STL catalog renders
│   └── media/                            # MuJoCo 4.1 hero render & animated gait/mechanism GIFs
├── firmware/esp32_kotta_v4/              # PlatformIO & Arduino ESP32 firmware (Wi-Fi trim UI + 50 Hz gaits)
├── urdf/                                 # Real-world 633.6 g URDF, meter-scale meshes & 4-bar validator
├── sim/                                  # Live MuJoCo Studio 4.1 interactive gait & telemetry testbed
├── rl/                                   # Multi-center Residual PPO RL pipeline & ESP32 C++ exporter
├── KOTTA_Mini_3D_Print_Pack_For_Friend.zip  # Ready-to-download 3.5 MB 3D print bundle
├── PROJECT_CONTEXT.md                    # Master V3/V4 mechanical & electrical engineering spec
└── LICENSE                               # MIT License
```

---

## 🗺️ Roadmap

- [x] **Phase 1 — Parametric CAD & Printable V4 Hardware:** 40-joint Fusion 360 assembly, `0.00 mm³` interference, 14 bed-oriented PLA STLs, O-ring hooks, ventral battery door, and full visual build docs.
- [x] **Phase 2 — ESP32 Firmware & MuJoCo 4.1 Digital Twin:** `1500 µs` safe zero-calibration boot, Wi-Fi NVS trim UI (`192.168.4.1`), 50 Hz gaits, real-world `633.6 g` URDF, and live MuJoCo Studio testbed.
- [x] **Phase 3 — Unified Multi-Center Residual PPO → ESP32:** Converged 4-center Residual PPO distilled & joint-PPO fused into one `~450 µs` ESP32 `PROGMEM` policy (`kotta_rl_policy.h`), Drone Mode-2 Dual-Joystick phone Web UI (`192.168.4.1`), and live MuJoCo Studio 3D Perturbation & Spring Lab.
- [ ] **Phase 4 — High-Speed Reflexes, World Models, VLA & V4.1 Hardware:** Sub-10ms spinal reflex arc & dynamic sprint gaits, `DreamerV3`/`TD-MPC2` online World Models, Stage 2 RasPi 3 + Gemini Robotics-ER / Action-Chunking VLA, `mujoco.sysid`, and Stage 1.5/V4.1 upgrades — see full checklist in [**`docs/future_enhancements.md`**](docs/future_enhancements.md).

---

## 🤝 Credits & License

Inspired by the open-source quadruped community — **KAME32** (*JavierIH*), **Sesame Bot** (*Dorian Todd*), **RealAnt**, and **DeepMind MuJoCo**.

Released under the [**MIT License**](LICENSE). Feel free to print, remix, simulate, train, and share your own **KOTTA-mini** builds!
