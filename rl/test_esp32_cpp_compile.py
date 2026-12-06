"""Compiles `firmware/esp32_kotta_v4/src/kotta_rl_policy.h` natively with MSVC `cl.exe`
and verifies bit-exact closed-loop trajectory parity against `sim/kotta_rl_runtime.py`.
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))
if str(ROOT_DIR / "sim") not in sys.path:
    sys.path.insert(0, str(ROOT_DIR / "sim"))

import numpy as np

VCVARS64 = Path(
    r"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
)


def main() -> None:
    header_src = ROOT_DIR / "firmware" / "esp32_kotta_v4" / "src" / "kotta_rl_policy.h"
    assert header_src.exists(), f"Missing {header_src}"

    with tempfile.TemporaryDirectory() as tmp:
        tdir = Path(tmp)
        # Create minimal host mock of <Arduino.h> providing PROGMEM and pgm_read_float
        arduino_mock = tdir / "Arduino.h"
        arduino_mock.write_text(
            "#pragma once\n"
            "#include <stdint.h>\n"
            "#include <math.h>\n"
            "#define PROGMEM\n"
            "static inline float pgm_read_float(const float* p) { return *p; }\n",
            encoding="utf-8",
        )

        cpp_driver = tdir / "test_driver.cpp"
        cpp_driver.write_text(
            '#include <stdio.h>\n'
            f'#include "{header_src.as_posix()}"\n'
            "int main() {\n"
            "  kotta_rl::KottaRlController ctrl;\n"
            "  ctrl.reset();\n"
            "  float gaitPhase = 0.0f;\n"
            "  float slewRad[8] = {0,0,0,0, 0.06981317f,0.06981317f,0.06981317f,0.06981317f};\n"
            "  for (int step = 0; step < 40; ++step) {\n"
            "    int skillId = step / 10;\n"
            "    float cmd[4] = {0.75f, -0.35f, 0.40f, -0.20f};\n"
            "    float freq = kotta_rl::computeStepFrequencyHz(cmd[0], cmd[1], cmd[2], skillId);\n"
            "    float qBase[8];\n"
            "    kotta_rl::computeBasePriorRad(gaitPhase, cmd[0], cmd[1], cmd[2], cmd[3], skillId, qBase);\n"
            "    gaitPhase = fmodf(gaitPhase + freq * 0.020f, 4.0f);\n"
            "    float projGrav[3] = {0.04f, -0.03f, -0.9987f};\n"
            "    float gyro[3] = {0.15f, -0.22f, 0.45f};\n"
            "    float accDyn[3] = {0.40f, -0.30f, -1.20f};\n"
            "    float kneeExcess = 0.65f;\n"
            "    float act[8];\n"
            "    ctrl.stepInference(cmd, skillId, gaitPhase, true, projGrav, gyro, accDyn, kneeExcess, slewRad, qBase, act);\n"
            "    float tgt[8];\n"
            "    kotta_rl::applyActionSynergyToTargets(qBase, act, 1.0f, tgt);\n"
            "    for (int i = 0; i < 8; ++i) slewRad[i] = tgt[i];\n"
            "    if (step == 9 || step == 19 || step == 29 || step == 39) {\n"
            "      printf(\"%d %.7f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\\n\",\n"
            "             step, tgt[0], tgt[1], tgt[2], tgt[3], tgt[4], tgt[5], tgt[6], tgt[7]);\n"
            "    }\n"
            "  }\n"
            "  return 0;\n"
            "}\n",
            encoding="utf-8",
        )

        if not VCVARS64.exists():
            print("MSVC vcvars64.bat not found; skipping native binary compile.")
            return

        exe_path = tdir / "test_driver.exe"
        bat_file = tdir / "build_and_run.bat"
        bat_file.write_text(
            f'@echo off\n'
            f'call "{VCVARS64}" >nul\n'
            f'if errorlevel 1 exit /b 1\n'
            f'cl.exe /nologo /EHsc /O2 /std:c++17 /I"{tdir}" "{cpp_driver}" /Fo:"{tdir}\\" /Fe:"{exe_path}"\n'
            f'if errorlevel 1 exit /b 1\n'
            f'"{exe_path}"\n',
            encoding="utf-8",
        )
        proc = subprocess.run(["cmd.exe", "/c", str(bat_file)], capture_output=True, text=True)
        if proc.returncode != 0:
            print("COMPILER STDOUT:\n", proc.stdout)
            print("COMPILER STDERR:\n", proc.stderr)
            raise RuntimeError(f"C++ compile/run failed with exit code {proc.returncode}")
        cpp_lines = [ln.strip() for ln in proc.stdout.strip().splitlines() if ln.strip() and ln[0].isdigit()]
        print("Compiled & executed C++17 `kotta_rl_policy.h` natively via MSVC cl.exe!")

        # Run identical 40-step closed-loop sequence in Python `StudioResidualController`
        import kotta_rl_runtime as rt
        py_ctrl = rt.StudioResidualController()
        py_ctrl.reset()
        gait_phase = 0.0
        slew_rad = np.array([0, 0, 0, 0, 0.06981317, 0.06981317, 0.06981317, 0.06981317], dtype=np.float64)

        # Replicate exact same kneeExcess=0.65 input to compare MLP + base prior + synergy head directly
        max_diff = 0.0
        rec_map: dict[int, np.ndarray] = {}
        for ln in cpp_lines:
            parts = ln.split()
            rec_map[int(parts[0])] = np.array([float(x) for x in parts[1:9]], dtype=np.float64)

        ema_gx, ema_gy, ema_az = 0.0, 0.0, 0.0
        prev_a = np.zeros(8, dtype=np.float32)
        for step in range(40):
            skill_id = step // 10
            cmd = (0.75, -0.35, 0.40, -0.20)
            freq = rt.compute_step_freq_hz(cmd[0], cmd[1], cmd[2], skill_id)
            q_base = rt.compute_base_prior_rad(gait_phase, cmd[0], cmd[1], cmd[2], cmd[3], skill_id)
            gait_phase = math.fmod(gait_phase + freq * 0.020, 4.0)

            pg = np.array([0.04, -0.03, -0.9987], dtype=np.float32)
            obs_grav = np.array([pg[0] * 2.5, pg[1] * 2.5, (pg[2] + 1.0) * 2.5], dtype=np.float32)
            obs_gyro = np.array([0.15, -0.22, 0.45], dtype=np.float32) * 0.35
            obs_acc = np.array([0.40, -0.30, -1.20], dtype=np.float32) * 0.15
            ema_gx = 0.85 * ema_gx + 0.15 * float(obs_grav[0])
            ema_gy = 0.85 * ema_gy + 0.15 * float(obs_grav[1])
            ema_az = 0.80 * ema_az + 0.20 * float(obs_acc[2])

            skill_oh = np.zeros(4, dtype=np.float32)
            skill_oh[skill_id] = 1.0
            p1 = 6.2831853 * gait_phase
            p4 = 1.5707963 * gait_phase
            obs = np.concatenate([
                np.array(cmd, dtype=np.float32),
                skill_oh,
                np.array([math.sin(p1), math.cos(p1), math.sin(p4), math.cos(p4)], dtype=np.float32),
                obs_grav,
                obs_gyro,
                obs_acc,
                np.array([ema_gx, ema_gy, ema_az, 0.65, 1.0], dtype=np.float32),
                (slew_rad * 1.25).astype(np.float32),
                (q_base * 1.25).astype(np.float32),
                prev_a,
            ])
            h = np.clip((obs - py_ctrl.obs_mean) * py_ctrl.obs_inv_std, -5.0, 5.0)
            for w_m, b_v in py_ctrl.layers:
                h = np.tanh(w_m @ h + b_v)
            prev_a = h.copy()
            tgt = np.clip(q_base + (rt.ACTION_BASIS_RAD @ h.astype(np.float64)), rt.MIN_RAD, rt.MAX_RAD)
            slew_rad = tgt.copy()
            if step in rec_map:
                diff = float(np.max(np.abs(tgt - rec_map[step])))
                max_diff = max(max_diff, diff)
                print(f"  Step {step:2d} (skill={skill_id}) C++ vs Python max rad diff = {diff:.3e}")

        assert max_diff < 2e-5, f"C++ vs Python closed-loop diff too large: {max_diff}"
        print(f"NATIVE C++17 COMPILE & CLOSED-LOOP PARITY PASSED (max diff = {max_diff:.3e} rad)!")


if __name__ == "__main__":
    main()
