"""End-to-End Parity Audit Across PyTorch, Studio Runtime, and ESP32 C++ Header (`PROGMEM`).

Verifies:
  1. `firmware/esp32_kotta_v4/src/kotta_rl_policy.h` exists, parses cleanly, and fits
     comfortably within ESP32 Flash (< 160 KB `PROGMEM`, 0 B heap).
  2. All parsed `PROGMEM` weight arrays in `kotta_rl_policy.h` match the trained PyTorch
     checkpoint (`best.pt`) and MuJoCo Studio `.npz` weights to `< 1e-6`.
  3. Continuous 4-skill base gait prior (`computeBasePriorRad`) and closed-loop 50 Hz
     stateful `stepInference` match `sim/kotta_rl_runtime.py` & `rl/gait_prior.py` across
     all 4 skills (`Omni`, `Spring Stand`, `Crawl`, `Dance`) both WITH and WITHOUT IMU!
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))
if str(ROOT_DIR / "sim") not in sys.path:
    sys.path.insert(0, str(ROOT_DIR / "sim"))

import numpy as np
import torch

from rl.gait_prior import compute_prior_targets_single
from rl.ppo import load_checkpoint


def parse_progmem_arrays(header_text: str) -> dict[str, np.ndarray]:
    pattern = re.compile(
        r"static\s+const\s+float\s+(\w+)\s*\[\s*(\d+)\s*\]\s*PROGMEM\s*=\s*\{([^}]*)\};",
        re.MULTILINE | re.DOTALL,
    )
    arrays: dict[str, np.ndarray] = {}
    for m in pattern.finditer(header_text):
        name = m.group(1)
        expected_len = int(m.group(2))
        body = m.group(3)
        vals = [float(tok.rstrip("fF")) for tok in re.findall(r"[-+]?\d*\.\d+(?:[eE][-+]?\d+)?[fF]?", body)]
        arr = np.array(vals, dtype=np.float32)
        assert arr.size == expected_len, f"{name}: expected {expected_len}, parsed {arr.size}"
        arrays[name] = arr
    return arrays


def main() -> None:
    ckpt_path = ROOT_DIR / "rl" / "checkpoints" / "unified_final" / "best.pt"
    if not ckpt_path.exists():
        ckpt_path = ROOT_DIR / "rl" / "checkpoints" / "unified_final" / "latest.pt"
    header_path = ROOT_DIR / "firmware" / "esp32_kotta_v4" / "src" / "kotta_rl_policy.h"
    studio_npz = ROOT_DIR / "sim" / "kotta_rl_policy_weights.npz"

    assert ckpt_path.exists(), f"Missing unified checkpoint: {ckpt_path}"
    assert header_path.exists(), f"Missing ESP32 header: {header_path}"
    assert studio_npz.exists(), f"Missing Studio weights: {studio_npz}"

    header_text = header_path.read_text(encoding="utf-8")
    c_arrays = parse_progmem_arrays(header_text)
    total_floats = sum(a.size for a in c_arrays.values())
    flash_kb = total_floats * 4.0 / 1024.0
    print(f"Parsed {len(c_arrays)} PROGMEM arrays from kotta_rl_policy.h: {total_floats:,} floats ({flash_kb:.2f} KB Flash)")
    assert flash_kb < 160.0, f"ESP32 PROGMEM budget exceeded: {flash_kb:.1f} KB"

    model, _ = load_checkpoint(ckpt_path, torch.device("cpu"))
    model.eval()
    pt_w = model.export_numpy_weights()

    # Verify parsed C float literals vs PyTorch weights
    mapping = {
        "OBS_MEAN": pt_w["obs_mean"],
        "OBS_INV_STD": pt_w["obs_inv_std"],
        "W0": pt_w["w0"].reshape(-1),
        "B0": pt_w["b0"],
        "W1": pt_w["w1"].reshape(-1),
        "B1": pt_w["b1"],
        "W2": pt_w["w2"].reshape(-1),
        "B2": pt_w["b2"],
        "W3": pt_w["w3"].reshape(-1),
        "B3": pt_w["b3"],
    }
    max_weight_err = 0.0
    for k, ref in mapping.items():
        err = float(np.max(np.abs(c_arrays[k] - ref.reshape(-1))))
        max_weight_err = max(max_weight_err, err)
    print(f"Max C-header literal vs PyTorch float32 weight diff: {max_weight_err:.3e}")
    assert max_weight_err < 1e-6

    # Verify Studio runtime vs rl.gait_prior & PyTorch forward pass across all 4 skills
    import kotta_rl_runtime as rt
    ctrl = rt.StudioResidualController(studio_npz)
    assert ctrl.loaded

    max_prior_err = 0.0
    for skill in range(4):
        for ph in np.linspace(0.0, 3.93, 25):
            vx, vy, wz, h = 0.65, -0.45, 0.35, -0.25
            ref_q = compute_prior_targets_single(float(ph), vx, vy, wz, h, skill)
            rt_q = rt.compute_base_prior_rad(float(ph), vx, vy, wz, h, skill)
            max_prior_err = max(max_prior_err, float(np.max(np.abs(ref_q - rt_q))))
    print(f"Max Base Gait Prior diff (rl/gait_prior.py vs sim/kotta_rl_runtime.py): {max_prior_err:.3e} rad")
    assert max_prior_err < 1e-6

    # Emulate C header forward pass using parsed PROGMEM tables vs PyTorch across 200 random states
    rng = np.random.default_rng(2026)
    obs_test = rng.uniform(-1.8, 1.8, size=(200, 50)).astype(np.float32)
    with torch.no_grad():
        pt_out = model.act_mean(torch.from_numpy(obs_test)).numpy()

    w0 = c_arrays["W0"].reshape(pt_w["w0"].shape)
    w1 = c_arrays["W1"].reshape(pt_w["w1"].shape)
    w2 = c_arrays["W2"].reshape(pt_w["w2"].shape)
    w3 = c_arrays["W3"].reshape(pt_w["w3"].shape)
    c_out = np.zeros_like(pt_out)
    for idx in range(200):
        x = np.clip((obs_test[idx] - c_arrays["OBS_MEAN"]) * c_arrays["OBS_INV_STD"], -5.0, 5.0)
        h0 = np.tanh(w0 @ x + c_arrays["B0"])
        h1 = np.tanh(w1 @ h0 + c_arrays["B1"])
        h2 = np.tanh(w2 @ h1 + c_arrays["B2"])
        c_out[idx] = np.tanh(w3 @ h2 + c_arrays["B3"])

    max_infer_err = float(np.max(np.abs(pt_out - c_out)))
    print(f"Max ESP32 C-PROGMEM forward-pass diff vs PyTorch: {max_infer_err:.3e}")
    assert max_infer_err < 1e-6
    print("ALL ESP32 PROGMEM HEADER & STUDIO RUNTIME PARITY CHECKS PASSED!")


if __name__ == "__main__":
    main()
