"""Full-Scale Specialist PPO Training Orchestrator for KOTTA-mini V4.

Trains all 4 Specialist Centers to convergence and benchmarks each against the
Open-Loop V4 Base Gait Prior.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from rl.evaluate_suite import benchmark_policy
from rl.networks import NumpyResidualPolicy
from rl.ppo import PPOConfig, train_ppo

SPECIALIST_SPECS = [
    ("walk_omni",         200, 3.5e-4, 0.28),
    ("push_recovery",     200, 3.5e-4, 0.32),
    ("spring_compliance", 220, 4.0e-4, 0.34),
    ("dance_agile",       180, 3.5e-4, 0.28),
]


def main() -> None:
    parser = argparse.ArgumentParser(description="Train KOTTA-mini 4 Specialist Residual PPO Centers.")
    parser.add_argument("--nsim", type=int, default=512)
    parser.add_argument("--scale", type=float, default=1.0, help="Multiplier on specialist iteration counts.")
    parser.add_argument("--only", type=str, default="", help="Optional single regime name to train.")
    args = parser.parse_args()

    spec_root = ROOT_DIR / "rl" / "checkpoints" / "specialists"
    spec_root.mkdir(parents=True, exist_ok=True)

    t0_all = time.perf_counter()
    print("=== Evaluating Open-Loop Baseline (1000 Hz Physics Parity) ===", flush=True)
    baseline_eval = benchmark_policy(None, sim_dt=0.001, imu_enabled=True)
    (spec_root / "baseline_eval.json").write_text(json.dumps(baseline_eval, indent=2), encoding="utf-8")

    all_evals: dict[str, dict] = {"open_loop_baseline": baseline_eval}

    for regime, base_iters, lr, init_std in SPECIALIST_SPECS:
        if args.only and regime != args.only:
            continue
        iters = max(40, int(round(base_iters * args.scale)))
        out_dir = spec_root / regime
        cfg = PPOConfig(
            regime=regime,
            nsim=args.nsim,
            horizon=32,
            max_iterations=iters,
            learning_rate=lr,
            min_lr=4.0e-5,
            init_std=init_std,
            save_interval=max(25, iters // 4),
            seed=100 + len(all_evals),
        )
        model, _ = train_ppo(cfg, out_dir, log_every=20)

        # Evaluate best checkpoint if saved, else final model
        best_npz = out_dir / "best.npz"
        pol = NumpyResidualPolicy.from_npz(best_npz) if best_npz.exists() else NumpyResidualPolicy(model.export_numpy_weights())
        ev = benchmark_policy(pol, sim_dt=0.001, imu_enabled=True)
        (out_dir / "eval_1000hz.json").write_text(json.dumps(ev, indent=2), encoding="utf-8")
        all_evals[regime] = ev
        print(f"--- [{regime}] 1000 Hz Benchmark Summary ---", flush=True)
        print(json.dumps({k: v for k, v in ev.items() if k != "spring_compliance"}, indent=2), flush=True)
        sc_summary = {k: v for k, v in ev["spring_compliance"].items() if k != "trace"}
        print("  spring_compliance:", sc_summary, flush=True)

    (spec_root / "all_specialists_eval.json").write_text(json.dumps(all_evals, indent=2), encoding="utf-8")
    print(f"\n=== ALL SPECIALIST CENTERS COMPLETE in {(time.perf_counter() - t0_all)/60.0:.1f} min ===", flush=True)


if __name__ == "__main__":
    main()
