"""GPU-Accelerated Residual PPO & Multi-Expert Distillation Engine for KOTTA-mini V4."""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Any

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim

from .env import KottaQuadrupedBatchEnv, ACTOR_OBS_DIM, CRITIC_OBS_DIM, ACTION_DIM
from .networks import ResidualActorCritic


@dataclass
class PPOConfig:
    regime: str = "walk_omni"
    nsim: int = 256
    horizon: int = 32
    max_iterations: int = 200
    learning_rate: float = 3.0e-4
    min_lr: float = 5.0e-5
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_coef: float = 0.20
    ent_coef: float = 0.0004
    vf_coef: float = 0.50
    max_grad_norm: float = 0.80
    update_epochs: int = 5
    num_minibatches: int = 4
    init_std: float = 0.24
    episode_length_s: float = 10.0
    sim_dt: float = 0.002
    seed: int = 42
    save_interval: int = 50


def save_checkpoint(
    path: Path,
    model: ResidualActorCritic,
    optimizer: optim.Optimizer | None,
    iteration: int,
    config: dict[str, Any],
    history: list[dict[str, float]],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(
        {
            "iteration": iteration,
            "model_state_dict": model.state_dict(),
            "optimizer_state_dict": optimizer.state_dict() if optimizer is not None else None,
            "config": config,
            "history": history,
        },
        str(path),
    )
    # Also save portable `.npz` weights alongside `.pt`
    np.savez(str(path.with_suffix(".npz")), **model.export_numpy_weights())


def load_checkpoint(path: Path, device: torch.device) -> tuple[ResidualActorCritic, dict[str, Any]]:
    ckpt = torch.load(str(path), map_location=device, weights_only=False)
    cfg = ckpt.get("config", {})
    model = ResidualActorCritic(init_std=cfg.get("init_std", 0.30)).to(device)
    model.load_state_dict(ckpt["model_state_dict"])
    return model, ckpt


def train_ppo(
    cfg: PPOConfig,
    out_dir: Path,
    init_model: ResidualActorCritic | None = None,
    freeze_norm: bool = False,
    bc_anchor_model: ResidualActorCritic | None = None,
    bc_anchor_coef: float = 0.0,
    log_every: int = 10,
) -> tuple[ResidualActorCritic, list[dict[str, float]]]:
    """Run vectorized PPO training on `KottaQuadrupedBatchEnv` + CUDA PyTorch."""
    out_dir.mkdir(parents=True, exist_ok=True)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.manual_seed(cfg.seed)
    np.random.seed(cfg.seed)

    env = KottaQuadrupedBatchEnv(
        nsim=cfg.nsim,
        regime=cfg.regime,
        sim_dt=cfg.sim_dt,
        episode_length_s=cfg.episode_length_s,
        enable_domain_rand=True,
        seed=cfg.seed,
    )

    if init_model is not None:
        model = init_model.to(device)
    else:
        model = ResidualActorCritic(init_std=cfg.init_std).to(device)

    if bc_anchor_model is not None:
        bc_anchor_model = bc_anchor_model.to(device)
        bc_anchor_model.eval()

    optimizer = optim.Adam(model.parameters(), lr=cfg.learning_rate, eps=1e-5)

    T, N = cfg.horizon, cfg.nsim
    batch_size = T * N
    minibatch_size = batch_size // cfg.num_minibatches

    obs_buf = torch.zeros((T, N, ACTOR_OBS_DIM), dtype=torch.float32, device=device)
    cobs_buf = torch.zeros((T, N, CRITIC_OBS_DIM), dtype=torch.float32, device=device)
    act_buf = torch.zeros((T, N, ACTION_DIM), dtype=torch.float32, device=device)
    logp_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    rew_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    done_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    val_buf = torch.zeros((T, N), dtype=torch.float32, device=device)

    a_obs_np, c_obs_np = env.reset()
    a_obs = torch.from_numpy(a_obs_np).to(device)
    c_obs = torch.from_numpy(c_obs_np).to(device)

    history: list[dict[str, float]] = []
    best_rew = -1e9
    t_start = time.perf_counter()

    print(
        f"\n=== PPO Training [{cfg.regime}] | device={device} | nsim={N} | horizon={T} "
        f"| steps/iter={batch_size} | max_iters={cfg.max_iterations} ===",
        flush=True,
    )

    for it in range(1, cfg.max_iterations + 1):
        it_t0 = time.perf_counter()
        # Cosine / linear LR annealing
        frac = 1.0 - (it - 1.0) / max(1.0, float(cfg.max_iterations))
        cur_lr = cfg.min_lr + (cfg.learning_rate - cfg.min_lr) * frac
        for pg in optimizer.param_groups:
            pg["lr"] = cur_lr

        # Collect rollout
        ep_metrics_acc: dict[str, float] = {}
        model.eval()
        for t in range(T):
            if not freeze_norm:
                model.actor_norm.update(a_obs)
            model.critic_norm.update(c_obs)

            obs_buf[t] = a_obs
            cobs_buf[t] = c_obs

            with torch.no_grad():
                action, logprob, _, value = model.get_action_and_value(a_obs, c_obs)
            act_buf[t] = action
            logp_buf[t] = logprob
            val_buf[t] = value

            next_a_np, next_c_np, rew_np, done_np, m_step = env.step(action.cpu().numpy())
            rew_buf[t] = torch.from_numpy(rew_np).to(device)
            done_buf[t] = torch.from_numpy(done_np.astype(np.float32)).to(device)

            a_obs = torch.from_numpy(next_a_np).to(device)
            c_obs = torch.from_numpy(next_c_np).to(device)

            for k, v in m_step.items():
                ep_metrics_acc[k] = ep_metrics_acc.get(k, 0.0) + v / T

        # Compute GAE advantages
        with torch.no_grad():
            next_val = model.value(c_obs)
            advantages = torch.zeros_like(rew_buf)
            lastgaelam = torch.zeros(N, dtype=torch.float32, device=device)
            for t in reversed(range(T)):
                nextnonterminal = 1.0 - done_buf[t]
                nextvalues = next_val if t == T - 1 else val_buf[t + 1]
                delta = rew_buf[t] + cfg.gamma * nextvalues * nextnonterminal - val_buf[t]
                lastgaelam = delta + cfg.gamma * cfg.gae_lambda * nextnonterminal * lastgaelam
                advantages[t] = lastgaelam
            returns = advantages + val_buf

        # Flatten rollout batch
        b_obs = obs_buf.reshape(batch_size, ACTOR_OBS_DIM)
        b_cobs = cobs_buf.reshape(batch_size, CRITIC_OBS_DIM)
        b_act = act_buf.reshape(batch_size, ACTION_DIM)
        b_logp = logp_buf.reshape(batch_size)
        b_adv = advantages.reshape(batch_size)
        b_ret = returns.reshape(batch_size)
        b_val = val_buf.reshape(batch_size)

        if bc_anchor_model is not None and bc_anchor_coef > 0.0:
            with torch.no_grad():
                b_anchor_mean = bc_anchor_model.act_mean(b_obs)
        else:
            b_anchor_mean = None

        # PPO epochs
        model.train()
        pg_losses, v_losses, ent_losses, kl_vals = [], [], [], []
        inds = np.arange(batch_size)
        for _ in range(cfg.update_epochs):
            np.random.shuffle(inds)
            for start in range(0, batch_size, minibatch_size):
                mb_idx = inds[start : start + minibatch_size]
                _, newlogprob, entropy, newvalue = model.get_action_and_value(
                    b_obs[mb_idx], b_cobs[mb_idx], b_act[mb_idx]
                )
                logratio = newlogprob - b_logp[mb_idx]
                ratio = logratio.exp()

                with torch.no_grad():
                    approx_kl = ((ratio - 1.0) - logratio).mean().item()
                kl_vals.append(approx_kl)

                mb_adv = b_adv[mb_idx]
                mb_adv = (mb_adv - mb_adv.mean()) / (mb_adv.std() + 1e-8)

                pg_loss1 = -mb_adv * ratio
                pg_loss2 = -mb_adv * torch.clamp(ratio, 1.0 - cfg.clip_coef, 1.0 + cfg.clip_coef)
                pg_loss = torch.max(pg_loss1, pg_loss2).mean()

                # Clipped value loss
                v_clipped = b_val[mb_idx] + torch.clamp(newvalue - b_val[mb_idx], -cfg.clip_coef, cfg.clip_coef)
                v_loss = 0.5 * torch.max((newvalue - b_ret[mb_idx]) ** 2, (v_clipped - b_ret[mb_idx]) ** 2).mean()

                ent_loss = entropy.mean()
                loss = pg_loss - cfg.ent_coef * ent_loss + cfg.vf_coef * v_loss

                if b_anchor_mean is not None and bc_anchor_coef > 0.0:
                    cur_mean = model.act_mean(b_obs[mb_idx])
                    bc_loss = torch.mean((cur_mean - b_anchor_mean[mb_idx]) ** 2)
                    # Retain a 30% specialist trust floor so rare specialist skills never regress!
                    loss = loss + (bc_anchor_coef * max(0.30, frac)) * bc_loss

                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), cfg.max_grad_norm)
                optimizer.step()

                # Anneal exploration std ceiling cleanly so policy sharpens over training
                max_log_std = -1.1 - 0.55 * (1.0 - frac)
                with torch.no_grad():
                    model.log_std.clamp_(-2.9, max_log_std)

                pg_losses.append(pg_loss.item())
                v_losses.append(v_loss.item())
                ent_losses.append(ent_loss.item())

        fps = batch_size / max(time.perf_counter() - it_t0, 1e-6)
        rec = {
            "iter": it,
            "total_steps": it * batch_size,
            "fps": round(fps, 1),
            "lr": cur_lr,
            "std": float(torch.exp(model.log_std).mean().item()),
            "pg_loss": float(np.mean(pg_losses)),
            "vf_loss": float(np.mean(v_losses)),
            "kl": float(np.mean(kl_vals)),
            **{k: round(v, 4) for k, v in ep_metrics_acc.items()},
        }
        history.append(rec)

        if rec["rew_mean"] > best_rew and it >= max(5, cfg.max_iterations // 5):
            best_rew = rec["rew_mean"]
            save_checkpoint(out_dir / "best.pt", model, optimizer, it, asdict(cfg), history)

        if it % log_every == 0 or it == 1 or it == cfg.max_iterations:
            print(
                f"  [{cfg.regime}] Iter {it:4d}/{cfg.max_iterations} | "
                f"rew={rec['rew_mean']:+6.3f} | v_err={rec['vel_xy_err_mms']:5.1f} mm/s | "
                f"z_err={rec['spring_z_err_mm']:4.1f} mm | tilt={rec['tilt_deg']:4.1f}° | "
                f"SG90={rec['sg90_peak_pct']:4.1f}% | fall={rec['fall_rate']*100:4.2f}% | "
                f"std={rec['std']:.3f} | FPS={fps:6.0f}",
                flush=True,
            )

        if it % cfg.save_interval == 0 or it == cfg.max_iterations:
            save_checkpoint(out_dir / "latest.pt", model, optimizer, it, asdict(cfg), history)
            (out_dir / "history.json").write_text(json.dumps(history, indent=2), encoding="utf-8")

    elapsed = time.perf_counter() - t_start
    print(f"=== Finished [{cfg.regime}] in {elapsed:.1f}s ({cfg.max_iterations * batch_size:,} env steps) ===\n", flush=True)
    return model, history
