"""Asymmetric Residual Actor-Critic Networks & Pure-NumPy Runtime Inference for KOTTA-mini V4.

Uses a fixed analytical zero-centered physical observation scaling on the 50-D Actor
input (guaranteeing zero normalization drift across all 4 Specialist Centers and
bit-exact C float32 parity on ESP32!), paired with Welford `RunningMeanStd` on the
78-D Privileged Critic.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

from .env import ACTOR_OBS_DIM, CRITIC_OBS_DIM, ACTION_DIM


class RunningMeanStd(nn.Module):
    """Welford online normalizer used for the 78-D Privileged Value Critic."""

    def __init__(self, shape: tuple[int, ...], eps: float = 1e-5, clip: float = 5.0) -> None:
        super().__init__()
        self.eps = eps
        self.clip = clip
        self.register_buffer("mean", torch.zeros(shape, dtype=torch.float32))
        self.register_buffer("var", torch.ones(shape, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float64))

    @torch.no_grad()
    def update(self, x: torch.Tensor) -> None:
        x_flat = x.reshape(-1, x.shape[-1]).to(dtype=torch.float32)
        batch_count = float(x_flat.shape[0])
        if batch_count < 1:
            return
        batch_mean = x_flat.mean(dim=0)
        batch_var = x_flat.var(dim=0, unbiased=False)

        delta = batch_mean - self.mean
        tot_count = float(self.count.item()) + batch_count

        new_mean = self.mean + delta * (batch_count / tot_count)
        m_a = self.var * float(self.count.item())
        m_b = batch_var * batch_count
        m2 = m_a + m_b + (delta ** 2) * (float(self.count.item()) * batch_count / tot_count)
        new_var = m2 / tot_count

        self.mean.copy_(new_mean)
        self.var.copy_(torch.clamp(new_var, min=1e-6))
        self.count.fill_(tot_count)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        inv_std = torch.rsqrt(self.var + self.eps)
        normed = (x - self.mean) * inv_std
        return torch.clamp(normed, -self.clip, self.clip)


class FixedIdentityNorm(nn.Module):
    """Deterministic clip-only input guard on pre-scaled 50-D physical Actor observations."""

    def __init__(self, dim: int = ACTOR_OBS_DIM, clip: float = 5.0) -> None:
        super().__init__()
        self.clip = clip
        self.eps = 0.0
        self.register_buffer("mean", torch.zeros((dim,), dtype=torch.float32))
        self.register_buffer("var", torch.ones((dim,), dtype=torch.float32))

    @torch.no_grad()
    def update(self, x: torch.Tensor) -> None:
        del x  # Intentional no-op: Actor uses fixed analytical physical scaling!

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return torch.clamp(x, -self.clip, self.clip)


class ResidualActorCritic(nn.Module):
    """Deployable `[50 -> 128 -> 128 -> 64 -> 8]` tanh Actor + Privileged `[78 -> 256 -> 256 -> 128 -> 1]` Critic."""

    def __init__(
        self,
        actor_obs_dim: int = ACTOR_OBS_DIM,
        critic_obs_dim: int = CRITIC_OBS_DIM,
        action_dim: int = ACTION_DIM,
        actor_hidden: tuple[int, ...] = (128, 128, 64),
        critic_hidden: tuple[int, ...] = (256, 256, 128),
        init_std: float = 0.25,
    ) -> None:
        super().__init__()
        self.actor_obs_dim = actor_obs_dim
        self.critic_obs_dim = critic_obs_dim
        self.action_dim = action_dim
        self.actor_hidden = actor_hidden

        self.actor_norm = FixedIdentityNorm(actor_obs_dim)
        self.critic_norm = RunningMeanStd((critic_obs_dim,))

        a_layers: list[nn.Module] = []
        in_d = actor_obs_dim
        for h_d in actor_hidden:
            lin = nn.Linear(in_d, h_d)
            nn.init.orthogonal_(lin.weight, gain=np.sqrt(2.0))
            nn.init.zeros_(lin.bias)
            a_layers.append(lin)
            a_layers.append(nn.Tanh())
            in_d = h_d
        self.actor_backbone = nn.Sequential(*a_layers)

        self.actor_head = nn.Linear(in_d, action_dim)
        # Small initial gain so Step 0 starts cleanly at the V4 base gait while keeping clear tanh gradient!
        nn.init.orthogonal_(self.actor_head.weight, gain=0.05)
        nn.init.zeros_(self.actor_head.bias)

        self.log_std = nn.Parameter(torch.full((action_dim,), float(np.log(init_std)), dtype=torch.float32))

        c_layers: list[nn.Module] = []
        in_c = critic_obs_dim
        for h_c in critic_hidden:
            lin = nn.Linear(in_c, h_c)
            nn.init.orthogonal_(lin.weight, gain=np.sqrt(2.0))
            nn.init.zeros_(lin.bias)
            c_layers.append(lin)
            c_layers.append(nn.ELU())
            in_c = h_c
        v_head = nn.Linear(in_c, 1)
        nn.init.orthogonal_(v_head.weight, gain=1.0)
        nn.init.zeros_(v_head.bias)
        c_layers.append(v_head)
        self.critic = nn.Sequential(*c_layers)

    def act_mean(self, actor_obs: torch.Tensor) -> torch.Tensor:
        x = self.actor_norm(actor_obs)
        h = self.actor_backbone(x)
        return torch.tanh(self.actor_head(h))

    def value(self, critic_obs: torch.Tensor) -> torch.Tensor:
        c = self.critic_norm(critic_obs)
        return self.critic(c).squeeze(-1)

    def get_action_and_value(
        self,
        actor_obs: torch.Tensor,
        critic_obs: torch.Tensor,
        action: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        mean = self.act_mean(actor_obs)
        std = torch.exp(torch.clamp(self.log_std, -2.9, -0.9))
        dist = torch.distributions.Normal(mean, std)
        if action is None:
            action = dist.sample()
        log_prob = dist.log_prob(action).sum(dim=-1)
        entropy = dist.entropy().sum(dim=-1)
        val = self.value(critic_obs)
        return action, log_prob, entropy, val

    def export_numpy_weights(self) -> dict[str, np.ndarray]:
        """Extract pure-NumPy float32 parameters for Studio runtime & ESP32 C++ export."""
        mean = self.actor_norm.mean.detach().cpu().numpy().astype(np.float32)
        inv_std = np.ones_like(mean, dtype=np.float32)

        linears = [m for m in self.actor_backbone if isinstance(m, nn.Linear)] + [self.actor_head]
        out: dict[str, np.ndarray] = {
            "obs_mean": mean,
            "obs_inv_std": inv_std,
            "num_layers": np.array([len(linears)], dtype=np.int32),
        }
        for idx, layer in enumerate(linears):
            out[f"w{idx}"] = layer.weight.detach().cpu().numpy().astype(np.float32)
            out[f"b{idx}"] = layer.bias.detach().cpu().numpy().astype(np.float32)
        return out


class NumpyResidualPolicy:
    """Zero-dependency pure-NumPy float32 forward pass (identical to ESP32 C++ inference)."""

    def __init__(self, weights: dict[str, np.ndarray]) -> None:
        self.obs_mean = weights["obs_mean"].astype(np.float32)
        self.obs_inv_std = weights["obs_inv_std"].astype(np.float32)
        n_layers = int(weights["num_layers"][0])
        self.layers: list[tuple[np.ndarray, np.ndarray]] = [
            (weights[f"w{i}"].astype(np.float32), weights[f"b{i}"].astype(np.float32))
            for i in range(n_layers)
        ]

    @classmethod
    def from_npz(cls, path: str | Path) -> "NumpyResidualPolicy":
        data = np.load(str(path))
        return cls({k: data[k] for k in data.files})

    def infer_single(self, obs_50: np.ndarray) -> np.ndarray:
        x = np.clip((obs_50.astype(np.float32) - self.obs_mean) * self.obs_inv_std, -5.0, 5.0)
        for w, b in self.layers:
            x = np.tanh(w @ x + b)
        return x

    def infer_batch(self, obs_batch: np.ndarray) -> np.ndarray:
        x = np.clip((obs_batch.astype(np.float32) - self.obs_mean[None, :]) * self.obs_inv_std[None, :], -5.0, 5.0)
        for w, b in self.layers:
            x = np.tanh(x @ w.T + b[None, :])
        return x
