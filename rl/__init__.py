"""KOTTA-mini V4 End-to-End Residual Reinforcement Learning & ESP32 Deployment Package."""

from .gait_prior import (
    SKILL_OMNI_TROT,
    SKILL_STAND_SPRING,
    SKILL_CRAWL,
    SKILL_DANCE,
    SKILL_NAMES,
    compute_prior_targets_batch,
    compute_prior_targets_single,
    compute_step_frequency_batch,
    compute_step_frequency_single,
)

__all__ = [
    "SKILL_OMNI_TROT",
    "SKILL_STAND_SPRING",
    "SKILL_CRAWL",
    "SKILL_DANCE",
    "SKILL_NAMES",
    "compute_prior_targets_batch",
    "compute_prior_targets_single",
    "compute_step_frequency_batch",
    "compute_step_frequency_single",
]
