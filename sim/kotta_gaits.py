"""Gait & 4-bar kinematics library for KOTTA-mini V3 (decoupled from GUI & viewer).

Implements 50 Hz servo target generation tailored to KOTTA-mini V3's X-stance +
tangential-axis 4-bar knee geometry (where negative crank angles lift the foot
UP and RADIALLY OUTWARD, and positive crank angles push DOWN and RADIALLY INWARD).
"""

from __future__ import annotations

import math
import numpy as np

LEGS = ("fl", "fr", "rl", "rr")

GAIT_MODES = (
    "Trot Walk (Forward / Back)",
    "Crawl Walk (4-Beat CoM-Shifted)",
    "Crab Side-Step (In-Out Scuttle)",
    "Turn In Place (CCW / CW)",
    "In-Out Knee Wave / Squat Demo",
    "Manual Servo Test (8-Ch Sliders)",
)

# Sign of hip_yaw (+Z URDF axis) that swings each leg's foot toward +X (Forward):
#   FL (+45 deg): -yaw rotates toward 0 deg (+X)
#   FR (-45 deg): +yaw rotates toward 0 deg (+X)
#   RL (+135 deg): -yaw rotates toward +90 deg (+X)
#   RR (-135 deg): +yaw rotates toward -90 deg (+X)
FORWARD_HIP_SIGN = {
    "fl": -1.0,
    "fr": +1.0,
    "rl": -1.0,
    "rr": +1.0,
}


def _swing_stance_profile(phase: float, duty: float = 0.55) -> tuple[float, float]:
    """Compute smooth (swing_progress_minus1_to_plus1, lift_0_to_1) for a leg cycle [0, 1).

    During stance [0, duty):
      - Hip sweeps linearly from +1 (front) to -1 (rear) for constant body ground speed.
      - Lift = 0.0 (flat stance height prevents radial in/out foot scrubbing!).
    During swing [duty, 1.0):
      - Hip returns smoothly from -1 (rear) to +1 (front) via cosine interpolation.
      - Lift follows a smooth sin^2 bell curve peaking at 1.0 mid-swing (flaring foot UP & OUT).
    """
    p = phase % 1.0
    if p < duty:
        u = p / duty  # 0 -> 1 during stance
        hip_norm = 1.0 - 2.0 * u
        lift = 0.0
    else:
        u = (p - duty) / (1.0 - duty)  # 0 -> 1 during swing
        hip_norm = -math.cos(math.pi * u)  # -1 -> +1 with zero endpoint velocity
        lift = math.sin(math.pi * u) ** 2  # smooth lift/touchdown with zero impact vertical velocity
    return hip_norm, lift


def compute_servo_targets(
    mode_idx: int,
    gait_phase: float,
    freq_hz: float,
    stride_deg: float,
    lift_deg: float,
    stance_trim_deg: float,
    direction: float,
    turn_bias: float,
    manual_deg: tuple[float, ...],
) -> tuple[np.ndarray, np.ndarray]:
    """Return (hip_targets_rad[4], knee_crank_targets_rad[4]) for legs (fl, fr, rl, rr)."""
    hips_deg = np.zeros(4, dtype=np.float64)
    knees_deg = np.full(4, stance_trim_deg, dtype=np.float64)

    if mode_idx == 0:
        # 1. Diagonal Trot Walk (FL+RR at 0.0, FR+RL at 0.5)
        offsets = (0.0, 0.5, 0.5, 0.0)
        for i, leg in enumerate(LEGS):
            hip_norm, lift = _swing_stance_profile(gait_phase + offsets[i], duty=0.54)
            fwd_scale = direction
            # Differential left/right stride scaling for curved steering
            if leg in ("fl", "rl"):
                fwd_scale -= 0.55 * turn_bias
            else:
                fwd_scale += 0.55 * turn_bias
            hips_deg[i] = FORWARD_HIP_SIGN[leg] * stride_deg * fwd_scale * hip_norm
            knees_deg[i] = stance_trim_deg - lift_deg * lift

    elif mode_idx == 1:
        # 2. Static 4-Beat Crawl Walk (RL -> FL -> RR -> FR) with In/Out CoM Weight Shift!
        # Order: RL swings [0.78..1.0], FL [0.03..0.25], RR [0.28..0.50], FR [0.53..0.75]
        # Uses KOTTA-mini's inside/outside knee DOF to lean body away from the swinging leg!
        offsets = (0.75, 0.25, 0.0, 0.50)
        duty = 0.76
        # Smooth lateral sway: lean right (-Y) when left legs (RL, FL) swing, lean left (+Y) when right legs swing
        lean_right = math.sin(2.0 * math.pi * (gait_phase - 0.12))
        for i, leg in enumerate(LEGS):
            hip_norm, lift = _swing_stance_profile(gait_phase + offsets[i], duty=duty)
            hips_deg[i] = FORWARD_HIP_SIGN[leg] * stride_deg * direction * hip_norm
            # Positive knee angle pushes down & pulls foot IN, tilting chassis toward opposite side
            side_shift = (-5.5 if leg in ("fl", "rl") else +5.5) * lean_right * (1.0 - lift)
            knees_deg[i] = stance_trim_deg + side_shift - lift_deg * lift

    elif mode_idx == 2:
        # 3. Crab Side-Step (Left / Right) — directly powered by Inside/Outside 4-bar knees!
        # Align hips closer to ±90 deg (±Y lateral axis) by rotating front hips outward & rear hips outward:
        # FL (+45 -> +72 deg: +27), FR (-45 -> -72 deg: -27), RL (+135 -> +108 deg: -27), RR (-135 -> -108 deg: +27)
        lateral_align = {"fl": +24.0, "fr": -24.0, "rl": -24.0, "rr": +24.0}
        # Diagonal pairs alternate pulling INWARD (+knee) vs flaring OUTWARD & UP (-knee)!
        offsets = (0.0, 0.5, 0.5, 0.0)
        dir_sign = 1.0 if direction >= 0.0 else -1.0
        for i, leg in enumerate(LEGS):
            p = (gait_phase + offsets[i]) % 1.0
            hips_deg[i] = lateral_align[leg]
            # Left legs (+Y: FL, RL) pull INWARD (+crank) during stance to pull body +Y (Left),
            # while Right legs (-Y: FR, RR) flare OUTWARD during swing and push during stance!
            is_left = leg in ("fl", "rl")
            pull_in_leg = is_left if dir_sign > 0 else (not is_left)
            if p < 0.52:
                # Stance scull stroke using inside/outside radial motion!
                u = p / 0.52
                scull = (2.0 * u - 1.0) * 14.5  # -14.5 deg -> +14.5 deg smooth radial sweep
                knees_deg[i] = stance_trim_deg + (scull if pull_in_leg else -scull)
            else:
                # Swing return with high clearance
                u = (p - 0.52) / 0.48
                lift = math.sin(math.pi * u) ** 2
                ret = math.cos(math.pi * u) * 14.5
                knees_deg[i] = stance_trim_deg + (ret if pull_in_leg else -ret) - lift_deg * lift

    elif mode_idx == 3:
        # 4. Turn In Place (CCW when direction >= 0, CW when direction < 0)
        offsets = (0.0, 0.5, 0.5, 0.0)
        spin = -direction if abs(direction) > 0.05 else -1.0
        for i, leg in enumerate(LEGS):
            hip_norm, lift = _swing_stance_profile(gait_phase + offsets[i], duty=0.54)
            # For CCW (+Z body spin), all 4 feet sweep -Z during stance
            hips_deg[i] = stride_deg * spin * hip_norm
            knees_deg[i] = stance_trim_deg - lift_deg * lift

    elif mode_idx == 4:
        # 5. Pure Inside/Outside Knee Wave & Squat Demo (Hips fixed at 0 deg)
        # Alternates 2 cycles of all-4-in-phase Squat/Push-up (showing radial in/out width change)
        # with 2 cycles of diagonal lift (showing outward swing flare)!
        sub = (gait_phase * 0.25) % 1.0
        s = math.sin(2.0 * math.pi * gait_phase)
        if sub < 0.5:
            # All 4 legs together: gentle radial/vertical squat keeping lateral scrub below SG90 stall
            for i in range(4):
                knees_deg[i] = stance_trim_deg + 18.0 * s
        else:
            # Diagonal alternating pure vertical/radial knee flare
            for i in range(4):
                sign = 1.0 if i in (0, 3) else -1.0
                knees_deg[i] = stance_trim_deg - lift_deg * max(0.0, sign * s)

    else:
        # 6. Manual 8-Channel Servo Test Sliders
        hips_deg[:] = manual_deg[0:4]
        knees_deg[:] = manual_deg[4:8]

    hips_rad = np.clip(np.radians(hips_deg), math.radians(-45.0), math.radians(+45.0))
    knees_rad = np.clip(np.radians(knees_deg), math.radians(-40.0), math.radians(+50.0))
    return hips_rad, knees_rad
