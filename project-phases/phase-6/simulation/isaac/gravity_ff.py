"""Gravity feed-forward for the Phase 3 force drives (Phase 5, simulation only).

The drives are ideal PD with a stall-torque cap and no gravity term, so holding a pose under
gravity leaves a steady sag: q_actual ≈ q_target − τ_g / Kp. Iterative joint bias:

    q_cmd ← q_cmd + (q_des − q_meas)

repeated until the measured tip is within a written tolerance of the commanded tip. This
module only computes biases and targets; it does not talk to hardware.
"""

import numpy as np

ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
# After compensation the residual tip error at a free hold (no contact) must be ≤ this.
# Chosen well below ADR 0005's 0.5 mm acceptance band so perception remains the larger error.
HOLD_TIP_TOL_MM = 0.25
MAX_ITERS = 6


def bias_step(q_cmd_deg, q_des_deg, q_meas_deg):
    """One iterative-learning update: add the measured joint error to the command."""
    return np.asarray(q_cmd_deg, float) + (np.asarray(q_des_deg, float) - np.asarray(q_meas_deg, float))


def tip_err_mm(tip_mm, target_mm):
    """Port-frame tip error (up, lateral, depth) and its Euclidean length."""
    e = np.asarray(tip_mm, float) - np.asarray(target_mm, float)
    return e, float(np.linalg.norm(e))


def within_tol(tip_mm, target_mm, tol_mm=HOLD_TIP_TOL_MM):
    return tip_err_mm(tip_mm, target_mm)[1] <= tol_mm
