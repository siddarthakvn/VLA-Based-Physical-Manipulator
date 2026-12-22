"""Deterministic safety supervisor for Phase 5 scripted motion (ADR 0005 section 6).

Every joint command is checked before it is applied. The supervisor never softens a
bound and never talks to hardware. Bounds are the initial DEFINITION values from the ADR
(ASSUMPTION until later measurements tighten them).
"""

import numpy as np

# ADR 0005 section 6 initial DEFINITION / ASSUMPTION bounds.
JOINT_MARGIN_DEG = 1.0
MAX_JOINT_STEP_DEG = 3.0
TIP_STEP_FAR_MM = 5.0
TIP_STEP_NEAR_MM = 1.0
NEAR_FACE_S_MM = -12.0  # tip depth past the face; more negative = farther out
TABLE_CLEAR_MM = 5.0  # tip must stay this far above the table top
PENETRATION_ABORT_MM = 0.1  # Phase 3 contact budget ASSUMPTION


class SafetySupervisor:
    def __init__(self, lower_rad, upper_rad, table_z_mm):
        self.lower = np.degrees(np.asarray(lower_rad, float)) + JOINT_MARGIN_DEG
        self.upper = np.degrees(np.asarray(upper_rad, float)) - JOINT_MARGIN_DEG
        self.table_z_mm = float(table_z_mm)
        self.aborted = False
        self.abort_reason = None

    def abort(self, reason):
        self.aborted = True
        self.abort_reason = reason
        return {"ok": False, "action": "abort", "reason": reason}

    def check(self, q_prev_deg, q_cmd_deg, tip_prev_mm, tip_cmd_mm, s_mm, penetration_mm=0.0):
        """Return allow / reject / abort. `s_mm` is tip depth past the jack face (negative = outside)."""
        if self.aborted:
            return {"ok": False, "action": "abort", "reason": self.abort_reason}
        q_prev = np.asarray(q_prev_deg, float)
        q_cmd = np.asarray(q_cmd_deg, float)
        if np.any(q_cmd < self.lower) or np.any(q_cmd > self.upper):
            return {"ok": False, "action": "reject", "reason": "joint_limit_margin"}
        if np.max(np.abs(q_cmd - q_prev)) > MAX_JOINT_STEP_DEG + 1e-9:
            return {"ok": False, "action": "reject", "reason": "joint_step"}
        tip_step = float(np.linalg.norm(np.asarray(tip_cmd_mm, float) - np.asarray(tip_prev_mm, float)))
        cap = TIP_STEP_NEAR_MM if s_mm >= NEAR_FACE_S_MM else TIP_STEP_FAR_MM
        if tip_step > cap + 1e-6:
            return {"ok": False, "action": "reject", "reason": f"tip_step_{tip_step:.2f}_gt_{cap}"}
        if float(tip_cmd_mm[2]) < self.table_z_mm + TABLE_CLEAR_MM:
            return {"ok": False, "action": "reject", "reason": "below_table_clearance"}
        if penetration_mm > PENETRATION_ABORT_MM:
            return self.abort(f"penetration_{penetration_mm:.3f}_mm")
        return {"ok": True, "action": "allow", "reason": None}
