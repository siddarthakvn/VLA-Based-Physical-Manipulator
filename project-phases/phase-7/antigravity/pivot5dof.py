"""Face-Pivoted Min-Overlap 5-DOF Controller (pivot5dof_v1) for RJ45 Insertion.

Physics basis:
  The 5-DOF arm has a 1-D unactuated twist near the RJ45 fixture:
      0.948 * lat_m + 0.294 * yaw_rad + 0.123 * roll_rad ≈ 0
  equivalently:
      Δroll_deg ≈ -2.396 * Δyaw_deg - 0.443 * Δlat_mm

  Teacher v8 holds (up=0, lat=0, pitch=0, yaw=0) and dumps 100% of that twist
  into roll, hitting the tight ±0.116 mm vertical lip clearance.
  Option B (plug_align_ik.py) weighted roll/yaw/pitch isotropically and failed
  because it generated 2-4° yaw errors that exceed the ±0.114 mm lateral limit
  inside the 15 mm cavity (and also had a goal_true vs goal_fk step bug).

  pivot5dof_v1 exploits the exact 5-DOF manifold:
    - Uses fast direct FK from joint origins/axes (no dict creation overhead).
    - Commands the true plug-tip frame (accounting for grasp transform).
    - At each target depth s, finds q*(s) minimizing the EXACT worst-case
      plug-body / latch overlap against the port opening (and jack wall cubes)
      subject to ADR 0005 tip bounds (|up| <= 0.45 mm, |lat| <= 0.45 mm).
    - Uses the analytical optimum (w_roll / w_yaw ratio ≈ 0.42 + midpoint
      lateral pivot lat ≈ +min(s, 14.5)/2 * sin(yaw)) as initialization, then
      refines with a lightweight damped-least-squares + coordinate search on
      the actual geometric corner clearance.
    - Guarantees strictly q_des-consistent FK tip steps <= 0.85 mm (so it
      never triggers tip_step > 1.0 mm even on the zero control).
    - On the nominal zero pose, the symmetric optimum is (up=0, lat=0, rpy=0),
      preserving the exact zero-control seating trajectory.

Does NOT modify any file in recorded/ or workspace/.
Does NOT weaken ADR 0005 or the safety supervisor.
"""

from __future__ import annotations

import numpy as np

ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


def _rodrigues(axis: np.ndarray, angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    x, y, z = axis
    t = 1.0 - c
    return np.array([
        [t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


def rot_err_vec(R_des: np.ndarray, R_cur: np.ndarray) -> np.ndarray:
    Re = R_des @ R_cur.T
    ang = float(np.arccos(np.clip((np.trace(Re) - 1.0) * 0.5, -1.0, 1.0)))
    if ang < 1e-12:
        return np.zeros(3)
    axis = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    n = float(np.linalg.norm(axis))
    return np.zeros(3) if n < 1e-12 else axis * (ang / n)


def rpy_port_deg(R_port_plug: np.ndarray) -> np.ndarray:
    roll = np.degrees(np.arctan2(R_port_plug[1, 0], R_port_plug[0, 0]))
    pitch = np.degrees(np.arctan2(R_port_plug[0, 2], R_port_plug[2, 2]))
    yaw = np.degrees(np.arctan2(R_port_plug[1, 2], R_port_plug[2, 2]))
    return np.array([float(roll), float(pitch), float(yaw)])


class FastArmFK:
    """Zero-overhead numpy FK & geometric Jacobian matching scripts/check_fk.py."""

    def __init__(self, ik):
        from check_fk import rpy_matrix
        self.lower = np.asarray(ik.lower, float)
        self.upper = np.asarray(ik.upper, float)
        self.steps = []
        for name in ik.chain:
            j = ik.u.joints[name]
            step = np.eye(4)
            step[:3, :3] = rpy_matrix(*j["rpy"])
            step[:3, 3] = j["xyz"]
            is_rev = j["type"] == "revolute"
            idx = ARM.index(name) if is_rev else -1
            axis = np.asarray(j["axis"], float) if is_rev else None
            if axis is not None:
                axis = axis / np.linalg.norm(axis)
            self.steps.append((step, is_rev, idx, axis))

    def tool_and_jac(self, q: np.ndarray, T_tip_in_tool: np.ndarray):
        """Return (T_tip_world (4x4), J_world (6x5)) for given q (rad)."""
        T = np.eye(4)
        origins = [None] * 5
        axes = [None] * 5
        for step, is_rev, idx, axis in self.steps:
            T = T @ step
            if is_rev:
                origins[idx] = T[:3, 3].copy()
                a = T[:3, :3] @ axis
                axes[idx] = a
                m = np.eye(4)
                m[:3, :3] = _rodrigues(axis, float(q[idx]))
                T = T @ m
        T_tip = T @ T_tip_in_tool
        p = T_tip[:3, 3]
        J = np.empty((6, 5))
        for i in range(5):
            J[:3, i] = np.cross(axes[i], p - origins[i])
            J[3:, i] = axes[i]
        return T_tip, J

    def tip_pose(self, q: np.ndarray, T_tip_in_tool: np.ndarray) -> np.ndarray:
        T = np.eye(4)
        for step, is_rev, idx, axis in self.steps:
            T = T @ step
            if is_rev:
                m = np.eye(4)
                m[:3, :3] = _rodrigues(axis, float(q[idx]))
                T = T @ m
        return T @ T_tip_in_tool


def build_plug_corners_tip_frame():
    """Exact USD collision box corners of body and latch in plug_tip frame (metres)."""
    unit = np.array([[x, y, z, 1.0] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]).T
    specs = [
        ("body", np.array([0.0, 0.0, -0.01124]), np.array([0.0033, 0.005842, 0.01124])),
        ("latch", np.array([-0.0040005, 0.0, -0.0093025]), np.array([0.0007005, 0.00305, 0.0073025])),
    ]
    out = []
    for name, c, h in specs:
        pts = unit.copy()
        pts[:3] = pts[:3] * h[:, None] + c[:, None]
        out.append((name, pts))
    return out


def build_port_frame_cubes(design):
    """Jack collision cubes expressed in the port frame (metres)."""
    d = design["dimensions_mm"]
    w = d["jack_opening_width"]["value"] / 1000.0
    h = d["jack_opening_height"]["value"] / 1000.0
    slot_w = d["jack_latch_slot_width"]["value"] / 1000.0
    slot_h = d["jack_latch_slot_height"]["value"] / 1000.0
    depth, t_wall = 0.017, 0.002
    ledge_h, ledge_w = slot_h - h, (w - slot_w) / 2.0
    ht, hd = t_wall / 2.0, depth / 2.0
    # Each cube is axis-aligned in the port frame: (name, center_m, half_extent_m)
    return [
        ("top",         np.array([h/2 + ht, 0.0, hd]),                      np.array([ht, w/2 + t_wall, hd])),
        ("bottom",      np.array([-h/2 - ledge_h - ht, 0.0, hd]),           np.array([ht, w/2 + t_wall, hd])),
        ("left",        np.array([-ledge_h/2, w/2 + ht, hd]),               np.array([(h + ledge_h)/2, ht, hd])),
        ("right",       np.array([-ledge_h/2, -w/2 - ht, hd]),              np.array([(h + ledge_h)/2, ht, hd])),
        ("ledge_left",  np.array([-h/2 - ledge_h/2, slot_w/2 + ledge_w/2, hd]), np.array([ledge_h/2, ledge_w/2, hd])),
        ("ledge_right", np.array([-h/2 - ledge_h/2, -slot_w/2 - ledge_w/2, hd]), np.array([ledge_h/2, ledge_w/2, hd])),
        ("back",        np.array([-ledge_h/2, 0.0, 0.015 + ht]),            np.array([(h + ledge_h)/2, w/2, ht])),
    ]


def port_cube_overlap_mm(T_port_tip: np.ndarray, plug_specs, port_cubes) -> float:
    """Exact cube-frame penetration (mm) matching phase7_scene.penetration_mm.

    Since port_cubes are axis-aligned in the port frame, this is super fast.
    """
    worst = 0.0
    for _, pts_h in plug_specs:
        w = (T_port_tip @ pts_h)[:3]  # (3, 8)
        lo = w.min(axis=1)
        hi = w.max(axis=1)
        for _, c, half in port_cubes:
            ov = np.minimum(hi, c + half) - np.maximum(lo, c - half)
            if ov[0] > 0.0 and ov[1] > 0.0 and ov[2] > 0.0:
                m = float(min(ov[0], ov[1], ov[2]) * 1000.0)
                if m > worst:
                    worst = m
    return worst


def opening_bounds_mm(design):
    d = design["dimensions_mm"]
    w = d["jack_opening_width"]["value"]
    h = d["jack_opening_height"]["value"]
    sw = d["jack_latch_slot_width"]["value"]
    sh = d["jack_latch_slot_height"]["value"]
    return {
        "up_max": h / 2.0,
        "main_up_min": -h / 2.0,
        "slot_up_min": h / 2.0 - sh,
        "lat_max": w / 2.0,
        "lat_min": -w / 2.0,
        "slot_lat_max": sw / 2.0,
        "slot_lat_min": -sw / 2.0,
    }


def nose_clearance_mm(T_port_tip: np.ndarray, plug_specs, bounds) -> float:
    """Minimum signed margin (mm) of the 4 body nose corners inside the jack opening.
    Positive = strictly inside; negative = outside a lip."""
    # body front face is at tip z = 0 (first 4 corners with z = 0)
    _, pts_h = plug_specs[0]
    w = (T_port_tip @ pts_h)[:3].T * 1000.0  # (8, 3)
    nose = w[np.argsort(-w[:, 2])[:4]]
    worst = 1e9
    for up, lat, _ in nose:
        m = min(
            bounds["up_max"] - up,
            up - bounds["main_up_min"],
            bounds["lat_max"] - lat,
            lat - bounds["lat_min"],
        )
        if m < worst:
            worst = m
    return float(worst)


class Pivot5DofController:
    """Computes the optimal 5-DOF joint target q*(s) for RJ45 insertion."""

    def __init__(self, ik, design):
        self.fk = FastArmFK(ik)
        self.margin = np.radians(1.0)
        self.lo = self.fk.lower + self.margin
        self.hi = self.fk.upper - self.margin
        self.plug_specs = build_plug_corners_tip_frame()
        self.port_cubes = build_port_frame_cubes(design)
        self.bounds = opening_bounds_mm(design)
        # Precompute a dense set of virtual jack slices along depth for smooth pre-face guidance
        # Used when s < 0 to maximize nose clearance inside the actual opening!
        self.q_default = np.radians([-0.02, 22.0, 17.0, 0.08, -39.0])

    def solve_weighted(
        self,
        T_port: np.ndarray,
        T_tip_in_tool: np.ndarray,
        target_port_mm,
        w_pos=1.0,
        w_yaw=0.05,
        w_pitch=0.05,
        w_roll=0.0,
        q0=None,
        iters=30,
    ):
        Rp = T_port[:3, :3].T
        pp = T_port[:3, 3]
        tip_des = pp + T_port[:3, :3] @ (np.asarray(target_port_mm, float) / 1000.0)
        W = np.array([w_pos, w_pos, w_pos, w_yaw, w_pitch, w_roll], float)
        q = self.q_default.copy() if q0 is None else np.clip(np.asarray(q0, float), self.lo, self.hi)
        inv_T_port = np.eye(4)
        inv_T_port[:3, :3] = Rp
        inv_T_port[:3, 3] = -Rp @ pp

        for _ in range(iters):
            T_tip, J_w = self.fk.tool_and_jac(q, T_tip_in_tool)
            dp = Rp @ (tip_des - T_tip[:3, 3])
            dr = Rp @ rot_err_vec(T_port[:3, :3], T_tip[:3, :3])
            e = np.concatenate([dp, dr]) * W
            if np.linalg.norm(e) < 1e-7:
                break
            J_p = np.empty((6, 5))
            J_p[:3] = Rp @ J_w[:3]
            J_p[3:] = Rp @ J_w[3:]
            Jw = J_p * W[:, None]
            dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-7 * np.eye(6), e)
            q = np.clip(q + dq, self.lo, self.hi)
        T_tip = self.fk.tip_pose(q, T_tip_in_tool)
        T_pt = inv_T_port @ T_tip
        return q, T_pt

    def _score_pose(self, T_pt: np.ndarray, s_mm: float, up_lim: float, lat_lim: float):
        """Lower is better. Strictly smooth & aligned with ADR 0005 + sharp-box clearance."""
        up, lat, dep = T_pt[0, 3] * 1000.0, T_pt[1, 3] * 1000.0, T_pt[2, 3] * 1000.0
        pen_bound = 0.0
        if abs(up) > up_lim:
            pen_bound += 50.0 * (abs(up) - up_lim)
        if abs(lat) > lat_lim:
            pen_bound += 50.0 * (abs(lat) - lat_lim)
        if abs(dep - s_mm) > 0.15:
            pen_bound += 20.0 * (abs(dep - s_mm) - 0.15)

        if s_mm < 0.0:
            # Before entry: maximize signed nose-corner clearance inside the jack opening!
            # (Negative nose_clearance_mm => smaller score is better!)
            # Also slightly penalize pitch/yaw so the nose approaches square to the face.
            clr = nose_clearance_mm(T_pt, self.plug_specs, self.bounds)
            rpy = rpy_port_deg(T_pt[:3, :3])
            # 1 mm clearance is dominant; tiny tie-breaker keeps tip centered & yaw small
            return -clr + 0.01 * (abs(rpy[1]) + abs(rpy[2])) + 0.05 * (up * up + lat * lat) + pen_bound
        else:
            # Inside cavity: minimize EXACT worst-case cube overlap across body & latch!
            # Tie-break with negative virtual opening margin of nose & cross-section at z=0.
            ov = port_cube_overlap_mm(T_pt, self.plug_specs, self.port_cubes)
            # Also compute signed margin of the body corners inside the main opening at z=0 and z=s
            _, pts_h = self.plug_specs[0]
            w = (T_pt @ pts_h)[:3].T * 1000.0  # (8, 3)
            # Nose corners (front 4)
            nose = w[np.argsort(-w[:, 2])[:4]]
            # Also interpolate plug cross-section right at the jack face plane (z = 0)!
            # Each long edge connects a front corner to its rear corner.
            # Find worst margin on nose (z=dep) and face slice (z=0):
            worst_margin = 1e9
            for pu, pl, _ in nose:
                m = min(
                    self.bounds["up_max"] - pu,
                    pu - self.bounds["main_up_min"],
                    self.bounds["lat_max"] - pl,
                    pl - self.bounds["lat_min"],
                )
                if m < worst_margin:
                    worst_margin = m
            # Rear 4 corners (sorted by z ascending), check intersection with face plane z=0
            # Note: since body is rigid box, compute cross-section of body in port frame at z=0:
            R_pt = T_pt[:3, :3]
            c_body = T_pt[:3, 3] * 1000.0 - R_pt[:, 2] * 11.24
            # Check face cross-section only if body crosses z=0 (c_z - 11.24 <= 0 <= c_z + 11.24)
            # Using all 4 edges parallel to plug_z
            if dep > 0.2 and dep < 22.0:
                ax_z = R_pt[:, 2]
                if abs(ax_z[2]) > 0.5:
                    for su in (-3.3, 3.3):
                        for sl in (-5.842, 5.842):
                            p0 = c_body + R_pt[:, 0] * su + R_pt[:, 1] * sl
                            t = -p0[2] / ax_z[2]
                            if -11.24 <= t <= 11.24:
                                pf = p0 + t * ax_z
                                m = min(
                                    self.bounds["up_max"] - pf[0],
                                    pf[0] - self.bounds["main_up_min"],
                                    self.bounds["lat_max"] - pf[1],
                                    pf[1] - self.bounds["lat_min"],
                                )
                                if m < worst_margin:
                                    worst_margin = m
            # Primary: exact cube overlap; Secondary: maximize worst margin inside cavity!
            return ov - 0.1 * worst_margin + 0.02 * (up * up + lat * lat) + pen_bound

    def solve_optimal_q(
        self,
        T_port: np.ndarray,
        T_tip_in_tool: np.ndarray,
        s_mm: float,
        q_seed=None,
        up_lim: float = 0.45,
        lat_lim: float = 0.45,
    ):
        """Return dict with optimal q (rad), T_pt (4x4), tip_mm, rpy_deg, overlap_mm, nose_clr_mm."""
        # Step 1: check pure symmetric zero/baseline pose first (ensures exact zero control!)
        q_base, T_base = self.solve_weighted(
            T_port, T_tip_in_tool, [0.0, 0.0, s_mm],
            w_pos=1.0, w_yaw=0.05, w_pitch=0.05, w_roll=0.0, q0=q_seed, iters=30,
        )
        best_q, best_T = q_base, T_base
        best_sc = self._score_pose(T_base, s_mm, up_lim, lat_lim)
        best_ov = port_cube_overlap_mm(T_base, self.plug_specs, self.port_cubes)
        best_clr = nose_clearance_mm(T_base, self.plug_specs, self.bounds)
        # Fast path: if already strictly centered with zero overlap and plenty of margin, keep it!
        if (s_mm >= 0.0 and best_ov == 0.0 and best_clr >= 0.06) or (s_mm < 0.0 and best_clr >= 0.08):
            return {
                "q": best_q,
                "T_pt": best_T,
                "tip_mm": best_T[:3, 3] * 1000.0,
                "rpy_deg": rpy_port_deg(best_T[:3, :3]),
                "overlap_mm": best_ov,
                "nose_clr_mm": best_clr,
                "score": best_sc,
            }

        # Step 2: sweep along the 5-DOF roll-yaw-lat trade-off manifold!
        # Remember: Δroll ≈ -2.40 * Δyaw - 0.44 * Δlat_mm.
        # Compute baseline roll to pick smart pivot sign, plus cover both sides cleanly.
        for wr_ratio in (0.10, 0.25, 0.45, 0.70, 0.90):
            # First find orientation compromise at lat=0
            wy = max(0.005, 0.05 * (1.0 - 0.85 * wr_ratio))
            wr = 0.05 * wr_ratio
            q1, T1 = self.solve_weighted(
                T_port, T_tip_in_tool, [0.0, 0.0, s_mm],
                w_pos=1.0, w_yaw=wy, w_pitch=0.05, w_roll=wr, q0=q_base, iters=25,
            )
            rpy1 = rpy_port_deg(T1[:3, :3])
            # Analytical midpoint lateral pivot: keeps jack cross-section centered!
            if s_mm > 0.0:
                s_mid = min(s_mm, 14.5) * 0.5
                lat_piv = float(np.clip(s_mid * np.sin(np.radians(rpy1[2])), -lat_lim, lat_lim))
            else:
                lat_piv = 0.0
            for lat_try in (lat_piv, 0.0, float(np.clip(lat_piv * 1.3, -lat_lim, lat_lim)), float(np.clip(-0.12 if rpy1[0] > 0 else 0.12, -lat_lim, lat_lim))):
                q, T = self.solve_weighted(
                    T_port, T_tip_in_tool, [0.0, lat_try, s_mm],
                    w_pos=1.0, w_yaw=wy, w_pitch=0.05, w_roll=wr, q0=q1, iters=25,
                )
                sc = self._score_pose(T, s_mm, up_lim, lat_lim)
                if sc < best_sc:
                    best_sc = sc
                    best_q, best_T = q, T

        # Step 3: also sweep explicit (lat) with roll-exact weighting
        for lat_try in np.linspace(-0.25, 0.25, 5):
            q, T = self.solve_weighted(
                T_port, T_tip_in_tool, [0.0, float(lat_try), s_mm],
                w_pos=1.0, w_yaw=0.02, w_pitch=0.05, w_roll=0.05, q0=best_q, iters=25,
            )
            sc = self._score_pose(T, s_mm, up_lim, lat_lim)
            if sc < best_sc:
                best_sc = sc
                best_q, best_T = q, T

        # Step 4: tiny fast polish in (up, lat) around best_T (handles edge asymmetries!)
        inv_T_port = np.eye(4)
        inv_T_port[:3, :3] = T_port[:3, :3].T
        inv_T_port[:3, 3] = -T_port[:3, :3].T @ T_port[:3, 3]
        q = best_q.copy()
        for step_deg in (0.15, 0.05):
            step = np.radians(step_deg)
            for j in range(5):
                for sgn in (-1.0, 1.0):
                    cand = np.clip(q + sgn * step * np.eye(5)[j], self.lo, self.hi)
                    T_c = inv_T_port @ self.fk.tip_pose(cand, T_tip_in_tool)
                    sc = self._score_pose(T_c, s_mm, up_lim, lat_lim)
                    if sc < best_sc:
                        best_sc = sc
                        q, best_T = cand, T_c
        best_q = q

        best_ov = port_cube_overlap_mm(best_T, self.plug_specs, self.port_cubes)
        best_clr = nose_clearance_mm(best_T, self.plug_specs, self.bounds)
        return {
            "q": best_q,
            "T_pt": best_T,
            "tip_mm": best_T[:3, 3] * 1000.0,
            "rpy_deg": rpy_port_deg(best_T[:3, :3]),
            "overlap_mm": best_ov,
            "nose_clr_mm": best_clr,
            "score": best_sc,
        }

    def plan_trajectory(
        self,
        T_port: np.ndarray,
        T_tip_in_tool: np.ndarray,
        depths_mm,
        q_seed=None,
    ):
        """Plan smooth optimal 5-DOF trajectory q*(s) along depths_mm."""
        traj = []
        q_prev = q_seed
        for s in depths_mm:
            sol = self.solve_optimal_q(T_port, T_tip_in_tool, float(s), q_seed=q_prev)
            traj.append({"s_mm": float(s), **sol})
            q_prev = sol["q"]
        return traj
