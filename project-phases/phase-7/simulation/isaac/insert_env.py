"""Phase 6 near-face insertion environment (Isaac Lab, simulation only).

The policy commands bounded Cartesian deltas of the plug tip in the port frame.
Approach stays along the port axis, matching the Phase 5 IK (position + direction).
Roll is not commanded. Every joint target still passes the Phase 5 safety supervisor.

This first environment is oracle: the true port frame aims the IK, and the true
plug tip scores ADR 0005. It is not a perception-in-the-loop result.

Reward weights in the config are ASSUMPTION placeholders for the first recorded run.
They are not tuned.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import torch

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "scripts"))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
URDF = ROOT / "simulation/isaac/output/rj45_arm.urdf"

# Phase 5 stage depths. Start at align so the policy does near-face motion, not the coarse approach.
ALIGN_S_MM = -6.0
SEAT_S_MM = 15.0
# Supervisor near-face cap. Action scale maps a unit action onto this tip step.
TIP_STEP_MM = 1.0
# ASSUMPTION: hold each Cartesian command for 12 physics steps (0.1 s at 120 Hz) so the
# Phase 3 drives can move. The env smoke measures the resulting tip motion.
DECIMATION = 12
# ASSUMPTION: 8 s episodes. At 0.1 s per step that is 80 commands.
EPISODE_S = 8.0
# Observation millimetres divided by this DEFINITION scale.
OBS_MM_SCALE = 10.0


@configclass
class InsertEnvCfg(DirectRLEnvCfg):
    decimation = DECIMATION
    episode_length_s = EPISODE_S
    action_space = 3
    observation_space = 9
    state_space = 0
    # use_fabric False so USD prim reads used for scoring match the physics state.
    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=DECIMATION, device="cuda:0", use_fabric=False)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(num_envs=1, env_spacing=2.0, replicate_physics=False)
    # First-run reward scales. ASSUMPTION, not tuned. Logged separately in extras.
    rew_progress = 1.0
    rew_abort = -1.0
    rew_success = 1.0
    # Reset tip offset in the port frame, mm. Zero is the aligned smoke start.
    reset_up_mm = 0.0
    reset_lat_mm = 0.0


class InsertEnv(DirectRLEnv):
    cfg: InsertEnvCfg

    def __init__(self, cfg: InsertEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        from ik_solver import ArmIk, TABLE_Z_MM
        from check_fk import Urdf

        self.design = json.loads(DESIGN.read_text())
        self.tip_off = self.design["plug_tip_from_tool0_mm"][2] / 1000.0
        self.grip = float(np.radians(self.design["grasp"]["gripper_joint_deg"]))
        self.ik = ArmIk(URDF)
        self.urdf = Urdf(URDF)
        self.table_z_mm = TABLE_Z_MM
        self.arm_ids, self.arm_names = self.robot.find_joints(ARM, preserve_order=True)
        grip_ids, _ = self.robot.find_joints(["gripper_joint"])
        self.grip_id = grip_ids[0]
        body_ids, body_names = self.robot.find_bodies(["tool0"])
        if not body_ids:
            raise RuntimeError(f"tool0 body not found in {body_names}")
        self.tool_body = body_ids[0]

        self.stage = self.sim.stage
        self.port_prim = self.stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
        from pxr import Usd, UsdGeom
        fixture = self.stage.GetPrimAtPath("/World/rj45_fixture")
        self.boxes = [p for p in Usd.PrimRange(fixture) if p.IsA(UsdGeom.Cube)]
        self.unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T
        # Lab did not refresh these USD xforms after physics (MEASUREMENT, insert env smoke).
        # Cache the plug geometry in the tool0 frame while the stage is still at the authored pose,
        # then pose it from the simulated tool0 body.
        tool_usd = self._wpose(self.stage.GetPrimAtPath("/World/rj45_arm/tool0"))
        inv_tool = np.linalg.inv(tool_usd)
        tip_usd = self._wpose(self.stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip"))
        self.tip_in_tool = inv_tool @ tip_usd
        self.plug_in_tool = [
            inv_tool @ self._wpose(self.stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}"))
            for n in ("body", "latch")
        ]

        self.q_des = np.zeros(5)
        self.bias = np.zeros(5)
        self.q_cmd = np.zeros(5)
        self.last_action = np.zeros(3)
        self.prev_dist_mm = 0.0
        self.supervisor = SafetySupervisor(self.ik.lower, self.ik.upper, TABLE_Z_MM)
        self.episode_success = False
        self.episode_aborted = False
        self.last_terms = {"progress_mm": 0.0, "abort": 0.0, "success": 0.0}
        self.last_tip_mm = None
        self.last_success = False
        self.last_aborted = False
        self.last_penetration_mm = 0.0
        self.last_steps = 0
        # Scored runs stay unrendered. The GUI viewer sets this true.
        self.render_enabled = False

        # Measure gravity bias once at the aligned align pose. Reused on reset (ASSUMPTION).
        self._place(ALIGN_S_MM, 0.0, 0.0)
        self.bias = self._measure_bias(self.q_des)
        self._hold(self.q_des + self.bias, 0.2)

    def _setup_scene(self):
        # DirectRLEnv already created /World. spawn_from_usd("/World") then keeps that
        # prim and does not load the file. Reference the scene onto the existing /World.
        stage = self.sim.stage
        world = stage.GetPrimAtPath("/World")
        world.GetReferences().AddReference(str(SCENE))
        if not stage.GetPrimAtPath("/World/rj45_arm"):
            raise RuntimeError("RJ45 scene reference did not create /World/rj45_arm")
        scene_phys = stage.GetPrimAtPath("/World/physicsScene")
        if scene_phys:
            scene_phys.SetActive(False)
        self.robot = Articulation(ArticulationCfg(
            prim_path="/World/rj45_arm",
            spawn=None,
            actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None)},
        ))
        self.scene.articulations["robot"] = self.robot

    def _wpose(self, prim):
        from pxr import UsdGeom
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    def port_pose(self):
        t = self._wpose(self.port_prim)
        return t[:3, :3], t[:3, 3]

    def tool_pose(self):
        """Simulated tool0 pose from the articulation body state."""
        pos = self.robot.data.body_pos_w[0, self.tool_body].detach().cpu().numpy()
        quat = self.robot.data.body_quat_w[0, self.tool_body].detach().cpu().numpy()  # wxyz
        w, x, y, z = [float(v) for v in quat]
        rot = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        t = np.eye(4)
        t[:3, :3] = rot
        t[:3, 3] = pos
        return t

    def tip_true_port(self):
        rot, pos = self.port_pose()
        tip = (self.tool_pose() @ self.tip_in_tool)[:3, 3]
        return rot.T @ (tip - pos) * 1000.0

    def arm_deg(self):
        q = self.robot.data.joint_pos[0].detach().cpu().numpy()
        return np.degrees(np.array([q[i] for i in self.arm_ids]))

    def tip_fk_world_mm(self, q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        t = self.urdf.fk(qd, "tool0")
        return (t[:3, 3] + self.tip_off * t[:3, 2]) * 1000.0

    def tip_fk_port(self, q_deg):
        rot, pos = self.port_pose()
        return rot.T @ (self.tip_fk_world_mm(q_deg) / 1000.0 - pos) * 1000.0

    def penetration_mm(self):
        from pxr import Usd, UsdGeom
        worst = 0.0
        bounds = []
        for p in self.boxes:
            r = UsdGeom.Cube(p).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            bounds.append((np.array(r.GetMin()), np.array(r.GetMax())))
        tool = self.tool_pose()
        for local in self.plug_in_tool:
            w = (tool @ local @ self.unit)[:3].T
            lo, hi = w.min(0), w.max(0)
            for blo, bhi in bounds:
                ov = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (ov > 0).all():
                    worst = max(worst, float(ov.min() * 1000))
        return worst

    def _full(self, q_arm_deg):
        q = self.robot.data.joint_pos.clone()
        for idx, val in zip(self.arm_ids, q_arm_deg):
            q[0, idx] = float(np.radians(val))
        q[0, self.grip_id] = self.grip
        return q

    def _ik(self, up_mm, lat_mm, s_mm, q0_deg):
        rot, pos = self.port_pose()
        tip = pos + rot @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = rot[:, 2]
        tool = tip - self.tip_off * z
        sol = self.ik.solve(tool, z, q0=np.radians(q0_deg), restarts=4)
        return None if sol is None else np.degrees(sol["q"])

    def _step_sim(self, q_cmd_deg):
        target = self._full(q_cmd_deg)
        self.robot.set_joint_position_target(target)
        self.scene.write_data_to_sim()
        self.sim.step(render=self.render_enabled)
        self.scene.update(dt=self.physics_dt)
        self.robot.update(self.physics_dt)

    def _hold(self, q_cmd_deg, seconds):
        n = max(1, int(seconds / self.physics_dt))
        for _ in range(n):
            self._step_sim(q_cmd_deg)

    def _place(self, s_mm, up_mm, lat_mm):
        q = self._ik(up_mm, lat_mm, s_mm, np.zeros(5))
        if q is None:
            raise RuntimeError(f"IK failed at reset tip ({up_mm}, {lat_mm}, {s_mm})")
        pos = self._full(q)
        zero = torch.zeros_like(pos)
        self.robot.write_joint_state_to_sim(pos, zero)
        self.robot.set_joint_position_target(pos)
        self.scene.write_data_to_sim()
        self.sim.step(render=self.render_enabled)
        self.scene.update(dt=self.physics_dt)
        self.robot.update(self.physics_dt)
        self.q_des = np.asarray(q, float)
        self.q_cmd = self.q_des.copy()

    def _measure_bias(self, q_des):
        q_cmd = np.array(q_des, float)
        target = self.tip_fk_world_mm(q_des)
        for _ in range(6):
            self._hold(q_cmd, 1.6)
            tip = self.tip_fk_world_mm(self.arm_deg())
            if np.linalg.norm(tip - target) <= HOLD_TIP_TOL_MM:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, self.arm_deg())
        return q_cmd - np.asarray(q_des, float)

    def _pre_physics_step(self, actions: torch.Tensor):
        self.actions = actions.clone().clamp(-1.0, 1.0)
        delta = self.actions[0].detach().cpu().numpy() * TIP_STEP_MM
        norm = float(np.linalg.norm(delta))
        if norm > TIP_STEP_MM:
            delta = delta * (TIP_STEP_MM / norm)
        self.pending_delta = delta
        self.last_action = self.actions[0].detach().cpu().numpy()

        tip = self.tip_fk_port(self.q_des)
        goal = tip + delta
        q_next = self._ik(float(goal[0]), float(goal[1]), float(goal[2]), self.q_des)
        self.command_ok = False
        if q_next is None:
            self.supervisor_reason = "ik_failed"
            return
        q_cmd = q_next + self.bias
        tip_prev = self.tip_fk_world_mm(self.q_des)
        tip_cmd = self.tip_fk_world_mm(q_next)
        dec = self.supervisor.check(
            self.q_cmd, q_cmd, tip_prev, tip_cmd, float(tip[2]), self.penetration_mm()
        )
        if dec["action"] == "reject":
            q_cmd = 0.5 * (self.q_cmd + q_cmd)
            q_next = 0.5 * (self.q_des + q_next)
            tip_cmd = self.tip_fk_world_mm(q_next)
            dec = self.supervisor.check(
                self.q_cmd, q_cmd, tip_prev, tip_cmd, float(self.tip_fk_port(q_next)[2]), self.penetration_mm()
            )
        if not dec["ok"]:
            self.supervisor_reason = dec["reason"]
            if dec["action"] == "abort":
                self.episode_aborted = True
            return
        self.q_des = np.asarray(q_next, float)
        self.q_cmd = np.asarray(q_cmd, float)
        self.command_ok = True
        self.supervisor_reason = None

    def _apply_action(self):
        self.robot.set_joint_position_target(self._full(self.q_cmd))

    def _dist_mm(self, tip):
        goal = np.array([0.0, 0.0, SEAT_S_MM])
        return float(np.linalg.norm(np.asarray(tip, float) - goal))

    def _score_now(self):
        tip = self.tip_true_port()
        pen = self.penetration_mm()
        depth_ok = tip[2] >= 14.0
        centre_ok = abs(tip[0]) <= 0.5 and abs(tip[1]) <= 0.5
        safe_ok = (not self.supervisor.aborted) and pen <= 0.1
        return tip, pen, bool(depth_ok and centre_ok and safe_ok)

    def _get_dones(self):
        pen = self.penetration_mm()
        if pen > 0.1 and not self.supervisor.aborted:
            self.supervisor.abort(f"penetration_{pen:.3f}_mm")
            self.episode_aborted = True
        tip, _, seated = self._score_now()
        # A seated pose still needs the ADR 0005 hold. Start the hold once, inside this step's done check.
        if seated and not self.episode_success and not self.episode_aborted:
            tip_end = tip.copy()
            self._hold(self.q_cmd, 1.0)
            tip_hold = self.tip_true_port()
            held = (tip_end[2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
            centre = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
            safe = (not self.supervisor.aborted) and self.penetration_mm() <= 0.1
            self.episode_success = bool(held and centre and safe)
            if not self.episode_success:
                # Hold failed: keep the episode going unless the supervisor aborted.
                pass
        terminated = torch.tensor(
            [self.episode_success or self.episode_aborted or self.supervisor.aborted],
            device=self.device, dtype=torch.bool,
        )
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        if bool(terminated[0] or time_out[0]):
            tip = self.tip_true_port()
            self.last_tip_mm = tip.tolist()
            self.last_success = bool(self.episode_success)
            self.last_aborted = bool(self.episode_aborted or self.supervisor.aborted)
            self.last_penetration_mm = float(self.penetration_mm())
            self.last_steps = int(self.episode_length_buf[0])
        return terminated, time_out

    def _get_rewards(self):
        tip = self.tip_true_port()
        dist = self._dist_mm(tip)
        progress = self.prev_dist_mm - dist
        self.prev_dist_mm = dist
        abort = 1.0 if (self.episode_aborted or self.supervisor.aborted) else 0.0
        success = 1.0 if self.episode_success else 0.0
        self.last_terms = {"progress_mm": progress, "abort": abort, "success": success}
        rew = (self.cfg.rew_progress * progress
               + self.cfg.rew_abort * abort
               + self.cfg.rew_success * success)
        self.extras["reward_terms"] = dict(self.last_terms)
        return torch.tensor([rew], device=self.device, dtype=torch.float32)

    def _get_observations(self):
        tip = self.tip_true_port()
        err = tip - np.array([0.0, 0.0, SEAT_S_MM])
        obs = np.concatenate([tip / OBS_MM_SCALE, err / OBS_MM_SCALE, self.last_action])
        return {"policy": torch.tensor(obs, device=self.device, dtype=torch.float32).unsqueeze(0)}

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        self.supervisor = SafetySupervisor(self.ik.lower, self.ik.upper, self.table_z_mm)
        self.episode_success = False
        self.episode_aborted = False
        self.last_action = np.zeros(3)
        self._place(ALIGN_S_MM, self.cfg.reset_up_mm, self.cfg.reset_lat_mm)
        self.q_cmd = self.q_des + self.bias
        self._hold(self.q_cmd, 0.3)
        self.prev_dist_mm = self._dist_mm(self.tip_true_port())
