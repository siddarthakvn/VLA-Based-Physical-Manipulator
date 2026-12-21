"""Phase 6-clone: parallel copies of the near-face insertion environment.

The recorded Phase 6 environment stays in insert_env.py. This file clones that
scene into many Isaac Lab environments. Success remains ADR 0005. The safety
supervisor still gates every command.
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

ALIGN_S_MM = -6.0
SEAT_S_MM = 15.0
TIP_STEP_MM = 1.0
DECIMATION = 12
EPISODE_S = 8.0
OBS_MM_SCALE = 10.0
HOLD_STEPS = 10  # 10 control steps of 0.1 s = the ADR 0005 1 s hold


@configclass
class InsertEnvParallelCfg(DirectRLEnvCfg):
    decimation = DECIMATION
    episode_length_s = EPISODE_S
    action_space = 3
    observation_space = 9
    state_space = 0
    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=DECIMATION, device="cuda:0", use_fabric=False)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=1, env_spacing=2.0, replicate_physics=True, filter_collisions=True,
    )
    rew_progress = 1.0
    rew_abort = -1.0
    rew_success = 1.0
    reset_up_mm = 0.0
    reset_lat_mm = 0.0
    random_reset = False
    reset_span_mm = 1.2


class InsertEnvParallel(DirectRLEnv):
    cfg: InsertEnvParallelCfg

    def __init__(self, cfg: InsertEnvParallelCfg, render_mode: str | None = None, **kwargs):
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
        self._cache_geometry()
        n = self.num_envs
        self.q_des = np.zeros((n, 5))
        self.q_cmd = np.zeros((n, 5))
        self.bias = np.zeros(5)
        self.last_action = np.zeros((n, 3))
        self.prev_dist_mm = np.zeros(n)
        self.supervisors = [SafetySupervisor(self.ik.lower, self.ik.upper, TABLE_Z_MM) for _ in range(n)]
        self.episode_success = np.zeros(n, dtype=bool)
        self.episode_aborted = np.zeros(n, dtype=bool)
        self.holding = np.zeros(n, dtype=bool)
        self.hold_left = np.zeros(n, dtype=int)
        self.hold_tip0 = np.zeros((n, 3))
        self.last_tip_mm = [None] * n
        self.last_success = np.zeros(n, dtype=bool)
        self.last_aborted = np.zeros(n, dtype=bool)
        self.last_penetration_mm = np.zeros(n)
        self.last_steps = np.zeros(n, dtype=int)
        self.render_enabled = False
        self.rng = np.random.default_rng(int(self.cfg.seed or 0))
        self.reset_up = np.zeros(n)
        self.reset_lat = np.zeros(n)

        self._place_ids(np.arange(n), ALIGN_S_MM, np.zeros(n), np.zeros(n))
        self.bias = self._measure_bias(self.q_des[0])
        self._hold_all(self.q_des + self.bias, 0.2)

    def _setup_scene(self):
        stage = self.sim.stage
        env0 = stage.GetPrimAtPath("/World/envs/env_0")
        if not env0:
            raise RuntimeError("missing /World/envs/env_0")
        env0.GetReferences().AddReference(str(SCENE))
        if not stage.GetPrimAtPath("/World/envs/env_0/rj45_arm"):
            raise RuntimeError("scene reference did not create /World/envs/env_0/rj45_arm")
        self._disable_nested_physics(stage, 0)
        if self.num_envs > 1:
            self.scene.clone_environments(copy_from_source=True)
            for i in range(self.num_envs):
                self._disable_nested_physics(stage, i)
        self.robot = Articulation(ArticulationCfg(
            prim_path="/World/envs/env_.*/rj45_arm",
            spawn=None,
            actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None)},
        ))
        self.scene.articulations["robot"] = self.robot

    def _disable_nested_physics(self, stage, env_id):
        prim = stage.GetPrimAtPath(f"/World/envs/env_{env_id}/physicsScene")
        if prim:
            prim.SetActive(False)

    def _cache_geometry(self):
        from pxr import Usd, UsdGeom

        self.port_prims = []
        self.boxes = []
        for i in range(self.num_envs):
            port = self.stage.GetPrimAtPath(f"/World/envs/env_{i}/rj45_fixture/rj45_port")
            fixture = self.stage.GetPrimAtPath(f"/World/envs/env_{i}/rj45_fixture")
            if not port or not fixture:
                raise RuntimeError(f"missing fixture prims in env {i}")
            self.port_prims.append(port)
            self.boxes.append([p for p in Usd.PrimRange(fixture) if p.IsA(UsdGeom.Cube)])
        tool = self._wpose(self.stage.GetPrimAtPath("/World/envs/env_0/rj45_arm/tool0"))
        inv_tool = np.linalg.inv(tool)
        tip = self._wpose(self.stage.GetPrimAtPath("/World/envs/env_0/rj45_arm/tool0/held_plug/plug_tip"))
        self.tip_in_tool = inv_tool @ tip
        self.plug_in_tool = [
            inv_tool @ self._wpose(self.stage.GetPrimAtPath(f"/World/envs/env_0/rj45_arm/tool0/held_plug/{name}"))
            for name in ("body", "latch")
        ]
        self.unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T

    def _wpose(self, prim):
        from pxr import UsdGeom
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    def port_pose(self, env_id):
        t = self._wpose(self.port_prims[env_id])
        return t[:3, :3], t[:3, 3]

    def tool_pose(self, env_id):
        pos = self.robot.data.body_pos_w[env_id, self.tool_body].detach().cpu().numpy()
        quat = self.robot.data.body_quat_w[env_id, self.tool_body].detach().cpu().numpy()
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

    def tip_true_port(self, env_id=0):
        rot, pos = self.port_pose(env_id)
        tip = (self.tool_pose(env_id) @ self.tip_in_tool)[:3, 3]
        return rot.T @ (tip - pos) * 1000.0

    def base_pose(self, env_id):
        pos = self.robot.data.root_pos_w[env_id].detach().cpu().numpy()
        quat = self.robot.data.root_quat_w[env_id].detach().cpu().numpy()
        w, x, y, z = [float(v) for v in quat]
        rot = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        return rot, pos

    def arm_deg(self, env_id=0):
        q = self.robot.data.joint_pos[env_id].detach().cpu().numpy()
        return np.degrees(np.array([q[i] for i in self.arm_ids]))

    def tip_fk_world_mm(self, q_deg, env_id=0):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        t = self.urdf.fk(qd, "tool0")
        tip_b = t[:3, 3] + self.tip_off * t[:3, 2]
        rot, pos = self.base_pose(env_id)
        return (pos + rot @ tip_b) * 1000.0

    def tip_fk_port(self, env_id, q_deg):
        rot, pos = self.port_pose(env_id)
        return rot.T @ (self.tip_fk_world_mm(q_deg, env_id) / 1000.0 - pos) * 1000.0

    def penetration_mm(self, env_id=0):
        from pxr import Usd, UsdGeom

        worst = 0.0
        bounds = []
        for prim in self.boxes[env_id]:
            box = UsdGeom.Cube(prim).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            bounds.append((np.array(box.GetMin()), np.array(box.GetMax())))
        tool = self.tool_pose(env_id)
        for local in self.plug_in_tool:
            world = (tool @ local @ self.unit)[:3].T
            lo, hi = world.min(0), world.max(0)
            for blo, bhi in bounds:
                overlap = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (overlap > 0).all():
                    worst = max(worst, float(overlap.min() * 1000))
        return worst

    def _joint_tensor(self, q_arm_deg):
        q = self.robot.data.joint_pos.clone()
        q_arm = np.asarray(q_arm_deg, float)
        if q_arm.ndim == 1:
            q_arm = np.repeat(q_arm[None, :], self.num_envs, axis=0)
        for env_id in range(self.num_envs):
            for idx, val in zip(self.arm_ids, q_arm[env_id]):
                q[env_id, idx] = float(np.radians(val))
            q[env_id, self.grip_id] = self.grip
        return q

    def _ik(self, env_id, up_mm, lat_mm, s_mm, q0_deg):
        rot, pos = self.port_pose(env_id)
        tip = pos + rot @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = rot[:, 2]
        tool_w = tip - self.tip_off * z
        rot_b, pos_b = self.base_pose(env_id)
        tool = rot_b.T @ (tool_w - pos_b)
        z_b = rot_b.T @ z
        sol = self.ik.solve(tool, z_b, q0=np.radians(q0_deg), restarts=4)
        return None if sol is None else np.degrees(sol["q"])

    def _step_sim(self, q_cmd_deg):
        self.robot.set_joint_position_target(self._joint_tensor(q_cmd_deg))
        self.scene.write_data_to_sim()
        self.sim.step(render=self.render_enabled)
        self.scene.update(dt=self.physics_dt)
        self.robot.update(self.physics_dt)

    def _hold_all(self, q_cmd_deg, seconds):
        n = max(1, int(seconds / self.physics_dt))
        for _ in range(n):
            self._step_sim(q_cmd_deg)

    def _place_ids(self, env_ids, s_mm, up_mm, lat_mm):
        q = self.robot.data.joint_pos.clone()
        for env_id in env_ids:
            env_id = int(env_id)
            solved = self._ik(env_id, float(up_mm[env_id]), float(lat_mm[env_id]), s_mm, np.zeros(5))
            if solved is None:
                raise RuntimeError(f"IK failed at env {env_id} reset")
            for idx, val in zip(self.arm_ids, solved):
                q[env_id, idx] = float(np.radians(val))
            q[env_id, self.grip_id] = self.grip
            self.q_des[env_id] = solved
            self.q_cmd[env_id] = solved
        zero = torch.zeros_like(q)
        ids = torch.as_tensor(np.asarray(env_ids, dtype=np.int64), device=self.device)
        self.robot.write_joint_state_to_sim(q[ids], zero[ids], env_ids=ids)
        self.robot.set_joint_position_target(q)
        self.scene.write_data_to_sim()
        self.sim.step(render=self.render_enabled)
        self.scene.update(dt=self.physics_dt)
        self.robot.update(self.physics_dt)

    def _measure_bias(self, q_des):
        q_cmd = np.array(q_des, float)
        target = self.tip_fk_world_mm(q_des, 0)
        held = np.repeat(q_cmd[None, :], self.num_envs, axis=0)
        for _ in range(6):
            self._hold_all(held, 1.6)
            tip = self.tip_fk_world_mm(self.arm_deg(0), 0)
            if np.linalg.norm(tip - target) <= HOLD_TIP_TOL_MM:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, self.arm_deg(0))
            held[:] = q_cmd
        return q_cmd - np.asarray(q_des, float)

    def _pre_physics_step(self, actions: torch.Tensor):
        self.actions = actions.clone().clamp(-1.0, 1.0)
        for env_id in range(self.num_envs):
            if self.holding[env_id] or self.episode_aborted[env_id] or self.episode_success[env_id]:
                continue
            delta = self.actions[env_id].detach().cpu().numpy() * TIP_STEP_MM
            norm = float(np.linalg.norm(delta))
            if norm > TIP_STEP_MM:
                delta = delta * (TIP_STEP_MM / norm)
            self.last_action[env_id] = self.actions[env_id].detach().cpu().numpy()
            tip = self.tip_fk_port(env_id, self.q_des[env_id])
            goal = tip + delta
            q_next = self._ik(env_id, float(goal[0]), float(goal[1]), float(goal[2]), self.q_des[env_id])
            if q_next is None:
                self.supervisors[env_id].abort("ik_failed")
                self.episode_aborted[env_id] = True
                continue
            q_cmd = q_next + self.bias
            tip_prev = self.tip_fk_world_mm(self.q_des[env_id], env_id)
            tip_cmd = self.tip_fk_world_mm(q_next, env_id)
            dec = self.supervisors[env_id].check(
                self.q_cmd[env_id], q_cmd, tip_prev, tip_cmd, float(tip[2]), self.penetration_mm(env_id)
            )
            if dec["action"] == "reject":
                q_cmd = 0.5 * (self.q_cmd[env_id] + q_cmd)
                q_next = 0.5 * (self.q_des[env_id] + q_next)
                tip_cmd = self.tip_fk_world_mm(q_next, env_id)
                dec = self.supervisors[env_id].check(
                    self.q_cmd[env_id], q_cmd, tip_prev, tip_cmd,
                    float(self.tip_fk_port(env_id, q_next)[2]), self.penetration_mm(env_id),
                )
            if not dec["ok"]:
                if dec["action"] == "abort":
                    self.episode_aborted[env_id] = True
                continue
            self.q_des[env_id] = np.asarray(q_next, float)
            self.q_cmd[env_id] = np.asarray(q_cmd, float)

    def _apply_action(self):
        self.robot.set_joint_position_target(self._joint_tensor(self.q_cmd))

    def _dist_mm(self, tip):
        return float(np.linalg.norm(np.asarray(tip, float) - np.array([0.0, 0.0, SEAT_S_MM])))

    def _score_now(self, env_id):
        tip = self.tip_true_port(env_id)
        pen = self.penetration_mm(env_id)
        depth_ok = tip[2] >= 14.0
        centre_ok = abs(tip[0]) <= 0.5 and abs(tip[1]) <= 0.5
        safe_ok = (not self.supervisors[env_id].aborted) and pen <= 0.1
        return tip, pen, bool(depth_ok and centre_ok and safe_ok)

    def _get_dones(self):
        terminated = []
        timed_out = []
        for env_id in range(self.num_envs):
            pen = self.penetration_mm(env_id)
            if pen > 0.1 and not self.supervisors[env_id].aborted:
                self.supervisors[env_id].abort(f"penetration_{pen:.3f}_mm")
                self.episode_aborted[env_id] = True
                self.holding[env_id] = False
            tip, _, seated = self._score_now(env_id)
            if seated and not self.episode_success[env_id] and not self.episode_aborted[env_id] and not self.holding[env_id]:
                self.holding[env_id] = True
                self.hold_left[env_id] = HOLD_STEPS
                self.hold_tip0[env_id] = tip
            elif self.holding[env_id]:
                self.hold_left[env_id] -= 1
                if self.hold_left[env_id] <= 0:
                    tip_hold = self.tip_true_port(env_id)
                    held = (self.hold_tip0[env_id][2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
                    centre = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
                    safe = (not self.supervisors[env_id].aborted) and self.penetration_mm(env_id) <= 0.1
                    self.episode_success[env_id] = bool(held and centre and safe)
                    self.holding[env_id] = False
            done = bool(self.episode_success[env_id] or self.episode_aborted[env_id] or self.supervisors[env_id].aborted)
            timeout = bool(self.episode_length_buf[env_id] >= self.max_episode_length - 1) and not self.holding[env_id]
            if done or timeout:
                tip = self.tip_true_port(env_id)
                self.last_tip_mm[env_id] = tip.tolist()
                self.last_success[env_id] = bool(self.episode_success[env_id])
                self.last_aborted[env_id] = bool(self.episode_aborted[env_id] or self.supervisors[env_id].aborted)
                self.last_penetration_mm[env_id] = float(self.penetration_mm(env_id))
                self.last_steps[env_id] = int(self.episode_length_buf[env_id])
            terminated.append(done)
            timed_out.append(timeout)
        return (
            torch.tensor(terminated, device=self.device, dtype=torch.bool),
            torch.tensor(timed_out, device=self.device, dtype=torch.bool),
        )

    def _get_rewards(self):
        rewards = []
        for env_id in range(self.num_envs):
            tip = self.tip_true_port(env_id)
            dist = self._dist_mm(tip)
            progress = self.prev_dist_mm[env_id] - dist
            self.prev_dist_mm[env_id] = dist
            abort = 1.0 if (self.episode_aborted[env_id] or self.supervisors[env_id].aborted) else 0.0
            success = 1.0 if self.episode_success[env_id] else 0.0
            rewards.append(
                self.cfg.rew_progress * progress + self.cfg.rew_abort * abort + self.cfg.rew_success * success
            )
        return torch.tensor(rewards, device=self.device, dtype=torch.float32)

    def _get_observations(self):
        rows = []
        for env_id in range(self.num_envs):
            tip = self.tip_true_port(env_id)
            err = tip - np.array([0.0, 0.0, SEAT_S_MM])
            rows.append(np.concatenate([tip / OBS_MM_SCALE, err / OBS_MM_SCALE, self.last_action[env_id]]))
        obs = torch.tensor(np.stack(rows), device=self.device, dtype=torch.float32)
        return {"policy": obs}

    def _sample_reset(self, env_id):
        if self.cfg.random_reset:
            span = float(self.cfg.reset_span_mm)
            self.reset_up[env_id] = float(self.rng.uniform(-span, span))
            self.reset_lat[env_id] = float(self.rng.uniform(-span, span))
        else:
            self.reset_up[env_id] = float(self.cfg.reset_up_mm)
            self.reset_lat[env_id] = float(self.cfg.reset_lat_mm)

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        ids = [int(i) for i in env_ids.detach().cpu().tolist()] if torch.is_tensor(env_ids) else [int(i) for i in env_ids]
        for env_id in ids:
            self.supervisors[env_id] = SafetySupervisor(self.ik.lower, self.ik.upper, self.table_z_mm)
            self.episode_success[env_id] = False
            self.episode_aborted[env_id] = False
            self.holding[env_id] = False
            self.hold_left[env_id] = 0
            self.last_action[env_id] = 0.0
            self._sample_reset(env_id)
        self._place_ids(ids, ALIGN_S_MM, self.reset_up, self.reset_lat)
        for env_id in ids:
            self.q_cmd[env_id] = self.q_des[env_id] + self.bias
        self._hold_all(self.q_cmd, 0.3)
        for env_id in ids:
            self.prev_dist_mm[env_id] = self._dist_mm(self.tip_true_port(env_id))
