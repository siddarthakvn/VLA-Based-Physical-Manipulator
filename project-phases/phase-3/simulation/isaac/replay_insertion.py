"""Kinematic replay of the planned RJ45 insertion in the Isaac Sim GUI (simulation only).

Joint positions are set directly every physics step along the IK path from
scripts/rj45_fixture_design.py, with gravity switched off: a visual check of the planned
straight insertion, not a controller (insertion control is Phase 5).

In the GUI: open simulation/isaac/usd/rj45_scene.usd, then Window > Script Editor, paste
    exec(open("/home/kvn/Documents/voice-grounded-physical-ai-arm/simulation/isaac/replay_insertion.py").read())
and press Run. The timeline starts by itself. Press Stop to reset the scene.
"""

import json
from pathlib import Path

import numpy as np
import omni.physx
import omni.timeline
import omni.usd
from pxr import UsdPhysics

ROOT = Path("/home/kvn/Documents/voice-grounded-physical-ai-arm")
DESIGN = json.loads((ROOT / "robot/reports/data/rj45_fixture_design.json").read_text())
ROBOT = "/World/rj45_arm"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
TO_PRE_INSERT_S = 3.0
HOLD_S = 1.0
INSERT_S = 6.0


def _schedule():
    """(time, arm angles in degrees) keyframes: home, pre-insert, then every IK path point."""
    path = np.array(DESIGN["chosen"]["path_q_deg"])
    t = [0.0, TO_PRE_INSERT_S, TO_PRE_INSERT_S + HOLD_S]
    q = [np.zeros(5), path[0], path[0]]
    step = INSERT_S / (len(path) - 1)
    for i in range(1, len(path)):
        t.append(t[-1] + step)
        q.append(path[i])
    return np.array(t), np.array(q)


class InsertionReplay:
    def __init__(self):
        from isaacsim.core.prims import SingleArticulation

        self.stage = omni.usd.get_context().get_stage()
        self.scene = UsdPhysics.Scene(self.stage.GetPrimAtPath("/World/physicsScene"))
        self.gravity = self.scene.GetGravityMagnitudeAttr().Get()
        self.scene.GetGravityMagnitudeAttr().Set(0.0)
        self.times, self.keys = _schedule()
        self.art = SingleArticulation(ROBOT)
        self.t = 0.0
        self.ready = False
        self.timeline = omni.timeline.get_timeline_interface()
        self.sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)
        self.stop_sub = self.timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), self._on_stop)
        self.timeline.play()

    def angles(self, t):
        t = min(t, self.times[-1])
        return np.array([np.interp(t, self.times, self.keys[:, j]) for j in range(5)])

    def _on_step(self, dt):
        if not self.timeline.is_playing():
            return
        if not self.ready:
            try:
                self.art.initialize()
            except AttributeError:
                return  # physics view not created yet on the first step after Play; retry next step
            self.dofs = list(self.art.dof_names)
            self.grip = np.radians(DESIGN["grasp"]["gripper_joint_deg"])
            self.ready = True
        q = np.zeros(len(self.dofs))
        for n, v in zip(ARM, self.angles(self.t)):
            q[self.dofs.index(n)] = np.radians(v)
        q[self.dofs.index("gripper_joint")] = self.grip
        self.art.set_joint_positions(q)
        self.art.set_joint_velocities(np.zeros(len(self.dofs)))
        self.art.apply_action(ArticulationAction(joint_positions=q))
        self.t += dt

    def _on_stop(self, _event):
        self.sub = None
        self.stop_sub = None
        self.scene.GetGravityMagnitudeAttr().Set(self.gravity)


from isaacsim.core.utils.types import ArticulationAction  # noqa: E402


replay = InsertionReplay()
print(f"RJ45 insertion replay: {replay.times[-1]:.1f} s, gravity off until Stop. Press Stop to reset.")
