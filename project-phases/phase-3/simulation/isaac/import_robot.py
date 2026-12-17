#!/usr/bin/env python3
"""Import the rj45_arm URDF into Isaac Sim 5.1 as USD and inspect the result (Phase 3).

Run with the Isaac Sim Python environment (headless):
  ~/isaacsim-511-env/bin/python simulation/isaac/import_robot.py /tmp/rj45_arm.urdf

Input: the expanded URDF (`xacro rj45_arm.urdf.xacro > /tmp/rj45_arm.urdf`). Mesh URIs
`package://rj45_arm_description/...` are rewritten to the local package path.
Writes:
  simulation/isaac/usd/rj45_arm.usd                 (gitignored: contains the kit meshes)
  robot/reports/data/isaac_import_check.json        (joint/link inventory from the USD)
"""

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "ros2_ws/src/rj45_arm_description"
USD_OUT = ROOT / "simulation/isaac/usd/rj45_arm.usd"
REPORT = ROOT / "robot/reports/data/isaac_import_check.json"


MIMIC_MARGIN_DEG = 15.0
SATURATION_ERROR_DEG = 2.0  # ASSUMPTION: servo reaches stall torque at 2 deg position error
ACTUATED = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "gripper_joint"]


def max_axis_inertia(urdf_path, samples=300, seed=0):
    """Largest inertia (kg m^2) each actuated joint drives, over random poses within limits.
    Gripper followers count through their mimic multiplier squared."""
    import sys
    import numpy as np
    sys.path.insert(0, str(ROOT / "scripts"))
    from check_fk import Urdf, rpy_matrix, vec

    u = Urdf(urdf_path)
    inert = {}
    for name, link in u.links.items():
        i = link.find("inertial")
        if i is None:
            continue
        o = i.find("origin")
        a = {k: float(v) for k, v in i.find("inertia").attrib.items()}
        ic = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]])
        r = rpy_matrix(*vec(o.get("rpy", "0 0 0"))) if o is not None else np.eye(3)
        com = vec(o.get("xyz", "0 0 0")) if o is not None else np.zeros(3)
        inert[name] = (float(i.find("mass").get("value")), com, r @ ic @ r.T)

    def subtree(link):
        out = [link]
        for j in u.joints.values():
            if j["parent"] == link:
                out += subtree(j["child"])
        return out

    rng = np.random.default_rng(seed)
    worst = {n: 0.0 for n in ACTUATED}
    for s in range(samples):
        q = {n: (0.0 if s == 0 else rng.uniform(*u.joints[n]["limit"])) for n in ACTUATED}
        for n in ACTUATED:
            jt = u.fk(q, u.joints[n]["child"])
            axis, origin = jt[:3, :3] @ u.joints[n]["axis"], jt[:3, 3]
            followers = [(n, 1.0)] + [(f, j["mimic"][1]) for f, j in u.joints.items()
                                      if j["mimic"] and j["mimic"][0] == n]
            total = 0.0
            for jn, mult in followers:
                if jn != n:
                    ft = u.fk(q, u.joints[jn]["child"])
                    axis, origin = ft[:3, :3] @ u.joints[jn]["axis"], ft[:3, 3]
                for link in subtree(u.joints[jn]["child"]):
                    if link not in inert or (jn == n and any(link in subtree(u.joints[f]["child"])
                                                             for f, _ in followers[1:])):
                        continue
                    m, com, ic = inert[link]
                    lt = u.fk(q, link)
                    rvec = lt[:3, :3] @ com + lt[:3, 3] - origin
                    iw = lt[:3, :3] @ ic @ lt[:3, :3].T + m * (rvec @ rvec * np.eye(3) - np.outer(rvec, rvec))
                    total += mult ** 2 * float(axis @ iw @ axis)
            worst[n] = max(worst[n], total)
    return worst


FRAME_LINK_MASS_KG = 1e-5


def fix_massless_links(stage):
    """PhysX gives a rigid body with mass 0 and no collider a default 1 kg; tool0 (a frame
    with no inertial) became a 1 kg weight at the wrist. Make such links negligible."""
    from pxr import Gf, UsdPhysics

    fixed = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            m = UsdPhysics.MassAPI.Apply(prim)
            if not m.GetMassAttr().Get():
                m.CreateMassAttr().Set(FRAME_LINK_MASS_KG)
                m.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(1e-10, 1e-10, 1e-10))
                fixed.append(prim.GetName())
    return fixed


def tune_drives(stage, urdf_path):
    """The importer's drives are acceleration-type with D = 0; for those PhysX treats maxForce
    as an acceleration limit, so the servo torque cap became ~0.8 rad/s^2 and the arm fell.
    Use force drives: maxForce = URDF effort (stall torque), K saturates the torque at
    SATURATION_ERROR_DEG, D is critical for the largest inertia the joint drives (so lighter
    poses are over-damped, never oscillatory)."""
    import math
    from pxr import PhysxSchema, UsdPhysics

    inertia = max_axis_inertia(urdf_path)
    out = {}
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName() in ACTUATED:
            n = prim.GetName()
            d = UsdPhysics.DriveAPI.Apply(prim, "angular")
            effort = d.GetMaxForceAttr().Get()
            k = effort / math.radians(SATURATION_ERROR_DEG)
            c = 2.0 * math.sqrt(k * inertia[n])
            d.CreateTypeAttr().Set("force")
            d.CreateStiffnessAttr().Set(k * math.pi / 180.0)
            d.CreateDampingAttr().Set(c * math.pi / 180.0)
            pj = PhysxSchema.PhysxJointAPI(prim)
            out[n] = {"type": "force", "max_force_Nm": effort, "stiffness_Nm_per_rad": k,
                      "damping_Nms_per_rad": c, "max_inertia_kgm2": inertia[n],
                      "max_joint_velocity_deg_s": pj.GetMaxJointVelocityAttr().Get() if pj else None}
    return out


def joint_axis_sign(stage, prim, urdf, name):
    """+1 if the Isaac joint's positive rotation equals the URDF joint's, -1 if reversed."""
    import numpy as np
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    j = UsdPhysics.RevoluteJoint(prim)
    body0 = stage.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0])
    axis = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}[j.GetAxisAttr().Get() or "X"]
    local = Gf.Rotation(Gf.Quatd(j.GetLocalRot0Attr().Get())).TransformDir(axis)
    world = UsdGeom.Xformable(body0).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).TransformDir(local)
    uj = urdf.joints[name]
    ref = urdf.fk({}, uj["child"])[:3, :3] @ uj["axis"]
    return 1.0 if float(np.dot(np.array(world), ref)) > 0 else -1.0


def fix_mimic_joints(stage, urdf_path):
    """The 5.1 importer leaves mimic followers with +-inf limits and no referenceJoint, which
    PhysX rejects. Set finite limits (full follower travel over the gripper_joint range plus
    a margin), the reference joint, and the gearing from the URDF multiplier. PhysX mimic:
    q_follower + gearing * q_reference + offset = 0, in each joint's own axis sign."""
    import math
    from pxr import PhysxSchema, UsdPhysics

    sys.path.insert(0, str(ROOT / "scripts"))
    from check_fk import Urdf

    urdf = Urdf(urdf_path)
    paths = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}
    fixes = {}
    for name, uj in urdf.joints.items():
        if not uj["mimic"] or name not in paths:
            continue
        ref_name, mult, off = uj["mimic"]
        prim = paths[name]
        s_f = joint_axis_sign(stage, prim, urdf, name)
        s_r = joint_axis_sign(stage, paths[ref_name], urdf, ref_name)
        gearing = -mult * s_f * s_r
        span = abs(mult) * math.degrees(urdf.joints[ref_name]["limit"][1]) + MIMIC_MARGIN_DEG
        j = UsdPhysics.RevoluteJoint(prim)
        j.GetLowerLimitAttr().Set(-span)
        j.GetUpperLimitAttr().Set(span)
        api = PhysxSchema.PhysxMimicJointAPI.Apply(prim, UsdPhysics.Tokens.rotX)
        api.CreateReferenceJointRel().SetTargets([paths[ref_name].GetPath()])
        api.CreateReferenceJointAxisAttr().Set(UsdPhysics.Tokens.rotX)
        api.CreateGearingAttr().Set(gearing)
        api.CreateOffsetAttr().Set(-off * s_f)
        fixes[name] = {"gearing": gearing, "limit_deg": span, "axis_sign": s_f, "reference_axis_sign": s_r}
    return fixes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    args = ap.parse_args()

    text = args.urdf.read_text().replace("package://rj45_arm_description/", f"{PKG}/")
    local_urdf = Path("/tmp/rj45_arm_isaac.urdf")
    local_urdf.write_text(text)
    USD_OUT.parent.mkdir(parents=True, exist_ok=True)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.kit.commands
    from pxr import Usd, UsdPhysics

    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    print("ImportConfig options:", sorted(a for a in dir(cfg) if not a.startswith("_")))
    settings = {
        "merge_fixed_joints": False,
        "fix_base": True,
        "import_inertia_tensor": True,
        "make_default_prim": True,
        "create_physics_scene": True,
        "distance_scale": 1.0,
        "convex_decomp": False,
        "collision_from_visuals": False,
        "self_collision": False,
        "parse_mimic": True,
    }
    applied = {}
    for k, v in settings.items():
        if hasattr(cfg, k):
            setattr(cfg, k, v)
            applied[k] = v
    print("applied:", applied)

    _, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=str(local_urdf), import_config=cfg, dest_path=str(USD_OUT))
    print("imported at", prim_path)

    stage = Usd.Stage.Open(str(USD_OUT))
    fixes = fix_mimic_joints(stage, args.urdf)
    massless = fix_massless_links(stage)
    drives = tune_drives(stage, args.urdf)
    stage.GetRootLayer().Save()
    print("mimic fixes:", fixes)
    joints, links, mimics = {}, [], {}
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint):
            j = UsdPhysics.RevoluteJoint(prim)
            joints[prim.GetName()] = {
                "path": str(prim.GetPath()), "axis": j.GetAxisAttr().Get(),
                "lower_deg": j.GetLowerLimitAttr().Get(), "upper_deg": j.GetUpperLimitAttr().Get(),
                "body0": [str(t) for t in j.GetBody0Rel().GetTargets()],
                "body1": [str(t) for t in j.GetBody1Rel().GetTargets()],
                "schemas": [str(s) for s in prim.GetAppliedSchemas()],
            }
            for attr in prim.GetAttributes():
                if "mimic" in attr.GetName().lower():
                    mimics.setdefault(prim.GetName(), {})[attr.GetName()] = str(attr.Get())
            for rel in prim.GetRelationships():
                if "mimic" in rel.GetName().lower():
                    mimics.setdefault(prim.GetName(), {})[rel.GetName()] = [str(t) for t in rel.GetTargets()]
        elif prim.HasAPI(UsdPhysics.RigidBodyAPI):
            links.append(prim.GetName())
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            print("articulation root:", prim.GetPath())
    out = {"usd": str(USD_OUT.relative_to(ROOT)), "import_settings": applied, "links_with_rigid_body": sorted(links),
           "revolute_joints": joints, "mimic": mimics, "mimic_fixes": fixes,
           "massless_links_set_to_kg": {n: FRAME_LINK_MASS_KG for n in massless}, "drives": drives}
    REPORT.write_text(json.dumps(out, indent=1, default=str))
    print(json.dumps({k: v for k, v in out.items() if k != "revolute_joints"}, indent=1, default=str))
    for n, j in sorted(joints.items()):
        print(f"{n:24s} axis {j['axis']} limits {j['lower_deg']:.3f} .. {j['upper_deg']:.3f} deg  "
              f"{j['body0']} -> {j['body1']}")
    app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
