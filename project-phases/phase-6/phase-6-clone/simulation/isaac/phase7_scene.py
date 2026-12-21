"""Phase 7 set-1 pose application and fixture-frame penetration (simulation).

Jack rotation follows generate_dataset.py. Grasp is a rigid offset of the held plug
about the nominal tip. Penetration is the overlap depth in each fixture cube frame,
so a rotated jack is not scored with a world-axis bounding box.
"""

import numpy as np


def rot(axis, deg):
    a = np.radians(deg)
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k
    return m


def trans(v):
    m = np.eye(4)
    m[:3, 3] = np.asarray(v, float)
    return m


def fixture_transform(face_m, approach, shift_mm, rot_deg):
    """T_fix from generate_dataset.py: translate, then yaw, pitch, and port roll about the face."""
    d = np.asarray(shift_mm, float) / 1000.0
    roll, yaw, pitch = [float(v) for v in rot_deg]
    rotation = rot((0, 0, 1), yaw) @ rot((0, 1, 0), pitch) @ rot(-np.asarray(approach, float), roll)
    face = np.asarray(face_m, float)
    return trans(face + d) @ rotation @ trans(-face)


def grasp_transform(shift_mm, rot_deg, tip_off_m):
    """Rigid plug offset about the nominal tip, same composition as generate_dataset.py."""
    gd = np.asarray(shift_mm, float) / 1000.0
    rx, ry, rz = [float(v) for v in rot_deg]
    offset = trans(gd) @ rot((1, 0, 0), rx) @ rot((0, 1, 0), ry) @ rot((0, 0, 1), rz)
    tip = np.array([0.0, 0.0, float(tip_off_m)])
    return trans(tip) @ offset @ trans(-tip)


def penetration_mm(plug_world_corners, fixture_cubes):
    """Worst overlap depth in millimetres.

    plug_world_corners: list of (8, 3) world corners.
    fixture_cubes: list of (world_from_cube 4x4, local half-extent 3).
    """
    worst = 0.0
    for corners in plug_world_corners:
        corners_h = np.concatenate([corners, np.ones((len(corners), 1))], axis=1).T
        for world_from_cube, half in fixture_cubes:
            local = (np.linalg.inv(world_from_cube) @ corners_h)[:3].T
            lo, hi = local.min(0), local.max(0)
            overlap = np.minimum(hi, half) - np.maximum(lo, -half)
            if (overlap > 0).all():
                scale = np.linalg.norm(world_from_cube[:3, :3], axis=0)
                worst = max(worst, float(np.min(overlap * scale) * 1000.0))
    return worst
