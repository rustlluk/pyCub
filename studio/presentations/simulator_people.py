"""Stylized human geometry shared by the simulator stills."""
import math
from pathlib import Path

import numpy as np
import pybullet as bullet

SKIN = [0.83, 0.53, 0.34, 1]
SWEATER = [0.12, 0.50, 0.38, 1]
HAIR = [0.19, 0.10, 0.065, 1]
SPHERE_MESH = Path(__file__).resolve().parents[2] / "icub_pybullet" / "other_meshes" / "ball" / "ball.obj"


def oval(sim, center, radii, color):
    visual = sim.createVisualShape(bullet.GEOM_MESH, fileName=str(SPHERE_MESH),
                                   meshScale=np.asarray(radii) / 0.025, rgbaColor=color)
    sim.createMultiBody(baseVisualShapeIndex=visual, basePosition=center)


def rounded_segment(sim, start, end, radius, color, *, solid=False):
    start, end = np.asarray(start), np.asarray(end)
    delta = end - start
    length = np.linalg.norm(delta)
    axis = np.cross([0, 0, 1], delta)
    angle = math.atan2(np.linalg.norm(axis), delta[2])
    rotation = sim.getQuaternionFromAxisAngle(axis, angle) if np.linalg.norm(axis) > 1e-8 else (
        [0, 0, 0, 1] if delta[2] >= 0 else [1, 0, 0, 0])
    visual = sim.createVisualShape(bullet.GEOM_CAPSULE, radius=radius, length=length, rgbaColor=color)
    collision = sim.createCollisionShape(bullet.GEOM_CAPSULE, radius=radius, height=length) if solid else -1
    return sim.createMultiBody(baseVisualShapeIndex=visual, baseCollisionShapeIndex=collision,
                               basePosition=(start + end) / 2, baseOrientation=rotation)


def add_person_upper_body(sim, center, *, head_yaw=0, head_pitch=0):
    """Draw the torso and rotate the head features around the head center."""
    center = np.asarray(center)
    oval(sim, center + [0, 0, 0.01], [0.115, 0.15, 0.29], SWEATER)
    rounded_segment(sim, center + [0, 0, 0.22], center + [0, 0, 0.30], 0.032, SKIN)

    pivot = np.array([-0.010, 0, 0.39])
    orientation = sim.getQuaternionFromEuler([0, head_pitch, head_yaw])
    rotation = np.asarray(sim.getMatrixFromQuaternion(orientation)).reshape(3, 3)
    for offset, radii, color in [
        (pivot, [0.075, 0.073, 0.095], SKIN),
        ([0.006, -0.012, 0.432], [0.079, 0.077, 0.077], HAIR),
        ([-0.072, 0.035, 0.386], [0.018, 0.021, 0.020], SKIN),
        ([0.005, 0.063, 0.378], [0.015, 0.019, 0.024], SKIN),
        ([-0.052, 0.055, 0.405], [0.009, 0.008, 0.009], [0.14, 0.09, 0.07, 1]),
    ]:
        oval(sim, center + pivot + rotation @ (offset - pivot), radii, color)
