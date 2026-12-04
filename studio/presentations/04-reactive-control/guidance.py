"""Render two staged simulator stills of a person and iCub hanging a poster."""
import math
import os
from pathlib import Path
import sys
import tempfile

import numpy as np
from PIL import Image
import pybullet as bullet

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE.parent))

from icub_pybullet.pycub import pyCub
from simulator_people import SKIN, SWEATER, add_person_upper_body, oval, rounded_segment


def box(sim, center, half_extents, color, *, solid=False):
    visual = sim.createVisualShape(bullet.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
    collision = sim.createCollisionShape(bullet.GEOM_BOX, halfExtents=half_extents) if solid else -1
    return sim.createMultiBody(baseVisualShapeIndex=visual, baseCollisionShapeIndex=collision, basePosition=center)


def add_person(sim, touch, holding):
    """Pose a simple human avatar with its fingertips at the given point."""
    center = np.array([0.11, -0.60, 0] if holding else [-0.26, -0.44, 0])
    add_person_upper_body(sim, center)

    shoulder = center + [0.02, 0.11, 0.18]
    elbow = np.array([-0.14, -0.25, 0.22] if holding else [-0.16, -0.16, 0.15])
    fingertips = np.asarray(touch)
    wrist = fingertips + ([0.075, -0.055, -0.006] if holding else [0.040, -0.08, 0.07])
    cuff = elbow + 0.49 * (wrist - elbow)
    rounded_segment(sim, shoulder, elbow, 0.043, SWEATER)
    rounded_segment(sim, elbow, cuff, 0.034, SWEATER)
    rounded_segment(sim, cuff, wrist, 0.021, SKIN)
    palm = wrist + 0.43 * (fingertips - wrist)
    rounded_segment(sim, wrist, palm, 0.020, SKIN)
    fingers = []
    for offset in (-0.021, -0.008, 0.006, 0.019):
        spread = np.array([0, 0, offset] if holding else [offset, 0, 0])
        fingers.append(rounded_segment(sim, palm + spread, fingertips + spread, 0.0075, SKIN, solid=True))
    rounded_segment(sim, wrist, palm + [0.024, -0.005, -0.023], 0.010, SKIN)
    return fingers


def add_poster(sim, x, center_y, center_z, holding):
    """Build the paper, its two-color print, and a visible tape tab."""
    paper = box(sim, [x, center_y, center_z], [0.0015, 0.199, 0.147], [0.99, 0.96, 0.85, 1], solid=True)
    ink_x = x + 0.0017
    box(sim, [ink_x, center_y, center_z], [0.00015, 0.181, 0.129], [0.51, 0.77, 0.78, 1])
    oval(sim, [ink_x + 0.001, center_y + 0.072, center_z + 0.054], [0.001, 0.034, 0.034],
         [1.0, 0.58, 0.12, 1])
    for points, color in [
        ([(-0.177, -0.119), (-0.060, 0.030), (0.12, -0.119)], [0.12, 0.38, 0.40, 1]),
        ([(-0.015, -0.119), (0.102, 0.006), (0.177, -0.102), (0.177, -0.119)], [0.23, 0.58, 0.46, 1]),
    ]:
        vertices = [[ink_x + 0.0006, center_y + y, center_z + z] for y, z in points]
        indices = [index for end in range(2, len(points)) for index in (0, end, end - 1)]
        visual = sim.createVisualShape(bullet.GEOM_MESH, vertices=vertices, indices=indices, rgbaColor=color)
        sim.createMultiBody(baseVisualShapeIndex=visual)
    if holding:
        box(sim, [ink_x + 0.001, center_y - 0.135, center_z + 0.141], [0.0006, 0.028, 0.016],
            [0.98, 0.81, 0.47, 1])
    return paper


def render_still(work, name, holding):
    origin = ROOT / "exercises" / "exercise_4" / "configs" / "exercise_4_1.yaml"
    config = work / "guidance.yaml"
    config.write_text(f"""parent: {origin.as_posix()}
gui:
  standard: false
  web: false
urdfs:
  paths: [plane/plane.obj]
  positions: [[-5, -5, -0.7]]
  fixed: [true]
  color: [[0.86, 0.88, 0.93]]
skin:
  skin_parts: [right_forearm]
  num_cores: 1
debug: false
""", encoding="utf-8")
    sim = pyCub(config=str(config))
    try:
        pose = {"r_shoulder_pitch": -88 if holding else -70, "r_shoulder_roll": 28, "r_shoulder_yaw": 77,
                "r_elbow": 39 if holding else 62, "r_wrist_pitch": -43, "r_wrist_prosup": -47,
                "l_shoulder_pitch": -6, "l_shoulder_roll": 12, "l_elbow": 22, "l_hip_pitch": 0,
                "neck_yaw": -10, "neck_pitch": -9}
        for joint in sim.joints:
            if joint.name in pose:
                sim.resetJointState(sim.robot, joint.robot_joint_id, math.radians(pose[joint.name]))
        if not holding:
            # Start farther from the wall so the two stills show a clear change in position.
            position, rotation = sim.getBasePositionAndOrientation(sim.robot)
            sim.resetBasePositionAndOrientation(sim.robot, np.asarray(position) + [0.063, 0, 0], rotation)

        wall_x, center_y, center_z = -0.382, 0.065, 0.23
        if holding:
            touch = [wall_x + 0.013, center_y - 0.135, center_z + 0.141]
        else:
            forearm = sim.precomputed_link_ids["r_forearm"]
            lower, upper = sim.getAABB(sim.robot, forearm)
            touch = [(lower[0] + upper[0]) / 2, (lower[1] + upper[1]) / 2, upper[2] - 0.027]
        box(sim, [wall_x - 0.06, 0, 0.6], [0.06, 2.0, 1.3], [0.83, 0.88, 0.91, 1])
        paper = add_poster(sim, wall_x + 0.0015, center_y, center_z, holding)
        fingers = add_person(sim, touch, holding)
        sim.performCollisionDetection()
        if holding:
            palm = sim.precomputed_link_ids["r_hand"]
            contacts = sim.getClosestPoints(sim.robot, paper, 0.003, linkIndexA=palm)
            if not any(contact[8] <= 0 for contact in contacts):
                raise RuntimeError("iCub's right hand did not touch the poster")
            print("iCub's right hand is against the poster", flush=True)
        else:
            sim.other_objects.extend((finger, "fingertip") for finger in fingers)
            sim.compute_skin()
            points = sim.activated_skin_points["r_forearm"]
            normals = sim.activated_skin_normals["r_forearm"]
            if not points or sim.getClosestPoints(sim.robot, paper, 0.015):
                raise RuntimeError("The guide should trigger the forearm sensors before iCub reaches the poster")
            print(f"The guide activated {len(points)} forearm sensors", flush=True)
            sensor = sim.createVisualShape(bullet.GEOM_SPHERE, radius=0.0035, rgbaColor=[1, 0.11, 0.07, 1])
            for point, normal in zip(points, normals):
                sim.createMultiBody(baseVisualShapeIndex=sensor, basePosition=point + 0.002 * normal)

        width, height = 1440, 680
        eye = [0.32, 0.93, 0.38] if holding else [-0.28, 0.89, 0.36]
        view = sim.computeViewMatrix(eye, [-0.18, -0.18, 0.22], [0, 0, 1])
        projection = sim.computeProjectionMatrixFOV(28, width / height, 0.02, 4)
        rgba = sim.getCameraImage(width, height, view, projection, renderer=bullet.ER_TINY_RENDERER,
                                  lightDirection=[0.6, 0.1, 1], lightAmbientCoeff=0.55,
                                  lightDiffuseCoeff=0.55)[2]
        image = work / name
        Image.frombytes("RGBA", (width, height), bytes(rgba)).convert("RGB").save(image, quality=94)
        image.replace(HERE / "assets" / name)
    finally:
        sim.disconnect()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        render_still(work, "touch-guidance.jpg", holding=False)
        render_still(work, "holding-poster.jpg", holding=True)
