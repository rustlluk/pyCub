"""Record Exercise 4 or capture stills for the tactile skin slides."""
import argparse
from contextlib import contextmanager
import math
import importlib.util
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
import tempfile

import numpy as np
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))

from icub_pybullet.pycub import pyCub, set_visualizer_factory
from studio.sim_bridge import EmbeddedVisualizerProxy
from studio.widgets.viewport import EmbeddedGLViewer

WIDTH, HEIGHT = 960, 540
SAMPLE_FPS, VIDEO_FPS = 40, 25
SCENARIOS = 4
EXPECTED_CONTACTS = (
    {"l_lower_leg"}, {"r_forearm"}, {"l_lower_leg", "r_forearm"},
    {"l_lower_leg", "r_forearm", "l_forearm"},
)


@contextmanager
def load_scenario(work, viewer, scenario):
    events = SimpleQueue()
    origin = ROOT / "exercises" / "exercise_4" / "configs" / f"exercise_4_{scenario}.yaml"
    config = work / "record.yaml"
    config.write_text(f"parent: {origin.as_posix()}\nskin:\n  num_cores: 1\ndebug: false\n")
    set_visualizer_factory(lambda client: EmbeddedVisualizerProxy(client, events))
    try:
        sim = pyCub(config=str(config))
        try:
            manifest = events.get_nowait()
            if manifest["type"] != "scene_init" or not manifest["meshes"]:
                raise RuntimeError("Studio did not provide the scene for this scenario")
            viewer.load_scene_manifest(manifest)
            yield sim, events
        finally:
            sim.disconnect()
    finally:
        set_visualizer_factory(None)


def capture_frame(app, viewer, events, sim):
    sim.visualizer.render()
    while not events.empty():
        event = events.get_nowait()
        if event["type"] == "frame":
            viewer.update_frame(event)
    app.processEvents()
    image = viewer._canvas.grabFramebuffer().convertToFormat(QImage.Format.Format_RGBA8888)
    if (image.width(), image.height()) != (WIDTH, HEIGHT):
        raise RuntimeError("The Studio viewport did not produce the requested frame size")
    return image


def write_frames(encoder, image, repeats=1):
    pixels = image.constBits()
    for _ in range(repeats):
        encoder.stdin.write(pixels)


def record_scenario(app, viewer, events, sim, encoder, controller_class, scenario):
    """Record the supplied controller under the same two-second scenario as the tester."""
    controller = controller_class(sim)
    dt = sim.config.simulation_step
    stride = round(1 / (dt * SAMPLE_FPS))
    contacts = {}

    def capture(repeats=1):
        write_frames(encoder, capture_frame(app, viewer, events, sim), repeats)

    capture(repeats=9)
    for step in range(round(2.0 / dt)):
        for name, points in sim.activated_skin_points.items():
            if not points or name in contacts:
                continue
            normal = np.mean(sim.activated_skin_normals[name], axis=0)
            if np.linalg.norm(normal) < 1e-8:
                continue
            link = sim.precomputed_link_ids[name]
            position = np.asarray(sim.getLinkState(sim.robot, link, computeForwardKinematics=True)[4])
            contacts[name] = (link, position, -normal / np.linalg.norm(normal))
            print(f"  {step * dt:.2f} s · {name} activated", flush=True)
        status = controller.process()
        if status not in (None, 0):
            raise RuntimeError(f"Controller returned {status} in scenario")
        sim.update_simulation(None)
        if step % stride == 0:
            capture()

    for name, (link, start, direction) in contacts.items():
        position = np.asarray(sim.getLinkState(sim.robot, link, computeForwardKinematics=True)[4])
        travel = float((position - start) @ direction)
        print(f"  {name}: final displacement along initial retreat direction "
              f"{1000 * travel:.1f} mm", flush=True)
        if name in EXPECTED_CONTACTS[scenario] and travel <= 0:
            raise RuntimeError(f"{name} did not retreat along the initial contact normal")
    missing = EXPECTED_CONTACTS[scenario] - contacts.keys()
    if missing:
        raise RuntimeError(f"Expected skin contacts not detected: {sorted(missing)}")


def load_controller(path):
    spec = importlib.util.spec_from_file_location("exercise_4_recording_solution", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot load solution: {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.RRMC


def viewport_encoder(path):
    return subprocess.Popen([
        "ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
        "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(VIDEO_FPS), "-i", "-",
        "-c:v", "libx264", "-threads", "2", "-crf", "21", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(path),
    ], stdin=subprocess.PIPE)


def encode(work, app, viewer, controller_class):
    mp4 = work / "exercise-4.mp4"
    with viewport_encoder(mp4) as encoder:
        for scenario in range(SCENARIOS):
            print(f"Recording scenario {scenario + 1} of {SCENARIOS}", flush=True)
            with load_scenario(work, viewer, scenario) as (sim, events):
                viewer._st.azimuth_deg = 160.0
                viewer._st.elevation_deg = 7.0
                viewer._st.distance = 1.25
                viewer.set_overlay_status(f"{scenario + 1} / {SCENARIOS}")
                record_scenario(app, viewer, events, sim, encoder, controller_class, scenario)
    if encoder.returncode:
        raise RuntimeError("FFmpeg did not finish recording the Studio viewport")

    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", str(mp4), "-c:v", "libvpx-vp9", "-threads", "2",
                    "-b:v", "0", "-crf", "31", str(work / "exercise-4.webm")], check=True)
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-ss", "0.60", "-i", str(mp4), "-frames:v", "1",
                    "-q:v", "3", str(work / "exercise-4.jpg")], check=True)
    split_scenarios(work, mp4)
    for filename in ("exercise-4.mp4", "exercise-4.webm", "exercise-4.jpg"):
        (work / filename).replace(HERE / "assets" / filename)


def capture_skin_pair(work, app, viewer, scenario, part, minimum_taxels, offset, azimuth):
    """Capture before and during contact from the same view in a one-ball scenario."""
    before = work / f"skin-{part}-before.jpg"
    active = work / f"skin-{part}-active.jpg"
    with load_scenario(work, viewer, scenario) as (sim, events):
        ball = next(item[0] for item in sim.other_objects if "ball" in item[1])
        start = np.array(sim.getBasePositionAndOrientation(ball)[0])
        viewer.set_show_grid(False)
        viewer._st.target = start + offset
        viewer._st.azimuth_deg = azimuth
        viewer._st.elevation_deg = 24.0
        viewer._st.distance = 0.37

        sim.compute_skin()
        if sim.activated_skin_points[part]:
            raise RuntimeError(f"{part} was active before the ball dropped")
        if not capture_frame(app, viewer, events, sim).save(str(before)):
            raise RuntimeError(f"Could not save {before.name}")

        link = sim.precomputed_link_ids[part]
        for _ in range(round(0.6 / sim.config.simulation_step)):
            sim.update_simulation(None)
            count = len(sim.activated_skin_points[part])
            if count >= minimum_taxels and sim.getContactPoints(ball, sim.robot, linkIndexB=link):
                drop = start[2] - sim.getBasePositionAndOrientation(ball)[0][2]
                if drop <= 0 or not capture_frame(app, viewer, events, sim).save(str(active)):
                    raise RuntimeError(f"Could not capture {part} activation after the ball dropped")
                print(f"{part}: {count} active taxels after a {drop:.3f} m drop", flush=True)
                return before, active
        raise RuntimeError(f"No activation from the falling ball was captured on {part}")


def capture_grasp_still(work):
    """Render a high-resolution view of iCub reaching for the Exercise 5 ball."""
    from PIL import Image
    from pybullet import ER_TINY_RENDERER
    from icub_pybullet.utils import Pose

    origin = ROOT / "exercises" / "exercise_5" / "exercise_5.yaml"
    config = work / "grasp.yaml"
    config.write_text(f"parent: {origin.as_posix()}\ngui:\n  standard: false\n  web: false\n"
                      "eyes:\n  l_eye: false\ndebug: false\n")
    sim = pyCub(config=str(config))
    try:
        ball = next(item[0] for item in sim.other_objects if "ball" in item[1])
        center = np.array(sim.getBasePositionAndOrientation(ball)[0])
        link = sim.end_effector.link_id
        orientation = sim.getLinkState(sim.robot, link, computeForwardKinematics=True)[5]
        target = center + [0.02, 0.045, 0.095]
        sim.move_cartesian(Pose(target.tolist(), orientation), wait=False, velocity=2)
        for _ in range(round(1.5 / sim.config.simulation_step)):
            sim.update_simulation(None)
        hand = sim.getLinkState(sim.robot, link, computeForwardKinematics=True)[4]
        if np.linalg.norm(hand - target) > 0.04:
            raise RuntimeError("The hand did not reach the approach pose for the grasp still")

        width, height = 1200, 800
        view = sim.computeViewMatrix([-0.82, 0.46, 0.22], [-0.24, 0.12, -0.015], [0, 0, 1])
        projection = sim.computeProjectionMatrixFOV(40, width / height, 0.02, 4)
        rgba = sim.getCameraImage(width, height, view, projection, renderer=ER_TINY_RENDERER)[2]
        image = work / "grasp-approach.jpg"
        Image.frombytes("RGBA", (width, height), bytes(rgba)).convert("RGB").save(image, quality=94)
        image.replace(HERE / "assets" / image.name)
    finally:
        sim.disconnect()


def add_shelf_mug(sim, center):
    """Make an open mug with a thick rim and loop handle for the shelf scene."""
    from pybullet import GEOM_MESH

    vertices = []
    indices = []
    angles = np.linspace(0, math.tau, 48, endpoint=False)

    def add_surface(rings):
        start = len(vertices)
        vertices.extend(vertex for ring in rings for vertex in ring)
        size = len(rings[0])
        for row in range(len(rings) - 1):
            for col in range(size):
                a = start + row * size + col
                b = start + row * size + (col + 1) % size
                indices.extend([a, b, b + size, a, b + size, a + size])

    cup_profile = [(0.001, 0), (0.033, 0), (0.037, 0.083), (0.032, 0.083),
                   (0.028, 0.006), (0.001, 0.006)]
    add_surface([[(radius * math.cos(angle), radius * math.sin(angle), z)
                  for angle in angles] for radius, z in cup_profile])

    tube_angles = np.linspace(0, math.tau, 12, endpoint=False)
    handle = []
    for angle in [*angles, angles[0]]:
        handle.append([(-0.037 - (0.024 + 0.006 * math.cos(tube)) * math.cos(angle), 0.006 * math.sin(tube),
                        0.045 + (0.029 + 0.006 * math.cos(tube)) * math.sin(angle))
                       for tube in tube_angles])
    add_surface(handle)
    mug = sim.createVisualShape(GEOM_MESH, vertices=vertices, indices=indices, rgbaColor=[0.99, 0.46, 0.07, 1])
    sim.createMultiBody(baseVisualShapeIndex=mug, basePosition=center)


def capture_shelf_still(work):
    """Stage a reach, verify forearm contact and render it from the side."""
    from PIL import Image
    from pybullet import ER_TINY_RENDERER, GEOM_BOX, GEOM_SPHERE

    origin = ROOT / "exercises" / "exercise_4" / "configs" / "exercise_4_1.yaml"
    config = work / "shelf.yaml"
    config.write_text(f"""parent: {origin.as_posix()}
gui:
  standard: false
  web: false
urdfs:
  paths: [plane/plane.obj]
  positions: [[-5, -5, -0.7]]
  fixed: [true]
  color: [[0.86, 0.89, 0.93]]
skin:
  skin_parts: [right_forearm]
  num_cores: 1
debug: false
""", encoding="utf-8")
    sim = pyCub(config=str(config))
    try:
        pose = {"r_shoulder_pitch": -83, "r_shoulder_roll": 38, "r_shoulder_yaw": 77, "r_elbow": 46,
                "l_shoulder_pitch": -5, "l_shoulder_roll": 17, "l_elbow": 25, "l_hip_pitch": 0,
                "neck_yaw": -15, "neck_pitch": -17}
        for joint in sim.joints:
            if joint.name in pose:
                sim.resetJointState(sim.robot, joint.robot_joint_id, math.radians(pose[joint.name]))

        def box(center, half_extents, color, collision=-1):
            visual = sim.createVisualShape(GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
            return sim.createMultiBody(baseCollisionShapeIndex=collision, baseVisualShapeIndex=visual,
                                       basePosition=center)

        shelf_top = 0.138
        shelf_extents = [0.18, 0.14, 0.018]
        shelf_center = [-0.425, 0.06, shelf_top - shelf_extents[2]]
        collision = sim.createCollisionShape(GEOM_BOX, halfExtents=shelf_extents)
        shelf = box(shelf_center, shelf_extents, [0.47, 0.32, 0.22, 1], collision)
        box([-0.58, 0.06, -0.309], [0.016, 0.14, 0.411], [0.34, 0.24, 0.19, 1])
        add_shelf_mug(sim, [-0.47, 0.09, shelf_top])

        # Include the static shelf in pyCub's list of objects tested by the skin.
        sim.other_objects.append((shelf, "shelf"))
        sim.performCollisionDetection()
        sim.compute_skin()
        part = "r_forearm"
        forearm = sim.precomputed_link_ids[part]
        points = sim.activated_skin_points[part]
        normals = sim.activated_skin_normals[part]
        contact_links = {contact[3] for contact in sim.getContactPoints(sim.robot, shelf) if contact[8] <= 0}
        if contact_links != {forearm} or not points:
            raise RuntimeError("The shelf should touch only the right forearm and trigger its skin")
        print(f"Shelf touched the right forearm and activated {len(points)} sensors", flush=True)

        sensor = sim.createVisualShape(GEOM_SPHERE, radius=0.0032, rgbaColor=[1, 0.10, 0.07, 1])
        for point, normal in zip(points, normals):
            sim.createMultiBody(baseVisualShapeIndex=sensor, basePosition=point + 0.002 * normal)

        width, height = 1280, 840
        view = sim.computeViewMatrix([-0.53, 0.97, 0.34], [-0.24, 0.10, 0.22], [0, 0, 1])
        projection = sim.computeProjectionMatrixFOV(31, width / height, 0.02, 4)
        pixels = sim.getCameraImage(width, height, view, projection, renderer=ER_TINY_RENDERER)[2]
        image = work / "shelf-contact.jpg"
        Image.frombytes("RGBA", (width, height), bytes(pixels)).convert("RGB").save(image, quality=94)
        image.replace(HERE / "assets" / image.name)
    finally:
        sim.disconnect()


def split_scenarios(work, source):
    """Export each equal-length run and a poster of its starting pose."""
    frames = int(subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=nb_frames",
        "-of", "default=noprint_wrappers=1:nokey=1", str(source),
    ]))
    length, remainder = divmod(frames, SCENARIOS)
    if not length or remainder:
        raise ValueError(f"Expected {SCENARIOS} equal-length runs, got {frames} frames")

    for index in range(SCENARIOS):
        name = f"drop-{index + 1}"
        start = f"{index * length / VIDEO_FPS:.6f}"
        trim = ["ffmpeg", "-y", "-v", "error", "-ss", start, "-i", str(source)]
        subprocess.run([*trim, "-frames:v", str(length), "-c:v", "libx264", "-threads", "2",
                        "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                        str(work / f"{name}.mp4")], check=True)
        subprocess.run([*trim, "-frames:v", str(length), "-c:v", "libvpx-vp9", "-threads", "2",
                        "-b:v", "0", "-crf", "31", str(work / f"{name}.webm")], check=True)
        subprocess.run([*trim, "-frames:v", "1", "-q:v", "3", str(work / f"{name}.jpg")], check=True)

    for index in range(1, SCENARIOS + 1):
        for extension in ("mp4", "webm", "jpg"):
            filename = f"drop-{index}.{extension}"
            (work / filename).replace(HERE / "assets" / filename)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--split", action="store_true", help="Use the existing exercise-4.mp4")
    mode.add_argument("--skin-activation", action="store_true", help="Capture before-and-after skin stills")
    mode.add_argument("--grasp-still", action="store_true", help="Render the Exercise 5 approach still")
    mode.add_argument("--shelf-still", action="store_true", help="Render the shelf contact example")
    parser.add_argument("--solution", type=Path, help="Python file containing the RRMC controller to record")
    args = parser.parse_args()
    if not (args.split or args.skin_activation or args.grasp_still or args.shelf_still) and not args.solution:
        parser.error("--solution is required when recording videos")
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        if args.split:
            split_scenarios(work, HERE / "assets" / "exercise-4.mp4")
        elif args.grasp_still:
            capture_grasp_still(work)
        elif args.shelf_still:
            capture_shelf_still(work)
        else:
            app = QApplication([])
            viewer = EmbeddedGLViewer()
            viewer.set_show_axes(False)
            viewer.resize(WIDTH, HEIGHT)
            viewer.show()
            app.processEvents()
            if args.skin_activation:
                arm = capture_skin_pair(work, app, viewer, 1, "r_forearm", 12, [-0.02, 0, -0.065], 130)
                leg = capture_skin_pair(work, app, viewer, 0, "l_lower_leg", 10, [-0.025, 0, -0.095], 225)
                for path in (*arm, *leg):
                    path.replace(HERE / "assets" / path.name)
            else:
                encode(work, app, viewer, load_controller(args.solution))
