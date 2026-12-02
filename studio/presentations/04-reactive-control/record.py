"""Record Exercise 4 or capture stills for the tactile skin slides."""
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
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


@dataclass
class Retreat:
    link: int
    start: np.ndarray
    direction: np.ndarray
    end_step: int
    travel: float = 0.0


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


def record_scenario(app, viewer, events, sim, encoder):
    """Use a short sensor-triggered retreat to make each response visible."""
    joint_ids = [joint.robot_joint_id for joint in sim.joints]
    joint_names = [joint.name for joint in sim.joints]
    balls = [item[0] for item in sim.other_objects if "ball" in item[1]]
    radii = {}
    for ball in balls:
        lower, upper = sim.getAABB(ball)
        radii[ball] = (upper[0] - lower[0]) / 2
    responses = {}
    previous_rates = set()
    zeros = [0.0] * len(joint_ids)
    dt = sim.config.simulation_step
    stride = round(1 / (dt * SAMPLE_FPS))

    def capture(repeats=1):
        write_frames(encoder, capture_frame(app, viewer, events, sim), repeats)

    # Let the viewer see where the balls start before advancing physics.
    capture(repeats=9)
    for step in range(round(1.6 / dt)):
        sim.update_simulation(None)
        points = {name: np.asarray(cloud) for name, cloud in sim.activated_skin_points.items() if len(cloud)}
        for ball in balls:
            if ball in responses or not points:
                continue
            center = np.asarray(sim.getBasePositionAndOrientation(ball)[0])
            distances = {name: np.linalg.norm(cloud - center, axis=1) for name, cloud in points.items()}
            name = min(distances, key=lambda part: distances[part].min())
            nearby = distances[name] < radii[ball] + sim.config.skin.radius + 0.005
            if not nearby.any():
                continue
            link = sim.precomputed_link_ids[name]
            normal = np.asarray(sim.activated_skin_normals[name])[nearby].mean(axis=0)
            normal_length = np.linalg.norm(normal)
            if normal_length < 1e-6:
                continue
            start = np.asarray(sim.getLinkState(sim.robot, link, computeForwardKinematics=True)[4])
            responses[ball] = Retreat(link, start, -normal / normal_length, step + round(0.30 / dt))
            print(f"  {step * dt:.2f} s · {name} sensed a ball", flush=True)

        active = [retreat for retreat in responses.values() if step <= retreat.end_step]
        rates = {}
        if active:
            q = [state[0] for state in sim.getJointStates(sim.robot, joint_ids)]
            jacobian = []
            velocity = []
            for retreat in active:
                position = np.asarray(sim.getLinkState(sim.robot, retreat.link, computeForwardKinematics=True)[4])
                retreat.travel = max(retreat.travel, float((position - retreat.start) @ retreat.direction))
                linear, _ = sim.calculateJacobian(sim.robot, retreat.link, [0, 0, 0], q, zeros, zeros)
                jacobian.extend(linear)
                velocity.extend(0.55 * retreat.direction)
            jacobian = np.asarray(jacobian)
            damped = jacobian @ jacobian.T + 0.04**2 * np.eye(len(velocity))
            solved = jacobian.T @ np.linalg.solve(damped, velocity)
            rates = {name: float(np.clip(rate, -2.4, 2.4)) for name, rate in zip(joint_names, solved) if abs(rate) > 0.02}
        if rates:
            sim.move_velocity(list(rates), list(rates.values()))
        sim.stop_robot(list(previous_rates - rates.keys()))
        previous_rates = set(rates)
        if step % stride == 0:
            capture()

    travel = [round(retreat.travel * 1000, 1) for retreat in responses.values()]
    print(f"  {len(responses)}/{len(balls)} balls sensed · retreat in mm: {travel}", flush=True)
    if len(responses) != len(balls) or not travel or min(travel) < 4:
        raise RuntimeError("A ball or a visible retreat is missing from this recording")


def viewport_encoder(path):
    return subprocess.Popen([
        "ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
        "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(VIDEO_FPS), "-i", "-",
        "-c:v", "libx264", "-threads", "2", "-crf", "21", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(path),
    ], stdin=subprocess.PIPE)


def encode(work, app, viewer):
    mp4 = work / "exercise-4.mp4"
    with viewport_encoder(mp4) as encoder:
        for scenario in range(SCENARIOS):
            print(f"Recording scenario {scenario + 1} of {SCENARIOS}", flush=True)
            with load_scenario(work, viewer, scenario) as (sim, events):
                viewer._st.azimuth_deg = 160.0
                viewer._st.elevation_deg = 7.0
                viewer._st.distance = 1.25
                viewer.set_overlay_status(f"{scenario + 1} / {SCENARIOS}")
                record_scenario(app, viewer, events, sim, encoder)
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
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        if args.split:
            split_scenarios(work, HERE / "assets" / "exercise-4.mp4")
        elif args.grasp_still:
            capture_grasp_still(work)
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
                encode(work, app, viewer)
