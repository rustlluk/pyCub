"""Record the four Exercise 4 worlds through Studio's embedded viewport."""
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


@dataclass
class Retreat:
    link: int
    start: np.ndarray
    direction: np.ndarray
    end_step: int
    travel: float = 0.0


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
        sim.visualizer.render()
        while not events.empty():
            event = events.get_nowait()
            if event["type"] == "frame":
                viewer.update_frame(event)
        app.processEvents()
        image = viewer._canvas.grabFramebuffer().convertToFormat(QImage.Format.Format_RGBA8888)
        if (image.width(), image.height()) != (WIDTH, HEIGHT):
            raise RuntimeError("The Studio viewport did not produce the requested frame size")
        pixels = image.constBits()
        for _ in range(repeats):
            encoder.stdin.write(pixels)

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


def encode(work, app, viewer):
    mp4 = work / "exercise-4.mp4"
    command = ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
               "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(VIDEO_FPS), "-i", "-",
               "-c:v", "libx264", "-threads", "2", "-crf", "21", "-pix_fmt", "yuv420p",
               "-movflags", "+faststart", str(mp4)]
    try:
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for scenario in range(4):
                print(f"Recording scenario {scenario + 1} of 4", flush=True)
                events = SimpleQueue()
                set_visualizer_factory(lambda client: EmbeddedVisualizerProxy(client, events))
                origin = ROOT / "exercises" / "exercise_4" / "configs" / f"exercise_4_{scenario}.yaml"
                config = work / "record.yaml"
                config.write_text(f"parent: {origin.as_posix()}\nskin:\n  num_cores: 1\ndebug: false\n")
                sim = pyCub(config=str(config))
                try:
                    manifest = events.get_nowait()
                    if manifest["type"] != "scene_init" or not manifest["meshes"]:
                        raise RuntimeError("Studio did not provide the scene for this scenario")
                    viewer.load_scene_manifest(manifest)
                    viewer._st.azimuth_deg = 160.0
                    viewer._st.elevation_deg = 7.0
                    viewer._st.distance = 1.25
                    viewer.set_overlay_status(f"{scenario + 1} / 4")
                    record_scenario(app, viewer, events, sim, encoder)
                finally:
                    sim.disconnect()
        if encoder.returncode:
            raise RuntimeError("FFmpeg did not finish recording the Studio viewport")
    finally:
        set_visualizer_factory(None)

    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", str(mp4), "-c:v", "libvpx-vp9", "-threads", "2",
                    "-b:v", "0", "-crf", "31", str(work / "exercise-4.webm")], check=True)
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-ss", "0.60", "-i", str(mp4), "-frames:v", "1",
                    "-q:v", "3", str(work / "exercise-4.jpg")], check=True)
    for filename in ("exercise-4.mp4", "exercise-4.webm", "exercise-4.jpg"):
        (work / filename).replace(HERE / "assets" / filename)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        app = QApplication([])
        viewer = EmbeddedGLViewer()
        viewer.set_show_axes(False)
        viewer.resize(WIDTH, HEIGHT)
        viewer.show()
        app.processEvents()
        encode(work, app, viewer)
