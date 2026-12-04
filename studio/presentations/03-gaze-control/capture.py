"""Capture Studio controls and simulator stills for the gaze lesson."""
import argparse
import os
from pathlib import Path
from queue import SimpleQueue
import sys
import tempfile

FOLDER = Path(__file__).resolve().parent
ROOT = FOLDER.parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(FOLDER.parent))


def capture_head():
    os.environ["QT_SCALE_FACTOR"] = "3"
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import QApplication
    from studio.i18n import I18nManager
    from studio.kid_ui.kid_ui import SECTIONS
    from studio.modes.kid_native import KidNativeMode
    from studio.sim_bridge import SimProcessSupervisor
    from studio.theme import apply_studio_theme

    app = QApplication([])
    apply_studio_theme(app, "light")
    i18n = I18nManager("en")
    supervisor = SimProcessSupervisor()
    mode = KidNativeMode(supervisor, i18n)
    head_index = next(i for i, section in enumerate(SECTIONS) if section["title"][1] == "Head")
    panel = mode._cards[head_index]
    panel.setParent(None)
    panel.show()
    for lang in ("en", "cs"):
        i18n.set_language(lang)
        panel.adjustSize()
        panel.resize(460, panel.sizeHint().height())
        app.processEvents()
        if not panel.grab().save(str(FOLDER / "assets" / f"head-{lang}.png")):
            raise OSError(f"Could not save Head panel for {lang}")
    panel.close()
    mode.close()
    panel.deleteLater()
    mode.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def capture_eye(work):
    from PIL import Image
    from icub_pybullet.pycub import pyCub, set_visualizer_factory
    from studio.sim_bridge import EmbeddedVisualizerProxy

    origin = ROOT / "exercises" / "exercise_3" / "exercise_3.yaml"
    config = Path(work) / "eye.yaml"
    config.write_text(
        f"parent: {origin.as_posix()}\ndebug: false\neyes:\n  l_eye: true\n",
        encoding="utf-8",
    )
    events = SimpleQueue()
    set_visualizer_factory(lambda sim: EmbeddedVisualizerProxy(sim, events))
    sim = pyCub(config=str(config))
    try:
        sim.move_position("neck_pitch", -0.5, wait=True)
        ew = sim.visualizer.eye_windows["l_eye"]
        ew.WIDTH = 1280
        ew.HEIGHT = 960
        sim.visualizer._refresh_eye_poses()
        ew.capture()
        Image.fromarray(ew.last_image).save(FOLDER / "assets" / "eye-view.png")
    finally:
        sim.disconnect()
        set_visualizer_factory(None)


def capture_challenge(work):
    import numpy as np
    import pybullet as bullet
    from PIL import Image
    from icub_pybullet.kid_api import KidRobot
    from icub_pybullet.pycub import pyCub

    origin = ROOT / "icub_pybullet" / "configs" / "with_ball.yaml"
    config = Path(work) / "challenge.yaml"
    config.write_text(
        f"parent: {origin.as_posix()}\ngui:\n  standard: false\ndebug: false\n"
        "vhacd:\n  use_vhacd: false\n",
        encoding="utf-8",
    )
    sim = pyCub(config=str(config))
    try:
        robot = KidRobot(sim, step_fn=sim.update_simulation)
        np.random.seed(2)
        if not robot.randomize_ball():
            raise RuntimeError("Could not place the ball for the simulator challenge")
        for _ in range(2):
            robot.turn_head(robot.ball_gaze_error())
            robot.jog_joint("neck_pitch", robot.ball_gaze_pitch_error())

        width, height = 1200, 900
        view = sim.computeViewMatrix([-1.17, -0.98, 0.65], [-0.36, -0.04, 0.12], [0, 0, 1])
        projection = sim.computeProjectionMatrixFOV(40, width / height, 0.02, 4)
        pixels = sim.getCameraImage(width, height, view, projection, renderer=bullet.ER_TINY_RENDERER)[2]
        Image.frombytes("RGBA", (width, height), bytes(pixels)).convert("RGB").save(
            FOLDER / "assets" / "simulator-challenge.png",
        )
    finally:
        sim.disconnect()


def capture_shared_attention(work):
    """Stage a person and iCub looking at the same ball on a table."""
    import math

    import numpy as np
    import pybullet as bullet
    from PIL import Image
    from icub_pybullet.kid_api import KidRobot
    from icub_pybullet.pycub import pyCub
    from simulator_people import SKIN, SWEATER, add_person_upper_body, oval, rounded_segment

    origin = ROOT / "icub_pybullet" / "configs" / "with_ball.yaml"
    config = Path(work) / "shared-attention.yaml"
    config.write_text(f"""parent: {origin.as_posix()}
gui:
  standard: false
  web: false
vhacd:
  use_vhacd: false
initial_joint_angles: {{"r_shoulder_pitch": -10, "r_shoulder_roll": 16, "r_elbow": 35,
                        "l_shoulder_pitch": -10, "l_shoulder_roll": 16, "l_elbow": 35}}
urdfs:
  paths: [plane/plane.obj, ball/ball.obj, table/table.obj]
  positions: [[-5, -5, -0.65], [-0.48, -0.035, 0.036], [-0.71, -0.38, -0.09]]
  fixed: [true, false, true]
  color: [[0.81, 0.86, 0.90], [0.95, 0.055, 0.045], [0.64, 0.46, 0.30]]
debug: false
""", encoding="utf-8")
    sim = pyCub(config=str(config))
    try:
        robot = KidRobot(sim, step_fn=sim.update_simulation)
        for _ in range(3):
            robot.turn_head(robot.ball_gaze_error())
            robot.jog_joint("neck_pitch", robot.ball_gaze_pitch_error())
        yaw_error, pitch_error = robot.ball_gaze_error(), robot.ball_gaze_pitch_error()
        if max(abs(yaw_error), abs(pitch_error)) > 2:
            raise RuntimeError(f"iCub missed the ball by {yaw_error}° in yaw and {pitch_error}° in pitch")
        print(f"iCub's gaze is within 2° of the ball ({yaw_error}° yaw, {pitch_error}° pitch)", flush=True)

        person = np.array([-0.87, 0.06, -0.023])
        add_person_upper_body(sim, person, head_yaw=math.radians(-157), head_pitch=math.radians(-47))
        rounded_segment(sim, person + [0.01, -0.11, 0.18], [-0.84, -0.13, 0.04], 0.038, SWEATER)
        rounded_segment(sim, [-0.84, -0.13, 0.04], [-0.765, -0.16, 0.04], 0.030, SWEATER)
        rounded_segment(sim, [-0.765, -0.16, 0.04], [-0.705, -0.17, 0.029], 0.020, SKIN)
        oval(sim, [-0.688, -0.175, 0.026], [0.034, 0.024, 0.016], SKIN)

        width, height = 1320, 800
        view = sim.computeViewMatrix([-0.61, -1.38, 0.54], [-0.44, 0, 0.23], [0, 0, 1])
        projection = sim.computeProjectionMatrixFOV(30.5, width / height, 0.02, 4)
        pixels = sim.getCameraImage(width, height, view, projection, renderer=bullet.ER_TINY_RENDERER,
                                    shadow=1, lightDirection=[0.35, -0.65, 1], lightAmbientCoeff=0.56,
                                    lightDiffuseCoeff=0.53)[2]
        Image.frombytes("RGBA", (width, height), bytes(pixels)).convert("RGB").save(
            FOLDER / "assets" / "shared-attention.webp", quality=94,
        )
    finally:
        sim.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["head", "eye", "challenge", "shared-attention", "all"],
                        nargs="?", default="all")
    part = parser.parse_args().part
    with tempfile.TemporaryDirectory() as work:
        for key in ("PYCUB_CACHE_DIR", "PYCUB_WORKSPACE_DIR", "XDG_DATA_HOME",
                    "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        if part in ("head", "all"):
            capture_head()
        if part in ("eye", "all"):
            capture_eye(work)
        if part in ("challenge", "all"):
            capture_challenge(work)
        if part in ("shared-attention", "all"):
            capture_shared_attention(work)
