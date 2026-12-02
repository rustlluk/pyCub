"""Capture Studio controls, the Exercise 3 eye view, and the kids' simulator scene."""
import argparse
import os
from pathlib import Path
from queue import SimpleQueue
import sys
import tempfile

FOLDER = Path(__file__).resolve().parent
ROOT = FOLDER.parents[2]
sys.path.insert(0, str(ROOT))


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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["head", "eye", "challenge", "all"], nargs="?", default="all")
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
