"""Regenerate the slide images from the repository with pyCub and Studio installed.

Run from any directory with 'python path/to/01-push-the-ball/capture.py'.
Use the optional 'scene' or 'studio' argument to regenerate just one set.
"""
import argparse
import os
from pathlib import Path
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
ASSETS = HERE / "assets"


def capture_scene(work):
    import pybullet as bullet
    from PIL import Image
    from icub_pybullet.pycub import pyCub

    exercise = ROOT / "exercises" / "exercise_1" / "exercise_1.yaml"
    config = work / "scene.yaml"
    config.write_text(
        f"parent: {exercise.as_posix()}\ngui:\n  standard: false\n  web: false\n"
        "vhacd:\n  use_vhacd: false\n", encoding="utf-8"
    )
    sim = pyCub(config=str(config))
    try:
        sim.update_simulation()
        for name, eye, target in [
            ("robot", [-1.10, -0.67, 0.41], [-0.10, 0, 0.09]),
            ("table", [-0.68, 0.78, 0.42], [-0.17, 0, -0.02]),
        ]:
            width, height = 1040, 840
            view = sim.computeViewMatrix(eye, target, [0, 0, 1])
            proj = sim.computeProjectionMatrixFOV(43, width / height, 0.02, 4)
            pixels = sim.getCameraImage(width, height, view, proj,
                                        renderer=bullet.ER_TINY_RENDERER)[2]
            Image.frombytes("RGBA", (width, height), bytes(pixels)).convert("RGB").save(ASSETS / f"{name}.png")
    finally:
        sim.disconnect()


def capture_studio():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")
    from PySide6.QtWidgets import QApplication
    from studio.launcher import PyCubMainWindow

    app = QApplication([])
    window = PyCubMainWindow(initial_lang="en", initial_theme="light")
    window.resize(1420, 860)
    window.show()
    for lang, name in [("en", "studio"), ("cs", "studio-cs")]:
        window.i18n.set_language(lang)
        app.processEvents()
        if not window.grab().save(str(ASSETS / f"{name}.png")):
            raise OSError("Could not save Studio screenshot")
    window.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["scene", "studio", "all"], nargs="?", default="all")
    part = parser.parse_args().part
    ASSETS.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        for key in ["PYCUB_CACHE_DIR", "PYCUB_WORKSPACE_DIR", "XDG_CACHE_HOME",
                    "XDG_DATA_HOME", "XDG_CONFIG_HOME", "MPLCONFIGDIR"]:
            os.environ[key] = str(work / key)
        if part in ("scene", "all"):
            capture_scene(work)
        if part in ("studio", "all"):
            capture_studio()
