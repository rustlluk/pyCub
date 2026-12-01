"""Capture the native Studio Head panel in English and Czech."""
import os
from pathlib import Path
import sys
import tempfile

FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(FOLDER.parents[2]))


def capture():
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


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        for key in ("PYCUB_CACHE_DIR", "PYCUB_WORKSPACE_DIR", "XDG_DATA_HOME",
                    "XDG_CACHE_HOME", "XDG_CONFIG_HOME"):
            os.environ[key] = work
        capture()
