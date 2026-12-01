"""Regenerate the Studio screenshots and the elbow tracking plots."""
import argparse
import os
from pathlib import Path
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
ASSETS = HERE / "assets"
sys.path.insert(0, str(ROOT))


def capture_buttons():
    os.environ["QT_SCALE_FACTOR"] = "3"
    os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--disable-gpu")
    from PySide6.QtWidgets import QApplication
    from studio.launcher import PyCubMainWindow

    app = QApplication([])
    window = PyCubMainWindow(initial_lang="en", initial_theme="light")
    kid = window.kid_native
    # Capture the native panels at lesson scale without starting a world.
    panels = {"right-arm": kid._cards[1], "step-speed": kid.step_spin.parentWidget()}
    for name, panel in panels.items():
        panel.setParent(None)
        panel.resize(460, panel.sizeHint().height())
        panel.show()
        for lang in ("en", "cs"):
            window.i18n.set_language(lang)
            kid.step_spin.setValue(5)
            kid.speed_btns[0][0].click()
            panel.adjustSize()
            panel.resize(460, panel.heightForWidth(460) if panel.hasHeightForWidth() else panel.sizeHint().height())
            app.processEvents()
            if not panel.grab().save(str(ASSETS / f"{name}-{lang}.png")):
                raise OSError(f"Unable to save {name}")
        panel.hide()
    capture_programming(window, app)
    window.close()


def capture_programming(window, app):
    from PySide6.QtCore import QEventLoop, QTimer, QUrl
    from PySide6.QtTest import QTest
    from PySide6.QtWebEngineWidgets import QWebEngineView

    def javascript(script):
        loop = QEventLoop()
        result = []
        view.page().runJavaScript(script, 0, lambda value: (result.append(value), loop.quit()))
        QTimer.singleShot(5000, loop.quit)
        loop.exec()
        if not result:
            raise RuntimeError("Blockly did not answer")
        return result[0]

    view = QWebEngineView()
    view.resize(520, 245)
    view.show()
    ready = QEventLoop()
    view.loadFinished.connect(ready.quit)
    view.load(QUrl.fromLocalFile(str(ROOT / "studio/assets/blockly/index.html")))
    QTimer.singleShot(10000, ready.quit)
    ready.exec()
    mode = window.kid_code
    editor_panel = mode.run_btn.parentWidget()
    editor_panel.setParent(None)
    editor_panel.resize(660, 430)
    editor_panel.show()
    # The template selector is normally elided to fit narrow windows.
    mode.template_combo.setMinimumWidth(255)
    transfer = window.kid_scratch.to_python_btn
    transfer.setParent(None)
    transfer.ensurePolished()
    transfer.show()
    for lang in ("en", "cs"):
        window.i18n.set_language(lang)
        mode._load_template(0)
        transfer.resize(transfer.sizeHint())
        app.processEvents()
        toolbar = mode.run_btn.geometry().united(mode.template_combo.geometry()).adjusted(-2, -2, 2, 2)
        if not editor_panel.grab(toolbar).save(str(ASSETS / f"kid-python-{lang}.png")):
            raise OSError("Could not capture the template selector")
        if not transfer.grab().save(str(ASSETS / f"scratch-python-{lang}.png")):
            raise OSError("Could not capture the Python export button")
        javascript(f"initWorkspace('{lang}', null); workspace.clear();")
        javascript("workspace.getToolbox().selectItemByPosition(0);")
        QTest.qWait(350)
        if not view.grab().save(str(ASSETS / f"scratch-{lang}.png")):
            raise OSError("Could not capture the block workspace")
    editor_panel.close()
    transfer.close()
    view.close()


def plot_tracking(work):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from icub_pybullet.pycub import pyCub

    scene = ROOT / "exercises" / "exercise_1" / "exercise_1.yaml"
    config = work / "control.yaml"
    config.write_text(f"parent: {scene.as_posix()}\ngui:\n  standard: false\n  web: false\n")
    traces = []
    joint = "r_elbow"
    threshold = 0.20
    for limit in (0.25, 1.0):
        client = pyCub(config=str(config))
        try:
            q0 = client.get_joint_state(joint)[0]
            client.move_position(joint, q0 + 0.25, wait=False, velocity=limit)
            dt = client.config.simulation_step
            values = [0.0]
            for _ in range(round(1.4 / dt)):
                client.update_simulation(None)
                values.append(client.get_joint_state(joint)[0] - q0)
            index = next(i for i, value in enumerate(values) if value >= threshold)
            before, after = values[index - 1:index + 1]
            fraction = (threshold - before) / (after - before)
            crossing_time = (index - 1 + fraction) * dt
            traces.append((limit, dt, values, crossing_time))
            print(f"{limit:g} rad/s reaches {threshold:.2f} rad at {crossing_time:.2f} s")
        finally:
            client.disconnect()
    for lang in ("en", "cs"):
        cs = lang == "cs"
        fig, ax = plt.subplots(figsize=(6.3, 4.0), layout="constrained")
        ax.axhline(0.25, linestyle="--", color="#425466", label="Cíl" if cs else "Target")
        ax.axhline(threshold, linestyle=":", color="#6e7c89", lw=1.5)
        for (limit, dt, values, crossing_time), color in zip(traces, ("#0065bd", "#aa5017")):
            label = f"{limit:g} rad/s"
            time_label = f"{crossing_time:.2f} s"
            if cs:
                label = label.replace(".", ",")
                time_label = time_label.replace(".", ",")
            ax.plot([i * dt for i in range(len(values))], values, lw=3, color=color, label=label)
            ax.vlines(crossing_time, 0, threshold, colors=color, linestyles=":", lw=1.7)
            ax.scatter(crossing_time, threshold, s=44, color=color, edgecolor="white", zorder=4)
            ax.annotate(time_label, (crossing_time, 0.025), xytext=(5, 0), textcoords="offset points",
                        color=color, va="center", fontweight="bold")
        ax.set(xlabel="Čas simulace (s)" if cs else "Simulation time (s)",
               ylabel="Změna úhlu v lokti (rad)" if cs else "Change in elbow angle (rad)",
               ylim=(-0.01, 0.28), xlim=(0, 1.4))
        if cs:
            from matplotlib.ticker import FuncFormatter
            formatter = FuncFormatter(lambda x, _: f"{x:g}".replace(".", ","))
            ax.xaxis.set_major_formatter(formatter)
            ax.yaxis.set_major_formatter(formatter)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=0.2)
        ax.legend(loc="lower right", frameon=False)
        fig.savefig(ASSETS / f"elbow-response-{lang}.png", dpi=175)
        plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["buttons", "plot", "all"], default="all", nargs="?")
    part = parser.parse_args().part
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        for key in ["PYCUB_CACHE_DIR", "PYCUB_WORKSPACE_DIR", "XDG_DATA_HOME",
                    "XDG_CONFIG_HOME", "XDG_CACHE_HOME", "MPLCONFIGDIR"]:
            os.environ[key] = str(work / key)
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        os.environ.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")
        if part in ("all", "plot"):
            plot_tracking(work)
        if part in ("all", "buttons"):
            capture_buttons()
