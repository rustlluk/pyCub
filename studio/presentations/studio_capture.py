"""Record an exercise world with Studio's embedded OpenGL viewport."""
from contextlib import contextmanager
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
import tempfile

from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from icub_pybullet.pycub import pyCub, set_visualizer_factory
from studio.sim_bridge import EmbeddedVisualizerProxy
from studio.widgets.viewport import EmbeddedGLViewer

WIDTH, HEIGHT, FPS = 960, 540, 30


class StudioCapture:
    def __init__(self, app, sim, viewer, events, encoder):
        self.app = app
        self.sim = sim
        self.viewer = viewer
        self.events = events
        self.encoder = encoder
        self.stride = round(1 / (sim.config.simulation_step * FPS))
        # Request viewport updates at the capture cadence.
        sim.last_render = float("inf")

    def frame(self):
        self.sim.visualizer.render()
        while not self.events.empty():
            event = self.events.get_nowait()
            if event["type"] == "frame":
                self.viewer.update_frame(event)
        self.app.processEvents()
        frame = self.viewer._canvas.grabFramebuffer()
        if frame.isNull():
            raise RuntimeError("The Studio OpenGL viewport did not return a frame")
        frame = frame.scaled(WIDTH, HEIGHT).convertToFormat(QImage.Format.Format_RGBA8888)
        self.encoder.stdin.write(frame.constBits())


@contextmanager
def studio_recording(number, destination, center, azimuth, elevation, distance, poster_time):
    """Yield the simulation and capture helper, then publish the encoded lesson assets."""
    with tempfile.TemporaryDirectory(dir=destination) as folder:
        work = Path(folder)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        app = QApplication([])
        viewer = EmbeddedGLViewer()
        viewer.set_show_axes(False)
        viewer.resize(WIDTH, HEIGHT)
        viewer.show()
        app.processEvents()
        events = SimpleQueue()
        set_visualizer_factory(lambda sim: EmbeddedVisualizerProxy(sim, events))
        origin = ROOT / "exercises" / f"exercise_{number}" / f"exercise_{number}.yaml"
        config = work / "record.yaml"
        config.write_text(f"parent: {origin.as_posix()}\ndebug: false\n")
        base = f"exercise-{number}"
        mp4 = work / f"{base}.mp4"
        command = ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
                   "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "-",
                   "-c:v", "libx264", "-threads", "2", "-crf", "21", "-pix_fmt", "yuv420p",
                   "-movflags", "+faststart", str(mp4)]
        try:
            sim = pyCub(config=str(config))
            try:
                manifest = events.get_nowait()
                if manifest["type"] != "scene_init" or not manifest["meshes"]:
                    raise RuntimeError("Studio did not provide the exercise scene")
                viewer.load_scene_manifest(manifest)
                viewer._st.target = center
                viewer._st.azimuth_deg = azimuth
                viewer._st.elevation_deg = elevation
                viewer._st.distance = distance
                with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
                    yield StudioCapture(app, sim, viewer, events, encoder)
                if encoder.returncode:
                    raise RuntimeError("FFmpeg did not finish recording the Studio viewport")
            finally:
                sim.disconnect()
        finally:
            set_visualizer_factory(None)
        subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", str(mp4), "-c:v", "libvpx-vp9", "-threads", "2",
                        "-b:v", "0", "-crf", "31", str(work / f"{base}.webm")], check=True)
        subprocess.run(["ffmpeg", "-y", "-v", "error", "-ss", str(poster_time), "-i", str(mp4),
                        "-frames:v", "1", "-q:v", "3", str(work / f"{base}.jpg")], check=True)
        for suffix in ("mp4", "webm", "jpg"):
            asset = work / f"{base}.{suffix}"
            asset.replace(destination / asset.name)
