"""Record the public Cartesian push example in the Exercise 1 world.

Requires pyCub, Pillow and FFmpeg. Run with the project's Python interpreter.
"""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from PIL import Image
import pybullet as bullet

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
from icub_pybullet.pycub import pyCub
from icub_pybullet.examples.push_the_ball_cartesian import push_the_ball

SAMPLE_FPS = 60
PLAYBACK_FPS = 30
WIDTH, HEIGHT = 960, 640


class RecordedWorld(pyCub):
    """Sample actual physics states independently of encoding speed."""

    def capture(self):
        angles = [state[0] for state in self.getJointStates(self.robot, self.joint_ids)]
        ball_pose = self.getBasePositionAndOrientation(self.ball)
        self.frames.append((angles, ball_pose))

    def update_simulation(self, sleep_duration=None):
        super().update_simulation(None)
        if self.getContactPoints(self.robot, self.ball):
            self.hit = True
        if self.steps_done % self.stride == 0:
            self.capture()
        if self.steps_done * self.config.simulation_step > 20:
            raise RuntimeError("Push did not finish within 20 simulated seconds")

    def run_demo(self):
        self.ball = self.other_objects[1][0]
        self.joint_ids = [joint.robot_joint_id for joint in self.joints]
        self.frames = []
        self.hit = False
        self.stride = round(1 / (SAMPLE_FPS * self.config.simulation_step))
        self.capture()
        start = self.frames[0][1][0]
        push_the_ball(self)
        for _ in range(round(2 / self.config.simulation_step)):
            self.update_simulation()
        self.capture()
        end = self.frames[-1][1][0]
        if not self.hit or math.dist(start[:2], end[:2]) < 0.05:
            raise RuntimeError(f"No verified push: contact={self.hit}, start={start}, end={end}")
        print(f"Verified contact. Ball moved from {start} to {end}. Frames: {len(self.frames)}", flush=True)

    def render(self, work):
        projection = self.computeProjectionMatrixFOV(46, WIDTH / HEIGHT, 0.02, 12)
        # Follow the ball after it leaves the close-up around the tabletop.
        start = self.frames[0][1][0]
        output = work / "exercise-1.mp4"
        command = ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pixel_format", "rgba",
                   "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(PLAYBACK_FPS), "-i", "-",
                   "-c:v", "libx264", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output)]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for index, (angles, (point, rotation)) in enumerate(self.frames):
                for joint, angle in zip(self.joint_ids, angles):
                    self.resetJointState(self.robot, joint, angle)
                self.resetBasePositionAndOrientation(self.ball, point, rotation)
                follow = min(1, math.dist(start[:2], point[:2]) / 0.55)
                shift = [follow * (p - s) for p, s in zip(point, start)]
                eye = [a + b for a, b in zip([-1.32, -0.67, 0.58], shift)]
                target = [a + b for a, b in zip([-0.19, 0, 0.0], shift)]
                view = self.computeViewMatrix(eye, target, [0, 0, 1])
                rgba = bytes(self.getCameraImage(WIDTH, HEIGHT, view, projection,
                                                  renderer=bullet.ER_TINY_RENDERER)[2])
                if index == 0:
                    Image.frombytes("RGBA", (WIDTH, HEIGHT), rgba).convert("RGB").save(work / "exercise-1.jpg")
                encoder.stdin.write(rgba)
        if encoder.returncode:
            raise RuntimeError("FFmpeg did not finish encoding the recording")
        for filename in ("exercise-1.mp4", "exercise-1.jpg"):
            (work / filename).replace(HERE / "assets" / filename)


if __name__ == "__main__":
    # Stage beside the destination for an atomic movie replacement.
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
        config = work / "record.yaml"
        exercise = ROOT / "exercises" / "exercise_1" / "exercise_1.yaml"
        config.write_text(f"parent: {exercise.as_posix()}\ngui:\n  standard: false\n  web: false\n")
        sim = RecordedWorld(config=str(config))
        try:
            sim.run_demo()
            sim.render(work)
        finally:
            sim.disconnect()
