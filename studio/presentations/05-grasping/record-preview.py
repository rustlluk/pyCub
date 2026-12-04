"""Record an Exercise 5 solution to a separate preview; never replace the deck assets."""
import argparse
import importlib.util
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
import tempfile

import numpy as np
import pybullet as bullet
from PIL import Image, ImageOps

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
from icub_pybullet.pycub import pyCub, set_visualizer_factory
from studio.sim_bridge import EmbeddedVisualizerProxy
from exercises.exercise_5.exercise_5_tester import evaluate_grasp

WIDTH, HEIGHT, FPS = 640, 426, 24
FRAME_STRIDE, PLAYBACK_FPS = 4, 12  # Two times the simulated speed.


class RecordedWorld(pyCub):
    def capture(self):
        q = [state[0] for state in self.getJointStates(self.robot, self.joint_ids)]
        ball = self.getBasePositionAndOrientation(self.ball)
        self.frames.append((q, ball))

    def update_simulation(self, sleep_duration=-1):
        before = self.steps_done
        super().update_simulation(sleep_duration)
        if self.steps_done > 240 * 60:
            raise RuntimeError('Solution exceeded 60 simulated seconds')
        if self.steps_done != before and self.steps_done % self.stride == 0:
            self.capture()


def load_solution(path):
    spec = importlib.util.spec_from_file_location('grasp_preview_solution', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Grasper


def render(sim, output):
    output.parent.mkdir(parents=True, exist_ok=True)
    projection = sim.computeProjectionMatrixFOV(40, WIDTH / HEIGHT, 0.02, 5)
    view = sim.computeViewMatrix([-0.95, 0.75, 0.48], [-0.28, 0.10, 0.0], [0, 0, 1])
    command = ['ffmpeg', '-y', '-v', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
               '-s', f'{WIDTH}x{HEIGHT}', '-r', str(PLAYBACK_FPS), '-i', '-', '-c:v', 'libx264',
               '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(output)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for q, (pos, orn) in sim.frames[::FRAME_STRIDE]:
            for joint, angle in zip(sim.joint_ids, q):
                sim.resetJointState(sim.robot, joint, angle)
            sim.resetBasePositionAndOrientation(sim.ball, pos, orn)
            sim.visualizer._refresh_eye_poses()
            sim.visualizer.eye_windows['l_eye'].capture()
            eye = sim.get_camera_images('l_eye')['l_eye']
            rgba = sim.getCameraImage(WIDTH, HEIGHT, view, projection, renderer=bullet.ER_TINY_RENDERER)[2]
            frame = Image.frombytes('RGBA', (WIDTH, HEIGHT), bytes(rgba)).convert('RGB')
            inset = Image.fromarray(eye[:, :, :3].astype(np.uint8)).resize((144, 108))
            frame.paste(ImageOps.expand(inset, border=3, fill='white'), (15, 15))
            encoder.stdin.write(frame.tobytes())
    if encoder.returncode:
        raise RuntimeError('FFmpeg failed to encode preview')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solution', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--attempts', type=int, default=1)
    args = parser.parse_args()
    controller = load_solution(args.solution)
    with tempfile.TemporaryDirectory() as work:
        os.environ['PYCUB_CACHE_DIR'] = str(Path(work) / 'cache')
        config = Path(work) / 'grasp.yaml'
        config.write_text(f'parent: {ROOT}/exercises/exercise_5/exercise_5.yaml\ndebug: false\n')
        for attempt in range(1, args.attempts + 1):
            print(f'Attempt {attempt}/{args.attempts}', flush=True)
            events = SimpleQueue()
            set_visualizer_factory(lambda client: EmbeddedVisualizerProxy(client, events))
            sim = None
            try:
                sim = RecordedWorld(config=str(config))
                sim.events = events
                sim.ball = sim.other_objects[1][0]
                sim.joint_ids = [j.robot_joint_id for j in sim.joints]
                sim.stride = round(1 / (FPS * sim.config.simulation_step))
                sim.frames = []
                for _ in range(10):
                    sim.update_simulation()
                sim.visualizer.render()
                sim.visualizer._capture_eyes_and_emit(force_emit=True)
                sim.last_render = float('inf')
                sim.capture()
                grasper = controller(sim)
                center = grasper.find_the_ball()
                print(f'Detected ball at {center}', flush=True)
                result = grasper.grasp(center)
                passed, clearance, contact = evaluate_grasp(sim, result)
                print(f'Tester: passed={passed}, clearance={100*clearance:.2f} cm, hand contact={contact}, '
                      f'return={result}, frames={len(sim.frames)}', flush=True)
                for _ in range(FPS):
                    sim.capture()
                output = args.output if args.attempts == 1 else args.output.with_name(
                    f'{args.output.stem}-{attempt:02d}-{"pass" if passed else "fail"}{args.output.suffix}'
                )
                render(sim, output)
                print(f'Preview written to {output}', flush=True)
            finally:
                if sim is not None:
                    sim.disconnect()
                set_visualizer_factory(None)


if __name__ == '__main__':
    main()
