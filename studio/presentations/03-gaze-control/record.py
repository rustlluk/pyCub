"""Record Exercise 3 gaze tracking in the Studio viewport."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from studio_capture import studio_recording


def gaze_frame(sim, head, ball):
    state = sim.getLinkState(sim.robot, head, computeForwardKinematics=True)
    origin = np.asarray(state[0])
    gaze = np.asarray(sim.getMatrixFromQuaternion(state[1])).reshape(3, 3)[:, 2]
    ball_pos = np.asarray(sim.getBasePositionAndOrientation(ball)[0])
    toward = ball_pos - origin
    length = np.linalg.norm(toward)
    return origin, gaze, ball_pos, toward / length, length


def record(capture):
    sim = capture.sim
    ball = sim.free_objects[0]
    head = sim.precomputed_link_ids['head']
    joints = sim.joints
    ids = [joint.robot_joint_id for joint in joints]
    neck = [joint for joint in joints if joint.name in ('neck_pitch', 'neck_yaw')]
    columns = [joint.joints_id for joint in neck]
    names = [joint.name for joint in neck]
    limits = np.array([(joint.lower_limit, joint.upper_limit) for joint in neck]).T
    zeros = [0.0] * len(ids)
    sim.move_position('neck_pitch', -0.5, wait=False)
    dt = sim.config.simulation_step
    errors, lateral = [], []
    for step in range(round(6 / dt)):
        time = step * dt
        origin, gaze, ball_pos, toward, length = gaze_frame(sim, head, ball)
        if step % capture.stride == 0:
            q = np.array([state[0] for state in sim.getJointStates(sim.robot, ids)])
            _, angular = sim.calculateJacobian(sim.robot, head, [0, 0, 0], q.tolist(), zeros, zeros)
            change = np.linalg.lstsq(np.asarray(angular)[:, columns], np.cross(gaze, toward), rcond=None)[0]
            sim.move_position(names, np.clip(q[columns] + change, *limits).tolist(), wait=False, velocity=2)
            for name, end, color in [('ball', ball_pos, [0.88, 0.06, 0.08]),
                                     ('gaze', origin + 1.12 * length * gaze, [0.05, 0.34, 0.90])]:
                line = SimpleNamespace(points=[origin, end], lines=[[0, 1]], colors=[color])
                sim.visualizer.vis.add_geometry(name, line, SimpleNamespace(line_width=4))
            capture.frame()
            if time > 1:
                errors.append(np.degrees(np.arccos(np.clip(gaze @ toward, -1, 1))))
                lateral.append(ball_pos[1])
        # Roll the physical ball sideways with a repeatable lateral drive.
        target_y = 0.22 * np.sin(2 * np.pi * time / 4.5)
        speed_y = sim.getBaseVelocity(ball)[0][1]
        force_y = np.clip(18 * (target_y - ball_pos[1]) - 5 * speed_y, -3, 3)
        sim.applyExternalForce(ball, -1, [0, force_y, 0], ball_pos, sim.WORLD_FRAME)
        sim.update_simulation(None)

    print(f'Mean gaze error {np.mean(errors):.2f}° · ball sweep {np.ptp(lateral):.2f} m', flush=True)
    if np.mean(errors) > 5 or np.ptp(lateral) < 0.25:
        raise RuntimeError('The recording did not show a tracked ball moving across the table')


if __name__ == '__main__':
    with studio_recording(3, HERE / 'assets', np.array([-0.40, 0.0, 0.04]),
                          azimuth=146, elevation=19, distance=1.72, poster_time=1.4) as capture:
        record(capture)
