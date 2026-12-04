"""Film controlled comparisons in the Exercise 2 simulator at half speed."""
import argparse
import math
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as bullet

from record import HERE, MEASURED, REFERENCE, Pose, capture_config, ease, encode, publish, pyCub

FPS = 24
WIDTH, HEIGHT = 1440, 960
CAMERA_WIDTH, CAMERA_HEIGHT = WIDTH // 2, 490
RADIUS = 0.03
SPARSE, DENSE = 4, 24
DWELL = 0.25
LINE = np.array([0.03, -0.075, 0])
ENDPOINT = np.array([0, -0.17, 0])
ENDPOINT_DURATION = 2
# Calibrated to the joint travel for this single command in the recorded world.
ENDPOINT_JOINT_SPEED_LIMIT = 0.239
COLORS = (MEASURED, REFERENCE)
INK = "#254359"
GRID = "#cfdee5"
CLIPS = ("endpoint-vs-waypoints", "waypoint-stops", "circle-waypoints")


class TrialWorld(pyCub):
    frames = None

    def begin(self):
        dt = self.config.simulation_step
        for _ in range(round(0.5 / dt) - 1):
            self.update_simulation(None)
        previous = np.asarray(self.end_effector.get_position().pos)
        self.update_simulation(None)
        self.initial = self.end_effector.get_position()
        self.start = np.asarray(self.initial.pos)
        self.start_step = self.steps_done
        self.joint_ids = [joint.robot_joint_id for joint in self.joints]
        self.sample_stride = round(1 / (FPS * self.config.simulation_step))
        assert math.isclose(self.sample_stride * self.config.simulation_step, 1 / FPS)
        self.frames = []
        self.sample(self.start, np.linalg.norm(self.start - previous) / dt)
        self.previous_position = self.start

    def sample(self, position, speed):
        angles = [state[0] for state in self.getJointStates(self.robot, self.joint_ids)]
        self.frames.append((position, angles, speed))

    def update_simulation(self, sleep_duration=None):
        super().update_simulation(None)
        if self.frames is not None:
            elapsed = self.steps_done - self.start_step
            dt = self.config.simulation_step
            position = np.asarray(self.end_effector.get_position().pos)
            if elapsed % self.sample_stride == 0:
                self.sample(position, np.linalg.norm(position - self.previous_position) / dt)
            self.previous_position = position
            if elapsed * dt > 8:
                raise RuntimeError("The comparison motion exceeded eight simulated seconds")

    def move_to(self, position, wait=False):
        self.move_cartesian(Pose(position.tolist(), self.initial.ori), wait=wait)


def record_trial(sim, name, first, line_duration):
    sim.begin()
    dt = sim.config.simulation_step
    stride = round(1 / (60 * dt))
    assert math.isclose(stride * dt, 1 / 60)
    finish = sim.start
    if name == "endpoint-vs-waypoints" and first:
        finish = sim.start + ENDPOINT
        sim.move_cartesian(Pose(finish.tolist(), sim.initial.ori),
                           wait=True, velocity=ENDPOINT_JOINT_SPEED_LIMIT)
        assert not sim.collision_during_motion
        elapsed_steps = sim.steps_done - sim.start_step
        elapsed = elapsed_steps * dt
        print(f"Single command completed in {elapsed:.3f} simulated seconds", flush=True)
        assert abs(elapsed - ENDPOINT_DURATION) <= 1 / FPS, elapsed
        remaining_steps = round(ENDPOINT_DURATION / dt) - elapsed_steps
        for _ in range(remaining_steps):
            sim.update_simulation(None)
    elif name == "waypoint-stops" and first:
        pause_speeds = []
        finish = sim.start + LINE
        for index in range(1, 4):
            target = sim.start + LINE * (index / 3)
            sim.move_to(target, wait=True)
            arrived = np.asarray(sim.end_effector.get_position().pos)
            error = np.linalg.norm(arrived - target)
            assert not sim.collision_during_motion and error < 0.01, (index, error, sim.collision_during_motion)
            if index < 3:
                for _ in range(round(DWELL / dt)):
                    sim.update_simulation(None)
                points = np.array([frame[0] for frame in sim.frames[-3:]])
                pause_speeds.append(np.max(np.linalg.norm(np.diff(points, axis=0), axis=1)) * FPS)
        line_duration = (sim.steps_done - sim.start_step) * dt
        assert max(pause_speeds) < 0.005, pause_speeds
        print(f"Blocking line finished in {line_duration:.2f} s with two measured stops", flush=True)
    else:
        if name != "circle-waypoints":
            duration, delta = (ENDPOINT_DURATION, ENDPOINT) if name == "endpoint-vs-waypoints" else (line_duration, LINE)
            finish = sim.start + delta

            def point(s):
                return sim.start + s * delta
        else:
            duration = 3.0
            count = SPARSE if first else DENSE
            angle = np.linspace(0, 2 * math.pi, count + 1)
            vertices = np.stack((np.zeros(count + 1), np.cos(angle) - 1, np.sin(angle)), axis=1)

            def point(s):
                chord = min(int(s * count), count - 1)
                fraction = s * count - chord
                offset = (1 - fraction) * vertices[chord] + fraction * vertices[chord + 1]
                return sim.start + RADIUS * offset

        intervals = math.ceil(duration * 60)
        for tick in range(intervals + 1):
            sim.move_to(point(ease(tick / intervals)))
            if tick < intervals:
                for _ in range(stride):
                    sim.update_simulation(None)

    for _ in range(round(0.5 / dt)):
        sim.update_simulation(None)
    trace = np.array([position for position, _, _ in sim.frames]) - sim.start
    tolerance = 0.01 if name == "waypoint-stops" and first else 0.005
    if name == "endpoint-vs-waypoints" and first:
        tolerance = 0.025
    assert np.linalg.norm(trace[-1] + sim.start - finish) < tolerance
    if name == "endpoint-vs-waypoints":
        along, height = trace[:, 1], trace[:, 2]
        # Compare with the chord between the observed endpoints in the plotted plane.
        chord_bend = np.max(np.abs(height - along * height[-1] / along[-1]))
        if first:
            assert chord_bend > 0.018, chord_bend
        else:
            assert np.max(np.abs(height)) < 0.003
        print(f"{'Single command' if first else 'Streamed waypoints'}: "
              f"vertical deviation from measured chord {chord_bend*100:.2f} cm", flush=True)
    elif name == "circle-waypoints":
        radii = np.hypot(trace[:, 1] + RADIUS, trace[:, 2])
        assert trace[:, 2].min() < -0.025 and trace[:, 2].max() > 0.025
        assert np.max(np.abs(trace[:, 0])) < 0.005
        print(f"{count} circle waypoints: minimum measured radius {radii.min()*100:.2f} cm", flush=True)
    if name == "waypoint-stops" and not first:
        speeds = np.linalg.norm(np.diff(trace, axis=0), axis=1) * FPS
        moving = speeds[round(0.35 * line_duration * FPS):round(0.65 * line_duration * FPS)]
        assert moving.min() > 0.02, moving
    return sim.frames, trace, line_duration


def axes(draw, box, xlim, ylim, ticks, labels, font):
    left, top, right, bottom = box

    def point(x, y):
        return (left + (right-left) * (x-xlim[0]) / (xlim[1]-xlim[0]),
                bottom - (bottom-top) * (y-ylim[0]) / (ylim[1]-ylim[0]))

    draw.rectangle(box, outline=GRID, width=2)
    for tick in ticks[0]:
        x, _ = point(tick, 0)
        draw.line((x, top, x, bottom), fill=GRID, width=2)
        draw.text((x, bottom + 7), f"{tick:g}", fill=INK, font=font, anchor="mt")
    for tick in ticks[1]:
        _, y = point(0, tick)
        draw.line((left, y, right, y), fill=GRID, width=2)
        draw.text((left - 10, y), f"{tick:g}", fill=INK, font=font, anchor="rm")
    draw.text((left, top - 7), labels[1], fill=INK, font=font, anchor="lb")
    draw.text(((left + right) / 2, bottom + 38), labels[0], fill=INK, font=font, anchor="mt")
    return point


def plots(name, trials, traces):
    background = Image.new("RGB", (WIDTH, HEIGHT), "#f6fafb")
    draw = ImageDraw.Draw(background)
    font = ImageFont.load_default(size=27)
    curves = []
    if name == "waypoint-stops":
        times = np.arange(max(map(len, traces))) / FPS
        speeds = [np.array([speed for _, _, speed in trial]) * 100 for trial in trials]
        upper = 10 * math.ceil(max(np.max(speed) for speed in speeds) / 10)
        right = math.ceil(times[-1] * 2) / 2
        speed_step = 5 if upper <= 30 else 10
        point = axes(draw, (190, 565, 1250, 866), (0, right), (0, upper),
                     (np.arange(0, right + 0.1, 0.5), np.arange(0, upper + 1, speed_step)),
                     ("t [s]", "|v| [cm/s]"), font)
        for speed in speeds:
            curves.append([point(t, v) for t, v in zip(times, speed)])
    elif name == "endpoint-vs-waypoints":
        goal = 100 * ENDPOINT[1]
        for index, trace in enumerate(traces):
            left = CAMERA_WIDTH * index + 98
            point = axes(draw, (left, 552, left + 520, 838), (-18, 2), (-5, 6),
                         ((-16, -12, -8, -4, 0), (-4, -2, 0, 2, 4, 6)), ("y [cm]", "z [cm]"), font)
            goal_x, goal_y = point(goal, 0)
            for y in np.arange(goal, -0.4, 0.65):
                draw.line([point(y, 0), point(y + 0.35, 0)], fill="#7b8998", width=4)
            draw.ellipse((goal_x - 8, goal_y - 8, goal_x + 8, goal_y + 8), outline="#7b8998", width=3)
            curves.append([point(y * 100, z * 100) for _, y, z in trace])
    else:
        for index, trace in enumerate(traces):
            left = CAMERA_WIDTH * index + 210
            point = axes(draw, (left, 552, left + 304, 856), (-7, 1), (-4, 4),
                         ((-6, -4, -2, 0), (-4, -2, 0, 2, 4)), ("y [cm]", "z [cm]"), font)
            for start in range(0, 360, 12):
                draw.line([point(100 * RADIUS * (math.cos(a) - 1), 100 * RADIUS * math.sin(a))
                           for a in np.deg2rad(np.arange(start, start + 8))], fill="#7b8998", width=4)
            curves.append([point(y * 100, z * 100) for _, y, z in trace])
    return background, curves


def images(sim, name, trials, traces):
    background, curves = plots(name, trials, traces)
    font = ImageFont.load_default(size=34)
    # A wider, lower front view keeps the right hand and iCub's face in both panels.
    aim = sim.start + np.array([0.09, -0.06, 0.18])
    eye = aim + np.array([-0.95, -0.45, 0.13])
    view = sim.computeViewMatrix(eye, aim, [0, 0, 1])
    projection = sim.computeProjectionMatrixFOV(33, CAMERA_WIDTH / CAMERA_HEIGHT, 0.02, 10)
    view_projection = np.reshape(projection, (4, 4), order="F") @ np.reshape(view, (4, 4), order="F")
    labels = (f"A  /  {SPARSE}", f"B  /  {DENSE}") if name == "circle-waypoints" else ("A", "B")
    for index in range(max(map(len, trials))):
        frame = background.copy()
        draw = ImageDraw.Draw(frame)
        for panel, (trial, curve, color, label) in enumerate(zip(trials, curves, COLORS, labels)):
            offset = panel * CAMERA_WIDTH
            position, angles, _ = trial[min(index, len(trial) - 1)]
            for joint_id, angle in zip(sim.joint_ids, angles):
                sim.resetJointState(sim.robot, joint_id, angle)
            rgba = bytes(sim.getCameraImage(CAMERA_WIDTH, CAMERA_HEIGHT, view, projection,
                                            renderer=bullet.ER_TINY_RENDERER)[2])
            frame.paste(Image.frombytes("RGBA", (CAMERA_WIDTH, CAMERA_HEIGHT), rgba), (offset, 0))
            projected = view_projection @ [*position, 1]
            x, y = projected[:2] / projected[3]
            x = offset + (1 + x) * CAMERA_WIDTH / 2
            y = (1 - y) * CAMERA_HEIGHT / 2
            draw.ellipse((x - 10, y - 10, x + 10, y + 10), outline="white", width=5)
            draw.ellipse((x - 8, y - 8, x + 8, y + 8), outline=color, width=3)
            draw.rounded_rectangle((offset + 18, 18, offset + 160, 76), radius=9, fill=color)
            draw.text((offset + 89, 46), label, fill="white", font=font, anchor="mm")
            points = curve[:index + 1]
            if len(points) > 1:
                draw.line(points, fill=color, width=6, joint="curve")
            x, y = points[-1]
            draw.ellipse((x - 8, y - 8, x + 8, y + 8), fill=color, outline="white", width=2)
        draw.line((CAMERA_WIDTH, 0, CAMERA_WIDTH, CAMERA_HEIGHT), fill=GRID, width=3)
        if index == 0:
            for _ in range(FPS // 2):
                yield frame
        yield frame


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", choices=CLIPS)
    name = parser.parse_args().clip
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        config = capture_config(work)
        sim = TrialWorld(config=str(config))
        try:
            first, first_trace, duration = record_trial(sim, name, True, None)
        finally:
            sim.disconnect()
        sim = TrialWorld(config=str(config))
        try:
            second, second_trace, _ = record_trial(sim, name, False, duration)
            if name == "circle-waypoints":
                minimum_radii = [np.hypot(trace[:, 1] + RADIUS, trace[:, 2]).min()
                                 for trace in (first_trace, second_trace)]
                assert minimum_radii[1] - minimum_radii[0] > 0.005, minimum_radii
            encode(work, name, images(sim, name, (first, second), (first_trace, second_trace)), FPS)
        finally:
            sim.disconnect()
        publish(work, name)
