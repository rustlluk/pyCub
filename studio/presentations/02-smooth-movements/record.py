"""Record three Cartesian motion examples from actual pyCub physics steps.

Run from the repository root with the Studio Python environment and FFmpeg.
"""
import argparse
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as bullet

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
from icub_pybullet.pycub import Pose, pyCub

FPS = 30
PLAYBACK_SCALE = 2
CAMERA_WIDTH, HEIGHT = 960, 960
WIDTH = 1440
DURATION = 2.0
SWITCH = 0.8
REFERENCE = "#0065bd"
MEASURED = "#a74b0a"
DISCARDED = "#7b8998"
CLIPS = ("cartesian-line", "cartesian-circle", "preemption")


def ease(s):
    return s**3 * (10 + s * (-15 + 6 * s))


def record(sim, name):
    """Stream Cartesian targets at 60 Hz and sample camera and hand at 30 Hz."""
    dt = sim.config.simulation_step
    stride = round(1 / (60 * dt))
    assert math.isclose(stride * dt, 1 / 60)
    for _ in range(round(0.5 / dt)):
        sim.update_simulation(None)
    initial = sim.end_effector.get_position()
    start = np.array(initial.pos)
    delta = np.array([0.05, -0.05, 0]) if name == "cartesian-line" else np.array([0, -0.09, 0])
    goal = start + delta
    replacement = start + np.array([0, 0.025, 0])
    switch = SWITCH if name == "preemption" else math.inf

    def original(t):
        s = ease(min(t / DURATION, 1))
        if name == "cartesian-circle":
            theta = 2 * math.pi * s
            return start + 0.03 * np.array([0, math.cos(theta) - 1, math.sin(theta)])
        return start + s * (goal - start)

    def reference(t):
        if t < switch:
            return original(t)
        # Cubic Hermite segment, starting at the measured position and velocity.
        duration = DURATION - switch
        s = min((t - switch) / duration, 1)
        return ((2*s**3 - 3*s**2 + 1) * splice_position
                + (s**3 - 2*s**2 + s) * duration * splice_velocity
                + (-2*s**3 + 3*s**2) * replacement)

    joint_ids = [joint.robot_joint_id for joint in sim.joints]
    frames = []
    position = start
    for tick in range(round((DURATION + 0.6) * 60) + 1):
        t = tick / 60
        if t == switch:
            splice_position = position
            splice_velocity = (position - previous) * 60
        if tick % 2 == 0:
            angles = [state[0] for state in sim.getJointStates(sim.robot, joint_ids)]
            frames.append((t, position, angles))
        if t <= DURATION:
            sim.move_cartesian(Pose(reference(t).tolist(), initial.ori), wait=False)
        previous = position
        for _ in range(stride):
            sim.update_simulation(None)
        position = np.array(sim.end_effector.get_position().pos)

    target = reference(DURATION)
    endpoint_error = np.linalg.norm(frames[-1][1] - target)
    assert endpoint_error < 0.006, (name, "endpoint error", endpoint_error)
    trace = np.array([position for _, position, _ in frames]) - start
    if name == "cartesian-line":
        line_error = np.linalg.norm(np.cross(trace, delta), axis=1) / np.linalg.norm(delta)
        assert np.max(line_error) < 0.006, ("line error", np.max(line_error))
    elif name == "cartesian-circle":
        radius = np.hypot(trace[:, 1] + 0.03, trace[:, 2])
        assert np.max(np.abs(radius - 0.03)) < 0.006, ("radius error", radius.min(), radius.max())
        assert np.max(np.abs(trace[:, 0])) < 0.006, ("plane error", np.max(np.abs(trace[:, 0])))
        assert trace[:, 2].min() < -0.025 and trace[:, 2].max() > 0.025
    else:
        switch_frame = round(SWITCH * FPS)
        switch_y = trace[switch_frame, 1]
        assert trace[switch_frame + 3, 1] < switch_y - 0.002, ("no follow-through", trace[:, 1])
        assert trace[-1, 1] > 0.019 and abs(trace[:, 1].min()) < abs(delta[1]), ("missed redirect", trace[:, 1])
        print(f"Preemption at {SWITCH:.2f} s, v_y = {splice_velocity[1]*100:.1f} cm/s", flush=True)
    print(f"{name}: verified motion, endpoint error {endpoint_error*1000:.1f} mm", flush=True)
    return frames, joint_ids, start, original, reference


def chart_axes(draw, box, xlim, ylim, ticks, labels, font, small):
    left, top, width, height = box
    right, bottom = left + width, top + height
    text_color = "#254359"

    def plot(x, y):
        return (left + width * (x - xlim[0]) / (xlim[1] - xlim[0]),
                bottom - height * (y - ylim[0]) / (ylim[1] - ylim[0]))

    draw.rectangle((left, top, right, bottom), outline="#cfdee5", width=2)
    for tick in ticks[0]:
        x, _ = plot(tick, 0)
        draw.line((x, top, x, bottom), fill="#cfdee5", width=2)
        draw.text((x, bottom + 10), f"{tick:g}", fill=text_color, font=small, anchor="mt")
    for tick in ticks[1]:
        _, y = plot(0, tick)
        draw.line((left, y, right, y), fill="#cfdee5", width=2)
        draw.text((left - 8, y), f"{tick:g}", fill=text_color, font=small, anchor="rm")
    draw.text((left, top - 15), labels[1], fill=text_color, font=font, anchor="lb")
    draw.text(((left + right) / 2, bottom + 47), labels[0], fill=text_color, font=font, anchor="mt")
    return plot


def chart(name, frames, start, original, reference):
    """Prepare the guides and chart background in plotted world coordinates."""
    if name == "cartesian-line":
        axes = ("x [cm]", "y [cm]")
        xlim, ylim = (-1, 6.5), (-6.5, 1)
        x_ticks, y_ticks = (0, 2, 4, 6), (-6, -4, -2, 0)
        def values(t, p):
            return 100 * (p[0] - start[0]), 100 * (p[1] - start[1])
    elif name == "cartesian-circle":
        axes = ("y [cm]", "z [cm]")
        xlim, ylim = (-7, 1), (-4, 4)
        x_ticks, y_ticks = (-6, -4, -2, 0), (-4, -2, 0, 2, 4)
        def values(t, p):
            return 100 * (p[1] - start[1]), 100 * (p[2] - start[2])
    else:
        axes = ("t [s]", "y [cm]")
        xlim, ylim = (0, 2.6), (-10, 4)
        x_ticks, y_ticks = (0, 0.5, 1, 1.5, 2, 2.5), (-10, -5, 0)
        def values(t, p):
            return t, 100 * (p[1] - start[1])

    left, top, size = (91, 150, 300) if name == "cartesian-line" else (68, 267, 352)
    font = ImageFont.load_default(size=31)
    small = ImageFont.load_default(size=25)
    text_color = "#254359"
    backdrop = Image.new("RGB", (WIDTH - CAMERA_WIDTH, HEIGHT), "#f6fafb")
    draw = ImageDraw.Draw(backdrop)

    plot = chart_axes(draw, (left, top, size, size), xlim, ylim, (x_ticks, y_ticks), axes, font, small)

    def point(t, p):
        return plot(*values(t, p))

    speed_curve = []
    if name == "cartesian-line":
        times = np.array([t for t, _, _ in frames])
        positions = np.array([p for _, p, _ in frames])
        speeds = 100 * np.linalg.norm(np.gradient(positions, times, axis=0), axis=1)
        peak = int(np.argmax(speeds))
        assert 0.6 < times[peak] < 1.5 and max(speeds[0], speeds[-1]) < 0.5
        upper = 2 * math.ceil(speeds[peak] / 2)
        speed_plot = chart_axes(draw, (68, 600, 352, 240), (0, times[-1]), (0, upper),
                                ((0, 0.5, 1, 1.5, 2, 2.5), range(0, upper + 1, 2)),
                                ("t [s]", "|v| [cm/s]"), font, small)
        speed_curve = [speed_plot(t, speed) for t, speed in zip(times, speeds)]
        print(f"Peak measured hand speed: {speeds[peak]:.2f} cm/s at {times[peak]:.2f} s", flush=True)
    if name == "preemption":
        switch_x, _ = point(SWITCH, start)
        draw.line((switch_x, top, switch_x, top + size), fill=DISCARDED, width=3)
        draw.text((switch_x, top + size + 105), "0.80 s", fill=text_color, font=small, anchor="mt")
    before_switch = backdrop.copy()
    if name == "preemption":
        for t in np.arange(SWITCH, DURATION, 0.09):
            segment = [(s, original(s)) for s in np.linspace(t, min(t + 0.047, DURATION), 5)]
            draw.line([point(s, p) for s, p in segment], fill=DISCARDED, width=4)

    projection = [point(t, p) for t, p, _ in frames]
    guide = [point(t, reference(t)) for t, _, _ in frames]
    if name == "preemption":
        ImageDraw.Draw(before_switch).line(
            [point(t, original(t)) for t, _, _ in frames], fill=REFERENCE, width=6, joint="curve"
        )
        splice = round(SWITCH * FPS)
        draw.line(guide[:splice] + [point(SWITCH, original(SWITCH))], fill=REFERENCE, width=6, joint="curve")
        draw.line(guide[splice:], fill=REFERENCE, width=6, joint="curve")
    else:
        draw.line(guide, fill=REFERENCE, width=6, joint="curve")
    return before_switch, backdrop, projection, guide, speed_curve


def render(sim, name, recording, work):
    frames, joint_ids, start, original, reference = recording
    before_switch, backdrop, positions, guide, speed_curve = chart(name, frames, start, original, reference)
    font = ImageFont.load_default(size=31)
    aim = start + np.array([0.11, -0.07, 0.18])
    eye = aim + np.array([-0.92, -0.65, 0.21])
    view = sim.computeViewMatrix(eye, aim, [0, 0, 1])
    projection = sim.computeProjectionMatrixFOV(34, CAMERA_WIDTH / HEIGHT, 0.02, 10)
    def images():
        last_angles = None
        for index in [0] * 15 + list(range(len(frames))):
            t, _, angles = frames[index]
            if angles is not last_angles:
                for joint_id, angle in zip(joint_ids, angles):
                    sim.resetJointState(sim.robot, joint_id, angle)
                rgba = bytes(sim.getCameraImage(CAMERA_WIDTH, HEIGHT, view, projection,
                                                renderer=bullet.ER_TINY_RENDERER)[2])
                camera = Image.frombytes("RGBA", (CAMERA_WIDTH, HEIGHT), rgba)
                switched = name == "preemption" and t >= SWITCH
                panel = (before_switch if name == "preemption" and not switched else backdrop).copy()
                draw = ImageDraw.Draw(panel)
                if index > 0:
                    draw.line(positions[:index+1], fill=MEASURED, width=5, joint="curve")
                for color, (x, y) in ((REFERENCE, guide[index]), (MEASURED, positions[index])):
                    draw.ellipse((x - 8, y - 8, x + 8, y + 8), fill=color, outline="white", width=2)
                if speed_curve:
                    if index > 0:
                        draw.line(speed_curve[:index + 1], fill=MEASURED, width=5, joint="curve")
                    x, y = speed_curve[index]
                    draw.ellipse((x - 8, y - 8, x + 8, y + 8), fill=MEASURED, outline="white", width=2)
                clock_color = MEASURED if switched else "#254359"
                clock_y = 63 if speed_curve else 134
                draw.text((panel.width / 2, clock_y), f"t = {t:.2f} s", fill=clock_color, font=font, anchor="mm")
                frame = Image.new("RGB", (WIDTH, HEIGHT))
                frame.paste(camera, (0, 0))
                frame.paste(panel, (CAMERA_WIDTH, 0))
                last_angles = angles
            yield frame

    encode(work, name, images(), FPS)


def encode(work, name, images, sample_fps):
    """Encode RGB frames at half the simulation sampling rate, with a matching poster."""
    images = iter(images)
    first = next(images)
    first.save(work / f"{name}.jpg", quality=94)
    width, height = first.size
    mp4 = work / f"{name}.mp4"
    raw_video = ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pixel_format", "rgb24",
                 "-video_size", f"{width}x{height}", "-framerate", str(sample_fps / PLAYBACK_SCALE), "-i", "-"]
    h264 = ["-r", str(sample_fps), "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p",
            "-threads", "4", "-movflags", "+faststart"]
    with subprocess.Popen(raw_video + h264 + [str(mp4)], stdin=subprocess.PIPE) as encoder:
        encoder.stdin.write(first.tobytes())
        for frame in images:
            encoder.stdin.write(frame.tobytes())
    if encoder.returncode:
        raise RuntimeError(f"FFmpeg failed to encode {name}")
    subprocess.run(
        ["ffmpeg", "-y", "-v", "error", "-i", str(mp4), "-c:v", "libvpx-vp9", "-b:v", "0",
         "-crf", "24", "-row-mt", "1", "-threads", "4", str(work / f"{name}.webm")],
        check=True,
    )


def capture_config(work):
    os.environ["PYCUB_CACHE_DIR"] = str(work / "cache")
    config = work / "record.yaml"
    exercise = ROOT / "exercises" / "exercise_2" / "exercise_2.yaml"
    config.write_text(f"parent: {exercise.as_posix()}\ngui:\n  standard: false\n  web: false\n")
    return config


def publish(work, name):
    for extension in ("mp4", "webm", "jpg"):
        filename = f"{name}.{extension}"
        (work / filename).replace(HERE / "assets" / filename)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clip", choices=CLIPS, help="Record a single clip instead of all three")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=HERE / "assets") as directory:
        work = Path(directory)
        config = capture_config(work)
        for name in (args.clip,) if args.clip else CLIPS:
            sim = pyCub(config=str(config))
            try:
                render(sim, name, record(sim, name), work)
            finally:
                sim.disconnect()
            publish(work, name)
