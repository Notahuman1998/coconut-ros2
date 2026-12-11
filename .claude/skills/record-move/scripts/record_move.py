#!/usr/bin/env python3
"""Record Coconut's RViz model following the real robot through one move, and check it.

Runs INSIDE the coconut container (ROS sourced by docker/ros.sh, DISPLAY=:1), while
`make robot` is running (the bridge + RViz). It never sends the robot anything: it only
reads GET /api/studio/live, the same read-only URL the bridge polls.

  1. waits until the robot starts moving (the user taps a move on the robot's phone page),
  2. screen-records RViz meanwhile and stops a few seconds after the robot is still again,
  3. cuts the move out of the recording into a real-time GIF,
  4. compares the order of the poses the robot held with the poses the bridge published on
     /joint_states (what RViz drew), and counts any the model skipped.

Usage, from the repo root on the host:
  docker compose exec -T -u ubuntu coconut /ws/src/coconut_ros2/docker/ros.sh \
    python3 /ws/src/coconut_ros2/.claude/skills/record-move/scripts/record_move.py \
    --robot http://192.168.1.42 --out /ws/src/coconut_ros2/.record-move/wave

Writes to --out: move.gif, report.md, robot.csv, joint_states.csv, capture.mkv, frames/.
Exit codes: 0 recorded (read report.md), 2 not ready (robot, RViz or bridge), 3 no move seen.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

from coconut_ros2.joint_map import CHANNEL_NAMES, parse_live

FPS = 10                 # screen-capture rate; RViz redraws at ~30 fps, the bridge at 10 Hz
PIXEL_CHANGE = 30        # grey levels: below this a pixel counts as unchanged (video noise)
FRAME_CHANGE = 200       # pixels: fewer changed pixels than this = same frame
KEY_POSE_MIN_S = 0.25    # a pose held this long counts; shorter ones are glide steps
TOLERANCE_DEG = 1        # rounding between the robot's degrees and /joint_states radians


def main() -> int:
    args = parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    offsets = read_offsets(args.bridge_yaml)

    # --- Ready? robot, RViz, bridge -------------------------------------------------------
    try:
        start_pose = read_pose(args.robot, timeout=3.0)
    except (OSError, ValueError) as err:
        print(f'NOT READY: cannot read {args.robot}/api/studio/live from the container: {err}\n'
              'Check: robot awake and on the same network; `curl` the same URL from the host. '
              'If the host reaches it but the container does not, look for a Docker network '
              'that overlaps the robot subnet (see SKILL.md).')
        return 2
    if ' - RViz' not in run(['xwininfo', '-root', '-tree']):
        print('NOT READY: no RViz window on the desktop. Start `make robot ROBOT=...` first.')
        return 2
    keep_screen_awake()

    rclpy.init()
    node = rclpy.create_node('record_move')
    published = []  # (time, pose in servo degrees) for each /joint_states from the bridge

    def on_joint_states(msg):
        by_name = dict(zip(msg.name, msg.position))
        if all(n in by_name for n in CHANNEL_NAMES):
            published.append((time.monotonic(),
                              [round(math.degrees(by_name[n]) + z) for n, z in zip(CHANNEL_NAMES, offsets)]))

    node.create_subscription(JointState, '/joint_states', on_joint_states, 50)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    time.sleep(3.0)
    if not published:
        print('NOT READY: no /joint_states in 3 s. Is `make robot` running in this container?')
        return 2
    if not close(published[-1][1], start_pose, 3):
        print(f'NOT READY: RViz shows {published[-1][1]} but the robot is at {start_pose}: '
              'the bridge is probably following another robot (or the fake one).')
        return 2

    # --- Record until the move is over ----------------------------------------------------
    capture = out / 'capture.mkv'
    x, y, size = parse_crop(args.crop)
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'x11grab', '-draw_mouse', '0',
         '-video_size', size, '-framerate', str(FPS), '-i', f"{os.environ.get('DISPLAY', ':1')}+{x},{y}",
         '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '8', str(capture)],
        stdin=subprocess.PIPE)
    t_capture = time.monotonic()
    print(f'RECORDING. Robot at {start_pose}. Waiting up to {args.max_wait:.0f} s for a move.', flush=True)

    samples = []  # (time, pose or None) read straight from the robot
    last, moved_at, last_change = start_pose, None, None
    deadline = t_capture + args.max_wait
    while time.monotonic() < deadline:
        t = time.monotonic()
        try:
            pose = read_pose(args.robot, timeout=1.5)
        except (OSError, ValueError):
            pose = None
        samples.append((t, pose))
        if pose is not None and pose != last:
            last, last_change = pose, t
            if moved_at is None:
                moved_at = t
                print(f'MOVE STARTED: {pose}', flush=True)
        if moved_at is not None and t - last_change >= args.still:
            print(f'STILL AGAIN after {last_change - moved_at:.1f} s of motion: {last}', flush=True)
            break
        time.sleep(max(0.0, 1.0 / args.poll_hz - (time.monotonic() - t)))
    try:
        ffmpeg.communicate(b'q', timeout=15)
    except subprocess.TimeoutExpired:
        ffmpeg.send_signal(signal.SIGINT)
        ffmpeg.wait(timeout=15)
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    write_csv(out / 'robot.csv', samples, t_capture)
    write_csv(out / 'joint_states.csv', published, t_capture)
    if moved_at is None:
        print(f'NO MOVE: the robot did not move within {args.max_wait:.0f} s.')
        return 3

    # --- GIF ------------------------------------------------------------------------------
    frames = extract_frames(capture, out / 'frames',
                            start=max(0.0, moved_at - t_capture - 3.0),
                            end=last_change - t_capture + 2.5)
    gif_note = make_gif(frames, out / 'move.gif', args.gif_width)

    # --- Did RViz show every pose the robot held? -------------------------------------------
    report = compare(samples, published, moved_at, last_change, t_capture)
    report.insert(0, f'GIF: {out / "move.gif"} ({gif_note})')
    (out / 'report.md').write_text('\n'.join(report) + '\n')
    print('\n'.join(report))
    return 0


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--robot', required=True, help='robot URL, e.g. http://192.168.1.42')
    p.add_argument('--out', required=True, help='folder for the GIF and report (made if missing)')
    p.add_argument('--max-wait', type=float, default=600, help='give up if no move starts (s)')
    p.add_argument('--still', type=float, default=3.0,
                   help='stop this long after the last pose change (s); raise it for moves with long holds')
    p.add_argument('--poll-hz', type=float, default=10.0, help='robot reads per second')
    p.add_argument('--crop', default='600x480+385+200',
                   help='screen area to record, WxH+X+Y on the 1024x768 desktop (default: the RViz 3D view)')
    p.add_argument('--gif-width', type=int, default=480)
    p.add_argument('--bridge-yaml', default='/ws/src/coconut_ros2/config/bridge.yaml',
                   help='to read zero_offsets_deg, so /joint_states converts back to servo degrees')
    return p.parse_args()


def read_offsets(path):
    try:
        params = yaml.safe_load(Path(path).read_text())['coconut_bridge']['ros__parameters']
        return [float(z) for z in params.get('zero_offsets_deg', [0.0] * 8)]
    except (OSError, KeyError, TypeError):
        return [0.0] * 8


def read_pose(url, timeout):
    with urllib.request.urlopen(url.rstrip('/') + '/api/studio/live', timeout=timeout) as reply:
        return parse_live(reply.read())


def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def keep_screen_awake():
    """The container desktop's screensaver blanks RViz after a while; recording that is useless."""
    run(['mate-screensaver-command', '--deactivate'])
    run(['gsettings', 'set', 'org.mate.screensaver', 'idle-activation-enabled', 'false'])


def parse_crop(crop):
    size, x, y = crop.split('+')
    return int(x), int(y), size


def close(a, b, tol):
    return a is not None and b is not None and max(abs(p - q) for p, q in zip(a, b)) <= tol


def write_csv(path, rows, t0):
    with open(path, 'w') as f:
        f.write('t_s,' + ','.join(CHANNEL_NAMES) + '\n')
        for t, pose in rows:
            f.write(f'{t - t0:.2f},' + (','.join(map(str, pose)) if pose else ',' * 7) + '\n')


def extract_frames(capture, folder, start, end):
    folder.mkdir(exist_ok=True)
    for old in folder.glob('f*.png'):
        old.unlink()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{start:.2f}', '-t', f'{end - start:.2f}',
                    '-i', str(capture), '-vf', f'fps={FPS}', str(folder / 'f%04d.png')], check=True)
    return sorted(folder.glob('f*.png'))


def changed_pixels(a, b):
    return int((np.abs(a.astype(np.int16) - b.astype(np.int16)) > PIXEL_CHANGE).sum())


def make_gif(paths, gif, width):
    """Still pose, the move in real time (identical frames merged), still pose again."""
    if not paths:
        return 'WARNING: no frames in the recording, no GIF made'
    images = [Image.open(p).convert('RGB') for p in paths]
    grey = [np.asarray(im.convert('L')) for im in images]
    moving = [i for i in range(1, len(images)) if changed_pixels(grey[i], grey[i - 1]) > FRAME_CHANGE]
    if not moving:
        first, last = 0, len(images) - 1
        note = 'WARNING: RViz did not move during the move'
    else:
        first, last = max(0, moving[0] - 1), min(len(images) - 1, moving[-1] + 1)
        note = f'{(last - first) / FPS:.1f} s of motion'
    step = 1 if (last - first) <= 15 * FPS else 2          # long moves: 5 fps keeps the file small
    keep = [(first, 1200)] + [(i, 1000 // FPS * step) for i in range(first + 1, last, step)] + [(last, 1400)]
    merged = []
    for i, ms in keep:
        if merged and changed_pixels(grey[i], grey[merged[-1][0]]) <= FRAME_CHANGE:
            merged[-1][1] += ms
        else:
            merged.append([i, ms])
    height = round(images[0].height * width / images[0].width)
    small = [images[i].resize((width, height), Image.LANCZOS) for i, _ in merged]
    palette = small[len(small) // 2].quantize(colors=128, method=Image.MEDIANCUT)
    frames = [im.quantize(palette=palette, dither=Image.NONE) for im in small]
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=[ms for _, ms in merged],
                   loop=0, optimize=True, disposal=1)
    return f'{note}, {len(frames)} frames, {sum(ms for _, ms in merged) / 1000:.1f} s, ' \
           f'{gif.stat().st_size / 1e6:.2f} MB'


def runs(rows):
    """Collapse (time, pose) rows into [pose, first time, last time] runs of one pose."""
    out = []
    for t, pose in rows:
        if pose is None:
            continue
        if out and close(out[-1][0], pose, TOLERANCE_DEG):
            out[-1][2] = t
        else:
            out.append([pose, t, t])
    return out


def merged(seq):
    """Drop repeats: A A B -> A B."""
    return [p for i, p in enumerate(seq) if i == 0 or not close(p, seq[i - 1], TOLERANCE_DEG)]


def is_subsequence(short, long):
    it = iter(long)
    return all(any(close(a, b, TOLERANCE_DEG) for b in it) for a in short)


def compare(samples, published, moved_at, last_change, t0):
    """Which of the poses the robot held did the model show?

    Matching each pose by time is unreliable: on a slow network the model shows a pose up to
    a second late, by which time the robot may be back in an identical earlier pose. So
    compare the order instead: the model's sequence of poses must be the robot's with some
    left out, and the number left out is what the model skipped.
    """
    before = [p for t, p in samples if p is not None and t < moved_at]
    start_pose = before[-1] if before else None
    robot = runs((t, p) for t, p in samples if t >= moved_at)
    key = [r for r in robot if r[2] - r[1] >= KEY_POSE_MIN_S or r is robot[-1]]
    robot_seq = merged([r[0] for r in key])

    model = runs((t, p) for t, p in published if t >= moved_at - 0.3)
    while model and start_pose and close(model[0][0], start_pose, TOLERANCE_DEG) \
            and not close(robot_seq[0], start_pose, TOLERANCE_DEG):
        model.pop(0)                         # the model still showing the pose before the move
    model_seq = merged([r[0] for r in model if any(close(r[0], k, TOLERANCE_DEG) for k in robot_seq)])

    names = {}
    for pose in robot_seq:
        names.setdefault(tuple(pose), 'S' if start_pose and close(pose, start_pose, 0) else None)
    letters = iter('ABCDEFGHIJKLMNOPQRTUVWXYZ')
    for pose in names:
        if names[pose] is None:
            names[pose] = next(letters, '?')

    def word(seq):
        return ' '.join(next((n for p, n in names.items() if close(list(p), q, TOLERANCE_DEG)), '?') for q in seq)

    in_move = [t for t, _ in published if moved_at - 1.0 <= t <= last_change + 2.0]
    gaps = [b - a for a, b in zip(in_move, in_move[1:])]
    failed = sum(1 for t, p in samples if p is None and moved_at <= t <= last_change)
    reads = sum(1 for t, _ in samples if moved_at <= t <= last_change)
    skipped = len(robot_seq) - len(model_seq)

    lines = [f'Move: {last_change - moved_at:.1f} s, starting {moved_at - t0:.1f} s into the recording.',
             f'Poses held >= {KEY_POSE_MIN_S} s, in order:',
             f'  robot: {word(robot_seq)}',
             f'  model: {word(model_seq)}']
    if not is_subsequence(model_seq, robot_seq):
        lines.append('CHECK: the model showed these poses in another order than the robot held them.')
    elif skipped == 0:
        lines.append('Every pose the robot held reached the model.')
    else:
        lines.append(f'The model skipped {skipped} of {len(robot_seq)} poses: a pose only reaches RViz '
                     'if a bridge read lands while the robot holds it.')
    if gaps:
        lines.append(f'Bridge: {len(in_move)} /joint_states during the move, longest gap {max(gaps):.1f} s'
                     + (' (slow network: the robot answered late)' if max(gaps) > 0.5 else '')
                     + f'; {failed} of {reads} of the recorder\'s own reads failed.')
    lines.append('Poses:')
    for pose, name in names.items():
        lines.append(f'  {name} = {list(pose)}')
    lines.append('Robot timeline (s into the recording, pose, held for):')
    for pose, t1, t2 in key:
        lines.append(f'  {t1 - t0:6.1f}  {word([pose])}  {t2 - t1:.1f} s')
    return lines


if __name__ == '__main__':
    sys.exit(main())
