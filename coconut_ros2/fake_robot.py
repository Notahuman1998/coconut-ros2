"""A fake Coconut: answers the same two URLs as the robot's firmware.

Use it to try the bridge without hardware:
    python3 -m coconut_ros2.fake_robot            # http://127.0.0.1:8080, legs move on their own
    python3 -m coconut_ros2.fake_robot --no-demo  # stands still until it gets a pose

    GET /api/studio/live          -> {"padConnected":false, ..., "pose":[8 angles]}
    GET /api/studio/pose?a=a0,..  -> sets all 8 angles (clamped like the robot), or 400

No ROS imports, stdlib only. Differences from the real robot: angles change at once
(the robot glides, at least 250 ms per move), and there is no idle power-off.
"""
from __future__ import annotations   # `float | None` on Python 3.9 too
import argparse
import json
import math
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from coconut_ros2.joint_map import MAX_DEG, MIN_DEG, STAND_POSE_DEG, clamp_deg

# The firmware's Studio guard (include/studio/move-studio.h) clamps the feet a bit more than
# the servo clamps: a foot lifts at most STUDIO_FOOT_LIFT_MAX = 165 degrees from "down".
FOOT_LIFT_MAX = 165
STUDIO_MIN_DEG = MIN_DEG[:5] + (180 - FOOT_LIFT_MAX,) + MIN_DEG[6:7] + (180 - FOOT_LIFT_MAX,)
STUDIO_MAX_DEG = MAX_DEG[:4] + (FOOT_LIFT_MAX,) + MAX_DEG[5:6] + (FOOT_LIFT_MAX,) + MAX_DEG[7:]

# Demo motion: a slow trot, from the CPG in coconut-quadruped's docs/robotics-math.md.
DEMO_HZ = 0.5
DEMO_HIP_SWING_DEG = 15
DEMO_FOOT_LIFT_DEG = 30
# (hip channel, foot channel, phase). Diagonal legs move together.
DEMO_LEGS = ((0, 5, 0.0),        # front right: R1, R3
             (1, 4, math.pi),    # rear right:  R2, R4
             (2, 6, math.pi),    # front left:  L1, L3
             (3, 7, 0.0))        # rear left:   L2, L4
HIP_FORWARD = (+1, +1, -1, -1)        # R1 R2 L1 L2: which way is "forward" in degrees
FOOT_UP = {4: +1, 5: -1, 6: +1, 7: -1}  # R4/L3: 0 = down, R3/L4: 180 = down


def demo_pose(t: float) -> list:
    """Pose of the demo trot at time t (seconds). Always inside Coconut's limits."""
    pose = list(STAND_POSE_DEG)
    for hip, foot, phase in DEMO_LEGS:
        angle = 2 * math.pi * DEMO_HZ * t + phase
        pose[hip] += HIP_FORWARD[hip] * DEMO_HIP_SWING_DEG * math.sin(angle)
        pose[foot] += FOOT_UP[foot] * DEMO_FOOT_LIFT_DEG * max(0.0, math.cos(angle))
    return clamp_deg(pose)


def _to_int(text: str) -> int:
    """Like Arduino's String.toInt(): the leading integer, or 0."""
    match = re.match(r'\s*[-+]?\d+', text)
    return int(match.group()) if match else 0


class FakeRobot:
    def __init__(self, demo: bool = True):
        self.demo = demo
        self.started_at = time.monotonic()
        self._pose = list(STAND_POSE_DEG)
        self._cmd = ''
        self._lock = threading.Lock()

    def live_json(self, now: float | None = None) -> dict:
        """The reply to GET /api/studio/live."""
        with self._lock:
            if self.demo:
                pose = demo_pose((time.monotonic() if now is None else now) - self.started_at)
            else:
                pose = list(self._pose)
            cmd = self._cmd
        return {'padConnected': False, 'lastButton': '', 'lastAgoMs': 999999,
                'cmd': cmd, 'pose': pose}

    def handle_pose(self, query: str) -> tuple:
        """GET /api/studio/pose?<query> -> (status, reply). Mimics the firmware's parser."""
        values = parse_qs(query, keep_blank_values=True).get('a', [''])[0].split(',')[:8]
        if len(values) != 8:
            return 400, {'error': 'need 8 angles'}
        pose = [min(max(_to_int(v), lo), hi)
                for v, lo, hi in zip(values, STUDIO_MIN_DEG, STUDIO_MAX_DEG)]
        with self._lock:
            self._pose = pose
            self.demo = False
            self._cmd = 'studio_pose'
        return 200, self.live_json()


def make_server(robot: FakeRobot, host: str = '127.0.0.1', port: int = 0) -> ThreadingHTTPServer:
    """An HTTP server for `robot`. port=0 picks a free port (see server_address)."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == '/api/studio/live':
                self._reply(200, robot.live_json())
            elif url.path == '/api/studio/pose':
                self._reply(*robot.handle_pose(url.query))
            else:
                self._reply(404, {'error': 'not found'})

        def _reply(self, status, data):
            body = json.dumps(data, separators=(',', ':')).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):  # quiet: no line per request
            pass

    return ThreadingHTTPServer((host, port), Handler)


def main(argv: list | None = None) -> None:
    parser = argparse.ArgumentParser(description='A fake Coconut robot (HTTP API only).')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--no-demo', action='store_true', help='stand still until a pose arrives')
    # ros2 launch / ros2 run add --ros-args ...: ignore anything we do not know.
    args, _ = parser.parse_known_args(argv)
    httpd = make_server(FakeRobot(demo=not args.no_demo), args.host, args.port)
    print(f'Fake Coconut on http://{args.host}:{args.port}  (Ctrl+C to stop)', flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == '__main__':
    main()
