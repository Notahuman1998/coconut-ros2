"""The URDF model has Coconut's 8 servos, in firmware order, with Coconut's limits.

Needs xacro, so it runs in the container (skipped elsewhere):
    python3 -m pytest test/test_urdf.py
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

xacro = pytest.importorskip('xacro')

XACRO_FILE = Path(__file__).resolve().parent.parent / 'description' / 'coconut.urdf.xacro'
# Coconut's servo clamps (include/config.h), channel order R1 R2 L1 L2 R4 R3 L3 L4
MIN_DEG = [90, 5, 5, 90, 0, 0, 0, 0]
MAX_DEG = [175, 90, 90, 175, 180, 180, 180, 180]


@pytest.fixture(scope='module')
def robot():
    return ET.fromstring(xacro.process_file(str(XACRO_FILE)).toxml())


def revolute_joints(robot):
    return [j for j in robot.findall('joint') if j.get('type') == 'revolute']


def test_joints_are_the_eight_servos_in_channel_order(robot):
    names = [j.get('name') for j in revolute_joints(robot)]
    assert names == ['R1', 'R2', 'L1', 'L2', 'R4', 'R3', 'L3', 'L4']


def test_limits_match_coconut_clamps(robot):
    for i, joint in enumerate(revolute_joints(robot)):
        limit = joint.find('limit')
        assert float(limit.get('lower')) == pytest.approx(math.radians(MIN_DEG[i]), abs=1e-6), joint.get('name')
        assert float(limit.get('upper')) == pytest.approx(math.radians(MAX_DEG[i]), abs=1e-6), joint.get('name')


def test_root_link_is_base_link(robot):
    children = {j.find('child').get('link') for j in robot.findall('joint')}
    roots = [l.get('name') for l in robot.findall('link') if l.get('name') not in children]
    assert roots == ['base_link']


def test_hips_hang_off_the_body_and_feet_off_the_hips(robot):
    parent = {j.get('name'): j.find('parent').get('link') for j in robot.findall('joint')}
    child = {j.get('name'): j.find('child').get('link') for j in robot.findall('joint')}
    for hip in ['R1', 'R2', 'L1', 'L2']:
        assert parent[hip] == 'base_link'
    for foot, hip in [('R3', 'R1'), ('R4', 'R2'), ('L3', 'L1'), ('L4', 'L2')]:
        assert parent[foot] == child[hip], foot


def test_foot_frames_exist(robot):
    links = {l.get('name') for l in robot.findall('link')}
    assert {'r3_foot', 'r4_foot', 'l3_foot', 'l4_foot'} <= links


# --- Forward kinematics: catches a copied origin that is wrong or mirrored ---------------

np = pytest.importorskip('numpy')
NAMES = ['R1', 'R2', 'L1', 'L2', 'R4', 'R3', 'L3', 'L4']
STAND = [135, 45, 45, 135, 0, 180, 0, 180]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _about(axis, q):
    k = np.array(axis, dtype=float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def feet_mm(robot, pose_deg):
    """Foot positions in base_link (mm) for a pose in servo degrees (channel order)."""
    angle = dict(zip(NAMES, pose_deg))
    by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}

    def transform(link):
        if link not in by_child:
            return np.eye(4)
        j = by_child[link]
        origin = j.find('origin')
        m = np.eye(4)
        m[:3, :3] = _rpy(*[float(v) for v in origin.get('rpy', '0 0 0').split()])
        m[:3, 3] = [float(v) for v in origin.get('xyz').split()]
        if j.get('type') == 'revolute':
            spin = np.eye(4)
            spin[:3, :3] = _about([float(v) for v in j.find('axis').get('xyz').split()],
                                  math.radians(angle[j.get('name')]))
            m = m @ spin
        return transform(j.find('parent').get('link')) @ m

    return {f: transform(f)[:3, 3] * 1000 for f in ['r3_foot', 'l3_foot', 'r4_foot', 'l4_foot']}


def test_stand_pose_puts_feet_in_the_four_corners_at_one_height(robot):
    feet = feet_mm(robot, STAND)
    heights = [p[2] for p in feet.values()]
    assert max(heights) - min(heights) < 1.0
    assert max(heights) < -30          # below the body
    assert feet['r3_foot'][0] > 40 and feet['l3_foot'][0] > 40     # front feet in front
    assert feet['r4_foot'][0] < -40 and feet['l4_foot'][0] < -40   # rear feet behind
    assert feet['r3_foot'][1] < -30 and feet['r4_foot'][1] < -30   # right feet on the right
    assert feet['l3_foot'][1] > 30 and feet['l4_foot'][1] > 30     # left feet on the left


@pytest.mark.parametrize('channel, lifted, foot', [
    (5, 120, 'r3_foot'),   # R3: 180 = down
    (4, 60, 'r4_foot'),    # R4: 0 = down
    (6, 60, 'l3_foot'),    # L3: 0 = down
    (7, 120, 'l4_foot'),   # L4: 180 = down
])
def test_lifting_a_foot_raises_it(robot, channel, lifted, foot):
    pose = list(STAND)
    pose[channel] = lifted
    assert feet_mm(robot, pose)[foot][2] > feet_mm(robot, STAND)[foot][2] + 10


@pytest.mark.parametrize('channel, forward, foot', [
    (0, 175, 'r3_foot'),   # R1: 175 = forward
    (1, 90, 'r4_foot'),    # R2: 5 = backward, so 90 is more forward than 45
    (2, 5, 'l3_foot'),     # L1: 5 = forward
    (3, 90, 'l4_foot'),    # L2: 175 = backward, so 90 is more forward than 135
])
def test_swinging_a_hip_forward_moves_its_foot_forward(robot, channel, forward, foot):
    pose = list(STAND)
    pose[channel] = forward
    assert feet_mm(robot, pose)[foot][0] > feet_mm(robot, STAND)[foot][0] + 3
