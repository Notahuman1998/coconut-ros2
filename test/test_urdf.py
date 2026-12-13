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


def _origin(element):
    """An element's <origin> as a 4x4 transform."""
    origin = element.find('origin')
    m = np.eye(4)
    m[:3, :3] = _rpy(*[float(v) for v in origin.get('rpy', '0 0 0').split()])
    m[:3, 3] = [float(v) for v in origin.get('xyz').split()]
    return m


def link_pose(robot, link, pose_deg):
    """A link's frame in base_link (metres) for a pose in servo degrees (channel order)."""
    joint = next((j for j in robot.findall('joint') if j.find('child').get('link') == link), None)
    if joint is None:
        return np.eye(4)
    m = _origin(joint)
    if joint.get('type') == 'revolute':
        spin = np.eye(4)
        spin[:3, :3] = _about([float(v) for v in joint.find('axis').get('xyz').split()],
                              math.radians(dict(zip(NAMES, pose_deg))[joint.get('name')]))
        m = m @ spin
    return link_pose(robot, joint.find('parent').get('link'), pose_deg) @ m


def feet_mm(robot, pose_deg):
    """Foot positions in base_link (mm) for a pose in servo degrees (channel order)."""
    return {f: link_pose(robot, f, pose_deg)[:3, 3] * 1000
            for f in ['r3_foot', 'l3_foot', 'r4_foot', 'l4_foot']}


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


# --- Visuals: the real 3D-printed parts ----------------------------------------------------
# Legs: Sesame's STLs (millimetres). Body: Oreo's housing (metres, already placed as assembled).

MESH_DIR = XACRO_FILE.parent.parent / 'meshes'
PREFIX = 'package://coconut_ros2/meshes/'
PARTS = {
    'base_link': ['oreo/middle_block.stl'],
    'bottom_cover': ['oreo/bottom_cover.stl'], 'top_shell': ['oreo/top_shell.stl'],
    'neck_base': ['oreo/neck_base.stl'],
    'r1_link': ['R1-v117.stl'], 'r2_link': ['R2-v117.stl'],
    'l1_link': ['L1-v117.stl'], 'l2_link': ['L2-v117.stl'],
    'r3_link': ['R3-v117.stl'], 'r4_link': ['R4-v117.stl'],
    'l3_link': ['L3-v117.stl'], 'l4_link': ['L4-v117.stl'],
}
HIPS = ['R1', 'R2', 'L1', 'L2']


def mesh_visuals(robot, link_name):
    link = next(l for l in robot.findall('link') if l.get('name') == link_name)
    return [v for v in link.findall('visual') if v.find('geometry/mesh') is not None]


def mesh_points_m(visual):
    """The mesh's vertices in its link frame, in metres (binary STL, scaled as the URDF says)."""
    mesh = visual.find('geometry/mesh')
    data = (MESH_DIR / mesh.get('filename')[len(PREFIX):]).read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    triangles = np.frombuffer(data[84:84 + 50 * count],
                              dtype=[('normal', '<3f4'), ('corners', '<9f4'), ('extra', '<u2')])
    points = triangles['corners'].reshape(-1, 3).astype(float)
    points = points * [float(v) for v in mesh.get('scale', '1 1 1').split()]
    origin = visual.find('origin')
    rotation = _rpy(*[float(v) for v in origin.get('rpy').split()])
    return points @ rotation.T + [float(v) for v in origin.get('xyz').split()]


def joint_xyz(robot, name):
    joint = next(j for j in robot.findall('joint') if j.get('name') == name)
    return np.array([float(v) for v in joint.find('origin').get('xyz').split()])


def test_each_part_shows_its_printed_mesh(robot):
    for link, files in PARTS.items():
        meshes = [v.find('geometry/mesh') for v in mesh_visuals(robot, link)]
        assert [m.get('filename') for m in meshes] == [PREFIX + f for f in files], link


@pytest.mark.parametrize('link', sorted(PARTS))
def test_every_part_is_robot_sized(robot, link):
    # Sesame's STLs are in mm, Oreo's in metres: a wrong scale makes a part 1000 times off.
    for visual in mesh_visuals(robot, link):
        size = np.ptp(mesh_points_m(visual), axis=0).max()
        assert 0.01 < size < 0.15, (link, size)


def test_every_mesh_file_is_shipped_and_used():
    used = sorted(f for files in PARTS.values() for f in files)
    assert sorted(p.relative_to(MESH_DIR).as_posix() for p in MESH_DIR.rglob('*.stl')) == used


# A visual origin that is wrong or mirrored puts a part centimetres away from its joints.

@pytest.mark.parametrize('hip, foot_joint', [('R1', 'R3'), ('R2', 'R4'), ('L1', 'L3'), ('L2', 'L4')])
def test_hip_part_reaches_both_of_its_servos(robot, hip, foot_joint):
    points = mesh_points_m(mesh_visuals(robot, hip.lower() + '_link')[0])
    for servo in [np.zeros(3), joint_xyz(robot, foot_joint)]:
        assert np.linalg.norm(points - servo, axis=1).min() < 0.006, (hip, servo)


@pytest.mark.parametrize('shin', ['R3', 'R4', 'L3', 'L4'])
def test_shin_part_ends_at_its_foot(robot, shin):
    points = mesh_points_m(mesh_visuals(robot, shin.lower() + '_link')[0])
    foot = joint_xyz(robot, shin.lower() + '_foot_fixed')
    assert np.linalg.norm(points - foot, axis=1).min() < 0.003


def test_every_link_has_one_colour(robot):
    # RViz2 paints every visual of a link with its first visual's material,
    # so parts of another colour need a link of their own.
    for link in robot.findall('link'):
        colours = {v.find('material').get('name') for v in link.findall('visual')}
        assert len(colours) <= 1, link.get('name')


def body_part_points_m(robot, link_name):
    """A body part's mesh vertices in base_link (the other body parts hang off it by fixed joints)."""
    points = mesh_points_m(mesh_visuals(robot, link_name)[0])
    if link_name == 'base_link':
        return points
    joint = next(j for j in robot.findall('joint') if j.find('child').get('link') == link_name)
    assert joint.get('type') == 'fixed' and joint.find('parent').get('link') == 'base_link'
    origin = joint.find('origin')
    rotation = _rpy(*[float(v) for v in origin.get('rpy').split()])
    return points @ rotation.T + [float(v) for v in origin.get('xyz').split()]


def test_hips_sit_where_oreos_middle_block_holds_their_servos(robot):
    # Coconut's hip servos sit in Oreo's middle block, further apart than in Sesame's frame.
    # Fitting Sesame's hip part onto Oreo's assembled femurs gives 81.8 mm (front-rear) and
    # 76.4 mm (left-right) between the servo shafts; a caliper on the real robot says ~80 mm.
    hip = {h: joint_xyz(robot, h) for h in HIPS}
    for a, b, mm in [('R1', 'R2', 81.8), ('L1', 'L2', 81.8), ('R1', 'L1', 76.4), ('R2', 'L2', 76.4)]:
        assert np.linalg.norm(hip[a] - hip[b]) * 1000 == pytest.approx(mm, abs=0.5), (a, b)
    block = body_part_points_m(robot, 'base_link')
    for name, p in hip.items():   # inside the middle block's footprint
        assert np.all(block.min(axis=0)[:2] < p[:2]) and np.all(p[:2] < block.max(axis=0)[:2]), name


def test_body_parts_stack_up_centred_on_the_hips(robot):
    bottom, block, top, neck = [body_part_points_m(robot, l)
                                for l in ['bottom_cover', 'base_link', 'top_shell', 'neck_base']]
    body = np.vstack([bottom, block, top, neck])
    hips = np.array([joint_xyz(robot, h) for h in HIPS])
    centre = (body.min(axis=0) + body.max(axis=0)) / 2
    assert np.allclose(centre[:2], hips[:, :2].mean(axis=0), atol=0.003)
    assert bottom[:, 2].max() <= block[:, 2].min() + 0.001   # bottom cover under the middle block
    assert block[:, 2].max() <= top[:, 2].min() + 0.001      # top shell on top of it
    assert neck[:, 2].max() > top[:, 2].max()                # neck base on top of everything


# --- Servo bodies: MG90S, drawn from simple shapes ------------------------------------------
# The hip servos sit in the middle block and don't turn with the leg; the knee servos sit in
# each shin's cage and turn with it. Every shaft must lie on its joint axis, or the leg would
# visibly turn about a point beside the spline.

SERVO_HOLDER = {'R1': 'base_link', 'R2': 'base_link', 'L1': 'base_link', 'L2': 'base_link',
                'R4': 'r4_link', 'R3': 'r3_link', 'L3': 'l3_link', 'L4': 'l4_link'}
POSES = {'stand': STAND, 'all 90': [90] * 8, 'knees 90': [135, 45, 45, 135, 90, 90, 90, 90]}
CASE_CENTRE = [0.00515, 0, -0.01875, 1]   # in the servo's frame (origin = spline tip)


def servo_joint(robot, channel):
    return next(j for j in robot.findall('joint')
                if j.find('child').get('link') == channel.lower() + '_servo')


def joint_axis(robot, name, pose_deg):
    """A revolute joint's axis in base_link: a point on it and its direction."""
    joint = next(j for j in robot.findall('joint') if j.get('name') == name)
    frame = link_pose(robot, joint.find('parent').get('link'), pose_deg) @ _origin(joint)
    return frame[:3, 3], frame[:3, :3] @ [float(v) for v in joint.find('axis').get('xyz').split()]


@pytest.mark.parametrize('channel', NAMES)
def test_each_servo_body_sits_in_the_part_that_holds_it(robot, channel):
    joint = servo_joint(robot, channel)
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == SERVO_HOLDER[channel]


@pytest.mark.parametrize('pose', sorted(POSES))
@pytest.mark.parametrize('channel', NAMES)
def test_servo_shaft_lies_on_its_joint_axis(robot, channel, pose):
    servo = link_pose(robot, channel.lower() + '_servo', POSES[pose])
    point, axis = joint_axis(robot, channel, POSES[pose])
    tip, shaft = servo[:3, 3], servo[:3, 2]
    off_axis = (tip - point) - np.dot(tip - point, axis) * axis
    assert np.linalg.norm(off_axis) < 0.0005             # the spline tip is on the axis
    assert abs(np.dot(shaft, axis)) > 0.9999             # and the shaft along it
    assert 0.002 < np.linalg.norm(tip - point) < 0.006   # next to this joint, not another one


def servo_box_mm(robot, link_name):
    """The bounding box of a servo's simple shapes in its own frame, in mm."""
    link = next(l for l in robot.findall('link') if l.get('name') == link_name)
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for visual in link.findall('visual'):
        assert visual.find('origin').get('rpy') == '0 0 0'   # cylinders stand along the shaft
        centre = np.array([float(v) for v in visual.find('origin').get('xyz').split()])
        box, cylinder = visual.find('geometry/box'), visual.find('geometry/cylinder')
        if box is not None:
            half = np.array([float(v) for v in box.get('size').split()]) / 2
        else:
            r = float(cylinder.get('radius'))
            half = np.array([r, r, float(cylinder.get('length')) / 2])
        lo, hi = np.minimum(lo, centre - half), np.maximum(hi, centre + half)
    return lo * 1000, hi * 1000


@pytest.mark.parametrize('channel', NAMES)
def test_servo_body_is_an_mg90s(robot, channel):
    # 32.1 mm long with its mounting tabs, 12.2 wide, 30 tall up to the spline tip (the origin)
    lo, hi = servo_box_mm(robot, channel.lower() + '_servo')
    assert hi - lo == pytest.approx([32.1, 12.2, 30.0], abs=0.1)
    assert hi[2] == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('channel', HIPS)
def test_hip_servo_lies_in_the_middle_block(robot, channel):
    servo = link_pose(robot, channel.lower() + '_servo', STAND)
    case = (servo @ CASE_CENTRE)[:3]
    block = body_part_points_m(robot, 'base_link')
    assert np.all(block.min(axis=0)[:2] < case[:2]) and np.all(case[:2] < block.max(axis=0)[:2])
    assert abs(case[0]) < abs(servo[0, 3])   # the case reaches toward the body's centre


@pytest.mark.parametrize('channel', ['R3', 'R4', 'L3', 'L4'])
def test_knee_servo_sits_in_its_shin_cage(robot, channel):
    shin = mesh_points_m(mesh_visuals(robot, channel.lower() + '_link')[0])
    case = (_origin(servo_joint(robot, channel)) @ CASE_CENTRE)[:3]
    assert np.all(shin.min(axis=0) < case) and np.all(case < shin.max(axis=0))
    foot = joint_xyz(robot, channel.lower() + '_foot_fixed')       # in the shin's frame, knee at 0
    assert np.linalg.norm(case - foot) < np.linalg.norm(foot) - 0.005   # the case hangs toward the foot
