"""Static checks on the AQUA-SENTINEL robot model (Milestone 2)."""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG, 'urdf', 'aqua_sentinel.urdf.xacro')
CONTROLLERS = os.path.join(PKG, 'config', 'controllers.yaml')

WHEELS = [f'{pos}_{side}_wheel' for side in ('left', 'right') for pos in ('front', 'middle', 'rear')]
SENSOR_FRAMES = ['imu_link', 'lidar_link', 'camera_link', 'thermal_link', 'gas_sensor_link',
                 'env_sensor_link', 'water_level_link', 'sonar_front_link', 'sonar_rear_link',
                 'sonar_left_link', 'sonar_right_link']


def run_xacro(*args):
    out = subprocess.run(['xacro', XACRO, f'controllers_file:={CONTROLLERS}', *args],
                         capture_output=True, text=True, check=True)
    return out.stdout


@pytest.fixture(scope='module')
def urdf():
    return ET.fromstring(run_xacro())


def links(root):
    return {l.get('name'): l for l in root.findall('link')}


def joints(root):
    return {j.get('name'): j for j in root.findall('joint')}


def test_check_urdf_accepts_model(tmp_path):
    f = tmp_path / 'aqua.urdf'
    f.write_text(run_xacro())
    res = subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    assert "root Link: base_link" in res.stdout


def test_six_driven_wheels(urdf):
    j = joints(urdf)
    for w in WHEELS:
        jt = j[f'{w}_joint']
        assert jt.get('type') == 'continuous'
        assert jt.find('axis').get('xyz') == '0 1 0'


def test_suspension_joints_are_limited_and_sprung(urdf):
    j = joints(urdf)
    for side in ('left', 'right'):
        for part in ('rocker', 'bogie'):
            jt = j[f'{part}_{side}_joint']
            assert jt.get('type') == 'revolute'
            lim = jt.find('limit')
            assert float(lim.get('lower')) < 0 < float(lim.get('upper'))
            assert float(jt.find('dynamics').get('damping')) > 0
    springs = [g for g in urdf.findall('gazebo') if g.find('springStiffness') is not None]
    assert len(springs) == 4
    assert all(float(g.find('springStiffness').text) > 0 for g in springs)


def test_every_link_has_positive_mass_and_valid_inertia(urdf):
    j = joints(urdf)
    child_joint = {jt.find('child').get('link'): jt for jt in j.values()}
    for name, link in links(urdf).items():
        inert = link.find('inertial')
        if inert is None:
            # pure frames (optical frames) are allowed: no geometry, fixed to their parent
            assert link.find('visual') is None and link.find('collision') is None, f'{name} has geometry but no inertial'
            assert child_joint[name].get('type') == 'fixed', f'{name} has no inertial and is not fixed'
            continue
        m = float(inert.find('mass').get('value'))
        assert m > 0, name
        i = inert.find('inertia')
        ixx, iyy, izz = (float(i.get(k)) for k in ('ixx', 'iyy', 'izz'))
        assert min(ixx, iyy, izz) > 0, name
        # triangle inequality for a physical inertia tensor
        assert ixx + iyy >= izz - 1e-9 and iyy + izz >= ixx - 1e-9 and ixx + izz >= iyy - 1e-9, name


def test_total_mass_is_plausible(urdf):
    total = sum(float(l.find('inertial/mass').get('value')) for l in links(urdf).values()
                if l.find('inertial') is not None)
    assert 30.0 < total < 45.0, total


def test_all_sensor_frames_present(urdf):
    names = links(urdf)
    missing = [s for s in SENSOR_FRAMES if s not in names]
    assert not missing, missing


def test_all_wheels_touch_the_same_ground_plane():
    """Forward kinematics at zero suspension angle: every wheel bottom at the same height."""
    import numpy as np
    root = ET.fromstring(run_xacro())
    j = joints(root)

    def origin(jt):
        o = jt.find('origin')
        return np.array([float(v) for v in o.get('xyz').split()])

    parent_of = {jt.find('child').get('link'): jt for jt in j.values()}
    radius = float(links(root)['front_left_wheel'].find('collision/geometry/cylinder').get('radius'))
    bottoms = []
    for w in WHEELS:
        p, link = np.zeros(3), w
        while link in parent_of:
            jt = parent_of[link]
            p = p + origin(jt)  # all origins in this chain have zero rotation
            link = jt.find('parent').get('link')
        bottoms.append(p[2] - radius)
    assert max(bottoms) - min(bottoms) < 1e-6, bottoms
    assert math.isclose(bottoms[0], -0.32, abs_tol=1e-6)


def test_ros2_control_block_lists_all_joints(urdf):
    rc = urdf.find('ros2_control')
    assert rc is not None
    names = {j.get('name') for j in rc.findall('joint')}
    assert {f'{w}_joint' for w in WHEELS} <= names
    assert {'rocker_left_joint', 'rocker_right_joint', 'bogie_left_joint', 'bogie_right_joint'} <= names


def test_prefix_namespaces_every_link_and_joint():
    root = ET.fromstring(run_xacro('prefix:=r2_', 'use_sim:=false'))
    assert all(n.startswith('r2_') for n in links(root))
    assert all(n.startswith('r2_') for n in joints(root))


def _sensors(root):
    return {s.get('name'): s for g in root.findall('gazebo') for s in g.findall('sensor')}


def test_all_gazebo_sensors_declared(urdf):
    s = _sensors(urdf)
    expected = {'lidar_3d': 'gpu_lidar', 'lidar_2d': 'gpu_lidar', 'rgbd': 'rgbd_camera',
                'thermal': 'thermal_camera', 'imu': 'imu', 'sonar_front': 'gpu_lidar',
                'sonar_rear': 'gpu_lidar', 'sonar_left': 'gpu_lidar', 'sonar_right': 'gpu_lidar'}
    for name, typ in expected.items():
        assert name in s, f'missing sensor {name}'
        assert s[name].get('type') == typ, name


def test_sensor_frame_ids_exist_as_links(urdf):
    names = links(urdf)
    for name, s in _sensors(urdf).items():
        fid = s.find('gz_frame_id')
        assert fid is not None, f'{name} has no gz_frame_id'
        assert fid.text in names, f'{name} frame {fid.text} is not a link'


def test_optical_frames_follow_rep103(urdf):
    j = joints(urdf)
    for cam in ('camera', 'thermal'):
        rpy = [float(v) for v in j[f'{cam}_optical_joint'].find('origin').get('rpy').split()]
        assert rpy == pytest.approx([-math.pi / 2, 0.0, -math.pi / 2])
