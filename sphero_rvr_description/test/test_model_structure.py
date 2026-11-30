"""Structural tests of the robot description (spec: rvr-robot-description)."""

import math
import pathlib
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

MODEL_DIR = pathlib.Path(__file__).resolve().parents[1] / 'model'
RVR = MODEL_DIR / 'sphero_rvr.urdf.xacro'
WHOLE = MODEL_DIR / 'whole_model.urdf.xacro'
BACKENDS = {
    'real': 'sphero_rvr_hardware/RvrSystemHardware',
    'mock': 'mock_components/GenericSystem',
    'gazebo': 'gz_ros2_control/GazeboSimSystem',
    'isaac': 'topic_based_ros2_control/TopicBasedSystem',
}


def expand(path=RVR, **args):
    cmd = ['xacro', str(path)] + [f'{k}:={v}' for k, v in args.items()]
    return subprocess.run(cmd, capture_output=True, text=True)


def model(**args):
    result = expand(**args)
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout)


def check_urdf(xml_text, tmp_path):
    f = tmp_path / 'model.urdf'
    f.write_text(xml_text)
    return subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)


def ros2_control(root):
    blocks = root.findall('ros2_control')
    assert len(blocks) == 1
    return blocks[0]


def interface_names(block):
    names = set()
    for comp in block:
        if comp.tag in ('joint', 'sensor'):
            for iface in comp:
                if iface.tag.endswith('_interface'):
                    names.add((comp.get('name'), iface.tag, iface.get('name')))
    return names


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


needs_check_urdf = pytest.mark.skipif(shutil.which('check_urdf') is None,
                                      reason='check_urdf not installed')


@needs_check_urdf
@pytest.mark.parametrize('backend', sorted(BACKENDS))
def test_every_backend_expands_and_parses(backend, tmp_path):
    result = expand(hardware=backend)
    assert result.returncode == 0, result.stderr
    checked = check_urdf(result.stdout, tmp_path)
    assert checked.returncode == 0 and 'Error' not in checked.stderr, checked.stderr


def test_unknown_backend_is_rejected_with_allowed_values():
    result = expand(hardware='foo')
    assert result.returncode != 0
    assert 'real' in result.stderr and 'isaac' in result.stderr


@pytest.mark.parametrize('backend,plugin', sorted(BACKENDS.items()))
def test_backend_selects_hardware_plugin(backend, plugin):
    block = ros2_control(model(hardware=backend))
    assert block.find('hardware/plugin').text.strip() == plugin


def test_joint_and_interface_names_are_identical_across_backends():
    sets = [interface_names(ros2_control(model(hardware=b))) for b in BACKENDS]
    assert all(s == sets[0] for s in sets)
    assert ('left_wheel_joint', 'command_interface', 'velocity') in sets[0]
    assert ('imu', 'state_interface', 'angular_velocity.z') in sets[0]


def test_real_backend_takes_calibration_from_the_shared_file():
    params = {p.get('name'): p.text for p in
              ros2_control(model(hardware='real')).findall('hardware/param')}
    assert float(params['ticks_per_revolution']) == pytest.approx(1610.6)
    assert float(params['wheel_radius']) == pytest.approx(0.033)
    assert params['port'] == '/dev/ttyTHS1'
    assert params['io_thread_priority'] == '60'


def test_calibrated_values_can_be_overridden():
    params = {p.get('name'): p.text for p in
              ros2_control(model(hardware='real', ticks_per_revolution='1234')
                           ).findall('hardware/param')}
    assert params['ticks_per_revolution'] == '1234'


def test_the_camera_end_is_the_front_of_the_real_robot(tmp_path):
    def front_reversed(**args):
        block = ros2_control(model(hardware='real', **args))
        return block.find("hardware/param[@name='front_reversed']").text

    assert front_reversed() == 'true'
    plain = tmp_path / 'calibration.yaml'
    plain.write_text('ticks_per_revolution: 1610.6\nwheel_radius: 0.033\nwheel_separation: 0.18\n')
    assert front_reversed(calibration_file=plain) == 'false'


def test_driven_joints_carry_their_side():
    block = ros2_control(model())
    sides = {j.get('name'): j.find("param[@name='side']").text for j in block.findall('joint')}
    assert sides == {'left_wheel_joint': 'left', 'right_wheel_joint': 'right'}


def test_default_frame_names_are_ros_compliant():
    links = {link.get('name') for link in model().findall('link')}
    assert {'base_link', 'imu_link', 'left_wheel_link', 'right_wheel_link'} <= links
    assert all('+' not in name for name in links)


def test_prefix_is_applied_to_every_link_and_joint():
    root = model(prefix='rvr_')
    assert all(link.get('name').startswith('rvr_') for link in root.findall('link'))
    assert all(j.get('name').startswith('rvr_') for j in root.findall('joint'))


@pytest.mark.parametrize('joint', ['left_wheel_joint', 'right_wheel_joint'])
def test_positive_rotation_drives_forward(joint):
    j = next(x for x in model().findall('joint') if x.get('name') == joint)
    assert j.get('type') == 'continuous'
    assert j.find('parent').get('link') == 'base_link'
    rpy = [float(v) for v in j.find('origin').get('rpy', '0 0 0').split()]
    axis = [float(v) for v in j.find('axis').get('xyz').split()]
    rot = rpy_matrix(*rpy)
    axis_base = [sum(rot[r][c] * axis[c] for c in range(3)) for r in range(3)]
    assert axis_base == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)
    # omega along +y, contact point at -z: v = omega x r points to -x, pushing the robot to +x.


def test_rear_wheels_mimic_the_driven_wheel_on_their_side():
    joints = {j.get('name'): j for j in model().findall('joint')}
    for rear, front in (('rear_left_wheel_joint', 'left_wheel_joint'),
                        ('rear_right_wheel_joint', 'right_wheel_joint')):
        mimic = joints[rear].find('mimic')
        assert mimic.get('joint') == front
        assert float(mimic.get('multiplier', '1')) == 1.0


def test_real_backend_contains_no_gazebo_elements():
    assert model(hardware='real').findall('gazebo') == []


def test_gazebo_backend_uses_gz_ros2_control_not_diff_drive():
    plugins = [p.get('filename') for p in model(hardware='gazebo').iter('plugin')
               if p.get('filename')]
    assert 'gz_ros2_control-system' in plugins
    assert 'gz-sim-diff-drive-system' not in plugins


def test_gazebo_backend_exposes_the_standard_topics():
    plugin = next(p for p in model(hardware='gazebo').iter('plugin')
                  if p.get('filename') == 'gz_ros2_control-system')
    remaps = {r.text.strip() for r in plugin.iter('remapping')}
    assert '/diff_drive_controller/cmd_vel:=/cmd_vel' in remaps
    assert '/diff_drive_controller/odom:=/odom' in remaps
    assert '/imu_sensor_broadcaster/imu:=/imu/data' in remaps


def _has_package(name):
    return subprocess.run(['ros2', 'pkg', 'prefix', name], capture_output=True).returncode == 0


needs_zed_wrapper = pytest.mark.skipif(not _has_package('zed_wrapper'),
                                       reason='zed_wrapper not in the workspace')


@needs_check_urdf
@needs_zed_wrapper
def test_full_platform_parses_with_a_single_root(tmp_path):
    result = expand(WHOLE)
    assert result.returncode == 0, result.stderr
    checked = check_urdf(result.stdout, tmp_path)
    assert checked.returncode == 0 and 'Error' not in checked.stderr, checked.stderr
    assert 'root Link: base_link' in checked.stdout


@needs_zed_wrapper
def test_platform_has_housing_and_zed_wrapper_camera_links():
    links = {link.get('name') for link in model(path=WHOLE).iter('link')}
    assert {'housing_link', 'zed2i_camera_link', 'zed2i_left_camera_frame'} <= links


@needs_zed_wrapper
def test_camera_is_mounted_on_base_link_at_the_measured_offset():
    joints = [j for j in model(path=WHOLE).findall('joint')
              if j.find('child').get('link') == 'zed2i_camera_link']
    assert len(joints) == 1
    joint = joints[0]
    assert joint.find('parent').get('link') == 'base_link'
    xyz = [float(v) for v in joint.find('origin').get('xyz').split()]
    rpy = [float(v) for v in joint.find('origin').get('rpy').split()]
    assert xyz == pytest.approx([0.08, 0.0, 0.142])
    assert rpy == pytest.approx([0.0, 0.0, 0.0])


@needs_zed_wrapper
@pytest.mark.parametrize('hardware', ['real', 'mock'])
def test_platform_keeps_the_base_ros2_control_block(hardware):
    def control(root):
        block = root.find('ros2_control')
        block.tail = None
        return ET.tostring(block)
    assert control(model(path=WHOLE, hardware=hardware)) == control(model(hardware=hardware))
