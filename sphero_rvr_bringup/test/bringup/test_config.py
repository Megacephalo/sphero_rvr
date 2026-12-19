"""Tests for bringup configuration (spec: rvr-bringup)."""

import pathlib
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from rvr_bringup import params

PKG = pathlib.Path(__file__).resolve().parents[2]
CONTROLLERS = PKG / 'config' / 'controllers.yaml'
EKF = PKG / 'config' / 'ekf.yaml'
DESCRIPTION = PKG.parent / 'sphero_rvr_description'
CALIBRATION = DESCRIPTION / 'config' / 'calibration.yaml'


def ddc(merged):
    return merged['diff_drive_controller']['ros__parameters']


def test_controller_manager_runs_all_three_controllers():
    cm = yaml.safe_load(CONTROLLERS.read_text())['controller_manager']['ros__parameters']
    assert cm['diff_drive_controller']['type'] == 'diff_drive_controller/DiffDriveController'
    assert cm['joint_state_broadcaster']['type'] == \
        'joint_state_broadcaster/JointStateBroadcaster'
    assert cm['imu_sensor_broadcaster']['type'] == 'imu_sensor_broadcaster/IMUSensorBroadcaster'


def test_diff_drive_uses_driven_joints_and_watchdog():
    p = ddc(yaml.safe_load(CONTROLLERS.read_text()))
    assert p['left_wheel_names'] == ['left_wheel_joint']
    assert p['right_wheel_names'] == ['right_wheel_joint']
    assert p['cmd_vel_timeout'] == pytest.approx(0.5)


def test_diff_drive_takes_timestamped_commands():
    assert ddc(yaml.safe_load(CONTROLLERS.read_text()))['use_stamped_vel'] is True


def test_calibration_is_merged_into_the_controller():
    merged = params.controller_parameters(CONTROLLERS, CALIBRATION, use_ekf=False)
    cal = yaml.safe_load(CALIBRATION.read_text())
    assert ddc(merged)['wheel_radius'] == pytest.approx(cal['wheel_radius'])
    assert ddc(merged)['wheel_separation'] == pytest.approx(cal['wheel_separation'])


def test_changing_the_calibration_file_updates_controller_and_urdf(tmp_path):
    cal = yaml.safe_load(CALIBRATION.read_text())
    cal['wheel_radius'] = 0.04
    custom = tmp_path / 'calibration.yaml'
    custom.write_text(yaml.safe_dump(cal))
    merged = params.controller_parameters(CONTROLLERS, custom, use_ekf=False)
    assert ddc(merged)['wheel_radius'] == pytest.approx(0.04)
    urdf = subprocess.run(['xacro', str(DESCRIPTION / 'model' / 'sphero_rvr.urdf.xacro'),
                           f'calibration_file:={custom}'], capture_output=True, text=True)
    assert urdf.returncode == 0, urdf.stderr
    hw = {p.get('name'): p.text for p in ET.fromstring(urdf.stdout).iter('param')}
    assert float(hw['wheel_radius']) == pytest.approx(0.04)


@pytest.mark.parametrize('use_ekf,controller_tf', [(True, False), (False, True)])
def test_exactly_one_node_owns_the_odom_transform(use_ekf, controller_tf):
    merged = params.controller_parameters(CONTROLLERS, CALIBRATION, use_ekf=use_ekf)
    assert ddc(merged)['enable_odom_tf'] is controller_tf
    ekf = params.ekf_parameters(EKF, prefix='')
    assert ekf['ekf_filter_node']['ros__parameters']['publish_tf'] is True


def test_prefix_is_applied_to_frames():
    merged = params.controller_parameters(CONTROLLERS, CALIBRATION, use_ekf=True, prefix='rvr_')
    assert ddc(merged)['base_frame_id'] == 'rvr_base_link'
    assert ddc(merged)['left_wheel_names'] == ['rvr_left_wheel_joint']
    imu = merged['imu_sensor_broadcaster']['ros__parameters']
    assert imu['sensor_name'] == 'rvr_imu' and imu['frame_id'] == 'rvr_imu_link'
    ekf = params.ekf_parameters(EKF, prefix='rvr_')['ekf_filter_node']['ros__parameters']
    assert ekf['base_link_frame'] == 'rvr_base_link'


def test_ekf_fuses_wheel_vx_and_vyaw_with_imu_vyaw_weighted_higher():
    ekf = yaml.safe_load(EKF.read_text())['ekf_filter_node']['ros__parameters']
    assert ekf['two_d_mode'] is True
    odom, imu = ekf['odom0_config'], ekf['imu0_config']
    # [x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az]
    assert [i for i, v in enumerate(odom) if v] == [6, 11]
    assert [i for i, v in enumerate(imu) if v] == [11]
    controllers = yaml.safe_load(CONTROLLERS.read_text())
    wheel_vyaw = ddc(controllers)['twist_covariance_diagonal'][5]
    imu_vyaw = controllers['imu_sensor_broadcaster']['ros__parameters'][
        'static_covariance_angular_velocity'][8]
    assert imu_vyaw < wheel_vyaw


def test_written_parameter_file_round_trips(tmp_path):
    out = params.write_yaml(params.controller_parameters(CONTROLLERS, CALIBRATION, True),
                            tmp_path / 'merged.yaml')
    assert yaml.safe_load(pathlib.Path(out).read_text())['diff_drive_controller']
