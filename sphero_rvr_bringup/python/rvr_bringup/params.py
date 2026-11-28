"""Build controller and EKF parameters from the shared calibration file."""

import copy
import pathlib

import yaml


def _load(path):
    return yaml.safe_load(pathlib.Path(path).read_text())


def controller_parameters(controllers_file, calibration_file, use_ekf, prefix=''):
    """Controller parameters with calibration, frame prefix and odom-TF ownership applied."""
    params = copy.deepcopy(_load(controllers_file))
    cal = _load(calibration_file)
    ddc = params['diff_drive_controller']['ros__parameters']
    ddc['wheel_radius'] = float(cal['wheel_radius'])
    ddc['wheel_separation'] = float(cal['wheel_separation'])
    ddc['enable_odom_tf'] = not use_ekf
    ddc['base_frame_id'] = prefix + ddc['base_frame_id']
    ddc['left_wheel_names'] = [prefix + n for n in ddc['left_wheel_names']]
    ddc['right_wheel_names'] = [prefix + n for n in ddc['right_wheel_names']]
    imu = params['imu_sensor_broadcaster']['ros__parameters']
    imu['sensor_name'] = prefix + imu['sensor_name']
    imu['frame_id'] = prefix + imu['frame_id']
    return params


def ekf_parameters(ekf_file, prefix=''):
    params = copy.deepcopy(_load(ekf_file))
    node = params['ekf_filter_node']['ros__parameters']
    node['base_link_frame'] = prefix + node['base_link_frame']
    return params


def write_yaml(params, path):
    path = pathlib.Path(path)
    path.write_text(yaml.safe_dump(params, sort_keys=False))
    return str(path)
