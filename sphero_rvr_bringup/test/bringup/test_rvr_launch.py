"""Launch-description tests of rvr.launch.py: what starts, by argument. Nothing is executed."""

import importlib.util
import pathlib
import subprocess

from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[2]

needs_zed_wrapper = pytest.mark.skipif(
    subprocess.run(['ros2', 'pkg', 'prefix', 'zed_wrapper'], capture_output=True).returncode != 0,
    reason='zed_wrapper not in the workspace')


@pytest.fixture
def module():
    spec = importlib.util.spec_from_file_location('rvr_launch', PKG / 'launch' / 'rvr.launch.py')
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


def text(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def expand(module, **overrides):
    """Run the launch file's setup with its defaults plus overrides; return (context, actions)."""
    description = module.generate_launch_description()
    context = LaunchContext()
    for arg in description.get_launch_arguments():
        context.launch_configurations[arg.name] = overrides.get(
            arg.name, text(context, arg.default_value))
    [setup] = [e for e in description.entities if isinstance(e, OpaqueFunction)]
    return context, setup.execute(context)


def cameras(context, actions):
    found = []
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            action.launch_description_source.get_launch_description(context)
            assert action.launch_description_source.location.endswith('/zed_camera.launch.py')
            found.append({text(context, k): text(context, v) for k, v in action.launch_arguments})
    return found


@needs_zed_wrapper
def test_chassis_and_camera_start_by_default(module):
    context, actions = expand(module)
    [camera] = cameras(context, actions)
    params_file = camera.pop('ros_params_override_path')
    assert params_file.endswith('config/zed_camera.yaml')
    # map -> odom is left to SLAM; odom -> camera comes from the camera.
    assert camera == {'camera_model': 'zed2i', 'camera_name': 'zed2i', 'publish_map_tf': 'false'}
    nodes = {a.node_executable for a in actions if isinstance(a, Node)}
    assert {'ros2_control_node', 'robot_state_publisher', 'ekf_node'} <= nodes


def test_chassis_alone_on_request(module):
    context, actions = expand(module, use_camera='false')
    assert cameras(context, actions) == []
    assert 'ros2_control_node' in {a.node_executable for a in actions if isinstance(a, Node)}


def test_missing_zed_wrapper_says_how_to_start_without_it(module, monkeypatch):
    def missing(package):
        raise PackageNotFoundError(package)

    monkeypatch.setattr(module, 'get_package_share_directory', missing, raising=False)
    with pytest.raises(RuntimeError, match='use_camera:=false'):
        expand(module)
    expand(module, use_camera='false')  # needs no camera package


def test_camera_odometry_never_jumps():
    text_ = (PKG / 'config' / 'zed_camera.yaml').read_text()
    tracking = yaml.safe_load(text_)['/**']['ros__parameters']['pos_tracking']
    assert tracking['area_memory'] is False
    assert tracking['reset_odom_with_loop_closure'] is False
