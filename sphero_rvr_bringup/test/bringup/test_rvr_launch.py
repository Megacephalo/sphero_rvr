"""Launch-description tests of rvr.launch.py: what starts, by argument. Nothing is executed."""

import importlib.util
import pathlib
import subprocess
from xml.etree import ElementTree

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
    # The robot model holds the camera, and odom -> base_link is the only path from odom.
    assert camera == {'camera_model': 'zed2i', 'camera_name': 'zed2i', 'publish_tf': 'false',
                      'publish_map_tf': 'false', 'publish_urdf': 'false'}
    nodes = {a.node_executable for a in actions if isinstance(a, Node)}
    assert {'ros2_control_node', 'robot_state_publisher', 'ekf_node'} <= nodes


def parents(module, monkeypatch, **overrides):
    """Expand the launch file; return {child link: parent link} of the robot model it publishes."""
    documents, process = [], module.xacro.process_file

    def spy(*args, **kwargs):
        documents.append(process(*args, **kwargs))
        return documents[-1]

    monkeypatch.setattr(module.xacro, 'process_file', spy)
    expand(module, **overrides)
    [document] = documents
    robot = ElementTree.fromstring(document.toxml())
    return {j.find('child').get('link'): j.find('parent').get('link')
            for j in robot.findall('joint')}


@needs_zed_wrapper
def test_camera_is_mounted_on_the_chassis_in_one_tf_tree(module, monkeypatch):
    tree = parents(module, monkeypatch)
    link, chain = 'zed2i_left_camera_optical_frame', []
    while link in tree:
        link = tree[link]
        chain.append(link)
    assert 'zed2i_camera_link' in chain and 'base_link' in chain


def test_model_without_the_camera_has_no_camera_links(module, monkeypatch):
    tree = parents(module, monkeypatch, use_camera='false')
    assert not [link for link in tree if link.startswith('zed2i')]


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
