"""Tests for the Zenoh setup script (robot = standalone router, laptop = router dialling the robot)."""

import os
import pathlib
import subprocess

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / 'scripts' / 'setup_zenoh.sh'


def run(*args, env=None):
    return subprocess.run(['bash', str(SCRIPT), *args], capture_output=True, text=True, env=env)


def unit_entries(text, key):
    return [line.split('=', 1)[1] for line in text.splitlines() if line.startswith(key + '=')]


def config_override(text):
    env = [e.strip('"') for e in unit_entries(text, 'Environment')]
    overrides = [e.split('=', 1)[1] for e in env if e.startswith('ZENOH_CONFIG_OVERRIDE=')]
    assert len(overrides) == 1, text
    return overrides[0].replace('\\"', '"').split(';')


def test_robot_router_listens_on_ipv4_and_dials_nobody():
    out = run('--print', 'robot')
    assert out.returncode == 0, out.stderr
    assert 'ros2 run rmw_zenoh_cpp rmw_zenohd' in ' '.join(unit_entries(out.stdout, 'ExecStart'))
    assert unit_entries(out.stdout, 'Restart') == ['on-failure']
    override = config_override(out.stdout)
    assert 'listen/endpoints=["tcp/0.0.0.0:7447"]' in override
    assert not any(o.startswith('connect/') for o in override)


def test_laptop_router_also_dials_the_robot():
    out = run('--print', 'laptop', '10.42.50.10')
    assert out.returncode == 0, out.stderr
    override = config_override(out.stdout)
    assert 'listen/endpoints=["tcp/0.0.0.0:7447"]' in override
    assert 'connect/endpoints=["tcp/10.42.50.10:7447"]' in override


def test_router_starts_after_the_network_and_runs_as_a_user():
    out = run('--print', 'robot')
    assert 'network-online.target' in unit_entries(out.stdout, 'After')
    users = unit_entries(out.stdout, 'User')
    assert users and users[0] and users[0] != 'root'


def test_laptop_without_robot_address_is_rejected():
    out = run('--print', 'laptop')
    assert out.returncode != 0
    assert 'usage' in out.stderr.lower()


def test_unknown_role_is_rejected():
    out = run('--print', 'server', '10.42.50.10')
    assert out.returncode != 0
    assert 'usage' in out.stderr.lower()


def test_print_env_sets_zenoh_and_the_shared_domain():
    out = run('--print-env')
    assert out.returncode == 0, out.stderr
    lines = out.stdout.splitlines()
    assert 'export RMW_IMPLEMENTATION=rmw_zenoh_cpp' in lines
    assert 'export ROS_DOMAIN_ID=10' in lines


def test_dump_versions_lists_ros_humble_packages(tmp_path):
    fake = tmp_path / 'dpkg-query'
    fake.write_text('#!/usr/bin/env bash\n'
                    'echo "args: $*" >&2\n'
                    'printf "ros-humble-rclcpp 16.0.21-1jammy.1\\nros-humble-rmw 6.1.4-1jammy.1\\n"\n')
    fake.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}')
    out = run('--dump-versions', env=env)
    assert out.returncode == 0, out.stderr
    assert out.stdout.splitlines() == ['ros-humble-rclcpp 16.0.21-1jammy.1',
                                       'ros-humble-rmw 6.1.4-1jammy.1']
    assert 'ros-humble-*' in out.stderr  # only ROS packages are queried
