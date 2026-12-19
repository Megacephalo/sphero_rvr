"""Tests for the host version-parity check (laptop vs robot `ros-humble-*` packages)."""

import pathlib
import subprocess

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / 'scripts' / 'check_ros_versions.sh'


def compare(tmp_path, a_lines, b_lines):
    a = tmp_path / 'laptop.txt'
    b = tmp_path / 'robot.txt'
    a.write_text(''.join(line + '\n' for line in a_lines))
    b.write_text(''.join(line + '\n' for line in b_lines))
    return subprocess.run(['bash', str(SCRIPT), str(a), str(b)], capture_output=True, text=True)


def test_same_upstream_version_with_different_build_dates_passes(tmp_path):
    out = compare(tmp_path,
                  ['ros-humble-rclcpp 16.0.21-1jammy.20260907.1'],
                  ['ros-humble-rclcpp 16.0.21-1jammy.20261105.2'])
    assert out.returncode == 0, out.stdout + out.stderr
    assert 'ros-humble-rclcpp' not in out.stdout


def test_upstream_version_mismatch_fails_and_names_both_versions(tmp_path):
    out = compare(tmp_path,
                  ['ros-humble-rclcpp 16.0.19-1jammy.20260304.1'],
                  ['ros-humble-rclcpp 16.0.21-1jammy.20260907.1'])
    assert out.returncode != 0
    assert 'ros-humble-rclcpp 16.0.19 16.0.21' in out.stdout


def test_package_on_one_host_only_is_reported_but_does_not_fail(tmp_path):
    out = compare(tmp_path,
                  ['ros-humble-rclcpp 16.0.21-1jammy.1', 'ros-humble-rviz2 11.2.20-1jammy.1'],
                  ['ros-humble-rclcpp 16.0.21-1jammy.2', 'ros-humble-zed-msgs 5.0.0-1jammy.1'])
    assert out.returncode == 0, out.stdout + out.stderr
    assert 'ros-humble-rviz2' in out.stdout
    assert 'ros-humble-zed-msgs' in out.stdout
    assert 'only on' in out.stdout.lower()


def test_missing_arguments_print_usage(tmp_path):
    out = subprocess.run(['bash', str(SCRIPT)], capture_output=True, text=True)
    assert out.returncode != 0
    assert 'usage' in out.stderr.lower()
