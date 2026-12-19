"""Tests for the calibration procedure (spec: rvr-odometry-validation)."""

import csv
import math
import pathlib

import pytest
import yaml

from rvr_characterise import calibration as cal

DATA = pathlib.Path(__file__).resolve().parent / 'data'
BENCH_OAB = [DATA / f'bench_oab{i}.csv' for i in (1, 2, 3)]
BENCH_SPIN = DATA / 'bench_spin1.csv'


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['host_time', 'left', 'right', 'loc_x', 'loc_y', 'yaw',
                                          'decode_errors'])
        w.writeheader()
        for r in rows:
            w.writerow(r)
    return path


def spin_rows(turn_deg, track_m, tpm=7767.7, n=50):
    """Synthetic in-place spin: tracks move +/- track_m, IMU yaw turns turn_deg."""
    rows = []
    for i in range(n + 1):
        f = i / n
        yaw = ((turn_deg * f + 180.0) % 360.0) - 180.0
        rows.append({'host_time': f * 4.0, 'left': int(-track_m * f * tpm),
                     'right': int(track_m * f * tpm), 'loc_x': 0, 'loc_y': 0, 'yaw': yaw,
                     'decode_errors': 0})
    return rows


def test_ticks_per_metre_from_recorded_bench_runs():
    result = cal.ticks_per_metre_from_out_and_back(BENCH_OAB)
    assert result.value == pytest.approx(7767.7, abs=1.0)
    assert result.trials == 6
    assert result.stdev < 10.0


def test_ticks_per_revolution_at_nominal_radius():
    tpm = cal.Estimate(7767.7, 0.0, 6)
    assert cal.ticks_per_revolution(tpm, 0.033).value == pytest.approx(1610.6, abs=0.1)


def test_effective_wheel_radius_from_measured_straight_runs(tmp_path):
    # 2.00 m measured while the encoders report 2.02 m at the nominal radius.
    tpr, nominal_r = 1610.6, 0.033
    ticks = 2.02 / (2 * math.pi * nominal_r) * tpr
    run = write_csv(tmp_path / 'straight.csv', [
        {'host_time': 0, 'left': 0, 'right': 0, 'loc_x': 0, 'loc_y': 0, 'yaw': 0,
         'decode_errors': 0},
        {'host_time': 10, 'left': int(ticks), 'right': int(ticks), 'loc_x': 0, 'loc_y': 2.02,
         'yaw': 0, 'decode_errors': 0}])
    r = cal.effective_wheel_radius([(run, 2.00)], tpr)
    assert r.value == pytest.approx(nominal_r * 2.00 / 2.02, rel=1e-3)


def test_wheel_separation_from_spins_with_external_turn_count(tmp_path):
    # One full turn measured externally; tracks moved +/-0.6 m -> separation 1.2 / (2*pi).
    run = write_csv(tmp_path / 'spin.csv', spin_rows(360.0, 0.6))
    sep = cal.wheel_separation([(run, 1.0)], ticks_per_m=7767.7)
    assert sep.value == pytest.approx(1.2 / (2 * math.pi), rel=1e-3)


def test_recorded_bench_spin_is_rejected_as_not_on_the_floor():
    with pytest.raises(cal.NotOnFloor):
        cal.wheel_separation([(BENCH_SPIN, 1.0)], ticks_per_m=7767.7)


def test_synthetic_spin_without_imu_rotation_is_rejected(tmp_path):
    run = write_csv(tmp_path / 'lifted.csv', spin_rows(0.0, 0.6))
    with pytest.raises(cal.NotOnFloor):
        cal.wheel_separation([(run, 1.0)], ticks_per_m=7767.7)


def test_calibration_file_contains_values_and_statistics(tmp_path):
    out = tmp_path / 'calibration.yaml'
    cal.write_calibration(out, tpr=cal.Estimate(1610.6, 1.1, 6),
                          radius=cal.Estimate(0.0327, 0.0001, 5),
                          separation=cal.Estimate(0.21, 0.004, 3))
    data = yaml.safe_load(out.read_text())
    assert data['ticks_per_revolution'] == pytest.approx(1610.6)
    assert data['wheel_radius'] == pytest.approx(0.0327)
    assert data['wheel_separation'] == pytest.approx(0.21)
    assert data['statistics']['wheel_separation'] == {'trials': 3, 'stdev': 0.004}


def test_recalibrating_keeps_which_end_is_the_front(tmp_path):
    out = tmp_path / 'calibration.yaml'
    out.write_text('wheel_radius: 0.05\nfront_reversed: true\n')
    cal.write_calibration(out, tpr=cal.Estimate(1610.6, 1.1, 6),
                          radius=cal.Estimate(0.0327, 0.0001, 5),
                          separation=cal.Estimate(0.21, 0.004, 3))
    data = yaml.safe_load(out.read_text())
    assert data['front_reversed'] is True
    assert data['wheel_radius'] == pytest.approx(0.0327)


def test_calibrate_command_writes_the_file_without_a_serial_port(tmp_path):
    from rvr_characterise import cli
    spin = write_csv(tmp_path / 'spin.csv', spin_rows(360.0, 0.6))
    out = tmp_path / 'calibration.yaml'
    argv = ['calibrate', '--out-and-back'] + [str(p) for p in BENCH_OAB] + [
        '--spin', f'{spin}:1', '--output', str(out)]
    assert cli.main(argv) == 0
    data = yaml.safe_load(out.read_text())
    assert data['ticks_per_revolution'] == pytest.approx(1610.6, abs=0.5)
    assert data['wheel_radius'] == pytest.approx(0.033)          # nominal: no straight runs
    assert data['statistics']['wheel_radius']['trials'] == 0
    assert data['wheel_separation'] == pytest.approx(1.2 / (2 * math.pi), rel=1e-3)


def test_calibrate_command_reports_a_lifted_robot(tmp_path, capsys):
    from rvr_characterise import cli
    out = tmp_path / 'calibration.yaml'
    argv = ['calibrate', '--out-and-back', str(BENCH_OAB[0]), '--spin', f'{BENCH_SPIN}:1',
            '--output', str(out)]
    assert cli.main(argv) == 2
    assert 'not on the floor' in capsys.readouterr().err
    assert not out.exists()
