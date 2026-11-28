"""Tests for the chrony setup script (laptop = server, robot = client)."""

import pathlib
import subprocess

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / 'scripts' / 'setup_chrony.sh'


def render(*args):
    return subprocess.run(['bash', str(SCRIPT), '--print', *args], capture_output=True, text=True)


def directives(text):
    return [line.split() for line in text.splitlines() if line and not line.startswith('#')]


def test_server_serves_the_robot_subnet_even_without_internet():
    out = render('server', '10.42.50.0/24')
    assert out.returncode == 0, out.stderr
    d = directives(out.stdout)
    assert ['allow', '10.42.50.0/24'] in d
    assert ['local', 'stratum', '10'] in d
    assert any(x[0] == 'pool' for x in d)  # upstream internet time when available


def test_client_uses_only_the_laptop_and_polls_it_often():
    out = render('client', '10.42.50.1')
    assert out.returncode == 0, out.stderr
    d = directives(out.stdout)
    server = [x for x in d if x[0] == 'server']
    assert server and server[0][1] == '10.42.50.1' and 'iburst' in server[0]
    assert not any(x[0] == 'pool' for x in d)
    assert ['makestep', '1.0', '3'] in d


def test_invalid_role_is_rejected():
    out = render('robot', '10.42.50.1')
    assert out.returncode != 0
    assert 'usage' in out.stderr.lower()


def test_missing_address_is_rejected():
    assert render('client').returncode != 0
