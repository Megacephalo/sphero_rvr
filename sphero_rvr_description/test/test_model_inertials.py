"""Tests for the physical (inertial) properties of the Sphero RVR model."""

import math
import pathlib
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

MODEL_DIR = pathlib.Path(__file__).resolve().parents[1] / 'model'
RVR_XACRO = MODEL_DIR / 'sphero_rvr.urdf.xacro'
HOUSING_XACRO = MODEL_DIR / 'housing.urdf.xacro'

# Sphero's published RVR weight is about 1 kg.
EXPECTED_RVR_MASS_KG = 1.0
WHEEL_RADIUS_M = 0.033


def _expand(xacro_file: pathlib.Path) -> str:
    result = subprocess.run(
        ['xacro', str(xacro_file)], capture_output=True, text=True, check=True)
    return result.stdout


def _links(urdf_xml: str):
    """Links that have geometry; geometry-free links are pure coordinate frames."""
    return [link for link in ET.fromstring(urdf_xml).findall('link')
            if link.find('visual') is not None or link.find('collision') is not None]


def _inertia(link):
    tensor = link.find('inertial/inertia')
    return {k: float(tensor.get(k)) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz')}


@pytest.fixture(scope='module')
def rvr_urdf():
    """Return the expanded RVR base model."""
    return _expand(RVR_XACRO)


@pytest.fixture(scope='module')
def housing_urdf():
    """Return the expanded housing model."""
    return _expand(HOUSING_XACRO)


@pytest.mark.skipif(shutil.which('check_urdf') is None, reason='check_urdf not installed')
def test_rvr_model_passes_check_urdf(rvr_urdf, tmp_path):
    """The expanded RVR model must be accepted by the URDF parser."""
    urdf_file = tmp_path / 'sphero_rvr.urdf'
    urdf_file.write_text(rvr_urdf)
    result = subprocess.run(['check_urdf', str(urdf_file)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert 'Error' not in result.stderr, result.stderr


@pytest.mark.parametrize('model', ['rvr_urdf', 'housing_urdf'])
def test_every_link_has_inertial_with_positive_mass(model, request):
    """Every link with geometry must declare <inertial> with a positive <mass> and an <inertia>."""
    for link in _links(request.getfixturevalue(model)):
        name = link.get('name')
        assert link.find('inertia') is None, f'{name}: <inertia> outside <inertial> is ignored'
        assert link.find('inertial') is not None, f'{name}: missing <inertial>'
        mass = link.find('inertial/mass')
        assert mass is not None, f'{name}: <inertial> without <mass>'
        assert float(mass.get('value')) > 0.0, f'{name}: mass must be positive'
        assert link.find('inertial/inertia') is not None, f'{name}: missing <inertia>'


@pytest.mark.parametrize('model', ['rvr_urdf', 'housing_urdf'])
def test_inertia_tensors_are_physically_valid(model, request):
    """Principal moments must be positive and satisfy the triangle inequality."""
    for link in _links(request.getfixturevalue(model)):
        i = _inertia(link)
        ixx, iyy, izz = i['ixx'], i['iyy'], i['izz']
        assert min(ixx, iyy, izz) > 0.0, link.get('name')
        assert ixx + iyy >= izz and iyy + izz >= ixx and ixx + izz >= iyy, link.get('name')


def test_total_rvr_mass_matches_published_weight(rvr_urdf):
    """The base plus wheels must weigh about 1 kg."""
    total = sum(float(link.find('inertial/mass').get('value')) for link in _links(rvr_urdf))
    assert total == pytest.approx(EXPECTED_RVR_MASS_KG, rel=0.1)


def test_wheel_inertia_matches_solid_cylinder_about_its_axle(rvr_urdf):
    """Each wheel's moment about its axle must equal m * r^2 / 2."""
    wheels = [link for link in _links(rvr_urdf) if '_wheel_' in link.get('name')]
    assert len(wheels) == 4
    for wheel in wheels:
        mass = float(wheel.find('inertial/mass').get('value'))
        axle_moment = _inertia(wheel)['iyy']
        assert axle_moment == pytest.approx(mass * WHEEL_RADIUS_M ** 2 / 2, rel=1e-6)
        assert not math.isclose(axle_moment, 0.02), 'legacy placeholder inertia still present'
