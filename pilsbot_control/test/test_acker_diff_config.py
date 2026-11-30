# Odometry covariances in acker_diff_controller.yaml (pilsbot/pilsbot_hw_ros#22).
# The controller ignores covariances; the localisation EKF fuses /odom's vx,
# vy (nonholonomic constraint, vy = 0) and yaw rate with these variances.
import pathlib

import pytest
import yaml

CONFIG = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'acker_diff_controller.yaml'
IGNORED = 1e6  # variance of a dimension the EKF must not trust

# Measured in the M3 spike against Gazebo ground truth
# (pilsbot/pilsbot_simulation#19): sigma 0.02 m/s vx, 0.01 m/s vy,
# 0.01 rad/s yaw rate. Re-measure at the robot test.
SIM_MEASURED_TWIST = [4.0e-4, 1.0e-4, IGNORED, IGNORED, IGNORED, 1.0e-4]


@pytest.fixture(scope='module')
def params():
    with open(CONFIG) as f:
        return yaml.safe_load(f)['pilsbot_velocity_controller']['ros__parameters']


def test_twist_covariance_has_the_sim_measured_values(params):
    assert params['twist_covariance_diagonal'] == pytest.approx(SIM_MEASURED_TWIST)


def test_fused_twist_dimensions_are_trusted(params):
    vx, vy, _, _, _, yaw_rate = params['twist_covariance_diagonal']
    for variance in (vx, vy, yaw_rate):
        assert 0.0 < variance < 1.0


def test_unused_twist_dimensions_stay_ignored(params):
    _, _, z, roll, pitch, _ = params['twist_covariance_diagonal']
    assert min(z, roll, pitch) >= IGNORED


def test_twist_covariance_names_its_source():
    lines = CONFIG.read_text().splitlines()
    index = next(i for i, line in enumerate(lines)
                 if line.strip().startswith('twist_covariance_diagonal'))
    start = index
    while start > 0 and lines[start - 1].strip().startswith('#'):
        start -= 1
    comment = ' '.join(lines[start:index]).lower()
    assert 'sim-measured' in comment and 're-measure' in comment
