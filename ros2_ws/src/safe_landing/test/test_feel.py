"""Descend over the analytic test worlds with a simulated ultrasonic
rangefinder and check FEEL."""
import math

import numpy as np

from make_worlds import WORLDS, terrain_height
from safe_landing.feel import FeelParams, GroundFeel, fit_line
from sonar_model import Sonar

FLAT = {"objects": [], "hill": None}


def descend(world, target, top=3.5, bottom=1.5, v=0.3, rate=10.0, noise=0.01, seed=0,
            drift_m=0.0, dropout=0.0, extra=None, params=None):
    """Hover over `target` and come down from `top` to `bottom` m above the
    ground there, like DESCEND does, feeding every reading to GroundFeel.
    drift_m: how far the drone's own height estimate drifts over the descent.
    extra(i) -> metres to take off reading i (something walking under)."""
    rng = np.random.default_rng(seed)
    sonar = Sonar(world, target)
    feel = GroundFeel(params or FeelParams())
    ground = terrain_height(world, *target)
    z, dt, i = ground + top, 1.0 / rate, 0
    n = int((top - bottom) / v * rate)
    res = feel.evaluate()
    while z > ground + bottom:
        r = sonar.read((target[0], target[1], z))
        if extra is not None:
            r -= extra(i)
        z_est = z + drift_m * i / n            # what the flight controller thinks
        if math.isfinite(r) and rng.random() >= dropout:
            feel.add_point(i * dt, target[0], target[1], z_est - (r + rng.normal(0, noise)))
        else:
            feel.add_dropout()
        z -= v * dt
        i += 1
        res = feel.evaluate()
        if res.unsafe:
            return res
    return res


def test_flat_grass_is_safe():
    res = descend(FLAT, (0.0, 0.0))
    assert res.complete and res.safe, res.reason
    assert res.noise_m < 0.02 and abs(res.ground_z) < 0.03


def test_height_estimate_drift_is_not_a_step():
    # Baro / EKF drift of 15 cm over the descent is a trend, not a step.
    res = descend(FLAT, (0.0, 0.0), drift_m=0.15)
    assert res.safe, res.reason


def test_one_stray_echo_is_ignored():
    res = descend(FLAT, (0.0, 0.0), extra=lambda i: 1.0 if i == 20 else 0.0)
    assert res.safe, res.reason


def test_someone_walking_under_is_a_step():
    res = descend(FLAT, (0.0, 0.0), extra=lambda i: 1.0 if 20 <= i < 28 else 0.0)
    assert res.unsafe and res.reason.startswith("step"), res.reason


def test_bush_reaching_under_the_drone_is_rejected():
    world = {"hill": None, "objects": [{"kind": "bush", "x": 0.5 + 0.9, "y": 0.0, "r": 0.9}]}
    res = descend(world, (0.0, 0.0))
    assert res.unsafe and res.reason.startswith("step"), res.reason


def test_bush_just_outside_landing_circle_is_ok():
    # The camera only promises 1 m of open ground around the spot. Readings
    # count from 3.5 m down, where the 40 deg cone covers about that circle,
    # so a bush whose edge is just beyond it is never heard.
    world = {"hill": None, "objects": [{"kind": "bush", "x": 1.1 + 0.9, "y": 0.0, "r": 0.9}]}
    res = descend(world, (0.0, 0.0))
    assert res.safe, res.reason


def test_small_rock_beside_the_centre_goes_unnoticed():
    # Documented limit: a 15 cm rock 0.7 m from the centre is the nearest
    # thing in the cone for the whole check. Its echo changes smoothly, so
    # the ground just looks ~10 cm higher. Small rocks are the camera's job.
    world = WORLDS["c1_field"]
    res = descend(world, (8.6, 4.2))  # among the rock cluster
    assert res.safe, res.reason
    assert res.ground_z > 0.05


def test_lost_echoes_are_rejected():
    # Tall grass or foliage: half the pings come back empty.
    res = descend(FLAT, (0.0, 0.0), dropout=0.5)
    assert res.unsafe and res.reason.startswith("no echo"), res.reason


def test_scattered_echo_is_rejected():
    # A bush top or long grass moving in the wind scatters the echo.
    res = descend(FLAT, (0.0, 0.0), noise=0.15)
    assert res.unsafe, res.reason
    assert res.reason.startswith(("unsteady", "step")), res.reason


def test_slope_goes_unnoticed():
    # Documented limit: on an even slope the nearest echo comes from the
    # cone's edge and shortens smoothly as the drone descends, so the ground
    # height looks steady. Slopes are the camera's job now.
    world = WORLDS["c2_hill"]
    res = descend(world, tuple(world["mission_xy"]))
    assert res.safe, res.reason


def test_line_fit_ignores_a_step_in_the_middle():
    t = np.arange(60, dtype=float)
    z = 0.002 * t
    z[25:35] += 0.8
    coef, res = fit_line(t, z, 0.12)
    assert abs(coef[0] - 0.002) < 1e-6
    assert (np.abs(res) > 0.12).sum() == 10


def test_no_verdict_from_a_few_readings():
    feel = GroundFeel(FeelParams())
    for i in range(5):
        feel.add_point(i * 0.1, 0, 0, 1.0 if i == 2 else 0.0)
    res = feel.evaluate()
    assert not res.unsafe and not res.complete


def _flat_readings(feel, z, n=60, seed=1):
    rng = np.random.default_rng(seed)
    for i in range(n):
        feel.add_point(i * 0.1, 0.0, 0.0, z + rng.normal(0, 0.01))
    return feel.evaluate()


def test_blind_roof_is_rejected():
    # No camera: a flat roof 5 m up feels like flat ground, but its height gives it away.
    res = _flat_readings(GroundFeel(FeelParams(takeoff_ground_z=0.0)), z=5.0)
    assert res.unsafe and "roof" in res.reason, res.reason


def test_blind_ground_at_takeoff_height_is_safe():
    res = _flat_readings(GroundFeel(FeelParams(takeoff_ground_z=0.0)), z=0.2)
    assert res.complete and res.safe, res.reason


def test_height_is_not_checked_when_the_camera_works():
    # With the camera the look already rejects roofs; a flat hilltop may be fine.
    res = _flat_readings(GroundFeel(FeelParams()), z=5.0)
    assert res.complete and res.safe, res.reason
