"""FEEL: check that the ground echo stays steady while the drone descends.

One ultrasonic rangefinder points straight down. Every reading gives the
height of the ground under the drone: drone height minus the measured
distance. Over firm, open ground that height stays the same while the drone
comes down, so the readings are checked for:

  * dropouts: readings with no usable echo. Tall grass, crops and foliage
    swallow the sound, and steep ground reflects it away.
  * steps: a run of readings that jumps by more than `step_threshold_m`
    from the rest: something tall came into the cone (a bush, a wall, a
    person walking under), or the drone is over an edge.
  * noise: the spread of the readings, robust to a few outliers. A soft
    or moving surface (bushes, long grass, water) scatters the echo.

The ground height is fitted as a straight line over time, so a slow drift
in the drone's own height estimate is not mistaken for a step or noise.

Whether the surface is even (slope, small rocks beside the centre) is the
camera's job: one downward echo can't see it. The sensor's cone reports
the nearest thing in it, though, so a rock or bush the descent brings into
the cone shows up as a step.

Without the camera (degraded mode) a flat roof feels just like flat ground.
Then `takeoff_ground_z` is set, and a surface well above the ground the
drone took off from is rejected as a probable roof.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class FeelParams:
    min_readings: int = 30           # usable echoes needed for a verdict (3 s at 10 Hz)
    early_readings: int = 15         # judge steps / noise / dropouts once this many are in
    max_dropout_fraction: float = 0.3
    step_threshold_m: float = 0.12   # = bump threshold: rocks, holes, edges bigger than this
    min_step_readings: int = 3       # one stray echo is not a step
    max_noise_m: float = 0.05        # robust std of the ground height
    takeoff_ground_z: float | None = None  # set when flying blind (no camera)
    max_height_m: float = 1.0        # blind: higher than this above takeoff ground = roof


@dataclass
class FeelResult:
    n_readings: int          # usable echoes
    n_dropouts: int          # readings without one
    noise_m: float           # robust std of the ground height around its fitted line
    step_readings: int       # readings off the line by more than step_threshold_m
    ground_z: float          # fitted ground height at the newest reading
    complete: bool           # enough readings to decide
    safe: bool               # complete and nothing wrong
    unsafe: bool             # something is definitely wrong (abort now)
    reason: str


def fit_line(t: np.ndarray, z: np.ndarray, threshold: float, iterations: int = 4):
    """z = a t + c, fitted to the readings within `threshold` of it.
    Starts from the median, so a step in the middle of the descent doesn't
    pull the line half-way and hide itself."""
    coef = np.array([0.0, float(np.median(z))])
    use = np.abs(z - coef[1]) <= threshold
    for _ in range(iterations):
        if use.sum() < 2 or np.ptp(t[use]) == 0:
            break
        coef = np.polyfit(t[use], z[use], 1)
        new_use = np.abs(z - np.polyval(coef, t)) <= threshold
        if new_use.sum() < 2 or np.array_equal(new_use, use):
            break
        use = new_use
    return coef, z - np.polyval(coef, t)


class GroundFeel:
    def __init__(self, params: FeelParams | None = None):
        self.p = params or FeelParams()
        self._pts: list[tuple[float, float, float, float]] = []   # t, x, y, z
        self.n_dropouts = 0

    def add_point(self, t: float, x: float, y: float, z: float) -> None:
        """A usable echo: the ground point it measured, at time t."""
        self._pts.append((t, x, y, z))

    def add_dropout(self) -> None:
        """A reading without a usable echo."""
        self.n_dropouts += 1

    @property
    def points(self) -> np.ndarray:
        """Measured ground points (x, y, z), for display."""
        return np.array(self._pts, float).reshape(-1, 4)[:, 1:]

    def evaluate(self) -> FeelResult:
        p = self.p
        a = np.array(self._pts, float).reshape(-1, 4)
        n, drops = len(a), self.n_dropouts
        total = n + drops
        ready = total >= p.early_readings
        if ready and drops > p.max_dropout_fraction * total:
            return FeelResult(n, drops, float("nan"), 0, float("nan"), False, False, True,
                              f"no echo: {drops} of {total} readings lost "
                              "(tall grass, foliage or steep ground?)")
        if n < 3:
            return FeelResult(n, drops, float("nan"), 0, float("nan"), False, False, False,
                              "collecting")

        t, z = a[:, 0] - a[0, 0], a[:, 3]
        coef, res = fit_line(t, z, p.step_threshold_m)
        steps = int((np.abs(res) > p.step_threshold_m).sum())
        noise = 1.4826 * float(np.median(np.abs(res - np.median(res))))
        ground_z = float(np.polyval(coef, t[-1]))
        complete = n >= p.min_readings

        reason, unsafe = "ok", False
        if ready and steps >= p.min_step_readings:
            unsafe, reason = True, (f"step: {steps} readings off the ground by "
                                    f">{p.step_threshold_m:.2f} m")
        elif ready and noise > p.max_noise_m:
            unsafe, reason = True, (f"unsteady echo: ground height scatters {noise * 100:.0f} cm "
                                    "(bush, long grass or water?)")
        elif (ready and p.takeoff_ground_z is not None
              and ground_z - p.takeoff_ground_z > p.max_height_m):
            unsafe, reason = True, (f"surface {ground_z - p.takeoff_ground_z:.1f} m above the "
                                    "takeoff ground (roof?) and no camera to check")
        elif not complete:
            reason = f"collecting ({n} readings, {drops} without echo)"
        return FeelResult(n, drops, noise, steps, ground_z, complete,
                          complete and not unsafe, unsafe, reason)
