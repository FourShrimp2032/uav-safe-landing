"""Look + feel together, the way the node chains them, without Gazebo."""
from make_worlds import WORLDS, distance_to_hazards, render_topdown, terrain_slope_deg
from safe_landing.look import find_spots
from test_feel import descend

GSD = 0.0202
W, H = 960, 540


def run_attempts(world, max_attempts=3):
    """Return (landed_xy or None, attempts) for a drone hovering over the
    mission point, retrying like landing_node does."""
    cx, cy = world["mission_xy"]
    img = render_topdown(world, (cx, cy), gsd_m=GSD)
    to_px = lambda x, y: (W / 2 + (x - cx) / GSD, H / 2 - (y - cy) / GSD)  # noqa: E731
    bad = []
    for attempt in range(max_attempts):
        res = find_spots(img, GSD, blocked_uv=bad)
        if not res.candidates:
            return None, attempt
        c = res.candidates[0]
        x, y = cx + (c.u - W / 2) * GSD, cy - (c.v - H / 2) * GSD
        feel = descend(world, (x, y))
        if feel.safe:
            return (x, y), attempt
        bad.append((*to_px(x, y), 1.5 / GSD))
    return None, max_attempts


def test_hill_slope_is_a_known_limit():
    # Neither sensor sees the C2 slope: the camera sees grass and the
    # downward sonar hears a steady echo. The drone lands on it first try.
    # Kept as a test so a fix (or a change in what is checked) shows up here.
    world = WORLDS["c2_hill"]
    landed, attempts = run_attempts(world)
    assert landed is not None and attempts == 0
    assert terrain_slope_deg(world, *landed) > 10


def test_field_lands_first_try():
    world = WORLDS["c1_field"]
    landed, attempts = run_attempts(world)
    assert landed is not None and attempts == 0
    assert distance_to_hazards(world, *landed) >= 0.5


def test_shadows_water_lands_on_grass_first_try():
    world = WORLDS["c5_shadows_water"]
    landed, attempts = run_attempts(world)
    assert landed is not None and attempts == 0
    assert distance_to_hazards(world, *landed) >= 0.5


def test_blue_water_is_rejected_by_colour():
    world = WORLDS["c5_shadows_water"]
    pond = next(o for o in world["objects"] if o["kind"] == "pond" and o["color"] == "blue")
    img = render_topdown(world, (pond["x"], pond["y"]), gsd_m=GSD)
    res = find_spots(img, GSD)
    rows, cols = res.cell_bad.shape
    centre = res.cell_bad[rows // 2 - 3:rows // 2 + 3, cols // 2 - 3:cols // 2 + 3]
    assert centre.all()
