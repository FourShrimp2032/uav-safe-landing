# LOOK on bare ground (dirt, concrete, indoor floors)

The original LOOK was built for summer fields: ground is green or brown, saturated,
with few edges. That model is **unchanged** (`look_ground: summer`). This adds a second
model for bare ground, like the test hall: brown-grey dirt, wet and dry patches, pebbles,
cables, cardboard, a paddling pool.

On plain hall floor the summer model marks **0 %** of the cells as bad, so it cannot
see pebbles there, and on the hall photo it missed the yellow cable, the green tent
pegs and the small rocks (it did catch the pool, the chair and the cone). So at this
site the drone must run `look_ground: auto` or `bare`.

## Choosing the model

| `look_ground` | What it does |
|---|---|
| `summer` (default in `params.yaml`) | the original rules, bit for bit (a test checks this) |
| `bare` | the bare-ground model below |
| `auto` | `summer` when at least 35 % of the view is vegetation green, otherwise `bare` |

`config/site_bare_indoor.yaml` (loaded by `ardupilot.launch.py`) sets `auto`.

## How the bare model works (`src/look_bare.cpp`)

The floor fills most of the picture, so its colour is learned from the picture itself.
An **object** is anything that is:

1. **A different colour from the floor**: the pool, the cone, the chair, a yellow cable,
   green tent pegs and tripod legs. The floor colour must be plausible (not blue, not
   vivid) and cover at least 30 % of the view. If it doesn't (for example, the camera
   sees mostly pool), nothing is landable.
2. **Much brighter or much darker than the floor around it** (over 1.6 m). Shadows and
   wet patches are only 0.5–0.9 × darker and keep the floor's colour, so they stay landable.
3. **A rock**: under the hall lamps a rock is a lit top plus a shadow. Both are found
   with top-hat filters and measured against the floor's own texture nearby, so mottled
   wet-and-dry dirt needs a stronger signal than smooth floor. The lit top and the shadow
   are merged. The whole must be at least 4 cm, and one of the two halves at least 2.6 cm,
   which separates a half-fist rock from 1–2 cm grit.
4. **A cable, hose or crack**: a dark line narrower than 3 cm and at least 10 cm long.

Any such object makes its whole 25 cm cell bad, however small a part of the cell it
covers. Brightness is measured as the camera's grey level, not Lab L: a shadow multiplies
the grey level, so contrast ratios do not change in it.

**Close look** (`close_look_agl_m`, 3 m in the site config): during the descent the drone
stops once, looks at the chosen spot again with a more sensitive rock setting (texture
factor 2.0 instead of 2.5), and goes around if anything is there. From look altitude a
4.5 cm rock is only a few pixels; from 3 m it is many more.

## Test results (`test/test_look_bare.cpp`, run by `colcon test`)

Two kinds of test:

- **Planted scenes.** The real hall floor (`test/data/site_floor_tile.jpg`, cut from your
  photo) with objects drawn in at known places and sizes, many random placements.
- **The real photo**, cut into three bands and stretched back to roughly top-down
  (`test/data/site_*.jpg`, about 0.4 cm per pixel), with hand-marked objects.

0.4 cm/px is the camera at about 5 m, 0.8 cm/px at about 10 m (54° lens, 1280 px).

**Rocks half the size of a fist (4.5 cm), 30 random placements each:**

| Resolution | Rock | Found from altitude | Landing spot put on it | Found with the close-look setting (same resolution) |
|---|---|---|---|---|
| 0.4 cm/px | light grey | 26/30 | 0/30 | 30/30 |
| 0.4 cm/px | dark | 28/30 | 1/30 | 29/30 |
| 0.4 cm/px | floor-coloured (shading only) | 26/30 | 1/30 | 28/30 |
| 0.6 cm/px | light grey / dark | 29/30, 29/30 | 0, 1 | 30/30, 30/30 |
| 0.8 cm/px | light grey / dark | 25/30, 26/30 | 1, 0 | 29/30, 30/30 |

6 cm rocks: from altitude 30/30 (light and dark) at every resolution, and no spot ever on one.

**Everything else:**

| Scene | Result |
|---|---|
| Paddling pool, 2.44 m | water and rim always flagged; spots always kept clear of the rim (16/16) |
| View that is mostly pool | the floor model refuses it (no valid floor), so there is no spot |
| 1 cm cable, black or yellow | 152/152 cells along it flagged; never a spot on it |
| Cone and small red chair | always flagged, never a spot on them |
| Wet patch (×0.62) / soft shadow (×0.55) | at most 1.3 % of nearby cells change (borderline pebbles), not the patch |
| Plain hall floor | 5.6–7.3 % of cells flagged (real pebbles), a landing spot in every frame |
| Grass, `auto` | identical result to `summer` |
| Real photo | every marked object flagged (17/17: cone, yellow and black cables, pebbles, white rock, rock chunk, tripod and box, pool water and rim, chair, debris box); no spot within 0.75 m of any of them |
| Speed | 80–120 ms per 1500-pixel-wide photo on the build machine, 270–340 ms on the Pi 5 |

## Known limits

- **The 1 m landing radius is too big for a cluttered floor.** Scattered pebbles leave no
  2 m clear circle. The site config uses 0.75 m; **set `required_radius_m` from your
  drone** (half its diagonal plus a margin). The busiest two photo bands have no
  0.75 m spot at all, which is the safe answer for them.
- **A rock the colour of the floor** is found only by its shading. In flat, shadowless
  light it can be missed. The close look catches 28/30 at 0.4 cm/px.
- **Cardboard and paper lying flat** are the floor's colour and only about 1.2× brighter,
  so they are flagged at their edges, not over their whole area. Landing on cardboard is
  physically fine, but the propeller wash can lift it.
- **2–3 cm pebbles** are sometimes flagged. That is conservative, and it is why a spot is
  not always found near the centre of the view.
- **The camera must be calibrated.** Rocks are judged in centimetres, so `camera_hfov_deg`
  and the resolution must match the real lens and mode (OV5647: about 53.5° on full-sensor
  modes, narrower on cropped ones).
- **Indoors there is no GPS.** ArduPilot accepts GUIDED (needed to fly to a chosen spot)
  only with a position estimate, for example optical flow. Without one, the failsafe falls
  back to a straight LAND, and the look-and-move algorithm cannot fly.
- The tests use photos taken at an angle and stretched to top-down, and rocks drawn in,
  not real flights. Record camera frames from the drone at 3, 5 and 10 m over the hall and
  add them to `test/data` before trusting the numbers above.

## Tuning

Everything is a ROS parameter. The ones worth touching:

| Parameter | Default | Effect |
|---|---|---|
| `look_ground` | summer | summer / bare / auto |
| `required_radius_m` | 1.0 (site: 0.75) | clear circle the drone needs |
| `close_look_agl_m` | 0 = off (site: 3.0) | height of the second look |
| `close_look_rock_texture_factor` | 2.0 | lower = more sensitive close look |
| `bare_rock_texture_factor` | 2.5 | lower = more rocks found from altitude, fewer spots |
| `bare_rock_min_m` | 0.04 | smallest rock that counts |
| `bare_cable_contrast` | 0.30 | lower = fainter lines count as cables |
