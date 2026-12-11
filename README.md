# UAV safe landing: "look, then feel"

A quadcopter lands safely on unprepared ground using one downward camera and one cheap ultrasonic rangefinder. It needs no LiDAR scanner and no stereo camera. Everything runs first in Gazebo (PX4 SITL + ROS 2 + MAVROS) and then moves to a real drone.

## How it works

1. **Look (10 m up):** the camera image is cut into 25 cm squares. A square is bad if it isn't grass or dirt coloured, or if its texture is busy (bushes, rocks, roofs, objects). The drone picks the open spot with at least 1 m clearance that is closest to the mission point. (`look.py`)
2. **Move** over that spot and **confirm** it from straight above.
3. **Descend and feel:** an ultrasonic rangefinder (DYP-A01) under the centre of the frame points straight down. From 3.5 m down to 1.5 m, every reading gives the height of the ground below: drone height minus the echo distance. Over firm, open ground that height stays the same while the drone descends. The check aborts on:
   - a step: several readings more than 12 cm off the rest (something tall came into the sonar's cone, an edge, someone walking under)
   - noise: the ground height scatters by more than 5 cm (bush, long grass, water)
   - dropouts: more than 30 % of the pings come back without an echo (tall grass and foliage swallow the sound)

   A slow drift in the drone's own height estimate is fitted out, so it doesn't count as a step. The check starts at 3.5 m because there the sonar's 40° cone covers about the 1 m landing circle; higher up it would also hear bushes beside it. (`feel.py`)
4. Meanwhile the camera watches for **moving objects** (people, animals, cars) by aligning consecutive frames on the ground and looking for what still changed. Anything moving near the landing circle triggers an abort, until the drone is 0.7 m above the ground. The camera is a wide-angle one (102°) so that it still sees a few metres around the spot near the ground. Roofs and tree tops also seem to move while the drone descends (they are closer, so they grow faster in the picture). That is told apart because they move straight outwards from the point below the drone, and because the camera already saw them as obstacles before the descent. (`motion.py`)
5. **Land** with the flight controller's land mode (PX4 AUTO.LAND in the simulation, ArduPilot LAND on the real drone) if the ground check passed. Otherwise **go around**: climb back to 10 m, mark the spot as bad, and look again. After 3 failed attempts, return home (RTL).

The camera decides *where to land* and is the only check of whether the surface is even: one downward echo can't measure a slope or a small rock beside the centre. The sonar decides whether the ground under the drone is firm and steady, so a bush, tall grass or something walking under costs a retry, not a crash.

## Hardware this simulates

| Part | Price | Mass |
|---|---|---|
| Raspberry Pi 5 (4 GB) + cooler | ~$65 | ~50 g |
| Pi Camera Module 3 Wide (102°), pointing down | ~$35 | ~4 g |
| DYP-A01ANYUB-V2.0 ultrasonic rangefinder (UART), pointing down | fill in | fill in |
| 5 V BEC, cables, mount | ~$30 | ~70 g |
| **Total without the rangefinder** | **~$130** | **~125 g, ~9 W** |

## Run it on a Mac

Gazebo and ROS 2 don't run natively on macOS, so everything runs in Docker and you watch Gazebo in your browser.

1. Install [Docker Desktop](https://www.docker.com/products/docker-desktop/). In Settings → Resources, give it at least **4 CPUs and 8 GB of memory**.
2. Clone this repo and build the image. The first build downloads several GB and compiles PX4, which takes 30–60 minutes.
   ```bash
   git clone https://github.com/FourShrimp2032/uav-safe-landing.git
   cd uav-safe-landing
   docker compose up -d --build
   ```
3. Open **http://localhost:6080/vnc.html** and click Connect. This is the container's screen, and Gazebo will appear here.
4. Open a shell inside the container and start a landing:
   ```bash
   docker compose exec sim bash
   ./scripts/run_sim.sh c1_field
   ```
   The first run builds the ROS package. The drone takes off, flies to the mission point at 10 m, picks a spot, and lands. The terminal prints every decision (`LOOK -> MOVE ...`).

Gazebo renders on the CPU inside Docker, so it runs slower than real time. That's expected, and the landing logic runs on simulation time, so the results are the same.

**Worlds:** `c1_field` (bushes and rocks), `c2_hill` (a slope the camera can't see), `c3_town` (houses, trees and a road), `c4_dynamic` (a person walks into the landing zone), `c5_shadows_water` (a stress test: low evening sun with long tree shadows, a blue pond and a green, algae-covered one). `c4_dynamic` downloads the person model from Gazebo Fuel the first time, so it needs internet.

### Watching what the algorithm sees
In a second shell (`docker compose exec sim bash`):
```bash
ros2 run rqt_image_view rqt_image_view /landing/debug/look   # bad squares red, candidates yellow
ros2 topic echo /landing/status                              # state, height, ground check
rviz2                                                        # add PointCloud2 /landing/debug/feel_points (frame: map): the ground under the drone, one point per echo
```

### Replaying what the camera saw
Every run records the debug picture in its rosbag. To turn the newest run of a world into a video:
```bash
python3 tools/debug_video.py c3_town
```
This writes `logs/c3_town/bag_<time>_look.mp4` and a folder with one picture per LOOK / CONFIRM decision, which you can open on your Mac. The colours are the same as in the live view.

### Results and KPIs
Each run writes to `logs/<world>/` on your Mac:
- `*_log.csv`: state, position, height, ground-check numbers, at 10 Hz (NFR-04)
- `*_result.json`: outcome, landing error, attempts, every state change and why
- `bag_*`: rosbag of all topics

For KPI-4 (≥ 30 runs per scenario), run a headless batch and summarize it:
```bash
./scripts/batch.sh c1_field 30
python3 tools/summarize.py c1_field
```
The summary checks every landing spot against the world's ground truth (slope < 10°, ≥ 0.5 m from any hazard) and reports KPI-2, KPI-3 and KPI-4.

KPI-1 (the camera sees 20 × 20 cm objects from 10 m) was measured offline: 128 frames rendered from 10 m with the 1280 × 720, 102° camera, 448 objects 5–15 cm tall on grass, fed to `find_spots`. An object counts as seen if a cell it covers is marked bad.

| Object | Seen |
|---|---|
| grey stone | 100 % |
| dark | 100 % |
| brown, as bright as the grass | 100 % |
| green, close to grass colour | 92 % |

No cell was marked bad on bare grass. Before the colour-edge check was added, brown objects were seen 67 % of the time and green ones 72 %, because they pass the colour rule and are about as bright as the grass.

## Repository layout

```
ros2_ws/src/safe_landing/
  safe_landing/look.py          camera: find open ground            (pure Python, unit-tested)
  safe_landing/feel.py          rangefinder: steady-echo check       (pure Python, unit-tested)
  safe_landing/motion.py        camera: moving objects               (pure Python, unit-tested)
  safe_landing/geometry.py      pixel <-> ground, echo -> 3D point   (pure Python, unit-tested)
  safe_landing/dyp_a01.py       DYP-A01 UART protocol                (pure Python, unit-tested)
  safe_landing/landing_node.py  ROS 2 node: state machine + MAVROS
  safe_landing/range_driver.py  real drone: DYP-A01 -> ROS + flight controller
  safe_landing/sonar_sim.py     simulation: Gazebo ray grid -> one ultrasonic reading
  config/params.yaml            every tunable number
  config/params_real.yaml       what differs on the real drone (ArduPilot, GUIDED)
  config/mavros_dyp.yaml        MAVROS: forward the rangefinder to ArduPilot
  launch/sim.launch.py          bridge + MAVROS + node + rosbag
  launch/real.launch.py         the same on the Raspberry Pi
sim/models/x500_landing/        PX4 x500 + camera + ultrasonic rangefinder
sim/px4/airframes/              PX4 airframe: x500 that arms without RC or QGroundControl
sim/worlds/                     C1-C4 (generated, don't edit by hand)
tools/make_worlds.py            generates worlds, textures, ground truth
tools/summarize.py              KPI report
scripts/run_sim.sh, batch.sh    run one landing / a batch
docker/                         the simulation container
```

To change a world, edit the `WORLDS` table in `tools/make_worlds.py` and run `python3 tools/make_worlds.py`.

## Tests without Gazebo

The algorithms are tested on top-down renders of the same worlds, and on a simulated descent over the analytic terrain with an ultrasonic model that reports the nearest surface in its cone. These tests run on any computer with Python, including your Mac:
```bash
pip install numpy opencv-python-headless pillow pyyaml pytest
python3 -m pytest ros2_ws/src/safe_landing/test
```
GitHub Actions runs them on every push.

## Status and known limits

- The algorithms pass their unit tests. **The full Gazebo run has not been tried end to end yet.** The first run may need small fixes: topic names, PX4 start-up timing, or thresholds tuned to how Gazebo actually renders the textures. Start with `c1_field`.
- **Shadows:** the drone's own shadow moves when the drone moves, which can look like a moving object. Shadows are turned off in C1, C2 and C4 and on in C3 (NFR-05). Expect to tune `motion.py` there.
- **Sun glare:** a reflection of the sun (on water, a wet roof, a car) slides across the picture as the drone moves, so the moving-object check can take it for something moving. The simulated sun has no specular light for this reason; test over shiny surfaces outdoors.
- **Slopes are not felt.** With one downward sonar there is nothing to fit a plane to. On an even slope the nearest echo comes from the edge of the cone and shortens smoothly as the drone descends, so the ground looks steady. The camera can't see a grassy slope either, so in `c2_hill` the drone lands on the 20° slope (`test_hill_slope_is_a_known_limit`). ArduPilot's own landing still works there, but tipping over is possible. Until this is fixed, choose mission points away from slopes.
- **Small rocks beside the centre** (10–20 cm, within the cone) change the echo smoothly, so they only make the ground look a little higher. Catching them is the camera's job.
- **Thin obstacles** such as power lines and thin branches aren't seen reliably by either sensor.
- **Green water:** a pond covered in algae is grass-coloured and smooth, and to the sonar calm water is flat ground. The colour-edge check marks its shore, but its middle still looks like a lawn, so a large green pond could still be chosen. Clear blue water is rejected by the colour check. `c5_shadows_water` contains both. A learned water detector (plan B) is the planned fix.
- **Deep shadows:** if shadows are dark enough, shadowed grass fails the brightness check and the drone lands in the sun further from the mission point. That is safe, but it is not where it was sent.
- **The real sonar's cone and range** are not measured yet. The simulation assumes a 40° cone and 7.5 m range (datasheet figure on a flat target). Grass and soft ground return weaker echoes. Measure both on the bench and outdoors, then set `feel_start_agl_m` to about `required_radius_m / tan(cone / 2)` and `sonar_sim.cone_deg` to the measured cone.
- **Prop wash** blows grass and dust about under the drone and can add noise to the echo near the ground. The check ends at 1.5 m; watch `echo_noise_m` in the logs on the first real descents.

## Moving to the real drone

The real drone is a Raspberry Pi 5 with the Pi camera and a DYP-A01ANYUB-V2.0 ultrasonic rangefinder, next to a Pixhawk running ArduPilot Copter. `ros2 launch safe_landing real.launch.py` starts MAVROS, the camera, `range_driver` and the landing node on the Pi.

**Rangefinder.** The DYP-A01 points straight down under the centre of the frame and is wired to a Pi UART (default `/dev/ttyAMA3`, enabled with `dtoverlay=uart3-pi5`; 5 V, sensor TX to Pi RX; leave the sensor's RX open so it sends its filtered value). It sends 4-byte frames at 9600 baud: `0xFF`, distance high byte, low byte, checksum (low byte of the sum), distance in mm. `range_driver` checks the checksum, publishes each reading on `/landing/range_down/scan` for the landing node (`inf` when there is no usable echo), and publishes the usable ones on `/mavros/distance_sensor/rangefinder_sub`. MAVROS's distance_sensor plugin (`config/mavros_dyp.yaml`) sends them to the flight controller as `DISTANCE_SENSOR`.

**ArduPilot parameters:** `RNGFND1_TYPE = 10` (MAVLink), `RNGFND1_ORIENT = 25` (down), `RNGFND1_MIN_CM = 28`, `RNGFND1_MAX_CM = 700` (from ArduPilot 4.6 these are `RNGFND1_MIN = 0.28` and `RNGFND1_MAX = 7.0`, in metres). The serial port to the Pi: `SERIALn_PROTOCOL = 2` (MAVLink2), `SERIALn_BAUD = 921`.

The flight controller now depends on the Pi for its rangefinder. If the Pi stops, ArduPilot falls back to the barometer and can still land.

**Check on the bench** (the parts that could not be tested without the hardware):
- `ros2 topic hz /landing/range_down/scan`: about 3–10 Hz, the distance matches a tape measure.
- `ros2 param get /mavros/distance_sensor config` shows the `rangefinder_sub` entry, and Mission Planner shows `rangefinder1` (`RNGFND1` in the status tab) changing with the distance.
- ArduPilot mode names: `mode_offboard: GUIDED`, `mode_land: LAND`, `mode_rtl: RTL` in `params_real.yaml`. `/mavros/extended_state` must report the landed state, which the node uses to detect touchdown.

**Camera.** `camera_ros` (libcamera) for the Pi camera. The image goes to the node without undistortion; the wide lens bends straight lines near the edges, so calibrate it, put the real FOV in `params.yaml` *and* in `model.sdf`, and undistort before trusting LOOK near the edges.

- Set `auto_takeoff: false` (done in `params_real.yaml`). The pilot flies to the area and switches to GUIDED to hand over; switching out of GUIDED at any time takes control back immediately.
- MAVROS `fcu_url` is the serial port, for example `/dev/ttyAMA0:921600`.
- Order: bench test, then hover and scan without landing (record bags), then land on a prepared pad, then rough ground. Always with a pilot ready to take over.
