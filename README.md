# UAV safe landing (C++ / ROS 2)

A quadcopter finds a safe spot and lands on unprepared ground, using a downward camera (and,
where fitted, rangefinders). It also lands by itself when it loses the link to the ground
station or the joystick, and keeps landing even if the link comes back.

The runtime is one ROS 2 node in C++ (`landing_node`). It runs in Gazebo with PX4, and on
the real drone, a Raspberry Pi 5 with ArduPilot on a Stellar H7 V2.

**Status:** builds and passes its tests on the Raspberry Pi. **It has not flown yet.** See
[Status and known limits](#status-and-known-limits) before the first flight.

## How it works

1. **Look.** The camera image is cut into 25 cm cells. A cell is bad if it holds anything
   that isn't open ground. The drone picks the open spot with enough clear space around it
   (`required_radius_m`) closest to where it was sent. Two ground models:
   - `summer`: the original rules for fields: green or brown, saturated, few edges (`look.cpp`).
   - `bare`: dirt, concrete and indoor floors. It learns the floor colour from the picture and
     flags anything of another colour (pool, cone, cable), much brighter or darker than the
     floor nearby, rocks from about 4 cm (a lit top plus its shadow), and cables or cracks
     (`look_bare.cpp`, [docs/BARE_GROUND_LOOK.md](docs/BARE_GROUND_LOOK.md)).
   - `auto` picks `summer` when at least 35 % of the view is vegetation, else `bare`.
2. **Move** over the spot and **confirm** it from straight above.
3. **Descend.**
   - With two rangefinders (the simulation): from 5 m the drone turns while descending, so the
     tilted beam draws a spiral over the landing circle; too much slope or a bump aborts (`feel.cpp`).
   - With the camera only (the real drone, `feel_enabled: false`): at `close_look_agl_m` (3 m)
     the drone stops, looks at the spot again with a more sensitive rock setting, and goes
     around if anything is there.
4. All the way down, the camera watches for **moving objects** (people, animals) near the
   landing circle; one aborts the landing until 0.7 m above the ground (`motion.cpp`).
5. **Land** (PX4 `AUTO.LAND` / ArduPilot `LAND`). Otherwise **go around**, mark the spot as
   bad and look again. After 3 failed attempts: return home, or land in place if the link is lost.

### Link-loss failsafe

The node watches the ground-station heartbeat (2 s), a joystick topic (1 s) and the autopilot's
own "GCS Failsafe" / "Radio Failsafe" messages. On a loss while armed it **latches**:

1. The flight controller's buzzer goes on (Lost Vehicle Sound, until disarm).
2. **Brake:** `LOITER` until the drone has stopped (under 0.3 m/s, at most 8 s). The flight
   controller's own link-loss `LAND` is taken over for this; a battery or EKF failsafe's `LAND`
   is followed instead.
3. **Search** from where it stopped, in `GUIDED`, at that height: look, move over the chosen
   spot, hold until it is still (under 0.2 m/s for 1.5 s), confirm, then descend **straight
   down** (only the height changes). No spot as wide as `required_radius_m`: the widest gap that
   still fits the drone. Nothing in view: up to 4 moves of up to 1 m (within 2 m) toward open
   floor, then back over the most open floor seen to land there.
4. Below 2.5 m above the floor (indoors), without a camera or without a height: `LAND`
   straight down.
5. **No position estimate** (indoors without GPS or optical flow, which is the case on the
   drone now): `GUIDED_NOGPS`. The flight controller holds height with its barometer, and the Pi
   only ever sends "hold height" or "go down" (thrust as a climb rate, never above 0.5), so it
   never climbs. If the camera sees blue in the landing circle below (the pool), it holds
   height, tilts 6° away for 1 s, the other way for 0.6 s to stop, levels, and looks again (up
   to 6 times). Clear: it descends, and switches to `LAND` below 0.8 m. Without a rangefinder,
   `LAND` once clear; without a camera, straight down. Without a position it still drifts.

**It never climbs** once it has taken over (link loss, or the pilot's hand-over to `GUIDED`):
every setpoint is clamped to the height at that moment, and lowered further if the rangefinder
shows the height estimate drifting. A rangefinder that disagrees with the height estimate (stuck)
is not used. Indoors a go-around looks again from where it is, and RTL is off. The wanted mode
is asked for every 0.3 s, so a pilot flipping the mode switch (even to RTL) gets well under half
a second. Only a disarm or a restart of the node ends it.

The real drone climbed into the ceiling of the test hall on 12 December 2026 with the earlier
version. Its flight log has not been read yet, so the exact cause is not confirmed. The
closed-loop simulation in `test/node_sim` makes the old code climb into a ceiling the same way
(the pilot's hand-over in `GUIDED` at 2.5 m asked for 4.6 m) and checks the rules above in every
scenario: [docs/NODE_SIMULATION.md](docs/NODE_SIMULATION.md). Details and the ArduPilot
parameters: [docs/ARDUPILOT_FAILSAFE.md](docs/ARDUPILOT_FAILSAFE.md).

## Hardware

**Real drone:**

| Part | Model | Notes |
|---|---|---|
| Companion computer | Raspberry Pi 5, 4 GB, Active Cooler | Ubuntu 24.04, ROS 2 Jazzy, MAVROS, OpenCV 4.6 |
| Flight controller | Stellar H7 V2, ArduPilot | USB, `/dev/ttyACM0` |
| USB-UART adapter | Silicon Labs CP2102 | `/dev/ttyUSB0` |
| Camera | OmniVision OV5647 | seen by libcamera on the Pi; run through `camera_ros` |
| Ultrasonic rangefinder | marked `A0120AU` | `/dev/ttyUSB0`, 9600 baud, DFRobot 0xFF-frame protocol; `ultrasonic_node` |
| Ground station | Extender GS | |

**Simulation** (`sim/models/x500_landing`): PX4 x500 with a 1280 × 720, 102° downward camera and
two rangefinders (straight down and tilted 15°).

## Run it on the real drone

From the Mac, copy the package to the Pi, build it and run the tests in one go. It keeps the
previous version and prints a rollback command:

```bash
cd uav-safe-landing-cpp
COPYFILE_DISABLE=1 tar czf - --exclude .DS_Store ros2_ws/src/safe_landing scripts/deploy_on_pi.sh scripts/install_service.sh \
  | ssh safe-landing@uav-safe-landing.local 'rm -rf ~/deploy_safe_landing && mkdir -p ~/deploy_safe_landing && tar xzmf - --warning=no-unknown-keyword -C ~/deploy_safe_landing && bash ~/deploy_safe_landing/scripts/deploy_on_pi.sh'
```

`scripts/survey_pi.sh` reports what is on the Pi without changing anything:
`ssh safe-landing@uav-safe-landing.local 'bash -s' < scripts/survey_pi.sh`.

### Start at boot

Once, on the Pi (asks for the sudo password):

```bash
bash ~/deploy_safe_landing/scripts/install_service.sh
```

This installs the `safe-landing` systemd service. From then on, every boot starts
`ardupilot.launch.py`: MAVROS, the landing node, the camera (640 x 480 BGR888, 15 frames/s),
the rangefinder and `fc_failsafe_node`. A crashed node is restarted; so is the whole service.
`fc_failsafe_node` reads the flight controller's `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT`,
`FS_THR_ENABLE` and `FS_OPTIONS` and writes only those that differ (5, 40 s, 3, bits 2 and 3 set,
bits 0, 1 and 4 cleared), never while armed, then reads them back. Look for `fc_failsafe:` in
`journalctl -u safe-landing`. `set_fc_failsafe:=false` leaves the parameters alone.

```bash
systemctl status safe-landing          # running?
journalctl -u safe-landing -f          # its log
sudo systemctl stop safe-landing       # before record.launch.py (both want the camera)
bash ~/deploy_safe_landing/scripts/install_service.sh remove
```

By hand instead: `ros2 launch safe_landing ardupilot.launch.py`.

To start the rangefinder alone: `ros2 run safe_landing ultrasonic_node` (it publishes
`/landing/range_down/range` and `/landing/range_down/scan`, which `landing_node` uses for height).

### Recording the camera and the rangefinder

```bash
ros2 launch safe_landing record.launch.py                          # camera + rangefinder
ros2 launch safe_landing record.launch.py with_mavros:=true        # + attitude, pose, state
ros2 launch safe_landing record.launch.py fps:=30 compress:=false  # everything, raw
```

It starts `camera_ros` (640 × 480 into `/landing/camera/image`), `ultrasonic_node` and, if asked,
MAVROS, and records everything into `~/landing_bags/<time>/` (mcap). Ctrl-C stops it and closes the
bag. Left to itself `camera_ros` sends XRGB8888 at 30 frames/s: a first test recorded 1.3 GB in 36 s
(~36 MB/s, the 64 GB card full in ~20 minutes), with the rangefinder at ~10 readings/s. So by default
the camera sends BGR888 at 15 frames/s and the bag is zstd-compressed; check with `ros2 bag info`.
Set the Pi's clock first: it has no internet, and the bag stamps every message with it.

`ardupilot.launch.py` loads `config/params.yaml`, then `config/site_bare_indoor.yaml` (ground
model `auto`, look height 5 m, landing radius 0.75 m, close look at 3 m, camera 640 × 480 at 53.5°),
then sets `autopilot: ardupilot`. The pilot flies to the area and switches to `GUIDED` to hand
over; a link loss does that by itself.

## Run the simulation on a Mac

Gazebo and ROS 2 don't run natively on macOS, so everything runs in Docker and Gazebo shows in
your browser.

1. Install [Docker Desktop](https://www.docker.com/products/docker-desktop/) and give it at
   least 4 CPUs and 8 GB of memory.
2. Build the image (the first build compiles PX4, 30–60 minutes):
   ```bash
   cd uav-safe-landing-cpp
   docker compose up -d --build
   ```
3. Open **http://localhost:6080/vnc.html** and click Connect.
4. Start a landing:
   ```bash
   docker compose exec sim bash
   ./scripts/run_sim.sh c1_field
   ```

Worlds: `c1_field` (bushes and rocks), `c2_hill` (a slope the camera can't see), `c3_town`
(houses, trees, a road), `c4_dynamic` (a person walks into the landing zone), `c5_shadows_water`
(long shadows, a blue pond and an algae-covered one). To change a world, edit `WORLDS` in
`tools/make_worlds.py` and run it.

Watching and results:

```bash
ros2 run rqt_image_view rqt_image_view /landing/debug/look   # bad cells red, candidates yellow
ros2 topic echo /landing/status                              # state, height, ground check, failsafe
python3 tools/debug_video.py c3_town                         # video of what the camera saw
./scripts/batch.sh c1_field 30 && python3 tools/summarize.py c1_field   # KPI batch
```

Each run writes `logs/<world>/*_log.csv`, `*_result.json` (outcome, attempts, every state
change, the failsafe) and a rosbag.

## Tests

```bash
colcon build --packages-select safe_landing
colcon test --packages-select safe_landing && colcon test-result --verbose
```

| Suite | What it checks |
|---|---|
| `test_algorithms` | camera geometry, the summer model, the rangefinder ground check, moving objects |
| `test_link_failsafe` | the latch (a reconnect does not clear it), disarmed/arming behaviour, mode enforcement against a pilot, the landing plan by height |
| `test_ultrasonic` | the rangefinder frame parser: the documented example, frames split across reads, noise, a corrupt frame, starting mid-frame |
| `test_look_bare` | the bare model on the real floor texture of the test hall with rocks, a pool, cables, a cone, a chair, wet patches and shadows planted at known places, plus the hall photo with hand-marked objects (`test/data`) |
| `test_node_sim` | the real `landing_node.cpp` in closed loop with a simulated ArduCopter, rangefinder, camera over the hall floor, radio, ground station and pilot: never climbs after a take-over, never hits the ceiling, buzzer, brake, search, straight-down descent, pilot fighting the failsafe, sensor faults. `colcon test` runs 8 of them; see [docs/NODE_SIMULATION.md](docs/NODE_SIMULATION.md) |

Results on the bare model (4.5 cm rocks, 30 random placements each, real hall floor texture):
the look from altitude finds 21–29 of 30 depending on rock colour and resolution, and the close
look 28–30 of 30; the pool, 1 cm cables, the cone and the chair are always flagged, and every
one of the 17 marked objects on the hall photo is flagged. Full tables in
[docs/BARE_GROUND_LOOK.md](docs/BARE_GROUND_LOOK.md).

GitHub Actions builds the package and runs the suites on every push.

## Repository layout

```
ros2_ws/src/safe_landing/
  src/landing_node.cpp         ROS 2 node: state machine, MAVROS, link-loss failsafe
  src/link_failsafe.cpp        failsafe logic: watchdog, latch, mode rules, landing plan
  src/look.cpp                 LOOK: summer model, spot selection
  src/look_bare.cpp            LOOK: bare-ground model
  src/feel.cpp                 rangefinders: slope and bump check
  src/motion.cpp               camera: moving objects
  src/geometry.cpp             pixel <-> ground, beam -> 3D point
  src/ultrasonic.cpp           rangefinder frame parser (no ROS)
  src/ultrasonic_node.cpp      ROS driver for the rangefinder on /dev/ttyUSB0
  include/safe_landing/        headers
  test/                        the test suites; test/data = hall photos
  test/node_sim/               closed-loop simulation of landing_node (fake_ros/ = no-ROS stand-in)
  config/params.yaml           every tunable number (simulation defaults)
  config/site_bare_indoor.yaml overrides for the test hall / real drone
  launch/sim.launch.py         simulation: bridge, MAVROS, node, rosbag
  launch/ardupilot.launch.py   real drone: MAVROS, node, camera, rangefinder, FC failsafe params
  src/fc_failsafe_node.cpp     sets the flight controller's FS_* failsafe parameters
  launch/record.launch.py      record camera + rangefinder (+ MAVROS) to a rosbag
docs/                          failsafe and bare-ground details
scripts/deploy_on_pi.sh        deploy to the Pi with backup and rollback
scripts/install_service.sh     start everything at boot (systemd)
scripts/survey_pi.sh           read-only report of what is on the Pi
scripts/run_sim.sh, batch.sh   simulation runs
sim/, tools/, docker/          simulation worlds, tools, container
```

## Status and known limits

**Not yet done:**

- **One real flight test, and it failed:** on 12 December 2026 the drone climbed into the ceiling
  of the hall. Its log has not been read yet. In the code there were three ways to climb (the
  hand-over assumed the 5 m look height; a stuck ultrasonic could raise the target height; RTL
  as a fallback). All three are fixed and checked in the closed-loop simulation, but the new
  version has **not flown yet**. The video of that test shows the drone also travelling far
  across the hall, past the safety net: that looks like a wrong position estimate (GPS under the
  roof, or optical flow) in LOITER / GUIDED, which the Pi cannot correct. Check the flight
  controller's position source before trusting LOITER and GUIDED indoors. Next: props-off bench test, then a
  low hover with someone on the motor kill.
- **Gazebo end to end** has not been run with the C++ node.
- **Camera calibration:** 53.5° is the OV5647's full-sensor field of view, not a calibration of
  this lens and mode. Rocks are judged in centimetres, so calibrate (`camera_calibration` is
  installed on the Pi) and set `camera_hfov_deg`, `camera_width`, `camera_height`.
- **Ultrasonic rangefinder driver** (`ultrasonic_node`) reads the real sensor (~10 readings/s with
  valid checksums in the first recording); its distances have not been checked against a tape
  measure yet.
- **ArduPilot parameters** are set by `fc_failsafe_node` through MAVROS. On the drone's
  Stellar H7 V2 (ArduCopter 4.6.3) it changed `FS_GCS_ENABLE` 0 -> 5, `FS_GCS_TIMEOUT` 5 -> 40 and
  `FS_OPTIONS` 16 -> 12 (`FS_THR_ENABLE` was already 3) and read them back. Since then the flight
  controller will not arm without the ground station and the radio connected
  ("PreArm: GCS failsafe on", "PreArm: Radio failsafe on").
- **After a link-loss landing** the latch stays set until the node restarts: reboot (or
  `sudo systemctl restart safe-landing`) before the next flight.
- **Unverified on the bench:** whether the Pi sees the ground station's heartbeat through MAVROS,
  the exact STATUSTEXT strings of this firmware, and how the joystick reaches the drone.
- **Landing radius:** set `required_radius_m` from the drone's size (half its diagonal plus a margin).

**Limits of the design:**

- **No GPS indoors.** ArduPilot accepts `GUIDED` only with a position estimate (for example
  optical flow). Without one the failsafe lands straight down and the drone cannot fly to a spot.
- **One rangefinder** cannot do the slope and bump spiral, so on the real drone the descent is
  camera-only (`feel_enabled: false`).
- **Bare model:** a rock the colour of the floor is seen only by its shadow; flat cardboard is
  flagged at its edges only; 2–3 cm pebbles are sometimes flagged, which costs landing spots.
- **No handover after a link loss:** by design the pilot cannot take the drone back by switching
  modes; only a disarm or a node restart ends it.
- **Summer model:** a green algae-covered pond can look like a lawn; thin wires and branches are
  not seen reliably; deep shadows can push the landing away from the mission point.
