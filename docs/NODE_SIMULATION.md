# Closed-loop simulation of the landing node (`test/node_sim`)

On 12 December 2026 the drone climbed into the ceiling of the test hall during a test and was
nearly destroyed (its flight log has not been read yet). The unit tests had all passed: they test the pieces (the latch, the
plan, the look), not the node flying a drone. `test/node_sim` does that. It compiles the real
`src/landing_node.cpp`, unchanged, and flies it against:

| Simulated | How |
|---|---|
| ArduCopter 4.6 | modes STABILIZE, ALT_HOLD, LOITER, GUIDED, LAND, RTL (climbs to 15 m first, the worst case); speed and acceleration limits; `FS_THR_ENABLE` 3, `FS_GCS_ENABLE` 5 with `FS_GCS_TIMEOUT` 40 s, `FS_OPTIONS` 12; auto-disarm after landing; refuses LOITER / GUIDED / RTL without a position estimate; STATUSTEXT "Radio Failsafe", "GCS Failsafe", "... Cleared", "Battery 1 low" |
| MAVROS | `/mavros/state` only with the 1 Hz heartbeat (so the mode the node sees can be a second old), pose at 30 Hz with 1 cm noise, extended state, set_mode with a delay, `cmd/command` |
| Ultrasonic rangefinder | 10 Hz, 1 cm noise, the A01NYUB's blind zone (reads about 0.28 m when closer); faults on demand |
| OV5647 camera | 640 x 480 at 7.5 Hz, drawn from the real floor texture of the test hall (`test/data/site_floor_tile.jpg`) through the node's own camera model, with a pool, rocks (drawn like the ones `test_look_bare` was tuned on), cables, boxes or clutter; dark beyond the edge of the floor, like a wall |
| Radio, ground station, pilot | the pilot takes off and flies (hover, cruise, climb); links drop and come back; a pilot who flips the mode switch every 3 s after the link is back, including to RTL; the pilot handing over in GUIDED |
| Computer speed | optionally, the node's control thread is held 20 times as long as LOOK takes here (about Pi 5 speed); the watchdog thread is not held, as on the real executor |

`fake_ros/` stands in for rclcpp and the messages: one thread, simulated time, no ROS. The
same scenario with the same seed runs the same way (except with the Pi-speed option, which
measures real time).

## The rules checked on every 10 ms tick

1. It never touches the ceiling, and never falls (disarmed in the air).
2. From the take-over (link-loss latch, or the pilot's hand-over to GUIDED) it never climbs more
   than 0.25 m above the height it was at, plus what momentum it already had when climbing.
3. The node never sends a setpoint above that height.
4. No RTL chosen by the node or the flight controller indoors or after a link loss.
5. After a latch: the buzzer goes on within 0.2 s; the first mode the node asks for is LOITER;
   no pilot mode lasts more than 2.6 s; LOITER does not last more than 13 s; it ends on the
   ground and disarmed; the buzzer goes off.
6. A spot the node chose itself is at least 0.25 m from every object on the floor, and the
   descent onto it drifts at most 0.35 m sideways.
7. A forced straight-down landing does not end in the pool or on a box when the node could have
   looked (position estimate, camera, high enough) and open floor was within 2 m.
8. After a battery failsafe the node asks for nothing but LAND.
9. In `GUIDED_NOGPS` the thrust (a climb rate) is never above 0.5: no climb asked for.
10. Without a position estimate, with a camera, from 1 m or higher: it does not land in the pool
    when open floor was within 2 m.
11. No latch without a real link loss, and none before it.

## Scenarios

| Group | Scenarios |
|---|---|
| radio lost while hovering, 1 to 5 m, LOITER and STABILIZE | 16 |
| radio lost while flying 1, 2, 3 m/s in three directions | 9 |
| radio lost while climbing 0.5 and 1 m/s, 1.2 m under the ceiling | 4 |
| link back after 1, 5, 15 s; the pilot flips STABILIZE / LOITER / ALT_HOLD / RTL, or keeps selecting RTL | 4 |
| rangefinder dead, dying at the loss, stuck at 0.3 / 0.6 / 1.2 / 7.4 m, no echo, 25 % short spikes, 0.8 m long or short, blind below 1.2 m; each at 2 and 3.5 m, 1 m under the ceiling | 22 |
| no position estimate at 3 and 1.5 m; position estimate lost 4 and 12 s into the failsafe | 4 |
| height estimate drifting up or down 0.08 m/s, ceiling 1 m above | 2 |
| camera dead, camera dying at the loss | 2 |
| floor plain, pool, rocks, cables, clutter, mixed; at 3 and 4.5 m | 12 |
| pilot hands over in GUIDED at 1.5, 2.5, 3.5, 5 m, 0.8 m under the ceiling; with a stuck rangefinder; over clutter; rangefinder dead | 7 |
| ground station lost (seen by the Pi; not seen, so the flight controller trips after 40 s); both links; ground station back with the pilot fighting | 4 |
| low ceiling (2.8 m over 2.4 m; 3.2 m over 2.8 m at 2 m/s) | 2 |
| set_mode missing for 4 s; mode changes taking 0.6 s | 2 |
| no loss; a "Radio Failsafe Cleared" text alone | 2 |
| steady push of 0.6 and 1.5 m/s² during the failsafe | 2 |
| node (re)started in the air, then radio lost; also with the rangefinder dead | 2 |
| Pi-speed computer: three floors, a pilot fighting with RTL, the GUIDED hand-over under a low ceiling | 5 |
| battery failsafe 0.5, 6, 12 s into the link-loss failsafe | 3 |
| **no position estimate** (no local position published, as on the drone now): pool at the edge and in the middle at 1.5, 2.5, 3.5 m; drifting toward the pool; plain floor; rangefinder dead; climbing under a low ceiling; pilot fighting; camera dead | 12 |
| radio lost while armed on the ground | 1 |
| **random** (`--fuzz N`): height, ceiling, mode, speed and direction, climb, which link, rangefinder fault, floor, camera, position estimate, drift, push, mode-change delay, link coming back with a fighting pilot | N |

## Results

Run on 12 December 2026 (x86 cloud machine):

| Code | Fixed scenarios (105) | Random scenarios |
|---|---|---|
| version that crashed (commit 7b7caab) | 95 pass, **10 fail**: 5 hit the ceiling (all the pilot's GUIDED hand-overs at 2.5 to 3.5 m and over clutter: the node asked for 4.6 to 4.8 m, the 5 m look height), plus RTL as a fallback indoors | not run |
| before the no-position landing | 105 pass | 204 of 204 pass (the 300-run was stopped at 204 for time) |
| this version (no-position landing, STATUSTEXT fix) | **117 pass** | **100 of 100 pass** |

The largest climb above the take-over height in any scenario is 0.22 m: the pilot flipping to
RTL after the link is back, with the node running at Pi speed (it switches the mode back within
about 0.4 s). The next largest, 0.19 m, is momentum when the link goes while climbing at 1 m/s.
Without a position estimate, with the pool below the drone (edge or middle, 1.5 to 3.5 m), it
moved off the blue and landed beside the pool in every scenario.

The crash video (IMG_3438) shows more than a climb: the drone travels far across the hall at
height, past the safety net, and comes down behind it. A drift that large is what a wrong
position estimate does in LOITER or GUIDED (indoors: GPS under a roof, or optical flow), and no
logic on the Pi can see that from the same estimate. This simulation assumes the estimate is
right (1 cm noise, optional height drift). Until the flight log shows what happened, check the
position source before relying on LOITER and GUIDED indoors.

## Running it

```bash
# with the package (colcon test runs a quick subset of 8):
colcon test --packages-select safe_landing
build/safe_landing/test_node_sim                   # every scenario
build/safe_landing/test_node_sim --fuzz 300        # plus 300 random ones
build/safe_landing/test_node_sim -v -k "pool"      # the node's log for the pool scenarios
build/safe_landing/test_node_sim --frame mixed 0 0 3 /tmp/x   # one camera frame + LOOK result
# without ROS (any machine with g++ and OpenCV 4), also against another landing_node.cpp:
bash ros2_ws/src/safe_landing/test/node_sim/build.sh [path/to/landing_node.cpp] && /tmp/node_sim
```

## What it does not show

- It is a model. ArduCopter's real controllers, its EKF (and how it drifts indoors), the real
  ultrasonic in prop wash, the real lens and lighting, and the real timing of MAVROS are all
  simpler here. It finds logic errors like the one that climbed into the ceiling; it does not
  replace a careful hover test.
- Walls, pillars and people are not in it. The search moves at most 2 m from where the drone
  stopped and toward open floor in the picture, but the camera only sees the floor.
- ROS quality-of-service settings are not modelled. That is how the first real flight's bug was
  missed: the node's STATUSTEXT subscription was "reliable" and MAVROS publishes it "best
  effort", so on the drone the node never heard "Radio Failsafe" (fixed; the log said so).
- How the ground station and the joystick really reach the drone, and whether the Pi sees the
  ground station's heartbeat, is still to be checked on the bench.
