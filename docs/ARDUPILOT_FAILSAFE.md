# Link-loss failsafe (Raspberry Pi 5 + ArduPilot on Stellar H7 V2)

If the drone loses the ground station or the joystick while armed, the Pi takes the
vehicle into the safe-landing algorithm and lands. **It keeps landing even if the link
comes back**, because handing the vehicle back to a pilot mid-descent may be the
dangerous part.

## What happens, in order

| t after the loss | What |
|---|---|
| 0 | A link goes quiet (`failsafe_gcs_timeout_s` = 2 s, joystick 1 s), or ArduPilot sends a "GCS Failsafe" / "Radio Failsafe" STATUSTEXT (that one trips at once). |
| +10 ms | The watchdog thread latches, turns the buzzer on (aux function 30, Lost Vehicle Sound, through `MAV_CMD_DO_AUX_FUNCTION`) and asks for `LOITER`, once even if the mode already looks right: the mode it sees comes with the 1 Hz heartbeat and may be a second old. This thread has its own callback group and never waits for camera or LOOK work. |
| next control tick (50 ms) | **Brake.** The ceiling is set: the drone is never sent above the height it is at now. It waits in `LOITER` until it has stopped (under 0.3 m/s, at most 8 s). If the flight controller has already switched to `LAND` for the same link loss, the Pi takes that over and asks for `LOITER` instead (`failsafe_take_over_fc_land`). After a failsafe of another kind (battery, EKF, ...) it follows the flight controller's `LAND`. |
| no position estimate | Indoors without GPS or optical flow there is no local position, LOITER is refused, and LAND drifts. Instead: `GUIDED_NOGPS`, attitude targets from the Pi at 20 Hz, thrust as a climb rate (0.5 = hold height) and never above 0.5. Blue in the landing circle in the camera picture (the pool): hold height, tilt 6° away for 1 s, 6° back for 0.6 s, level 1.5 s, look again (up to 6 times). Clear: descend; below 0.8 m by the rangefinder, `LAND`. `fc_failsafe` clears `GUID_OPTIONS` bit 3 so that thrust means climb rate. |
| when stopped | **Plan** from the height above the floor where it stopped: below `failsafe_min_look_agl_m` (2.5 m indoors), no camera or no height: `LAND` straight down. Otherwise `GUIDED`, look from that height (above 11 m: come down to 10 m first). It never climbs. |
| search | Move over the chosen spot, hold until it is still (under 0.2 m/s for 1.5 s), confirm it, then descend **straight down** (only the height changes; no turning without the slope check). A close look at 3 m can reject it: then it looks again from where it is (no climbing back up). No spot wide enough: the widest gap that still fits the drone (`failsafe_fallback_radius_m`). Nothing at all in view: fly to another viewpoint at the same height, toward the open floor in the picture (at most 4 moves of up to 1 m, within 2 m of where it stopped). Still nothing: back over the most open floor seen, and `LAND` there. |
| any time after | The wanted mode is asked for every 0.3 s even when it looks right, so a pilot who flips the mode switch (even to RTL, which climbs) gets at most about 0.4 s. |
| backstop | `LOITER` or `GUIDED` refused for 1.5 s (no position estimate): `LAND`. Control thread silent for 2 s: the watchdog thread requests `LAND` itself. The flight controller's own `FS_GCS_TIMEOUT` (40 s) `LAND` during the search is followed. |
| end | Touchdown or auto-disarm: buzzer off. `*_result.json` gets `"outcome": "failsafe_landed"` and a `failsafe` block. |

**Never above the take-over height.** Every setpoint is clamped to the height at the take-over
(link loss, or the pilot's hand-over to `GUIDED`). If the rangefinder reads more than 15 cm
higher above the floor than at the take-over for 5 readings in a row (the height estimate has
drifted), the limit comes down by that much. The rangefinder itself is checked against the
height estimate (the local z the drone had on the floor before take-off): if they disagree for
5 readings (a stuck ultrasonic), it is not used until they agree again.

The latch is cleared only by restarting the node. A link is only watched after it has been
heard once, and nothing trips while disarmed, so a bench with no ground station is quiet.
At arming every link gets a fresh timeout.

**The pilot cannot take the drone back by switching modes. That is the requirement, and it
is also a hazard.** The ways out are: disarm / motor kill (the node never blocks that),
or stop the node (the flight controller's own failsafe then applies).

## Which links are watched

| Link | How | Parameters |
|---|---|---|
| Ground-station heartbeat | MAVLink HEARTBEAT from `failsafe_gcs_sysid` on `failsafe_mavlink_topic` | `failsafe_gcs_timeout_s` (0 = off) |
| Joystick, ROS | `sensor_msgs/Joy` freshness | `failsafe_joystick_topic`, `failsafe_joystick_timeout_s` |
| Joystick, MAVLink | a message id from the ground station, e.g. 69 MANUAL_CONTROL | `failsafe_mavlink_joystick_msgid` |
| The autopilot's own verdict | STATUSTEXT containing a pattern (and not "Cleared") | `failsafe_statustext_patterns` |

**Two things to check on the bench, because they depend on your setup and I could not test them:**

1. *Does the Pi see the ground-station heartbeat at all?* Run
   `ros2 topic list | grep -i mavlink` (the topic is `mavlink_source` in recent MAVROS,
   older ones used `mavlink/from`), then with the ground station connected look for
   `sysid: 255, msgid: 0`. If it never appears, the heartbeat channel never arms and
   **does not protect you**. The node warns about this 15 s after arming
   (`'ground station heartbeat' has not been heard since arming`). The STATUSTEXT path still works.
2. *Where does the joystick go?* If it reaches ArduPilot through the ground-station box as
   RC or MANUAL_CONTROL, the Pi may never see it. Then the joystick loss is only caught by
   ArduPilot's radio failsafe, via the STATUSTEXT path. Confirm the exact STATUSTEXT strings your firmware
   prints and edit `failsafe_statustext_patterns`.

Do not run MAVROS with the same MAVLink system id as the ground station (255).

## ArduPilot parameters

I checked the value lists against the [ArduCopter 4.7 parameter list](https://ardupilot.org/copter/docs/parameters-Copter-stable-V4.7.3.html)
and the [GCS failsafe page](https://ardupilot.org/copter/docs/gcs-failsafe.html). Check them
against your firmware version.

The flight controller has its own failsafes, and they would otherwise **pre-empt the Pi**: at the
default `FS_GCS_TIMEOUT` of 5 s it would switch to LAND in the middle of the look-and-descend,
and the Pi could only follow. So the Pi acts first and the flight controller is the backstop:

| Parameter | Value | Why |
|---|---|---|
| `FS_GCS_ENABLE` | 5 (Land) | Backstop if the Pi dies. |
| `FS_GCS_TIMEOUT` | about 40 s (range 2 to 120) | Longer than a whole look, descend and land (about 25 s plus a retry). Shorter pre-empts the algorithm. Longer leaves you uncovered if the Pi dies. |
| `FS_THR_ENABLE` | 3 (Land) | Radio loss: the flight controller switches to LAND at once; the Pi takes that over (brake, search). If the Pi is dead, the LAND stands. |
| `FS_OPTIONS` | 12 (bit 2 plus bit 3) | Bit 2: don't leave GUIDED on a radio failsafe. Bit 3: keep landing on any further failsafe. |
| `DISARM_DELAY` | default or lower | The node ends the run on auto-disarm. |

Telemetry to the Pi: the serial port MAVROS uses needs `SERIALn_PROTOCOL` = 2 (MAVLink 2),
and its stream rates must include extended status (landed state) and RC channels. If setpoints
are ignored, check `SYSID_MYGCS` against MAVROS's `system_id`.

**Indoors, keep RTL off the mode switch.** A pilot who selects RTL makes ArduPilot climb to
`RTL_ALT` (15 m by default). The Pi switches it back within about 0.4 s, which in the simulation
still costs about 0.1 m of climb.

## Running it

```bash
ros2 launch safe_landing ardupilot.launch.py fcu_url:=/dev/ttyACM0:921600
```

`/dev/ttyACM0` is the USB port of the flight controller, `/dev/ttyUSB0` the CP2102 adapter.
The pilot flies out and switches to `GUIDED` to start the landing algorithm; auto-takeoff is
off. Pass `feel_enabled:=true` only if both range beams are connected.

## Things that depend on your hardware

- **`feel_enabled`** (slope and bump check) needs the tilted second beam. With a single
  ultrasonic rangefinder it cannot work, so the ArduPilot launch file turns it off: the descent
  is camera-only, ending in `LAND`. The ultrasonic should be wired to the flight controller, which
  uses it for landing.
- **Camera field of view.** `camera_hfov_deg` is 102 in `params.yaml`, which is the
  Camera Module 3 Wide. A standard OV5647 module is much narrower (about 54 degrees, but check
  your lens), and a wrong value puts every candidate spot in the wrong place. Calibrate and set it.
- A rangefinder that reaches only a few metres leaves the node on the autopilot's height estimate
  above that, which is fine for choosing a spot.

## Tests

`test/test_link_failsafe.cpp` covers the latch (including "reconnecting does not clear it"), the
disarmed and arming behaviour, mode enforcement against a pilot who switches modes, the
height-based plan and the flight controller parameters. `test/node_sim` runs the real
`landing_node.cpp` in closed loop against a simulated ArduCopter with these failsafes; see
[NODE_SIMULATION.md](NODE_SIMULATION.md).
