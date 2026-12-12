# Link-loss failsafe (Raspberry Pi 5 + ArduPilot on Stellar H7 V2)

If the drone loses the ground station or the joystick while armed, the Pi takes the
vehicle into the safe-landing algorithm and lands. **It keeps landing even if the link
comes back**, because handing the vehicle back to a pilot mid-descent may be the
dangerous part.

## What happens, in order

| t after the loss | What |
|---|---|
| 0 | A link goes quiet (`failsafe_gcs_timeout_s` = 2 s, joystick 1 s), or ArduPilot sends a "GCS Failsafe" / "Radio Failsafe" STATUSTEXT (that one trips at once). |
| +10 ms | The watchdog thread latches and asks ArduPilot for `GUIDED`. ArduPilot holds position when it enters GUIDED. This thread has its own callback group and never waits for camera or LOOK work. |
| next control tick (50 ms) | The control thread takes over and picks a plan from height above ground: |
| | below 4 m, no camera or no height: `LAND` straight away |
| | 4 to 11 m: look for a spot from where it is, then confirm, descend, `LAND` |
| | higher than 11 m: come down to 10 m first, then as above. It never climbs. |
| any time after | A mode switch by the pilot (or an RTL from the autopilot) is overridden every 0.3 s: `GUIDED` while the algorithm runs, `LAND` once it is landing. If the autopilot or pilot selects `LAND`, the node follows it. |
| fallbacks | No safe zone, too many looks, too many go-arounds, a lost rangefinder: `LAND` where it is. **Never RTL** once the link is lost. |
| backstop | `GUIDED` refused for 1.5 s (no position estimate): `LAND`. Control thread silent for 2 s: the watchdog thread requests `LAND` itself. |
| end | Touchdown or auto-disarm. `*_result.json` gets `"outcome": "failsafe_landed"` and a `failsafe` block. |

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
| `FS_THR_ENABLE` | 3 (Land) | Radio loss is handled by the flight controller first. That lands without choosing a spot, and the Pi follows it. |
| `FS_OPTIONS` | 12 (bit 2 plus bit 3) | Bit 2: don't leave GUIDED on a radio failsafe. Bit 3: keep landing on any further failsafe. |
| `DISARM_DELAY` | default or lower | The node ends the run on auto-disarm. |

Telemetry to the Pi: the serial port MAVROS uses needs `SERIALn_PROTOCOL` = 2 (MAVLink 2),
and its stream rates must include extended status (landed state) and RC channels. If setpoints
are ignored, check `SYSID_MYGCS` against MAVROS's `system_id`.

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
disarmed and arming behaviour, mode enforcement against a pilot who switches modes, and the
height-based plan. `landing_node.cpp` itself needs ROS and MAVROS to build, so it is covered by
the CI build, not by that test.
