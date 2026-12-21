# Simulation-only HITL thrust gate

This gate is now integrated into `ThrusterTilt`, **opt-in and off by default**.
It is not a hardware safety controller and does not make this branch a complete
HITL system. No code in the gate opens an FCU connection, publishes MAVLink,
arms the FCU or automatically authorizes a session.

## Enforcement

- In enabled mode there are **no subscriptions** to legacy
  `/<boat>/thrusters/{left,right}/thrust`. Both simulated forces are assigned
  from the gate immediately before propulsion physics, under the same mutex.
  Diagnostic `thrust_applied` topics are outputs, not alternative actuators.
- The independent FCU input is the actual MAVROS raw source topic. Only a
  CRC-valid PX4 Rover heartbeat from the configured system/component is used.
  Both the armed and HIL bits must remain set.
- The independent sensor input is `HitlSensorHealth`, emitted by
  `hitl_gps_adapter` only when `health_topic` is explicitly configured and all
  GPS/IMU/magnetic/pressure paths are configured. Reports check validated GPS,
  all four sample clocks, auxiliary freshness and the sensor fault latch.
  Killing the adapter stops these reports; restarting changes its instance ID.
- Physics must provide fresh joint feedback and advancing simulation steps.
  Pause, time reversal, reset, missing feedback and a wall-clock stall revoke
  the session. Reset also invalidates cached physics handles, so feedback is
  discovered and enabled again instead of silently remaining unavailable.
- A paired command must have the current session, a strictly increasing
  nonzero sequence, finite values and a fresh, strictly increasing production
  timestamp. Timestamp age is checked during application too, not just at
  reception. Unknown, duplicated, stale or malformed commands revoke the pair.

Timeouts use `steady_clock`, not simulation time. Production stamps use the
same x86 system clock as MAVROS and the adapter. System-clock regressions also
inhibit output. Defaults are:

| Stream/check | Deadline |
|---|---:|
| Paired command and first command after authorization | 200 ms |
| Simulation-step wall-clock freshness | 200 ms |
| FCU heartbeat | 1500 ms |
| Sensor-health report | 200 ms |
| Sensor adapter's native input gaps | 500 ms (`max_gap_ms`) |

The gate's wall timer runs at 20 ms; actual forces are checked each physics
step. Native sensor loss is detected by the adapter's own gap limit and health
report, not necessarily within the command's 200 ms deadline. Zero force is
not braking: a free-floating vessel can coast.

## Explicit wiring, no existing profile changed

For a **new, isolated** CUSTOM boat configuration, the relevant fragment is:

```yaml
robot_1:
  thruster_config: CUSTOM
  vessel_devices:
    enabled: true
    thruster_tilt_enabled: true
    hitl_guard:
      enabled: true
      ros_domain: 62
      mavlink_source: /hitl_io/uas1/mavlink_source
      sensor_health: /hitl_io/sensor_health
```

The normal per-vessel configuration validation rejects native-thruster layouts,
YAML-generated thrusters, missing topics, invalid types and out-of-range
timeouts. Enabling an invalid SDF configuration fails closed, not back to
legacy thrust. No real-boat or working SITL profile is enabled by this change.

The matching `hitl_io.launch.py` accepts optional
`hitl_sensor_health_topic:=/hitl_io/sensor_health`; its default is empty and
the entire launch still starts no processes by default. When the model's gate
is enabled, **all of that ThrusterTilt instance's ROS endpoints** use the
selected HIL domain. Gazebo Transport remains on the selected simulation
partition. Domain/partition isolation is not network authentication.

## Simulation interfaces

Under `/<boat>/devices/`:

- `hitl/state` (`HitlGuardState`, reliable transient-local, wall-published):
  actual armed/HIL freshness, sensor health, simulation/physics readiness,
  current session, authorization generation, forces and last reason.
- `hitl/session` (`SetHitlSession`): an explicit operator action, never called
  automatically by a launch file or adapter. An authorization request must
  quote the current `authorization_generation`. The server creates a session
  and consumes that generation. Active leases cannot be renewed by the service.
  A fault/reset consumes another generation, rejecting queued authorization
  retries. Revocation is always allowed.
- `hitl/command` (`HitlThrustCommand`, best-effort volatile depth 1): paired
  normalized left/right values with system-time `header.stamp`, session ID and
  sequence. Output is `clamp(clamp(value, -1, 1) * 2350, -1000, 8529.75)` N.

Adapter and model boot IDs are random replay barriers, not credentials.
Heartbeat has no sender timestamp: its age is measured from MAVROS's receive
stamp, not proof that an upstream network did not delay it. CRC and source IDs
do not authenticate a publisher. Do not expose the HIL domain to untrusted
writers or treat these software checks as physical actuator isolation.

The [HIL actuator adapter](px4_hitl_actuator_adapter.md) now connects raw FCU
outputs to paired commands, separately opt-in and offline-tested. It never
calls `hitl/session` and never refreshes cached output on a timer. Mapping
indices/signs are explicit; real V5 motor-function mapping remains unverified.
The guard-specific test below retains a disposable producer; the separate
actuator integration test uses the actual adapter through MAVROS/UDP.

## Verification and remaining limits

`test_hitl_guard_simulation.py` starts:

1. a private headless Harmonic world with the actual `ThrusterTilt` plugin on
   a free-floating, fully submerged twin-prop fixture and an unguarded sibling;
2. an independent synthetic sensor producer, the real sensor adapter and the
   local MAVROS `hil` plugin/router;
3. a loopback UDP fake FCU and, for SIGKILL tests, a disposable command process.

Only HIL_GPS/HIL_SENSOR may leave MAVROS for that fake FCU. No serial port or
hardware endpoint is accepted by this test. Independent Gazebo scene poses
verify positive acceleration with thrust and near-zero acceleration after
inhibition (not a claim of zero velocity). Other checks cover:

- direct/internal-topic bypass attempts and unchanged unguarded sibling input;
- first-command expiry, production-age expiry, duplicates, wrong session,
  stale/future stamps and NaN;
- command SIGKILL and same-session restart without automatic authorization;
- actual sensor-adapter SIGKILL/restart and a native magnetometer gap;
- heartbeat loss, bad CRC, HIL loss, disarm, pause/reset and server SIGSTOP;
- stale authorization requests and candidate left/right sign/force saturation.

These are development regression tests, not held-out trials or a reliability
estimate. The fixture is not a full CCS/M10 hull, uses synthetic sensor timing,
and does not validate EKF GPS fusion, controller outputs, steering, ARM
business software, perception or real actuator isolation. Do not arm a real
FCU simply to satisfy this gate on the current incomplete branch.
