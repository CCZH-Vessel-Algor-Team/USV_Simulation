# PX4 HITL incremental implementation

This branch is based on local `develop` and is **not yet a validated real-FCU
HITL system**. An offline scripted-FCU/full-vessel profile now exists.
Development is in `/home/cc-liu/px4_hitl_usv_simulation` so it does
not overwrite the operator's existing modified workspace.

## What exists

- `hitl_gps_adapter` receives Gazebo NavSat, converts N/E/U to MAVLink N/E/D,
  maps simulation sampling time to the system-time epoch, encodes HIL_GPS and
  publishes a MAVROS raw message. It defaults to output disabled and does not
  open a serial port, arm the controller, or send control commands.
- The output can be explicitly enabled only with a Gazebo topic, MAVROS sink,
  distinct source IDs and a finite NavSat-to-MSL altitude offset. The operator
  must determine and validate this offset; setting it to zero is not proof that
  altitude is MSL.
- The same adapter can also publish `mavros_msgs/HilSensor` from native Gazebo
  IMU, Magnetometer and FluidPressure topics. Set all three input topics and
  `hil_sensor_topic` together. `imu_to_body_rpy_rad` and `mag_to_body_rpy_rad`
  describe the sensor mounts, defaulting to aligned axes. Data is sent in
  body FLU, Tesla and Pa, leaving wire conversions to MAVROS. Pressure altitude
  and temperature are derived using a standard atmosphere; they are not
  independent measurements from Gazebo.
- HIL_SENSOR packets are sent on new IMU samples; magnetometer and barometer
  bits are set only for new measurements. A clock fault or gap latches the
  affected path off until restart. After inertial output has started, losing
  magnetometer or pressure also stops HIL_SENSOR, independently of HIL_GPS.
- `HitlLeaseGuard` is now enforced by `HitlThrusterGate` inside `ThrusterTilt`
  when a new model configuration explicitly enables it. Existing profiles
  remain unguarded/unchanged by default. Guarded mode removes the legacy input
  subscriptions and checks the paired output before every physics step.
- Independent raw MAVROS heartbeats supply the actual HIL/armed bits; the
  sensor adapter can publish optional fresh, instance/sequence-tagged health.
  Sessions are explicitly authorized with replay-resistant generations and
  never automatically renewed on process/data recovery. Pause, reset, stalled
  physics, stale commands or health loss latch the pair off. See
  [the guard contract](px4_hitl_guard.md) for deadlines and scope.
- Candidate normalized outputs retain the 2350 scale and existing
  `ThrusterTilt` force limits of −1000 to 8529.75. The normalized-to-force
  signs/limits have been exercised through the physical plugin; this is not a
  verified FCU motor-channel mapping.
- `hitl_actuator_adapter`, disabled by default, receives CRC-checked raw
  HIL_ACTUATOR_CONTROLS from an explicit FCU source and publishes only newly
  sampled paired commands to the private gate. It checks mode, flags, all
  normalized values, receive age and FCU time progression. It requires explicit
  channel/sign configuration and a post-start inactive baseline followed by a
  new operator-authorized session; it has no authorization/FCU command clients.
  See [the actuator contract](px4_hitl_actuator_adapter.md).

## Offline tests and constraints

The [2026-12-15 actuator validation](px4_hitl_actuator_validation_20261215.md)
records the actual adapter/MAVROS/mock-FCU/physics path, startup/restart refusal,
source and sample-time fault tests, final regressions and persistent evidence.

The subsequent [full-vessel validation](px4_hitl_full_vessel_validation_20261215.md)
adds an offline x86 profile using the complete CCS hull/world and native
motion-coupled GNSS/IMU/magnetic/pressure inputs. Signed motion, wire feedback,
pause/reset/stream-loss inhibition and the actual system composition have passed
development checks. Two earlier attempts unexpectedly latched sensor checks;
their cause is still unresolved. New clock/callback diagnostics do not constitute
a repair or a reliability claim. Defaults and freshness limits were not widened.

The [subsequent offline investigation](px4_hitl_reliability_20261215.md)
reproduced two pre-authorization sensor latches. A fixed-size first-fault timing
trace matched the same native samples to an independent subscriber: magnetic/GPS
callbacks were processed about 99 ms later in the C++ adapter. The precise
transport/scheduling/blocking source is still unproven, so no timing limits or
acceptance rules were changed. Both failed runs are retained; the default CTest
pass does not supersede them. Bringup now also contains a transport-free parameter
backup/recovery core and file-only auditor, tested with used-list shrinkage,
side effects and unknowns. It has not been integrated into a new hardware harness.

The [callback root-cause repair](px4_hitl_callback_repair_20261215.md) then captured
an actual 100ms sleep in gz-transport 13.6.0 `OnNewSrvConnection` while its
topic-reception mutex was held. The standalone sensor executable now reserves
its own unused service-discovery port before creating a Gazebo Node, leaving the
message plane, partition, world service clients and all safety limits untouched.
The same late-service regression fails on the preserved old executable and passes
on the repair; a real magnetic-input gap still latches without automatic recovery.
Two unoptimized full-vessel runs still exceeded the cumulative clock budget due
to independently measured source-world slowdown (not the old callback queue).
One separately budgeted RelWithDebInfo build of the same source passed both
unchanged full-vessel development cases, with about 22ms source drift before the
deliberate faults. This establishes a bounded optimized-build result, not universal
timing stability. All previous failures, including an unexplained Gazebo exit in
the unoptimized default regression, are retained.

The [2026-12-14 validation record](px4_hitl_guard_validation_20261214.md)
lists measurements, passed/skipped checks, the unrelated M10 test-path blocker,
and durable evidence paths.

The isolated router test starts the actual local MAVROS router with an explicit
UDP loopback endpoint, sends synthetic Gazebo sensor messages and receives
HIL_GPS and HIL_SENSOR at a mock UDP FCU. It verifies low-speed units, MSL
offset, sensor mounting, wire axes and units, update masks and source IDs. It
also verifies that HIL_SENSOR stops after a magnetometer gap and does not
resume when that data source returns. The adapter test checks that output
defaults off and duplicate GPS timestamps latch publication off.

The `usv_bringup` feature branch includes `launch/hitl_io.launch.py`. It
starts no processes by default. The enabled configuration was smoke-tested
with a local UDP fake FCU in its separate ROS domain. A headless Harmonic
sensor fixture using the CCS topic names and native sensor systems also
produced both wire messages; at rest the packet contained about −9.8 m/s² on
FRD Z and 1013.25 hPa at the fixture's sea-level reference. This fixture did
not run the CCS hull or models. Confirm the actual model and timing before
a live test.

Guard unit tests and an isolated Harmonic/MAVROS/UDP mock-FCU regression now
cover first-command and production-age expiry, bypass attempts, command and
sensor-adapter SIGKILL/restart, auxiliary-input loss, replay/age faults,
heartbeat/HIL/armed loss, bad CRC, pause/reset and server SIGSTOP. Independent
scene poses check actual thrust acceleration and its removal, not just command
echo. The fixture is not the full vessel. These are development cases, not
held-out reliability evidence.

A disarmed real V5 sensor-only bench trial observed GPS, IMU, magnetic field
and pressure inside PX4. It did not establish GPS estimator fusion or a
control loop. See `docs/rigs/v5_hitl_sensor_bench_20261214.md` in the main
workspace for the test and parameter-restoration limitations.

On 2026-12-15, a separately approved **single disarmed 30-second full-CCS
sensor-only trial** observed GNSS position/velocity aid sources fused, fresh
valid local/global position, and finite final innovation ratios on the real V5.
The one local-position sample still had `heading_good_for_control=false`; full
heading/ARM/navigation readiness and actuator control remain unverified.
An automatic restoration check stopped because HIL exposes a smaller used-
parameter list; a reviewed restoration-only recovery then restored all 996
backed-up values, including simulated gyro biases and saved magnetic declination,
and verified non-HIL/disarmed state after reboot. See the main workspace's
`docs/rigs/v5_hitl_full_vessel_bench_20261215T055323Z.md`. No additional hardware
injection/reboot/motion is authorized by that completed trial.

The MAVLink definition labels `eph/epv` as dilution of precision; the inspected
PX4 HIL receiver instead consumes the values as position accuracy. Values in
the isolated test are illustrative and **must not be considered calibrated**.

Next: retain the optimized build and validate source pacing over longer bounded loads,
then continue ARM profile/time/TF/perception integration and plan a newly approved
heading/output observation. Full-vessel I/O/dynamics and real V5 GNSS fusion have
bounded development evidence, not a real PX4 motion loop or long-term timing
clearance. V5 motor mapping and full navigation readiness, GCS forwarding and
real-boat actuator isolation remain unverified.
