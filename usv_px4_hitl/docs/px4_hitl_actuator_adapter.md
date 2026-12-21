# FCU actuator output → guarded simulation

[2026-12-15 verification and evidence](px4_hitl_actuator_validation_20261215.md).

`hitl_actuator_adapter` is implemented and tested **offline**. It consumes the
actual MAVROS raw source topic and publishes only `HitlThrustCommand` to a
private simulation gate. It has no FCU connection, MAVLink publisher, service
client, arm/mode request or automatic authorization. Default output is disabled.
It does not make the complete vessel HITL system ready.

## Source contract, not an inferred motor layout

The checked official V5 firmware commit is
`935addf1d6bec6e955b155494a52e7eb4b750eb3`:

- [`HIL_ACTUATOR_CONTROLS.hpp`](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/mavlink/streams/HIL_ACTUATOR_CONTROLS.hpp)
  copies `actuator_outputs_sim`, uses its boot/sample timestamp, sets armed/HIL
  in **mode**, and sets **flags=0**. Flags are not a channel-enable mask.
- [`PWMSim.cpp`](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/simulation/pwm_out_sim/PWMSim.cpp)
  normalizes reversible motors/other functions to `[-1,1]` and non-reversible
  motors to `[0,1]`. The adapter preserves negative values; it does not
  recenter `[0,1]` or infer armed state from positive controls.
- Local MAVROS `hil/actuator_controls` drops the original `time_usec` after
  converting it to a synchronized ROS stamp and does not retain wire identity.
  Raw input is used so those fields and CRC remain available for validation.

Enabling requires explicit source IDs, distinct zero-based left/right channel
indices `0..15`, and independent signs `+1/-1`. There is no default channel or
sign. All 16 values must be finite and within the wire's normalized range;
unsupported flags, zero/invalid sample times and malformed frames fail closed.

The **candidate** configuration remains controls[0] → left,
controls[1] → right, signs +1/+1, corresponding to proposed HIL output functions
Motor2/Motor1. This relationship has **not** been verified on the real V5.
Read back its HIL output functions and motor reversibility before hardware
testing; this change does not set them. The local modified PX4 SITL
`GZMixingInterfaceServo.cpp` is only the 2350 scale/side-topic reference, not
proof that official V5 functions are configured the same way.

The final gate retains `clamp(clamp(u,-1,1)*2350,-1000,8529.75)` N. Reverse
saturates early; neither this scale nor the fixture is a real-thruster calibration.

## No timer can renew a held output

Commands are emitted **only on a newly received, validated message 93**:

1. Check configured system/component, MAVLink framing, payload shape and CRC.
2. Check the original MAVROS receive stamp for age, monotonic progress and
   future/replay errors.
3. Check FCU `time_usec` strictly increases. A first-frame host-time anchor
   compares subsequent FCU progression with a monotonic receive clock.
4. Require both armed and HIL bits in the actuator packet, in addition to the
   gate's independent heartbeat check.
5. Require fresh, ready guard state and an explicitly authorized **new** session.
6. Use the older of receive time and mapped FCU time as command production
   time; never replace it with callback/timer time. Pre-session samples are
   not carried into the newly bound session.

The wall timer publishes diagnostics and detects gaps; it never resends a
valid command. It may emit a **sequence-zero invalidation** for a bound session,
which the gate rejects and latches off, rather than renewing a zero-force lease.
If that message is lost, or the process is killed, the independent gate still
expires its last valid command.

Defaults: FCU output gap/receive age 200 ms, cumulative clock drift budget
100 ms, guard-state freshness 100 ms. CRC/value/flags/clock failures latch the
input path until process restart. Normal disarm/HIL-bit loss blocks the session
without permanently faulting the sample clock, but restoring bits cannot
restore that session.

The first FCU-to-host offset and constant transport delay cannot be measured
from message 93 alone. CRC, IDs and boot nonces are not authentication. Signed
frame metadata is checked, not independently cryptographically verified; keep
the HIL domain private. Long-duration hardware drift/latency remains unverified.

## Session lifecycle

The adapter must observe a fresh **post-start inactive guard state**, followed
by a different explicitly authorized session. A transient-local cached inactive
message predating startup cannot prime it. Starting/restarting while the gate
is active cannot adopt the running token.

- A local stream/guard fault drops its binding and invalidates the old session.
- Restored data, restored mode bits and process restart do not authorize motion.
- For an input clock/CRC/value fault: restart the adapter, observe healthy
  input plus an inactive baseline, then obtain a new explicit session.
- The adapter never calls `hitl/session`. The operator/test driver owns that
  action. A missed transition conservatively leaves it unbound.

`/<boat>/devices/hitl/adapter_state` reports instance ID, input health,
fault latch, inactive-baseline readiness, bound session, accepted/rejected/
published frame counts, last FCU sample time and reason. Healthy input is not
EKF readiness, permission to arm or proof of valid vessel navigation.

## Wiring

Example **node parameters only**, not a hardware-test authorization:

```yaml
enable_output: true
mavlink_source_topic: /hitl_io/uas1/mavlink_source
guard_state_topic: /usv_1/devices/hitl/state
command_topic: /usv_1/devices/hitl/command
fcu_system: 1
fcu_component: 1
left_channel: 0
right_channel: 1
left_sign: 1
right_sign: 1
use_sim_time: false
```

Command topics must end in `/<boat>/devices/hitl/command`; the guard-state
topic must be the matching `.../state`. Parameters are startup/read-only.
Use the same private domain as the gate and MAVROS.

The bringup `hitl_io.launch.py` adds a second opt-in:
`enable_hitl_actuator_adapter` (default false), plus explicit
`hitl_actuator_command_topic`, `hitl_actuator_{left,right}_channel` and
`hitl_actuator_{left,right}_sign`. No ambiguous mapping is accepted. The entire
launch still starts nothing by default, and enabling the sensor-only path does
not enable the actuator adapter. No existing real-boat/SITL profile is changed.

## Verification boundary

Pure tests cover signed mapping, mode/flags, input age/clock drift, duplicate/
rewound times, invalid values and session lifecycle. ROS tests check safe
defaults, configuration immutability, CRC/payload validation and cached
pre-start guard rejection.

`test_hitl_actuator_simulation.py` uses a private Harmonic twin-prop fixture,
real MAVROS, both actual adapters and a loopback UDP fake FCU. It verifies
new-sample physics, message-93-only loss while heartbeats continue, real adapter
SIGKILL/restart, refusing startup-active sessions, source/CRC/value/time faults,
guard freshness, normal armed-zero output and explicit channel/sign mappings.
Only HIL_GPS/HIL_SENSOR may leave MAVROS for that fake FCU. Independent scene
poses verify acceleration and force removal.

These are development regressions, not held-out reliability trials. The fake
FCU emits scripted output; it is not the PX4 controller or a closed-loop
estimator. Sensors are synthetic and independent of vessel motion. Full vessel
sensing/dynamics, real V5 outputs/function mapping, EKF readiness, ARM software
and navigation remain unverified. No real hardware is needed for these tests.
