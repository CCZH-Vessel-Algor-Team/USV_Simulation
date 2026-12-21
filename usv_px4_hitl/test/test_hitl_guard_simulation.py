"""Actual HitlThrusterTilt physics on an isolated synthetic twin-prop rig, no FCU.

Synthetic samples feed the real raw-MAVLink adapter, UDP bridge and
mavlink-routerd; a loopback UDP mock FCU supplies heartbeats. No serial port is
opened and no MAVROS process is involved.
"""
import collections
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time
import uuid

import numpy as np
import pytest

from hitl_router_test_support import free_udp_port, router_executable, write_router_config


def fixture_model(ns, domain, guarded):
    parts = []
    for side, y in (('left', 0.75), ('right', -0.75)):
        for name, mass in (('tilt', 0.2), ('engine', 0.5), ('propeller', 0.1)):
            parts.append(f'''<link name="{ns}/{side}_{name}_link">
              <pose>0 {y} -0.3 0 0 0</pose><inertial><mass>{mass}</mass>
              <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
              </inertial></link>''')
        parts.append(f'''<joint name="{ns}/{side}_tilt_joint" type="revolute">
          <parent>{ns}/base_link</parent><child>{ns}/{side}_tilt_link</child>
          <axis><xyz>0 1 0</xyz><limit><lower>0</lower><upper>1.3089969389957472</upper>
          <effort>10000</effort><velocity>0.25</velocity></limit></axis></joint>
          <joint name="{ns}/{side}_engine_fixed" type="fixed">
          <parent>{ns}/{side}_tilt_link</parent><child>{ns}/{side}_engine_link</child></joint>
          <joint name="{ns}/{side}_engine_propeller_joint" type="revolute">
          <parent>{ns}/{side}_engine_link</parent><child>{ns}/{side}_propeller_link</child>
          <axis><xyz>1 0 0</xyz></axis></joint>''')
    if guarded:
        plugin = f'''<plugin filename="libHitlThrusterTilt.so" name="usv_px4_hitl::HitlThrusterTilt">
          <hitl_guard_enabled>true</hitl_guard_enabled>
          <hitl_ros_domain>{domain}</hitl_ros_domain>
          <hitl_mavlink_source>/test/fcu_source</hitl_mavlink_source>
          <hitl_sensor_health>/test/sensor_health</hitl_sensor_health>
          <hitl_heartbeat_timeout_ms>400</hitl_heartbeat_timeout_ms>'''
    else:
        plugin = '''<plugin filename="libThrusterTilt.so" name="usv_vessel_devices::ThrusterTilt">'''
    return f'''<model name="{ns}"><pose>0 {0 if guarded else 20} 0 0 0 0</pose>
      <link name="{ns}/base_link"><inertial><mass>100</mass>
      <inertia><ixx>100</ixx><iyy>100</iyy><izz>100</izz></inertia></inertial></link>
      {''.join(parts)}
      {plugin}
      <namespace>{ns}</namespace><max_angle>1.3089969389957472</max_angle>
      <speed>0.25</speed><tolerance>0.005</tolerance><fluid_level>0</fluid_level>
      <propeller_diameter>0.2</propeller_diameter></plugin></model>'''


def test_guard_enforces_physical_force_and_fault_latching(tmp_path, monkeypatch):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node as GzNode
    from google.protobuf import text_format
    from mavros_msgs.msg import Mavlink
    from pymavlink.dialects.v20 import common
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from std_msgs.msg import Float64MultiArray
    from usv_px4_hitl.msg import HitlGuardState, HitlThrustCommand
    from usv_px4_hitl.srv import SetHitlSession

    domain = 120 + os.getpid() % 80
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('GZ_PARTITION', 'hitl_guard_' + uuid.uuid4().hex)
    prefix = Path(get_package_prefix('usv_px4_hitl'))
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    fcu_address = None
    wire_decoder = common.MAVLink(None)
    wire_counts = collections.Counter()
    router_port = free_udp_port()
    router_config = tmp_path / 'mavlink_router.conf'
    write_router_config(router_config, router_port, fcu.getsockname()[1])
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join([
        str(prefix / 'lib'),
        str(Path(get_package_prefix('usv_vessel_devices')) / 'lib'),
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')]))
    world = tmp_path / 'hitl_guard.sdf'
    world.write_text(f'''<sdf version="1.9"><world name="hitl_guard">
      <gravity>0 0 0</gravity><physics name="physics" type="dart">
      <max_step_size>0.005</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      {fixture_model('guarded', domain, True)}{fixture_model('legacy', domain, False)}
      </world></sdf>''')
    log = (tmp_path / 'process.log').open('w')
    processes = []
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('isolated_hitl_guard_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = [None]
    physics = {}
    observed_commands = []
    subscriptions = [
        node.create_subscription(HitlGuardState, '/guarded/devices/hitl/state',
                                 lambda msg: state.__setitem__(0, msg), qos),
        node.create_subscription(Float64MultiArray, '/guarded/devices/thrusters/physics',
                                 lambda msg: physics.update(guarded=list(msg.data)), 10),
        node.create_subscription(Float64MultiArray, '/legacy/devices/thrusters/physics',
                                 lambda msg: physics.update(legacy=list(msg.data)), 10),
        node.create_subscription(HitlThrustCommand, '/guarded/devices/hitl/command',
                                 lambda msg: observed_commands.append(msg),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
    ]
    raw_pub = node.create_publisher(Mavlink, '/test/fcu_source', 10)
    cmd_pub = node.create_publisher(HitlThrustCommand, '/guarded/devices/hitl/command', 1)
    client = node.create_client(SetHitlSession, '/guarded/devices/hitl/session')
    gz = GzNode()
    direct = {ns: [gz.advertise(f'/{ns}/thrusters/{side}/thrust', Double)
                   for side in ('left', 'right')] for ns in ('guarded', 'legacy')}
    internal = gz.advertise('/guarded/devices/thrusters/left/thrust_applied', Double)
    poses = collections.deque(maxlen=10000)

    def on_poses(message):
        for pose in message.pose:
            if pose.name == 'guarded':
                stamp = message.header.stamp
                poses.append((stamp.sec + stamp.nsec * 1e-9, pose.position.x))

    pose_topic = '/world/hitl_guard/dynamic_pose/info'
    assert gz.subscribe(Pose_V, pose_topic, on_poses)
    encoder = common.MAVLink(None, srcSystem=1, srcComponent=1)
    sequence = 0
    active_session = 0
    command_mode = 'off'
    armed, hil, send_heartbeat, send_sensors, send_mag = True, True, True, True, True
    left, right = 0.1, 0.1
    last_pump = 0
    last_sensor_flags = None
    sensor_control = tmp_path / 'sensor_control.json'
    sensor_control.write_text(json.dumps({'sensors': True, 'mag': True}))
    max_pump_gap_ms = 0
    stage = 'startup'
    stats = [None]
    trace = (tmp_path / 'steps.jsonl').open('w', buffering=1)
    server = adapter = child = None
    stats_topic = '/world/hitl_guard/stats'
    assert gz.subscribe(WorldStatistics, stats_topic, lambda msg: stats.__setitem__(0, msg))

    def record(name):
        nonlocal stage
        stage = name
        current = state[0]
        trace.write(json.dumps({
            'stage': name, 'monotonic': time.monotonic(),
            'max_pump_gap_ms': max_pump_gap_ms,
            'authorized': current.authorized if current else None,
            'sim_ns': current.sim_time_ns if current else None,
            'sim_advancing': current.sim_advancing if current else None,
            'physics_ready': current.physics_ready if current else None,
            'sensors_healthy': current.sensors_healthy if current else None,
            'reason': current.reason if current else None,
            'world_paused': stats[0].paused if stats[0] else None,
        }) + '\n')
        print('STEP:', name, flush=True)

    def launch_adapter():
        proc = subprocess.Popen([
            str(prefix / 'lib/usv_px4_hitl/hitl_gps_adapter'), '--ros-args',
            '-p', 'enable_output:=true', '-p', 'gazebo_navsat_topic:=/test/gps',
            '-p', 'gazebo_imu_topic:=/test/imu',
            '-p', 'gazebo_magnetometer_topic:=/test/mag',
            '-p', 'gazebo_pressure_topic:=/test/baro',
            '-p', 'mavlink_sink_topic:=/test/mavlink_sink',
            '-p', 'health_topic:=/test/sensor_health',
            '-p', 'source_system:=42', '-p', 'source_component:=190',
            '-p', 'navsat_to_msl_offset_m:=0.0',
            '-p', 'max_gap_ms:=300', '-p', 'max_clock_drift_ms:=200',
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        return proc

    def heartbeat_packet():
        packet = common.MAVLink_heartbeat_message(
            common.MAV_TYPE_GROUND_ROVER, common.MAV_AUTOPILOT_PX4,
            (128 if armed else 0) | (32 if hil else 0), 0, 3, 3)
        data = packet.pack(encoder)
        msg = Mavlink()
        msg.header.stamp = node.get_clock().now().to_msg()
        (msg.magic, msg.len, msg.incompat_flags, msg.compat_flags,
         msg.seq, msg.sysid, msg.compid) = data[:7]
        msg.msgid = int.from_bytes(data[7:10], 'little')
        payload = data[10:10 + msg.len]
        payload += b'\0' * (-len(payload) % 8)
        msg.payload64 = list(struct.unpack('<' + 'Q' * (len(payload) // 8), payload))
        msg.checksum = int.from_bytes(data[10 + msg.len:12 + msg.len], 'little')
        msg.framing_status = Mavlink.FRAMING_OK
        return msg, data

    def pump():
        nonlocal last_pump, sequence, max_pump_gap_ms, last_sensor_flags, fcu_address
        now = time.monotonic_ns()
        if now - last_pump < 25_000_000:
            return
        if last_pump:
            max_pump_gap_ms = max(max_pump_gap_ms, (now - last_pump) * 1e-6)
        last_pump = now
        # Bind port zero and learn the router's UDP endpoint from received sensor
        # packets; no fixed local port or external FCU URL.
        while True:
            try:
                data, fcu_address = fcu.recvfrom(4096)
            except BlockingIOError:
                break
            for packet in wire_decoder.parse_buffer(data) or []:
                assert packet.get_type() in ('HIL_GPS', 'HIL_SENSOR')
                wire_counts[packet.get_type()] += 1
        if send_heartbeat and fcu_address is not None:
            _, data = heartbeat_packet()
            fcu.sendto(data, fcu_address)
        flags = (send_sensors, send_mag)
        if flags != last_sensor_flags:
            temporary = sensor_control.with_suffix('.new')
            temporary.write_text(json.dumps({'sensors': send_sensors, 'mag': send_mag}))
            temporary.replace(sensor_control)
            last_sensor_flags = flags
        if command_mode != 'off':
            if command_mode != 'duplicate':
                sequence += 1
            msg = HitlThrustCommand(session_id=active_session, sequence=sequence,
                                    left=left, right=right)
            msg.header.stamp = node.get_clock().now().to_msg()
            if command_mode == 'stale':
                msg.header.stamp.sec -= 2
            elif command_mode == 'future':
                msg.header.stamp.sec += 2
            elif command_mode == 'wrong_session':
                msg.session_id += 1
            elif command_mode == 'nan':
                msg.left = float('nan')
            cmd_pub.publish(msg)

    def wait(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert server.poll() is None, (tmp_path / 'process.log').read_text()[-6000:]
            pump()
            executor.spin_once(timeout_sec=0.005)
            if predicate():
                return
        record(stage + ':timeout')
        raise AssertionError(f'Timeout in {stage}: state={state[0]}, physics={physics}, '
                             f'world_stats={stats[0]}, max_pump_gap_ms={max_pump_gap_ms}\n' +
                             (tmp_path / 'process.log').read_text()[-6000:])

    def hold(duration):
        deadline = time.monotonic() + duration
        wait(lambda: time.monotonic() >= deadline, duration + 2)

    def ready():
        return state[0] and state[0].armed and state[0].hil and \
            state[0].sensors_healthy and state[0].sim_advancing and state[0].physics_ready

    def call(authorize, generation=None):
        request = SetHitlSession.Request(
            authorize=authorize, authorization_generation=(
                state[0].authorization_generation if generation is None else generation))
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    def authorize():
        nonlocal active_session, command_mode
        command_mode = 'off'
        wait(ready)
        response = call(True)
        assert response.success, response
        active_session = response.session_id
        command_mode = 'fresh'
        wait(lambda: state[0].authorized and state[0].left_force == left * 2350)
        return response

    def stopped():
        return state[0] and not state[0].authorized and \
            state[0].left_force == state[0].right_force == 0 and \
            physics.get('guarded', [1])[0] == 0 and physics['guarded'][6] == 0 and \
            physics['guarded'][1] == physics['guarded'][3] == 0 and \
            physics['guarded'][7] == physics['guarded'][9] == 0

    def control(**kwargs):
        process = subprocess.Popen([
            'gz', 'service', '-s', '/world/hitl_guard/control',
            '--reqtype', WorldControl.DESCRIPTOR.full_name,
            '--reptype', Boolean.DESCRIPTOR.full_name,
            '--timeout', '3000', '--req', str(WorldControl(**kwargs)),
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
        processes.append(process)
        wait(lambda: process.poll() is not None, 5)
        stdout, stderr = process.communicate(timeout=1)
        assert process.returncode == 0, stderr
        response = Boolean()
        text_format.Parse(stdout, response)
        assert response.data

    def acceleration_after(seconds):
        begin = poses[-1][0]
        hold(seconds)
        samples = np.array([p for p in poses if p[0] >= begin])
        assert len(samples) >= 5
        acceleration = 2 * np.polyfit(samples[:, 0] - begin, samples[:, 1], 2)[0]
        trace.write(json.dumps({'measurement': 'scene_pose_acceleration',
                               'stage': stage, 'acceleration_m_s2': acceleration,
                               'left_force': state[0].left_force,
                               'right_force': state[0].right_force}) + '\n')
        return acceleration

    try:
        server = subprocess.Popen(['gz', 'sim', '-r', '-s', str(world)],
                                  stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(server)
        router = subprocess.Popen(
            [router_executable(), '-c', str(router_config)],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(router)
        bridge = subprocess.Popen([
            str(prefix / 'lib/usv_px4_hitl/hitl_mavlink_bridge'), '--ros-args',
            '-p', 'enable_output:=true', '-p', 'mavlink_sink_topic:=/test/mavlink_sink',
            '-p', 'mavlink_source_topic:=/test/fcu_source',
            '-p', 'router_host:=127.0.0.1', '-p', f'router_port:={router_port}',
            '-p', 'bind_host:=127.0.0.1', '-p', 'bind_port:=0',
            '-p', 'allowed_sensor_system:=42', '-p', 'allowed_sensor_component:=190',
            '-p', 'fcu_system:=1', '-p', 'fcu_component:=1',
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(bridge)
        source = subprocess.Popen([
            sys.executable, str(Path(__file__).with_name('hitl_guard_sensor_source.py')),
            str(sensor_control)], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(source)
        adapter = launch_adapter()
        record('wait_initial_health')
        wait(lambda: ready() and len(physics) == 2 and len(poses) > 5, 25)
        assert wire_counts['HIL_GPS'] and wire_counts['HIL_SENSOR']
        assert client.wait_for_service(timeout_sec=3)
        wait(stopped)

        # Neither unauthenticated paired commands, direct legacy input, nor an
        # internal output-topic publisher can apply a force to the guarded model.
        record('legacy_bypass_and_no_authorization')
        command_mode = 'fresh'
        for pub in direct['guarded']:
            pub.publish(Double(data=8000))
        internal.publish(Double(data=8000))
        for pub in direct['legacy']:
            pub.publish(Double(data=100))
        hold(0.25)
        assert stopped()
        assert abs(poses[-1][1]) < 1e-7
        wait(lambda: physics['legacy'][0] == physics['legacy'][6] == 100)

        armed = False
        wait(lambda: not state[0].armed)
        assert not call(True).success
        armed, hil = True, False
        wait(lambda: state[0].armed and not state[0].hil)
        assert not call(True).success
        hil = True
        command_mode = 'off'
        record('physical_force_then_lease_expiry')
        authorize()
        # Independent scene poses prove force application, not just command echo.
        assert acceleration_after(0.3) > 1.0
        command_mode = 'off'
        wait(stopped)
        assert abs(acceleration_after(0.3)) < 0.05  # coasting is expected, not braking
        previous_generation = state[0].authorization_generation
        command_mode = 'fresh'
        hold(0.25)
        assert stopped()
        assert not call(True, previous_generation - 1).success
        command_mode = 'off'

        # Expiry starts at authorization, including before the very first command.
        response = call(True)
        assert response.success
        wait(lambda: state[0].authorized)
        wait(stopped)
        record('first_command_expiry_passed')

        # Production age also expires during application, not only at receipt:
        # a delayed first packet must not gain a second full lease on arrival.
        record('source_timestamp_expiry')
        response = call(True)
        assert response.success
        delayed = HitlThrustCommand(
            session_id=response.session_id, sequence=1, left=0.1, right=0.1)
        delayed.header.stamp = (node.get_clock().now() -
                                rclpy.duration.Duration(nanoseconds=100_000_000)).to_msg()
        cmd_pub.publish(delayed)
        wait(lambda: state[0].authorized and state[0].left_force == 235)
        wait(stopped)
        assert state[0].reason == 'paired command production timestamp expired'

        # A SIGKILLed producer cannot keep a cached simulated force alive.
        wait(ready)
        record('producer_sigkill_and_same_session_restart')
        challenge = state[0].authorization_generation
        child_script = Path(__file__).with_name('hitl_guard_command_source.py')
        child = subprocess.Popen([sys.executable, str(child_script),
                                  '/guarded/devices/hitl/command', str(challenge)],
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(child)
        wait(lambda: any(c.session_id == challenge for c in observed_commands), 8)
        response = call(True, challenge)
        assert response.success
        wait(lambda: state[0].authorized and state[0].left_force == 235)
        child.kill()
        child.wait(timeout=3)
        wait(stopped)
        before_restart = len(observed_commands)
        child = subprocess.Popen([sys.executable, str(child_script),
                                  '/guarded/devices/hitl/command', str(challenge)],
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(child)
        wait(lambda: len(observed_commands) > before_restart)
        hold(0.25)
        assert stopped()
        assert not call(True, challenge).success
        child.kill()
        child.wait(timeout=3)

        # Fresh sequence numbers are insufficient: invalid data/session/age all latch.
        for mode in ('duplicate', 'wrong_session', 'stale', 'future', 'nan'):
            record('command_fault:' + mode)
            command_mode = 'off'
            authorize()
            command_mode = mode
            wait(stopped)
            command_mode = 'fresh'
            hold(0.12)
            assert stopped()
        command_mode = 'off'

        # Actual sensor adapter death and restart require explicit reauthorization.
        record('sensor_adapter_sigkill_and_restart')
        authorize()
        adapter.kill()
        adapter.wait(timeout=3)
        wait(stopped)
        adapter = launch_adapter()
        wait(ready, 10)
        hold(0.12)
        assert stopped()
        command_mode = 'off'

        # A real auxiliary-input gap is reported unhealthy and stays latched.
        record('magnetometer_gap')
        authorize()
        send_mag = False
        wait(stopped)
        send_mag = True
        hold(0.4)
        assert stopped() and not state[0].sensors_healthy
        adapter.terminate()
        adapter.wait(timeout=3)
        adapter = launch_adapter()
        wait(ready, 10)
        command_mode = 'off'

        # Loss of HIL, disarm, missing heartbeat, CRC errors, pause and reset.
        for fault in ('hil', 'armed', 'heartbeat', 'crc', 'pause', 'reset', 'stall'):
            record('fault:' + fault)
            authorize()
            old_generation = state[0].authorization_generation
            if fault == 'hil':
                hil = False
            elif fault == 'armed':
                armed = False
            elif fault == 'heartbeat':
                send_heartbeat = False
            elif fault == 'crc':
                msg, _ = heartbeat_packet()
                msg.checksum ^= 1
                raw_pub.publish(msg)
            elif fault == 'pause':
                control(pause=True)
            elif fault == 'stall':
                os.killpg(server.pid, signal.SIGSTOP)
                try:
                    hold(0.3)
                finally:
                    os.killpg(server.pid, signal.SIGCONT)
            else:
                control(reset={'all': True}, pause=False)
            wait(stopped)
            record('fault_latched:' + fault)
            if fault == 'pause':
                assert not call(True).success
            armed = hil = send_heartbeat = True
            if fault == 'pause':
                control(pause=False)
            record('wait_recovery:' + fault)
            wait(ready)
            hold(0.12)
            assert stopped()
            assert not call(True, old_generation).success
            command_mode = 'off'

        # Test the candidate side/sign mapping through the actual physical plugin.
        left, right = 0.5, -0.5
        authorize()
        wait(lambda: physics['guarded'][0] == 1175 and physics['guarded'][6] == -1000
             and physics['guarded'][1] > 0 and physics['guarded'][7] < 0)
        assert call(False).success
        command_mode = 'off'
        wait(stopped)
        print('PASS: actual force/zero acceleration, legacy isolation, command SIGKILL, '
              'sensor-adapter SIGKILL/restart, auxiliary gap, replay/age, heartbeat/HIL/armed, '
              'CRC, pause/reset, first-command expiry and asymmetric thrust mapping')
    finally:
        record('cleanup')
        gz.unsubscribe(pose_topic)
        gz.unsubscribe(stats_topic)
        client.destroy()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                if process is server:
                    os.killpg(process.pid, signal.SIGCONT)
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        log.close()
        trace.close()
        fcu.close()
