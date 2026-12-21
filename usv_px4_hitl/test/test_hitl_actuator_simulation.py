"""Loopback fake FCU -> mavlink-routerd -> raw bridge -> real actuator adapter -> guarded physics.

No serial port, hardware URL, FCU commands or automatic session authorization.
The test driver acts as the operator of this private simulated fixture only.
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

from hitl_router_test_support import free_udp_port, router_executable, write_router_config
from test_hitl_guard_simulation import fixture_model


def test_fcu_actuator_samples_drive_only_authorized_simulation(tmp_path, monkeypatch):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    from mavros_msgs.msg import Mavlink
    from pymavlink.dialects.v20 import common
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import Float64MultiArray
    from usv_px4_hitl.msg import HitlActuatorState, HitlGuardState, HitlThrustCommand
    from usv_px4_hitl.srv import SetHitlSession

    domain = 120 + os.getpid() % 80
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('GZ_PARTITION', 'hitl_actuator_' + uuid.uuid4().hex)
    prefix = Path(get_package_prefix('usv_px4_hitl'))
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join([
        str(prefix / 'lib'), str(Path(get_package_prefix('usv_vessel_devices')) / 'lib'),
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')]))
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    address = None
    decoder = common.MAVLink(None)
    outbound = collections.Counter()
    hb_encoder = common.MAVLink(None, srcSystem=1, srcComponent=1)
    act_encoder = common.MAVLink(None, srcSystem=1, srcComponent=1)
    router_port = free_udp_port()
    router_config = tmp_path / 'mavlink_router.conf'
    write_router_config(router_config, router_port, fcu.getsockname()[1])
    world = tmp_path / 'actuator.sdf'
    world.write_text(f'''<sdf version="1.9"><world name="actuator">
      <gravity>0 0 0</gravity><physics name="physics" type="dart">
      <max_step_size>0.005</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      {fixture_model('guarded', domain, True)}</world></sdf>''')
    sensor_control = tmp_path / 'sensors.json'
    sensor_control.write_text(json.dumps({'sensors': True, 'mag': True}))
    log = (tmp_path / 'process.log').open('w')
    trace = (tmp_path / 'steps.jsonl').open('w', buffering=1)
    processes = []
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('hitl_actuator_fixture', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    guard, adapter_state = [None], [None]
    physics = [None]
    subscriptions = [
        node.create_subscription(HitlGuardState, '/guarded/devices/hitl/state',
                                 lambda msg: guard.__setitem__(0, msg), qos),
        node.create_subscription(HitlActuatorState, '/guarded/devices/hitl/adapter_state',
                                 lambda msg: adapter_state.__setitem__(0, msg), qos),
        node.create_subscription(Float64MultiArray, '/guarded/devices/thrusters/physics',
                                 lambda msg: physics.__setitem__(0, list(msg.data)), 10),
    ]
    raw_pub = node.create_publisher(Mavlink, '/test/fcu_source', 10)
    guard_pub = node.create_publisher(HitlGuardState, '/guarded/devices/hitl/state', qos)
    dummy_pub = node.create_publisher(HitlThrustCommand, '/guarded/devices/hitl/command', 1)
    client = node.create_client(SetHitlSession, '/guarded/devices/hitl/session')
    gz = GzNode()
    poses = collections.deque(maxlen=10000)

    def on_pose(message):
        for pose in message.pose:
            if pose.name == 'guarded':
                stamp = message.header.stamp
                poses.append((stamp.sec + stamp.nsec * 1e-9, pose.position.x))

    pose_topic = '/world/actuator/dynamic_pose/info'
    assert gz.subscribe(Pose_V, pose_topic, on_pose)
    start = time.monotonic_ns()
    last_tick, last_usec = 0, 0
    dummy, dummy_session, dummy_sequence = False, 0, 0
    controls = [0.125, -0.125] + [0.0] * 14
    fault = None
    stage = 'startup'
    server = receiver = None

    def record(name):
        nonlocal stage
        stage = name
        g, a = guard[0], adapter_state[0]
        trace.write(json.dumps({
            'stage': name, 'monotonic': time.monotonic(),
            'guard_authorized': g.authorized if g else None,
            'left_force': g.left_force if g else None, 'right_force': g.right_force if g else None,
            'adapter_bound': a.bound if a else None,
            'adapter_faulted': a.faulted if a else None,
            'adapter_baseline': a.baseline_ready if a else None,
            'published_frames': a.published_frames if a else None,
            'adapter_reason': a.reason if a else None,
            'receiver_pid': receiver.pid if receiver else None,
            'receiver_running': receiver.poll() is None if receiver else None,
            'adapter_state_time_ns': (a.header.stamp.sec * 1_000_000_000 +
                                      a.header.stamp.nanosec) if a else None,
        }) + '\n')
        print('STEP:', name, flush=True)

    def spawn(arguments):
        process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    def launch_receiver(mapping=(1, 0, -1, 1)):
        adapter_state[0] = None
        left, right, left_sign, right_sign = mapping
        return spawn([
            str(prefix / 'lib/usv_px4_hitl/hitl_actuator_adapter'), '--ros-args',
            '-p', 'enable_output:=true', '-p', 'mavlink_source_topic:=/test/fcu_source',
            '-p', 'guard_state_topic:=/guarded/devices/hitl/state',
            '-p', 'command_topic:=/guarded/devices/hitl/command',
            '-p', 'fcu_system:=1', '-p', 'fcu_component:=1',
            '-p', f'left_channel:={left}', '-p', f'right_channel:={right}',
            '-p', f'left_sign:={left_sign}', '-p', f'right_sign:={right_sign}',
        ])

    def actuator_packet(now):
        nonlocal last_usec
        usec = 1_000_000 + (now - start) // 1000
        if fault == 'duplicate':
            usec = last_usec
        elif fault == 'rewind':
            usec = max(1, last_usec - 1000)
        elif fault == 'zero_time':
            usec = 0
        else:
            last_usec = usec
        values = controls.copy()
        if fault == 'nan':
            values[15] = float('nan')
        elif fault == 'range':
            values[1] = 1.1
        mode = 128 | 32
        if fault == 'disarmed':
            mode = 32
        elif fault == 'no_hil':
            mode = 128
        act_encoder.srcSystem = 2 if fault == 'wrong_system' else 1
        act_encoder.srcComponent = 2 if fault == 'wrong_component' else 1
        packet = common.MAVLink_hil_actuator_controls_message(
            usec, values, mode, 1 if fault == 'flags' else 0)
        data = packet.pack(act_encoder)
        if fault == 'wire_crc':
            data = data[:-1] + bytes([data[-1] ^ 1])
        return data

    def ros_frame(data):
        message = Mavlink()
        message.header.stamp = node.get_clock().now().to_msg()
        (message.magic, message.len, message.incompat_flags, message.compat_flags,
         message.seq, message.sysid, message.compid) = data[:7]
        message.msgid = int.from_bytes(data[7:10], 'little')
        payload = data[10:10 + message.len]
        payload += b'\0' * (-len(payload) % 8)
        message.payload64 = list(struct.unpack('<' + 'Q' * (len(payload) // 8), payload))
        message.checksum = int.from_bytes(data[10 + message.len:12 + message.len], 'little')
        message.framing_status = Mavlink.FRAMING_OK
        return message

    def pump():
        nonlocal last_tick, address, dummy_sequence
        now = time.monotonic_ns()
        if now - last_tick < 20_000_000:
            return
        last_tick = now
        while True:
            try:
                data, address = fcu.recvfrom(4096)
            except BlockingIOError:
                break
            for packet in decoder.parse_buffer(data) or []:
                assert packet.get_type() in ('HIL_GPS', 'HIL_SENSOR')
                outbound[packet.get_type()] += 1
        if address is not None:
            heartbeat = common.MAVLink_heartbeat_message(
                common.MAV_TYPE_GROUND_ROVER, common.MAV_AUTOPILOT_PX4, 128 | 32, 0, 3, 3)
            fcu.sendto(heartbeat.pack(hb_encoder), address)
            if fault != 'stream_gap':
                fcu.sendto(actuator_packet(now), address)
        if dummy:
            dummy_sequence += 1
            command = HitlThrustCommand(session_id=dummy_session, sequence=dummy_sequence,
                                       left=0.1, right=0.1)
            command.header.stamp = node.get_clock().now().to_msg()
            dummy_pub.publish(command)

    def wait(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert server.poll() is None, (tmp_path / 'process.log').read_text()[-5000:]
            pump()
            executor.spin_once(timeout_sec=0.005)
            if predicate():
                return
        record(stage + ':timeout')
        raise AssertionError(f'{stage}: guard={guard[0]}, adapter={adapter_state[0]}, '
                             f'physics={physics[0]}\n' +
                             (tmp_path / 'process.log').read_text()[-6000:])

    def hold(seconds):
        deadline = time.monotonic() + seconds
        wait(lambda: time.monotonic() >= deadline, seconds + 2)

    def ready():
        g = guard[0]
        return g and g.armed and g.hil and g.sensors_healthy and g.sim_advancing and g.physics_ready

    def receiver_ready():
        a = adapter_state[0]
        return ready() and a and a.input_healthy and a.baseline_ready and not a.bound and not a.faulted

    def call(authorize):
        future = client.call_async(SetHitlSession.Request(
            authorize=authorize, authorization_generation=guard[0].authorization_generation))
        wait(future.done)
        response = future.result()
        assert response.success, response
        return response.session_id

    def running(left=293.75, right=293.75):
        g, a = guard[0], adapter_state[0]
        return g and g.authorized and a and a.bound and \
            g.left_force == left and g.right_force == right and \
            physics[0] and physics[0][0] == left and physics[0][6] == right

    def stopped():
        g, p = guard[0], physics[0]
        return g and not g.authorized and g.left_force == g.right_force == 0 and \
            p and p[0] == p[1] == p[3] == p[6] == p[7] == p[9] == 0

    def authorize(left=293.75, right=293.75):
        wait(receiver_ready)
        call(True)
        wait(lambda: running(left, right))

    def restart(mapping=(1, 0, -1, 1)):
        nonlocal receiver
        previous = adapter_state[0].instance_id if adapter_state[0] else 0
        if receiver and receiver.poll() is None:
            receiver.terminate()
            wait(lambda: receiver.poll() is not None)
        receiver = launch_receiver(mapping)
        wait(lambda: receiver_ready() and adapter_state[0].instance_id != previous, 12)
        hold(0.12)
        assert stopped()  # Restart and returning valid samples are not authorization.

    def measure_acceleration():
        first = poses[-1][0]
        hold(0.3)
        samples = np.array([sample for sample in poses if sample[0] >= first])
        assert len(samples) >= 5
        acceleration = 2 * np.polyfit(samples[:, 0] - first, samples[:, 1], 2)[0]
        trace.write(json.dumps({'measurement': 'scene_pose_acceleration',
                               'stage': stage, 'acceleration_m_s2': acceleration}) + '\n')
        return acceleration

    try:
        server = spawn(['gz', 'sim', '-r', '-s', str(world)])
        spawn([router_executable(), '-c', str(router_config)])
        spawn([str(prefix / 'lib/usv_px4_hitl/hitl_mavlink_bridge'), '--ros-args',
               '-p', 'enable_output:=true', '-p', 'mavlink_sink_topic:=/test/mavlink_sink',
               '-p', 'mavlink_source_topic:=/test/fcu_source',
               '-p', 'router_host:=127.0.0.1', '-p', f'router_port:={router_port}',
               '-p', 'bind_host:=127.0.0.1', '-p', 'bind_port:=0',
               '-p', 'allowed_sensor_system:=42', '-p', 'allowed_sensor_component:=190',
               '-p', 'fcu_system:=1', '-p', 'fcu_component:=1'])
        spawn([sys.executable, str(Path(__file__).with_name('hitl_guard_sensor_source.py')),
               str(sensor_control)])
        spawn([str(prefix / 'lib/usv_px4_hitl/hitl_gps_adapter'), '--ros-args',
               '-p', 'enable_output:=true', '-p', 'gazebo_navsat_topic:=/test/gps',
               '-p', 'gazebo_imu_topic:=/test/imu',
               '-p', 'gazebo_magnetometer_topic:=/test/mag',
               '-p', 'gazebo_pressure_topic:=/test/baro',
               '-p', 'mavlink_sink_topic:=/test/mavlink_sink',
               '-p', 'health_topic:=/test/sensor_health',
               '-p', 'source_system:=42', '-p', 'source_component:=190',
               '-p', 'navsat_to_msl_offset_m:=0.0',
               '-p', 'max_gap_ms:=300', '-p', 'max_clock_drift_ms:=200'])
        record('wait_sensor_and_heartbeat_health')
        wait(lambda: ready() and physics[0] and len(poses) > 5, 25)
        assert client.wait_for_service(timeout_sec=3)
        assert outbound['HIL_GPS'] and outbound['HIL_SENSOR']

        # Deliberately keep one simulated session alive before the adapter even
        # exists. Startup must REFUSE this active session, not adopt its token.
        record('startup_refuses_existing_active_session')
        dummy_session = call(True)
        dummy = True
        wait(lambda: guard[0].authorized and guard[0].left_force == 235)
        receiver = launch_receiver()
        wait(lambda: adapter_state[0] and adapter_state[0].input_healthy, 12)
        hold(0.15)
        assert not adapter_state[0].bound and not adapter_state[0].baseline_ready
        assert adapter_state[0].published_frames == 0
        assert guard[0].authorized
        record('startup_active_refusal_verified')
        dummy = False
        wait(stopped)
        wait(receiver_ready)

        record('new_explicit_session_and_swapped_signed_mapping')
        authorize()
        record('new_session_forwarding_confirmed')
        assert measure_acceleration() > 1
        record('message_93_stops_but_heartbeat_continues')
        fault = 'stream_gap'
        wait(stopped)
        assert abs(measure_acceleration()) < 0.05
        fault = None
        hold(0.15)
        assert stopped() and adapter_state[0].faulted
        record('message_93_gap_latched')
        restart()

        record('real_actuator_adapter_sigkill')
        authorize()
        receiver.kill()
        receiver.wait(timeout=3)
        wait(stopped)
        record('receiver_sigkill_guard_zero')
        restart()

        for case in ('duplicate', 'rewind', 'zero_time', 'flags', 'nan', 'range',
                     'wrong_system', 'wrong_component', 'wire_crc', 'ros_crc', 'ros_stale'):
            record('hard_fault:' + case)
            authorize()
            if case.startswith('ros_'):
                raw = ros_frame(actuator_packet(time.monotonic_ns()))
                if case == 'ros_crc':
                    raw.checksum ^= 1
                else:
                    raw.header.stamp.sec -= 2
                raw_pub.publish(raw)
            else:
                fault = case
            wait(stopped)
            wait(lambda: adapter_state[0].faulted)
            record('latched:' + case)
            fault = None
            hold(0.12)
            assert stopped()
            restart()

        for case in ('disarmed', 'no_hil', 'guard_stale'):
            record('session_fault:' + case)
            authorize()
            if case == 'guard_stale':
                stale = guard[0]
                stale.header.stamp.sec -= 2
                guard_pub.publish(stale)
            else:
                fault = case
            wait(stopped)
            record('latched_session:' + case)
            fault = None
            wait(receiver_ready)
            hold(0.12)
            assert stopped() and not adapter_state[0].faulted

        record('armed_zero_controls_are_valid_not_inferred_disarm')
        controls = [0.0] * 16
        hold(0.05)
        authorize(0, 0)
        record('armed_zero_forwarding_confirmed')
        previous = adapter_state[0].published_frames
        hold(0.12)
        assert running(0, 0) and adapter_state[0].published_frames > previous
        call(False)
        wait(stopped)

        record('candidate_channel_0_left_1_right_mapping')
        controls[0], controls[1] = 0.5, -0.5
        restart((0, 1, 1, 1))
        authorize(1175, -1000)
        wait(lambda: physics[0][1] > 0 and physics[0][7] < 0)
        record('candidate_mapping_confirmed')
        call(False)
        wait(stopped)
        wait(lambda: adapter_state[0].baseline_ready and not adapter_state[0].bound)
        record('all_cases_passed')
        print('PASS: real mavlink-router/raw bridge/adapter/guard/physics, source identity/'
              'CRC/time/value faults, startup-active refusal, process kill/restart, '
              'no timer renewal, signed mapping; no hardware')
    finally:
        gz.unsubscribe(pose_topic)
        client.destroy()
        executor.shutdown()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        context.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        fcu.close()
        log.close()
        trace.close()
