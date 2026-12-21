"""Opt-in full CCS hull/native sensors -> MAVROS -> UDP scripted FCU -> guard.

No serial URLs or real FCU. Only this private simulated world is authorized by
the test driver. The fake FCU is NOT a PX4 estimator or controller.
"""
import collections
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from hitl_router_test_support import free_udp_port, router_executable

pytestmark = pytest.mark.skipif(
    os.environ.get('USV_HITL_VESSEL_INTEGRATION') != '1',
    reason='opt-in full CCS/native sensor test; requires feature bringup and simulation overlay',
)


def test_full_vessel_native_sensor_feedback_and_guard(tmp_path, monkeypatch):
    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.magnetometer_pb2 import Magnetometer
    from gz.msgs10.navsat_pb2 import NavSat
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.transport13 import Node as GzNode
    from google.protobuf.json_format import MessageToDict
    from pymavlink.dialects.v20 import common
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64MultiArray
    from usv_sim_full.scripts import session_manager as session
    from usv_px4_hitl.msg import HitlActuatorState, HitlGuardState
    from usv_px4_hitl.srv import SetHitlSession

    bringup = Path(get_package_share_directory('usv_bringup'))
    sim = Path(get_package_share_directory('usv_sim_full'))
    profile = bringup / 'config/system/system_hitl_x86.yaml'
    modules = yaml.safe_load(profile.read_text())['launches']
    scene_file = (profile.parent / modules['simulation']['arguments']['config_path']['path']).resolve()
    scene = yaml.safe_load(scene_file.read_text())
    io = modules['hitl_io']['arguments'].copy()
    domain = 120 + os.getpid() % 60
    public_domain = domain + 1
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(public_domain))
    monkeypatch.setenv('GZ_PARTITION', 'hitl_full_vessel_' + uuid.uuid4().hex)
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join([
        str(Path(get_package_prefix('usv_px4_hitl')) / 'lib'),
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''), os.environ.get('LD_LIBRARY_PATH', '')]))
    monkeypatch.setenv('GZ_SIM_RESOURCE_PATH', os.pathsep.join([
        str(sim / 'description/models'), str(sim / 'worlds/models'),
        str(sim / 'worlds'), os.environ.get('GZ_SIM_RESOURCE_PATH', '')]))
    # Only isolation settings and ephemeral UDP ports differ from the shipped profile.
    scene['robot_1']['px4_hitl']['guard']['ros_domain'] = domain
    io['hitl_ros_domain'] = domain
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    router_port = free_udp_port()
    io['hitl_fcu_url'] = (
        f'udp://127.0.0.1:{router_port}@127.0.0.1:{fcu.getsockname()[1]}')
    io['hitl_router_config_file'] = str(tmp_path / 'mavlink_router.conf')
    io['hitl_mavlink_router_executable'] = router_executable()
    effective = session.build_effective_robot_config(scene, scene['robot_1'])
    params, _ = session.generate_session_sensor_params_xacro(scene, str(scene_file), str(tmp_path))
    session.generate_sensors_overlay(effective, str(tmp_path), params)
    urdf = session.compile_xacro_to_urdf(None, effective, str(tmp_path))
    converted = subprocess.run(['gz', 'sdf', '-p', urdf], capture_output=True, text=True, check=True)
    (tmp_path / 'model.sdf').write_text(converted.stdout)
    model = ET.fromstring(converted.stdout).find('model')
    assert model is not None
    assert model.find("plugin[@name='vrx::Surface']") is not None
    assert model.find("plugin[@name='gz::sim::systems::Hydrodynamics']") is not None
    assert model.find("plugin[@name='gz::sim::systems::Thruster']") is None
    assert model.find("plugin[@name='usv_vessel_devices::ThrusterTilt']") is None
    hitl_plugin = model.find("plugin[@name='usv_px4_hitl::HitlThrusterTilt']")
    assert hitl_plugin is not None
    assert hitl_plugin.findtext('hitl_guard_enabled').lower() == 'true'
    root = ET.parse(sim / 'worlds' / (scene['environment']['world_name'] + '.sdf')).getroot()
    world_name = root.find('world').get('name')
    ET.SubElement(model, 'pose').text = ' '.join(map(str, scene['robot_1']['spawn_pose']))
    root.find('world').append(model)  # Preserve the complete production hull and world.
    world = tmp_path / 'full_hitl.sdf'
    ET.ElementTree(root).write(world)
    bridge = session.generate_bridge_config(effective)
    assert not any('/thrusters/' in entry['ros_topic_name'] for entry in bridge)

    gz = GzNode()
    native = {key: collections.deque(maxlen=30000)
              for key in ('imu', 'gps', 'mag', 'baro', 'odom')}
    received = {key: [] for key in native}
    topics = {
        'imu': (IMU, io['hitl_gazebo_imu_topic']),
        'gps': (NavSat, io['hitl_gazebo_navsat_topic']),
        'mag': (Magnetometer, io['hitl_gazebo_magnetometer_topic']),
        'baro': (FluidPressure, io['hitl_gazebo_pressure_topic']),
        'odom': (Odometry, '/model/usv_1/odometry'),
    }
    def on_native(message, key):
        stamp = message.header.stamp
        received[key].append((time.monotonic_ns(), stamp.sec * 1_000_000_000 + stamp.nsec))
        native[key].append(message)

    for key, (kind, topic) in topics.items():
        assert gz.subscribe(kind, topic, lambda msg, name=key: on_native(msg, name))
    private = rclpy.context.Context()
    rclpy.init(context=private, domain_id=domain)
    node = rclpy.create_node('hitl_vessel_observer', context=private)
    executor = rclpy.executors.SingleThreadedExecutor(context=private)
    executor.add_node(node)
    public = rclpy.context.Context()
    rclpy.init(context=public, domain_id=public_domain)
    public_node = rclpy.create_node('hitl_public_observer', context=public)
    state, adapter, physics = [None], [None], [None]
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(HitlGuardState, '/usv_1/devices/hitl/state',
                             lambda msg: state.__setitem__(0, msg), qos)
    node.create_subscription(HitlActuatorState, '/usv_1/devices/hitl/adapter_state',
                             lambda msg: adapter.__setitem__(0, msg), qos)
    node.create_subscription(Float64MultiArray, '/usv_1/devices/thrusters/physics',
                             lambda msg: physics.__setitem__(0, list(msg.data)), 10)
    client = node.create_client(SetHitlSession, '/usv_1/devices/hitl/session')
    wire = collections.defaultdict(lambda: collections.deque(maxlen=30000))
    decoder = common.MAVLink(None)
    encoder = common.MAVLink(None, srcSystem=1, srcComponent=1)
    address = None
    controls = [0.0] * 16
    send_actuators = True
    last_send = 0
    epoch = time.monotonic_ns()
    processes, logs = [], []
    trace = (tmp_path / 'steps.jsonl').open('w', buffering=1)
    stage = 'startup'
    server = None

    def spawn(command, name):
        stream = (tmp_path / (name + '.log')).open('w')
        logs.append(stream)
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    def start_io():
        args = [f'{key}:={str(value).lower() if isinstance(value, bool) else value}'
                for key, value in io.items()]
        return spawn(['ros2', 'launch', str(bringup / 'launch/hitl_io.launch.py'), *args],
                     f'hitl_io_{len(processes)}')

    def pump():
        nonlocal address, last_send
        while True:
            try:
                data, address = fcu.recvfrom(8192)
            except BlockingIOError:
                break
            for packet in decoder.parse_buffer(data) or []:
                assert packet.get_type() in ('HIL_GPS', 'HIL_SENSOR'), packet.get_type()
                wire[packet.get_type()].append(packet)
        now = time.monotonic_ns()
        if address and now - last_send >= 20_000_000:
            last_send = now
            heartbeat = common.MAVLink_heartbeat_message(
                common.MAV_TYPE_GROUND_ROVER, common.MAV_AUTOPILOT_PX4, 128 | 32, 0, 3, 3)
            fcu.sendto(heartbeat.pack(encoder), address)
            if send_actuators:
                command = common.MAVLink_hil_actuator_controls_message(
                    1_000_000 + (now - epoch) // 1000, controls, 128 | 32, 0)
                fcu.sendto(command.pack(encoder), address)

    def record(name, **measurements):
        nonlocal stage
        stage = name
        g, a = state[0], adapter[0]
        trace.write(json.dumps({
            'stage': name, 'monotonic': time.monotonic(),
            'guard_authorized': g.authorized if g else None,
            'guard_reason': g.reason if g else None,
            'sensors_healthy': g.sensors_healthy if g else None,
            'adapter_faulted': a.faulted if a else None,
            'physics': physics[0], 'native_counts': {key: len(data) for key, data in native.items()},
            'wire_counts': {key: len(data) for key, data in wire.items()},
            'native_last': {key: MessageToDict(data[-1], preserving_proto_field_name=True)
                            for key, data in native.items() if data},
            'wire_last': {key: data[-1].to_dict() for key, data in wire.items() if data},
            **measurements,
        }) + '\n')
        print('STEP:', name, measurements, flush=True)

    def wait(predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert server.poll() is None, (tmp_path / 'gazebo.log').read_text()[-6000:]
            pump()
            executor.spin_once(timeout_sec=0.003)
            if predicate():
                return
        record(stage + ':timeout')
        raise AssertionError(f'{stage}: guard={state[0]}, adapter={adapter[0]}, '
                             f'counts={ {key: len(data) for key, data in native.items()} }')

    def hold(seconds):
        deadline = time.monotonic() + seconds
        wait(lambda: time.monotonic() >= deadline, seconds + 2)

    def ready():
        g, a = state[0], adapter[0]
        return g and g.armed and g.hil and g.sensors_healthy and g.physics_ready and g.sim_advancing \
            and a and a.input_healthy and a.baseline_ready and not a.bound and not a.faulted

    def stopped():
        g, p = state[0], physics[0]
        return g and not g.authorized and g.left_force == g.right_force == 0 and p \
            and all(p[index] == 0 for index in (0, 1, 3, 6, 7, 9))

    def session_call(authorize):
        future = client.call_async(SetHitlSession.Request(
            authorize=authorize, authorization_generation=state[0].authorization_generation))
        wait(future.done)
        if not future.result().success:
            record('session_request_rejected', response=future.result().message)
        assert future.result().success, future.result()

    def command(left, right):
        controls[0], controls[1] = left, right
        wait(lambda: state[0].authorized and
             abs(state[0].left_force - max(-1000, left * 2350)) < 0.01 and
             abs(state[0].right_force - max(-1000, right * 2350)) < 0.01)

    def sim_stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    def tail(key, seconds=0.3):
        values = list(native[key])
        newest = sim_stamp(values[-1])
        return [msg for msg in values if sim_stamp(msg) >= newest - seconds]

    def speed():
        return float(np.mean([msg.twist.linear.x for msg in tail('odom')]))

    def yaw_rate():
        return float(np.mean([msg.twist.angular.z for msg in tail('odom')]))

    def control(**kwargs):
        result = subprocess.run([
            'gz', 'service', '-s', f'/world/{world_name}/control',
            '--reqtype', WorldControl.DESCRIPTOR.full_name, '--reptype', Boolean.DESCRIPTOR.full_name,
            '--timeout', '5000', '--req', str(WorldControl(**kwargs)),
        ], capture_output=True, text=True, check=True, timeout=8)
        assert 'data: true' in result.stdout

    def stop_process(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)

    try:
        server = spawn(['gz', 'sim', '-r', '-s', str(world), '--headless-rendering'], 'gazebo')
        record('native_sensors_on_full_hull')
        wait(lambda: all(len(data) > 10 for data in native.values()), 35)
        hold(3.0)  # Measured settling window, not a readiness assertion.
        io_process = start_io()
        wait(ready, 25)
        assert client.wait_for_service(timeout_sec=2)
        assert stopped()
        # Real graph isolation, not namespace-only inspection.
        private_topics = dict(node.get_topic_names_and_types())
        public_topics = dict(public_node.get_topic_names_and_types())
        assert '/hitl_io/mavlink/source' in private_topics
        assert '/hitl_io/mavlink/source' not in public_topics
        assert '/hitl_io/mavlink/sink' in private_topics
        assert '/hitl_io/mavlink/sink' not in public_topics
        assert '/usv_1/devices/hitl/command' not in public_topics
        record('private_io_and_native_readiness')
        hold(1.0)
        rates = {}
        for key, hz in (('imu', 100), ('gps', 20), ('mag', 50), ('baro', 20)):
            values = tail(key, 1.0)
            stamps = np.array([sim_stamp(msg) for msg in values])
            assert np.all(np.diff(stamps) > 0), key
            rates[key] = float((len(stamps) - 1) / (stamps[-1] - stamps[0]))
            assert 0.9 * hz <= rates[key] <= 1.1 * hz, (key, rates[key])
        assert wire['HIL_GPS'] and wire['HIL_SENSOR']
        record('measured_native_rates', rate_hz=rates,
               stationary_frd_z=float(np.mean([msg.zacc for msg in list(wire['HIL_SENSOR'])[-50:]])))
        session_call(True)
        command(0.15, 0.15)
        hold(1.6)
        forward = speed()
        gps_forward = float(np.mean([msg.velocity_east for msg in tail('gps')]))
        wire_forward = float(np.mean([msg.ve * 0.01 for msg in list(wire['HIL_GPS'])[-5:]]))
        record('forward_native_and_wire_velocity', body_vx=forward,
               native_east=gps_forward, wire_east=wire_forward)
        assert forward > 0.15 and gps_forward > 0.1 and wire_forward > 0.1
        command(-0.15, -0.15)
        hold(2.2)
        reverse = speed()
        record('reverse_native_velocity', body_vx=reverse)
        assert reverse < -0.1
        command(-0.15, 0.15)
        hold(1.6)
        left_turn = yaw_rate()
        left_imu = float(np.mean([msg.angular_velocity.z for msg in tail('imu')]))
        left_wire = float(np.mean([msg.zgyro for msg in list(wire['HIL_SENSOR'])[-20:]]))
        record('left_turn_imu_and_wire', yaw_rate_flu=left_turn, native_z=left_imu,
               wire_frd_z=left_wire)
        assert left_turn > 0.03 and left_imu > 0.03 and left_wire < -0.03
        command(0.15, -0.15)
        hold(1.6)
        right_turn = yaw_rate()
        record('right_turn', yaw_rate_flu=right_turn)
        assert right_turn < -0.03
        command(0, 0)
        hold(0.1)
        assert state[0].authorized  # Armed zero is not disarm.
        record('message_93_gap_native_sensors_continue')
        before = len(native['imu'])
        send_actuators = False
        wait(stopped)
        hold(0.25)
        assert len(native['imu']) > before and adapter[0].faulted
        send_actuators = True
        hold(0.15)
        assert stopped()
        record('gap_latched_no_recovery')
        stop_process(io_process)
        io_process = start_io()
        wait(ready, 20)
        assert stopped()
        session_call(True)
        command(0.1, 0.1)
        control(pause=True)
        wait(stopped)
        hold(0.65)
        before_gps, before_imu = len(wire['HIL_GPS']), len(wire['HIL_SENSOR'])
        hold(0.2)
        assert len(wire['HIL_GPS']) == before_gps and len(wire['HIL_SENSOR']) == before_imu
        control(pause=False)
        hold(0.25)
        assert stopped() and not state[0].sensors_healthy
        record('pause_resume_requires_sensor_restart_and_new_session')
        stop_process(io_process)
        io_process = start_io()
        wait(ready, 20)
        assert stopped()
        session_call(True)
        command(0.1, 0.1)
        control(reset={'all': True}, pause=False)
        wait(stopped)
        hold(0.3)
        assert stopped() and not state[0].sensors_healthy
        record('world_reset_latched')
        stop_process(io_process)
        start_io()
        wait(ready, 20)
        assert stopped()
        record('reset_native_feedback_recovered_but_no_auto_authorization')
        print('PASS: full CCS/native sensors and signed motion through UDP/mavlink-router/guard; no hardware')
    finally:
        (tmp_path / 'native_timing.json').write_text(json.dumps(received))
        for _, topic in topics.values():
            gz.unsubscribe(topic)
        executor.shutdown()
        node.destroy_node()
        private.shutdown()
        public_node.destroy_node()
        public.shutdown()
        for process in reversed(processes):
            stop_process(process)
        fcu.close()
        for stream in logs:
            stream.close()
        trace.close()


def test_x86_profile_launches_isolated_unpowered_vessel(tmp_path, monkeypatch):
    """Execute the actual system composition, without any heartbeat or authorization."""
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from pymavlink.dialects.v20 import common
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from usv_px4_hitl.msg import HitlGuardState

    bringup = Path(get_package_share_directory('usv_bringup'))
    profile = bringup / 'config/system/system_hitl_x86.yaml'
    modules = yaml.safe_load(profile.read_text())['launches']
    sim_args, io = (modules[key]['arguments'] for key in ('simulation', 'hitl_io'))
    scene_file = (profile.parent / sim_args['config_path']['path']).resolve()
    scene = yaml.safe_load(scene_file.read_text())
    domain = 120 + os.getpid() % 60
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain + 1))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('GZ_PARTITION', 'hitl_profile_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    # Override only run isolation and runtime artifacts, never the dynamics or deadlines.
    scene['robot_1']['px4_hitl']['guard']['ros_domain'] = domain
    scene['sensor_config_path'] = str(scene_file.parent / scene['sensor_config_path'])
    copied_scene = tmp_path / 'scene.yaml'
    copied_scene.write_text(yaml.safe_dump(scene))
    sim_args['config_path'] = {'path': str(copied_scene)}
    sim_args['runtime_config_file'] = str(tmp_path / 'sensors.yaml')
    sim_args['model_manifest_file'] = str(tmp_path / 'model_manifest.yaml')
    io['hitl_ros_domain'] = domain
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    router_port = free_udp_port()
    io['hitl_fcu_url'] = (
        f'udp://127.0.0.1:{router_port}@127.0.0.1:{fcu.getsockname()[1]}')
    io['hitl_router_config_file'] = str(tmp_path / 'mavlink_router.conf')
    io['hitl_mavlink_router_executable'] = router_executable()
    copied_profile = tmp_path / 'system.yaml'
    copied_profile.write_text(yaml.safe_dump({'launches': modules}, sort_keys=False))
    private = rclpy.context.Context()
    rclpy.init(context=private, domain_id=domain)
    node = rclpy.create_node('hitl_profile_private_observer', context=private)
    executor = rclpy.executors.SingleThreadedExecutor(context=private)
    executor.add_node(node)
    public = rclpy.context.Context()
    rclpy.init(context=public, domain_id=domain + 1)
    public_node = rclpy.create_node('hitl_profile_public_observer', context=public)
    states = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(HitlGuardState, '/usv_1/devices/hitl/state',
                             lambda msg: states.append(msg), qos)
    packets = collections.Counter()
    decoder = common.MAVLink(None)
    stream = (tmp_path / 'system.log').open('w')
    process = subprocess.Popen(
        ['ros2', 'launch', str(bringup / 'launch/system.launch.py'),
         f'system_config_file:={copied_profile}'],
        stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    stable_since = None
    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            assert process.poll() is None, (tmp_path / 'system.log').read_text()[-6000:]
            while True:
                try:
                    data, _ = fcu.recvfrom(8192)
                except BlockingIOError:
                    break
                for packet in decoder.parse_buffer(data) or []:
                    assert packet.get_type() in ('HIL_GPS', 'HIL_SENSOR')
                    packets[packet.get_type()] += 1
            executor.spin_once(timeout_sec=0.01)
            if states:
                g = states[-1]
                assert not g.authorized and g.left_force == g.right_force == 0
                assert not g.armed and not g.hil  # No fake-FCU heartbeat was sent.
                if g.sensors_healthy and g.physics_ready and g.sim_advancing:
                    stable_since = stable_since or time.monotonic()
                else:
                    stable_since = None
                if stable_since and time.monotonic() - stable_since >= 3:
                    break
        else:
            raise AssertionError(f'Profile never sustained native sensor readiness: {states[-1:]}, '
                                 f'packets={packets}\n' + (tmp_path / 'system.log').read_text()[-7000:])
        assert packets['HIL_GPS'] >= 20 and packets['HIL_SENSOR'] >= 100
        public_topics = dict(public_node.get_topic_names_and_types())
        assert '/usv_1/source/gazebo/odom' in public_topics
        # History/dynamic-object consumers may advertise subscriptions to public
        # odom. What is forbidden is a simulator-owned navigation publisher.
        assert not public_node.get_publishers_info_by_topic('/usv_1/odom')
        assert not any('/hitl/' in topic or '/hitl_io/' in topic for topic in public_topics)
        assert not public_node.get_publishers_info_by_topic('/tf')
        assert not public_node.get_publishers_info_by_topic('/tf_static')
        manifest = yaml.safe_load((tmp_path / 'model_manifest.yaml').read_text())
        assert manifest['robots'][0]['name'] == 'usv_1'
        urdf = Path(manifest['robots'][0]['urdf_path'])
        (tmp_path / 'profile_robot.urdf').write_text(urdf.read_text())
        (tmp_path / 'summary.json').write_text(json.dumps({
            'packets': dict(packets), 'states': len(states),
            'sensors_healthy': states[-1].sensors_healthy, 'authorized': states[-1].authorized,
            'public_topics': public_topics, 'public_domain': domain + 1, 'private_domain': domain,
            'native_ready_seconds': time.monotonic() - stable_since,
        }, indent=2))
        print('PASS: actual x86 profile, full hull, stable native I/O, separate domains, no public truth TF')
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        private.shutdown()
        public_node.destroy_node()
        public.shutdown()
        fcu.close()
        stream.close()
