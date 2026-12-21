"""Real sensor executable + late Gazebo service discovery; no FCU or hardware.

CTest supplies the test-only remote advertiser executable. USV_HITL_SENSOR_EXE
can select a preserved old executable for the negative-control replay; assertions,
sensor deadlines, and service stimulus are identical.
"""

import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time
import uuid


def test_late_services_do_not_block_sensor_topic_reception(tmp_path, monkeypatch):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.magnetometer_pb2 import Magnetometer
    from gz.msgs10.navsat_pb2 import NavSat
    from gz.transport13 import Node as GzNode
    from mavros_msgs.msg import Mavlink
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from usv_px4_hitl.msg import HitlSensorHealth

    helper = Path(os.environ['USV_HITL_DISCOVERY_SOURCE'])
    prefix = Path(get_package_prefix('usv_px4_hitl'))
    adapter = Path(os.environ.get(
        'USV_HITL_SENSOR_EXE', str(prefix / 'lib/usv_px4_hitl/hitl_gps_adapter')))
    assert helper.is_file() and adapter.is_file()
    leases = []

    def reserve_port():
        lease = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        lease.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        lease.bind(('127.0.0.1', 0))
        leases.append(lease)
        return lease.getsockname()[1]

    world_service_port, publisher_service_port = reserve_port(), reserve_port()
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('GZ_PARTITION', 'hitl_discovery_' + uuid.uuid4().hex)
    # Keep the independent native source out of the service-discovery lock.
    # The adapter is deliberately given the WORLD plane: its executable must
    # isolate its own unused service plane, not rely on an external launcher.
    monkeypatch.setenv('GZ_DISCOVERY_SRV_PORT', str(publisher_service_port))
    child_env = dict(os.environ, GZ_DISCOVERY_SRV_PORT=str(world_service_port))
    gz = GzNode()
    topics = {
        'gps': '/hitl_discovery/gps', 'imu': '/hitl_discovery/imu',
        'mag': '/hitl_discovery/mag', 'baro': '/hitl_discovery/baro',
    }
    publishers = {
        'gps': gz.advertise(topics['gps'], NavSat),
        'imu': gz.advertise(topics['imu'], IMU),
        'mag': gz.advertise(topics['mag'], Magnetometer),
        'baro': gz.advertise(topics['baro'], FluidPressure),
    }
    assert all(publishers.values())
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('hitl_discovery_observer', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    health, sensor_receipts, gps_receipts = [], [], []
    def on_wire(msg):
        now = time.monotonic_ns()
        if msg.msgid == 107:
            sensor_receipts.append(now)
        elif msg.msgid == 113:
            gps_receipts.append(now)
    subscriptions = [
        node.create_subscription(HitlSensorHealth, '/hitl_discovery/health',
                                 lambda msg: health.append((time.monotonic_ns(), msg.healthy)), qos),
        node.create_subscription(Mavlink, '/hitl_discovery/wire', on_wire, qos),
    ]
    assert subscriptions
    logs, processes, stages = [], [], []
    tick, next_tick = 0, 0
    start = time.monotonic_ns()
    publish_magnetic = True
    require_healthy = False
    result = {'hardware_access': False, 'world_service_port': world_service_port,
              'publisher_service_port': publisher_service_port, 'stages': stages}

    def spawn(command, name):
        log = (tmp_path / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=log,
                                   stderr=subprocess.STDOUT, env=child_env,
                                   start_new_session=True)
        processes.append(process)
        return process

    def record(stage):
        stages.append({'stage': stage, 'monotonic_ns': time.monotonic_ns(),
                       'sensors': len(sensor_receipts), 'gps': len(gps_receipts),
                       'health': health[-1] if health else None})

    def pump():
        nonlocal tick, next_tick
        now = time.monotonic_ns()
        if now >= next_tick:
            stamp = 1_000_000_000 + now - start
            imu = IMU()
            imu.linear_acceleration.z = 9.8
            imu.angular_velocity.z = 0.01
            magnetic = Magnetometer()
            magnetic.field_tesla.x = 0.00002
            magnetic.field_tesla.z = -0.00004
            baro = FluidPressure(pressure=101325.0)
            gps = NavSat(latitude_deg=34.69212, longitude_deg=119.481403, altitude=1.25,
                         velocity_north=0.2)
            for key, message, send in (
                ('mag', magnetic, publish_magnetic and tick % 2 == 0),
                ('baro', baro, tick % 5 == 0),
                ('gps', gps, tick % 5 == 0),
                ('imu', imu, True),
            ):
                if send:
                    message.header.stamp.sec = stamp // 1_000_000_000
                    message.header.stamp.nsec = stamp % 1_000_000_000
                    assert publishers[key].publish(message)
            tick += 1
            next_tick = now + 10_000_000
        executor.spin_once(timeout_sec=0.002)
        assert all(process.poll() is None for process in processes), 'Test-owned process exited'
        if require_healthy:
            assert health and health[-1][1], (
                'Sensor health lost during unrelated service discovery; '
                + (tmp_path / 'adapter.log').read_text())

    def wait(predicate, timeout):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            pump()
            if predicate():
                return
        raise AssertionError('Bounded wait expired: ' + json.dumps(stages))

    def observe(seconds):
        until = time.monotonic() + seconds
        wait(lambda: time.monotonic() >= until, seconds + 1)

    try:
        arguments = {
            'enable_output': 'true', 'source_system': 42, 'source_component': 190,
            'navsat_to_msl_offset_m': 0.0, 'mavlink_sink_topic': '/hitl_discovery/wire',
            'health_topic': '/hitl_discovery/health',
            **{f'gazebo_{name}_topic': topics[key] for name, key in
               (('navsat', 'gps'), ('imu', 'imu'), ('magnetometer', 'mag'), ('pressure', 'baro'))},
        }  # No max_gap/max_clock_drift override: test the actual 500/100ms defaults.
        command = [str(adapter), '--ros-args']
        for key, value in arguments.items():
            command.extend(['-p', f'{key}:={value}'])
        spawn(command, 'adapter')
        wait(lambda: health and health[-1][1] and len(sensor_receipts) > 20
             and len(gps_receipts) > 3, 12)
        require_healthy = True
        record('healthy_before_late_services')
        before = len(sensor_receipts)
        # Separate processes have separate service responder addresses. Each
        # provokes the old unconditional 100ms discovery sleep, not a service call.
        for index in range(3):
            spawn([str(helper), f'/hitl_discovery/unrelated_{index}'], f'service_{index}')
        wait(lambda: all('READY' in (tmp_path / f'service_{i}.log').read_text()
                         for i in range(3)), 10)
        record('late_service_advertisers_ready')
        observe(2.0)
        assert len(sensor_receipts) - before > 100
        assert all(healthy for receipt, healthy in health
                   if receipt >= stages[0]['monotonic_ns'])
        match = re.search(r'private service discovery port=(\d+)',
                          (tmp_path / 'adapter.log').read_text())
        assert match and int(match[1]) not in (world_service_port, publisher_service_port)
        result['adapter_service_port'] = int(match[1])
        record('sensor_flow_and_health_preserved')

        # The fix must NOT suppress real auxiliary loss or automatically recover.
        require_healthy = False
        publish_magnetic = False
        wait(lambda: health and not health[-1][1], 2)
        record('magnetic_gap_still_revokes_health')
        observe(0.1)
        at_fault = len(sensor_receipts)
        gps_at_fault = len(gps_receipts)
        publish_magnetic = True
        observe(0.4)
        assert len(sensor_receipts) == at_fault and len(gps_receipts) > gps_at_fault
        assert not health[-1][1]
        record('fresh_data_does_not_clear_latch')
        result['passed'] = True
    finally:
        result.update(sensor_count=len(sensor_receipts), gps_count=len(gps_receipts),
                      sensor_receipts_ns=sensor_receipts, health=health)
        (tmp_path / 'assessment.json').write_text(json.dumps(result, indent=2) + '\n')
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)
            if process.stdin:
                process.stdin.close()
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        for log in logs:
            log.close()
        for lease in leases:
            lease.close()
