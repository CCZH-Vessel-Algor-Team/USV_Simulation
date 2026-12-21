"""Isolated Gazebo Transport -> raw HITL adapter -> bridge -> mavlink-routerd -> mock UDP FCU."""
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from gz.msgs10.fluid_pressure_pb2 import FluidPressure
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.magnetometer_pb2 import Magnetometer
from gz.msgs10.navsat_pb2 import NavSat
from gz.transport13 import Node as GzNode
from pymavlink.dialects.v20 import common as mavlink
import pytest

from hitl_router_test_support import free_udp_port, router_executable, write_router_config


@pytest.mark.parametrize('telemetry_only', [False, True], ids=['strict', 'slow-simulation'])
def test_sensor_packets_reach_mock_fcu_via_mavlink_router(tmp_path, monkeypatch, telemetry_only):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('GZ_PARTITION', 'hitl_' + uuid.uuid4().hex)
    topic = '/hitl_router_test/navsat'
    imu_topic = '/hitl_router_test/imu'
    mag_topic = '/hitl_router_test/mag'
    baro_topic = '/hitl_router_test/pressure'
    sink_topic = '/hitl_router_test/sink'
    source_topic = '/hitl_router_test/source'
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    fcu_port = fcu.getsockname()[1]
    router_port = free_udp_port()
    router_config = tmp_path / 'mavlink_router.conf'
    write_router_config(router_config, router_port, fcu_port)
    prefix = Path(get_package_prefix('usv_px4_hitl'))
    adapter_exe = prefix / 'lib/usv_px4_hitl/hitl_gps_adapter'
    bridge_exe = prefix / 'lib/usv_px4_hitl/hitl_mavlink_bridge'
    assert adapter_exe.is_file() and bridge_exe.is_file()
    env = os.environ.copy()
    logs = (tmp_path / 'process.log').open('w+')
    processes = []
    try:
        processes.append(subprocess.Popen(
            [router_executable(), '-c', str(router_config)],
            stdout=logs, stderr=subprocess.STDOUT, env=env))
        processes.append(subprocess.Popen([
            str(bridge_exe), '--ros-args',
            '-p', 'enable_output:=true',
            '-p', f'mavlink_sink_topic:={sink_topic}',
            '-p', f'mavlink_source_topic:={source_topic}',
            '-p', 'router_host:=127.0.0.1',
            '-p', f'router_port:={router_port}',
            '-p', 'bind_host:=127.0.0.1', '-p', 'bind_port:=0',
            '-p', 'allowed_sensor_system:=42', '-p', 'allowed_sensor_component:=190',
            '-p', 'fcu_system:=1', '-p', 'fcu_component:=1',
        ], stdout=logs, stderr=subprocess.STDOUT, env=env))
        processes.append(subprocess.Popen([
            str(adapter_exe), '--ros-args',
            '-p', 'enable_output:=true',
            '-p', f'gazebo_navsat_topic:={topic}',
            '-p', f'mavlink_sink_topic:={sink_topic}',
            '-p', 'source_system:=42',
            '-p', 'source_component:=190',
            '-p', 'navsat_to_msl_offset_m:=1.25',
            '-p', f'telemetry_only:={str(telemetry_only).lower()}',
            '-p', f'max_gap_ms:={500 if telemetry_only else 1000}',
            '-p', f'max_clock_drift_ms:={100 if telemetry_only else 500}',
            '-p', f'gazebo_imu_topic:={imu_topic}',
            '-p', f'gazebo_magnetometer_topic:={mag_topic}',
            '-p', f'gazebo_pressure_topic:={baro_topic}',
            '-p', 'imu_to_body_rpy_rad:=[0.0, 0.0, 1.5707963267948966]',
        ], stdout=logs, stderr=subprocess.STDOUT, env=env))
        node = GzNode()
        pub = node.advertise(topic, NavSat)
        imu_pub = node.advertise(imu_topic, IMU)
        mag_pub = node.advertise(mag_topic, Magnetometer)
        baro_pub = node.advertise(baro_topic, FluidPressure)
        decoder = mavlink.MAVLink(None)

        def receive_packets():
            while True:
                try:
                    data, _ = fcu.recvfrom(4096)
                except BlockingIOError:
                    return
                yield from decoder.parse_buffer(data) or []

        start = time.monotonic_ns()
        found = None
        imu_only = None
        magnetic = None
        pressure = None
        first_packet = None
        last_packets = {}
        sim_time_divisor = 2 if telemetry_only else 1
        tick = 0
        while time.monotonic_ns() - start < 15_000_000_000:
            logs.flush()
            assert all(p.poll() is None for p in processes), (
                (tmp_path / 'process.log').read_text(errors='replace'))
            elapsed = time.monotonic_ns() - start
            sim_elapsed = elapsed // sim_time_divisor
            sample = NavSat(
                latitude_deg=34.69212, longitude_deg=119.481403, altitude=1.25,
                velocity_north=0.2, velocity_east=-0.1, velocity_up=0.05)
            sample.header.stamp.sec = 1 + sim_elapsed // 1_000_000_000
            sample.header.stamp.nsec = sim_elapsed % 1_000_000_000
            imu = IMU()
            imu.linear_acceleration.x = 1.0
            imu.linear_acceleration.z = 9.8
            imu.angular_velocity.z = 0.2
            mag = Magnetometer()
            mag.field_tesla.x = 0.00002
            mag.field_tesla.y = 0.00003
            mag.field_tesla.z = -0.00004
            baro = FluidPressure(pressure=101325.0)
            if tick % 4 == 0:
                for publisher, measurement in ((pub, sample), (mag_pub, mag), (baro_pub, baro)):
                    measurement.header.stamp.CopyFrom(sample.header.stamp)
                    publisher.publish(measurement)
            imu.header.stamp.CopyFrom(sample.header.stamp)
            imu_pub.publish(imu)
            tick += 1
            for msg in receive_packets():
                assert msg.get_type() in ('HIL_GPS', 'HIL_SENSOR')
                if first_packet is None:
                    first_packet = elapsed
                last_packets[msg.get_type()] = elapsed
                if msg.get_type() == 'HIL_GPS':
                    found = msg
                else:
                    if telemetry_only:
                        assert msg.fields_updated in (0x3f, 0x1c0, 0x1a00)
                    if msg.fields_updated == 0x3f:
                        imu_only = msg
                    if msg.fields_updated & 0x1c0 == 0x1c0:
                        magnetic = msg
                    if msg.fields_updated & 0x1a00 == 0x1a00:
                        pressure = msg
            if found is not None and magnetic is not None and pressure is not None and imu_only:
                if not telemetry_only or (
                    elapsed - first_packet >= 600_000_000
                    and all(elapsed - received < 250_000_000 for received in last_packets.values())
                ):
                    break
            time.sleep(0.01)
        else:
            pytest.fail((tmp_path / 'process.log').read_text(errors='replace'))
        logs.flush()
        assert found is not None and magnetic is not None and pressure is not None and imu_only, (
            f'GPS={found}; mag={magnetic}; pressure={pressure}; IMU-only={imu_only}\n'
            + (tmp_path / 'process.log').read_text(errors='replace'))
        assert (found.get_srcSystem(), found.get_srcComponent()) == (42, 190)
        assert (found.vn, found.ve, found.vd, found.alt) == (20, -10, -5, 2500)
        assert (magnetic.get_srcSystem(), magnetic.get_srcComponent()) == (42, 190)
        assert abs(imu_only.xacc) < 1e-5
        assert abs(imu_only.yacc + 1.0) < 1e-5
        assert abs(imu_only.zacc + 9.8) < 1e-5
        assert abs(imu_only.zgyro + 0.2) < 1e-5
        assert abs(magnetic.xmag - 0.2) < 1e-5
        assert abs(magnetic.ymag + 0.3) < 1e-5
        assert abs(magnetic.zmag - 0.4) < 1e-5
        assert abs(pressure.abs_pressure - 1013.25) < 1e-4
        assert pressure.temperature == 15.0
        assert pressure.pressure_alt == 0.0
        if telemetry_only:
            assert 'continuing telemetry only' in (tmp_path / 'process.log').read_text(
                errors='replace')

        gap_start = time.monotonic_ns()
        resume_mag_after_ns = 800_000_000 if telemetry_only else 1_200_000_000
        gps_after_gap = False
        last_sensor_elapsed = 0
        during_gap_masks, after_gap_masks = set(), set()
        while (gap_elapsed := time.monotonic_ns() - gap_start) < 1_800_000_000:
            sim_elapsed = (time.monotonic_ns() - start) // sim_time_divisor
            sample.header.stamp.sec = 1 + sim_elapsed // 1_000_000_000
            sample.header.stamp.nsec = sim_elapsed % 1_000_000_000
            resumed = gap_elapsed > resume_mag_after_ns
            baro.header.stamp.CopyFrom(sample.header.stamp)
            baro_pub.publish(baro)
            if not telemetry_only or not resumed:
                imu.header.stamp.CopyFrom(sample.header.stamp)
                imu_pub.publish(imu)
            if not telemetry_only or resumed:
                pub.publish(sample)
            if resumed:
                mag.header.stamp.CopyFrom(sample.header.stamp)
                mag_pub.publish(mag)
            for msg in receive_packets():
                if msg.get_type() == 'HIL_SENSOR':
                    last_sensor_elapsed = gap_elapsed
                    if gap_elapsed > resume_mag_after_ns + 500_000_000:
                        after_gap_masks.add(msg.fields_updated)
                    elif 550_000_000 < gap_elapsed < resume_mag_after_ns:
                        during_gap_masks.add(msg.fields_updated)
                if msg.get_type() == 'HIL_GPS' and resumed:
                    gps_after_gap = True
                if telemetry_only and 550_000_000 < gap_elapsed < resume_mag_after_ns:
                    assert msg.get_type() != 'HIL_GPS'
            time.sleep(0.01)
        assert gps_after_gap
        log = (tmp_path / 'process.log').read_text(errors='replace')
        if telemetry_only:
            assert during_gap_masks == {0x3f, 0x1a00}  # IMU and barometer keep reporting.
            assert after_gap_masks == {0x1c0, 0x1a00}  # Magnetometer resumes without IMU.
            assert 'input resumed after' in log
            assert 'latched off' not in log
        else:
            assert last_sensor_elapsed < resume_mag_after_ns
            assert 'HIL_SENSOR output latched off until restart' in log
    finally:
        for process in reversed(processes):
            process.terminate()
        for process in reversed(processes):
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        fcu.close()
        logs.close()
