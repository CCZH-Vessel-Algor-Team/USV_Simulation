"""mavlink-routerd + raw bridge allowlist regression; loopback UDP only."""
import os
from pathlib import Path
import socket
import struct
import subprocess
import time
import uuid

import pytest
from ament_index_python.packages import get_package_prefix
from pymavlink.dialects.v20 import common as mavlink

from hitl_router_test_support import free_udp_port, router_executable, write_router_config


def ros_frame(node, data):
    from mavros_msgs.msg import Mavlink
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


def test_bridge_filters_sensor_output_and_forwards_fcu_feedback(tmp_path, monkeypatch):
    import rclpy
    from mavros_msgs.msg import Mavlink
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    monkeypatch.setenv('ROS_DOMAIN_ID', str(130 + os.getpid() % 50))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    router_port = free_udp_port()
    config = tmp_path / 'mavlink_router.conf'
    write_router_config(config, router_port, fcu.getsockname()[1])
    prefix = Path(get_package_prefix('usv_px4_hitl'))
    bridge_exe = prefix / 'lib/usv_px4_hitl/hitl_mavlink_bridge'
    sink_topic, source_topic = '/bridge_test/sink', '/bridge_test/source'
    log = (tmp_path / 'bridge.log').open('w')
    processes = [
        subprocess.Popen([router_executable(), '-c', str(config)],
                         stdout=log, stderr=subprocess.STDOUT),
        subprocess.Popen([
            str(bridge_exe), '--ros-args', '-p', 'enable_output:=true',
            '-p', f'mavlink_sink_topic:={sink_topic}',
            '-p', f'mavlink_source_topic:={source_topic}',
            '-p', 'router_host:=127.0.0.1', '-p', f'router_port:={router_port}',
            '-p', 'bind_host:=127.0.0.1', '-p', 'bind_port:=0',
            '-p', 'allowed_sensor_system:=42', '-p', 'allowed_sensor_component:=190',
            '-p', 'fcu_system:=1', '-p', 'fcu_component:=1',
        ], stdout=log, stderr=subprocess.STDOUT),
    ]
    rclpy.init()
    node = rclpy.create_node('hitl_bridge_filter_test')
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    got = []
    node.create_subscription(Mavlink, source_topic, lambda msg: got.append(msg), qos)
    pub = node.create_publisher(Mavlink, sink_topic, qos)
    decoder = mavlink.MAVLink(None)
    try:
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

        sensor_encoder = mavlink.MAVLink(None, srcSystem=42, srcComponent=190)
        wrong_source = mavlink.MAVLink(None, srcSystem=99, srcComponent=190)
        sensor = mavlink.MAVLink_hil_sensor_message(
            1234567, 0, 0, -9.8, 0, 0, 0, 0.2, 0.3, -0.4, 1013.25, 0, 0, 15, 0x1bff, 0)
        # Wrong source and non-sensor commands must never leave the bridge.
        for packet, encoder in (
            (sensor, wrong_source),
            (mavlink.MAVLink_param_set_message(1, 1, b'SYS_HITL', 0.0, 6), sensor_encoder),
            (mavlink.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3), sensor_encoder),
        ):
            pub.publish(ros_frame(node, packet.pack(encoder)))
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.01)
            with pytest.raises(BlockingIOError):
                fcu.recvfrom(4096)

        gps = mavlink.MAVLink_hil_gps_message(
            1234567, 3, 346921200, 1194814030, 2500, 100, 100, 20, 20, -10, -5, 0, 10)
        gps_bytes = gps.pack(sensor_encoder)
        end = time.monotonic() + 2.0
        received = None
        while time.monotonic() < end and received is None:
            pub.publish(ros_frame(node, gps_bytes))
            rclpy.spin_once(node, timeout_sec=0.02)
            try:
                data, address = fcu.recvfrom(4096)
            except BlockingIOError:
                continue
            for packet in decoder.parse_buffer(data) or []:
                if packet.get_type() == 'HIL_GPS':
                    received, router_address = packet, address
        assert received is not None
        assert (received.get_srcSystem(), received.get_srcComponent()) == (42, 190)
        assert received.alt == 2500 and received.vn == 20

        heartbeat = mavlink.MAVLink_heartbeat_message(10, 12, 32, 0, 3, 3).pack(
            mavlink.MAVLink(None, srcSystem=1, srcComponent=1))
        end = time.monotonic() + 2.0
        while time.monotonic() < end and not got:
            fcu.sendto(heartbeat, router_address)
            rclpy.spin_once(node, timeout_sec=0.02)
        assert got and got[0].msgid == 0
        assert (got[0].sysid, got[0].compid) == (1, 1)
        assert got[0].framing_status == Mavlink.FRAMING_OK
    finally:
        for process in reversed(processes):
            process.terminate()
        for process in reversed(processes):
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        fcu.close()
        log.close()


def test_read_only_monitor_receives_telemetry_and_cannot_send_anything(tmp_path):
    fcu = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fcu.bind(('127.0.0.1', 0))
    fcu.setblocking(False)
    monitor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    monitor.bind(('127.0.0.1', 0))
    monitor.setblocking(False)
    sensor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sensor.bind(('127.0.0.1', 0))
    sensor.setblocking(False)
    router_port = free_udp_port()
    monitor_port = monitor.getsockname()[1]
    while monitor_port == router_port:
        monitor.close()
        monitor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        monitor.bind(('127.0.0.1', 0))
        monitor.setblocking(False)
        monitor_port = monitor.getsockname()[1]
    config = tmp_path / 'monitor_router.conf'
    write_router_config(config, router_port, fcu.getsockname()[1], monitor_port)
    log = (tmp_path / 'monitor_router.log').open('w')
    process = subprocess.Popen(
        [router_executable(), '-c', str(config)], stdout=log, stderr=subprocess.STDOUT)
    sensor_encoder = mavlink.MAVLink(None, srcSystem=42, srcComponent=190)
    fcu_encoder = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    decoder = mavlink.MAVLink(None)
    try:
        hil_gps = mavlink.MAVLink_hil_gps_message(
            1234567, 3, 346921200, 1194814030, 2500, 100, 100, 20, 20, -10, -5, 0, 10)
        hil_gps_wire = hil_gps.pack(sensor_encoder)
        end = time.monotonic() + 2.0
        router_address = None
        while time.monotonic() < end and router_address is None:
            assert process.poll() is None
            sensor.sendto(hil_gps_wire, ('127.0.0.1', router_port))
            try:
                data, router_address = fcu.recvfrom(4096)
            except BlockingIOError:
                time.sleep(0.02)
                continue
            packets = decoder.parse_buffer(data) or []
            assert packets and packets[0].get_type() == 'HIL_GPS'
        assert router_address is not None

        heartbeat = mavlink.MAVLink_heartbeat_message(10, 12, 61, 0, 3, 3).pack(fcu_encoder)
        gps_raw = mavlink.MAVLink_gps_raw_int_message(
            1234567, 3, 346921200, 1194814030, 1715, 100, 100, 20, 20, 10).pack(fcu_encoder)
        global_pos = mavlink.MAVLink_global_position_int_message(
            1234567, 346921198, 1194814028, 1706, 3, 20, -10, 0, 9000).pack(fcu_encoder)
        estimator = mavlink.MAVLink_estimator_status_message(
            1234567, 959, 0.1, 0.02, 0.01, 0.01, float('nan'), float('nan'), 0.2, 0.1).pack(
                fcu_encoder)
        for wire in (heartbeat, gps_raw, global_pos, estimator):
            fcu.sendto(wire, router_address)

        seen = {}
        required = {'GPS_RAW_INT', 'GLOBAL_POSITION_INT', 'ESTIMATOR_STATUS'}
        monitor_router_address = None
        end = time.monotonic() + 2.0
        while time.monotonic() < end and not required <= seen.keys():
            assert process.poll() is None
            try:
                data, monitor_router_address = monitor.recvfrom(8192)
            except BlockingIOError:
                time.sleep(0.01)
                continue
            for packet in decoder.parse_buffer(data) or []:
                assert (packet.get_srcSystem(), packet.get_srcComponent()) == (1, 1)
                assert packet.get_type() in {
                    'HEARTBEAT', 'GPS_RAW_INT', 'GLOBAL_POSITION_INT', 'ESTIMATOR_STATUS'}
                seen[packet.get_type()] = packet
        assert required <= seen.keys()
        assert seen['GPS_RAW_INT'].lat == 346921200 and seen['GPS_RAW_INT'].satellites_visible == 10
        assert seen['ESTIMATOR_STATUS'].flags == 959

        # The monitor socket now knows mavlink-router's loopback source address.
        # Everything it sends must be dropped by DenyAllIn, including valid sensor
        # frames and an unknown-MAVLink-ID frame that would otherwise bypass CRC.
        assert monitor_router_address is not None
        fcu.settimeout(0.02)
        for _ in range(100):
            try:
                fcu.recvfrom(4096)
            except socket.timeout:
                break
        forbidden = [
            hil_gps_wire,
            mavlink.MAVLink_param_set_message(1, 1, b'SYS_HITL', 1.0, 6).pack(
                mavlink.MAVLink(None, srcSystem=1, srcComponent=1)),
            bytes([0xFD, 1, 0, 0, 1, 42, 190]) + (0xABCDEF).to_bytes(3, 'little') + b'\x00\x00\x00',
        ]
        for wire in forbidden:
            monitor.sendto(wire, monitor_router_address)
        time.sleep(0.3)
        with pytest.raises((BlockingIOError, TimeoutError)):
            fcu.recvfrom(4096)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        fcu.close()
        monitor.close()
        sensor.close()
        log.close()
