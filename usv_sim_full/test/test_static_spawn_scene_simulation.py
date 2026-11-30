"""Opt-in physical spawn rejection against the actual CCS static scene."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import pytest


pytestmark = pytest.mark.skipif(
    os.environ.get('USV_STATIC_SPAWN_INTEGRATION') != '1',
    reason='requires installed ROS/Gazebo; runs in its own domain and partition')


def test_physical_backends_reject_pv_overlap_without_marked_map_and_keep_passages(tmp_path, monkeypatch):
    assert os.environ.get('ROS_DOMAIN_ID') not in (None, '0', '33', '42')
    monkeypatch.setenv('GZ_PARTITION', 'static_spawn_'+uuid.uuid4().hex)
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from google.protobuf import text_format
    # Initialize the transport binding before its generated protobuf modules.
    # Reversing this order breaks nested Pose classes in subsequent Gazebo tests.
    import gz.transport13  # noqa: F401
    from gz.msgs10.scene_pb2 import Scene
    from nav_msgs.msg import OccupancyGrid
    from usv_interfaces.msg import DynamicShipSnapshot
    from usv_interfaces.srv import SpawnDynamicShip, ClearDynamicShips
    from usv_sim_full.dynamic_ship_catalog import ShipCatalog

    package = Path(get_package_share_directory('usv_sim_full'))
    resources = os.pathsep.join((str(package/'worlds/models'), str(package/'description/models'),
                                 os.environ.get('GZ_SIM_RESOURCE_PATH', '')))
    monkeypatch.setenv('GZ_SIM_RESOURCE_PATH', resources)
    monkeypatch.setenv('SDF_PATH', resources)
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('vrx_gz'))/'lib')
                       +os.pathsep+os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''))
    world_name = 'static_spawn_validation'
    root = ET.parse(package/'worlds/ccs_open_water_crop.sdf').getroot()
    world = root.find('world')
    world.set('name', world_name)
    world.remove(world.find('gui'))
    ET.SubElement(world.find("plugin[@name='gz::sim::systems::SceneBroadcaster']"),
                  'dynamic_pose_hertz').text = '20'
    path = tmp_path/'world.sdf'
    ET.ElementTree(root).write(path)
    catalog = ShipCatalog(package/'description/models/target_fleet/catalog.json')
    layout = json.loads((package/'worlds/models/ccs_offshore_pv_farm/layout.json').read_text())
    x, y = layout['placements'][147]['center_enu_m']

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('static_spawn_validation_client', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    publisher = node.create_publisher(
        OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    message = OccupancyGrid()
    message.header.frame_id = 'map'
    message.info.resolution = 10.
    message.info.width = message.info.height = 600
    message.info.origin.position.x = message.info.origin.position.y = -3000.
    message.info.origin.orientation.w = 1.
    message.data = [0]*(600*600)  # deliberately no static obstacles in the navigation map
    publisher.publish(message)
    snapshots = []
    node.create_subscription(DynamicShipSnapshot, '/dynamic_ship/snapshot', snapshots.append, 10)
    spawn = node.create_client(SpawnDynamicShip, '/dynamic_ship/spawn')
    clear = node.create_client(ClearDynamicShips, '/dynamic_ship/clear')
    processes, logs = [], []

    def launch(name, command):
        log = (tmp_path/(name+'.log')).open('w')
        logs.append(log)
        processes.append(subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

    def wait(predicate, timeout=45):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in processes), f'Validation process exited: {tmp_path}'
            executor.spin_once(timeout_sec=.05)
            if predicate():
                return
        raise AssertionError(f'Validation timed out; see {tmp_path}')

    def call(client, request):
        wait(client.service_is_ready)
        future = client.call_async(request)
        wait(future.done, 30)
        return future.result()

    def request(name, model_id, px, py, yaw=0., virtual=False):
        msg = SpawnDynamicShip.Request(
            name=name, model_id=model_id, speed=0., half_distance=100., virtual_ship=virtual)
        msg.pose.position.x, msg.pose.position.y = px, py
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return msg

    def names():
        result = subprocess.run(
            ['gz', 'service', '-s', f'/world/{world_name}/scene/info',
             '--reqtype', 'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene',
             '--timeout', '5000', '--req', ''],
            capture_output=True, text=True, timeout=10)
        assert result.returncode == 0 and result.stdout.strip(), result.stderr
        return {model.name for model in text_format.Parse(result.stdout, Scene()).model}

    rejected = {}
    try:
        launch('gazebo', ['gz', 'sim', '-s', '-r', '-v', '3', str(path)])
        launch('clock', [str(Path(get_package_prefix('ros_gz_bridge'))/'lib/ros_gz_bridge/parameter_bridge'),
                         '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
        launch('manager', [
            str(Path(get_package_prefix('usv_sim_full'))/'lib/usv_sim_full/dynamic_ship_manager_node'),
            '--ros-args', '-p', 'use_sim_time:=true', '-p', 'world_name:='+world_name,
            '-p', 'spawn_world_sdf:='+str(path), '-p', "ownship_model:=''",
            '-p', 'default_mesh_profile:='+str(package/'description/models/target_ship/10m_mesh_profile.yaml')])
        wait(spawn.service_is_ready)
        # A latched all-free map removes /map as an explanation for any rejection.
        publisher.publish(message)
        wait(lambda: bool(snapshots))
        for model_id in catalog.models:
            name = 'blocked_'+model_id
            response = call(spawn, request(name, model_id, x-18, y-10.5))
            assert not response.success, (model_id, response.message)
            assert 'static scene obstacle' in response.message, (model_id, response.message, tmp_path)
            assert 'CCS Offshore PV Farm' in response.message
            rejected[name] = response.message
        # A tall vessel at a panel/beam, not only a pile, must also be rejected.
        response = call(spawn, request('blocked_overhead', 'vb_rumba', x, y))
        assert not response.success and 'static scene obstacle' in response.message
        rejected['blocked_overhead'] = response.message

        virtual = call(spawn, request('virtual_inside_pv', 'vb_rumba', x-18, y-10.5, virtual=True))
        assert virtual.success
        outside = call(spawn, request('clear_open_water', 'legacy_10m', 0., 0.))
        assert outside.success, (outside.message, tmp_path)
        wait(lambda: snapshots and any(ship.model_name == 'clear_open_water' for ship in snapshots[-1].ships))
        passage = call(spawn, request('clear_pv_passage', 'legacy_10m', x+35, y, math.pi/2))
        assert passage.success, (passage.message, tmp_path)
        wait(lambda: snapshots and {s.model_name for s in snapshots[-1].ships} == {
            'virtual_inside_pv', 'clear_open_water', 'clear_pv_passage'})
        actual = names()
        assert not (actual & rejected.keys())
        assert 'virtual_inside_pv' not in actual
        assert {'clear_open_water', 'clear_pv_passage'} <= actual
        cleaned = call(clear, ClearDynamicShips.Request())
        assert cleaned.success
        remaining = names()
        assert not {'clear_open_water', 'clear_pv_passage', 'virtual_inside_pv'} & remaining
        (tmp_path/'validation.json').write_text(json.dumps({
            'partition': os.environ['GZ_PARTITION'], 'ros_domain_id': os.environ['ROS_DOMAIN_ID'],
            'navigation_map': 'all free, 600 x 600 cells at 10 m; no PV marking',
            'pile_center_enu_m': [x-18, y-10.5],
            'rejected_physical_spawns': rejected,
            'checks': ['all 13 physical model choices rejected at a PV pile',
                       'overhead structure rejected using full vessel height',
                       'rejected models absent from actual Gazebo scene',
                       'open water and real inter-platform passage accepted',
                       'virtual vessel exempt and absent from Gazebo',
                       'physical instances confirmed then cleared'],
        }, indent=2)+'\n')
        print('PASS: static geometry rejects 14 overlaps, accepts water/passages and keeps virtual behavior:', tmp_path)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        for log in logs:
            log.close()
