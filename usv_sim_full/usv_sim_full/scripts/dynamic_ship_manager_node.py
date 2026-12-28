#!/usr/bin/env python3

import json
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from contextlib import nullcontext
from types import SimpleNamespace
import yaml

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PointStamped, Pose, PoseWithCovarianceStamped, Twist
from nav2_colregs_msgs.msg import TrackedShip, TrackedShipList
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from usv_interfaces.srv import (
    SpawnDynamicShip, DeleteDynamicShip, ClearDynamicShips,
    SetDynamicShipConfig, ListDynamicShipModels,
)
from usv_interfaces.msg import BuoyArray, DynamicShipModelInfo, DynamicShipObservation, DynamicShipSnapshot
from usv_sim_full.dynamic_ship_catalog import (
    LEGACY_MODELS, ShipCatalog, check_water_footprint, rectangles_overlap,
)
from usv_sim_full.pose_feedback import (
    PoseTracker, is_feedback_fresh_ns, yaw_from_quaternion,
)
from usv_sim_full.spawn_scene import StaticSpawnScene, resource_paths


def _fmt_pose_xyzrpy(xyz, rpy):
    return (
        f"{float(xyz[0]):.6f} {float(xyz[1]):.6f} {float(xyz[2]):.6f} "
        f"{float(rpy[0]):.6f} {float(rpy[1]):.6f} {float(rpy[2]):.6f}"
    )


def _as_vec(raw, length, default=0.0):
    if isinstance(raw, (list, tuple)):
        vals = [float(v) for v in raw[:length]]
    else:
        vals = []
    if len(vals) < length:
        vals.extend([float(default)] * (length - len(vals)))
    return vals


def _resolve_profile_path(path_text, config_base_dir):
    p = str(path_text or '').strip()
    if not p:
        return ''
    if os.path.isabs(p):
        return p
    return os.path.normpath(os.path.join(config_base_dir, p))


class GazeboPoseCache:
    """Gazebo 动态实体位姿缓存：/world/<world>/dynamic_pose/info。

    One subscription supplies both accumulated control feedback and complete
    observation frames. Missing bindings leave tracked publication unavailable.
    """

    def __init__(self, world_name, logger=None, now_ns=None, pose_feedback_timeout=1.0):
        self._lock = threading.Lock()
        self._samples = {}
        self._frame = None
        self._pending_frame = None
        self._watermark_ns = None
        self._max_observed_ns = None
        self._not_before_ns = 0
        self._awaiting_absence = set()
        self._now_ns = now_ns
        self._future_window_ns = int(pose_feedback_timeout * 1e9)
        self._node = None
        self._topic = f'/world/{world_name}/dynamic_pose/info'
        try:
            import gz.transport13 as gz_transport
            from gz.msgs10.pose_v_pb2 import Pose_V
        except ImportError:
            if logger is not None:
                logger.warning(
                    'gz.transport Python 绑定不可用，停止发布动态船跟踪快照')
            return
        self._node = gz_transport.Node()
        self._node.subscribe(Pose_V, self._topic, self._on_pose_v)
        if logger is not None:
            logger.info(f'GazeboPoseCache 订阅 {self._topic}')

    def _on_pose_v(self, msg):
        if self._now_ns is None:
            return
        with self._lock:
            now_ns = self._now_ns()
            # Promote BEFORE considering a newer future frame. Retain the earliest
            # pending frame so a slower /clock cannot starve this subscription.
            self._promote_pending(now_ns)
            sec, nsec = msg.header.stamp.sec, msg.header.stamp.nsec
            if sec < 0 or not 0 <= nsec < 1_000_000_000:
                return
            stamp_ns = sec * 1_000_000_000 + nsec
            # A delayed old-epoch packet must not poison the next membership
            # fence. Only bounded clock/pose skew can enter pending/observed state.
            if stamp_ns - now_ns > self._future_window_ns:
                return
            # Separate from the accepted watermark: even a future frame not kept
            # in the single pending slot must fence a later membership change.
            self._max_observed_ns = max(
                stamp_ns, self._max_observed_ns if self._max_observed_ns is not None else stamp_ns)
            roots = {}
            for entry in msg.pose:
                name = entry.name
                if not name or '::' in name or '/' in name:
                    continue
                q = entry.orientation
                values = (entry.position.x, entry.position.y, entry.position.z,
                          q.x, q.y, q.z, q.w)
                if (name in roots or not all(map(math.isfinite, values))
                        or not any((q.x, q.y, q.z, q.w))):
                    roots[name] = None  # Ambiguous/malformed roots cannot disappear silently.
                    continue
                roots[name] = (float(entry.position.x), float(entry.position.y),
                               yaw_from_quaternion(q.x, q.y, q.z, q.w), stamp_ns)
            frame = (stamp_ns, roots)
            if stamp_ns <= now_ns:
                self._accept(frame)
            elif self._pending_frame is None or stamp_ns < self._pending_frame[0]:
                self._pending_frame = frame

    def _accept(self, frame):
        """Accept an advancing frame under the cache lock.

        :param frame: Exact timestamp and root-pose mapping.
        """
        stamp_ns, roots = frame
        if (stamp_ns < self._not_before_ns or
                (self._watermark_ns is not None and stamp_ns <= self._watermark_ns)):
            return
        self._watermark_ns = stamp_ns
        self._frame = frame
        self._samples.update(roots)
        if self._awaiting_absence.isdisjoint(roots):
            self._awaiting_absence.clear()

    def _promote_pending(self, now_ns):
        """Promote a waiting observation under the cache lock.

        :param now_ns: Current simulation time in nanoseconds.
        """
        if self._pending_frame is not None and self._pending_frame[0] <= now_ns:
            frame, self._pending_frame = self._pending_frame, None
            self._accept(frame)

    def snapshot(self):
        """Return accumulated control samples and the latest whole frame.

        :return: A control-sample copy and an immutable-by-convention frame tuple.
        """
        with self._lock:
            if self._now_ns is not None:
                self._promote_pending(self._now_ns())
            return dict(self._samples), self._frame

    def invalidate_frame(self, removed_name=None):
        """Fence membership and any deletion witness atomically under the cache lock.

        :param removed_name: Confirmed removed root requiring a subsequent absence witness.
        """
        with self._lock:
            if removed_name is not None:
                self._samples.pop(removed_name, None)
                self._awaiting_absence.add(removed_name)
            self._not_before_ns = max(
                self._not_before_ns,
                self._now_ns() if self._now_ns is not None else 0,
                self._max_observed_ns + 1 if self._max_observed_ns is not None else 0)
            self._frame = None
            self._pending_frame = None

    def reset(self):
        """Clear both cache views and ordering state after a ROS clock rewind."""
        with self._lock:
            self._samples.clear()
            self._frame = None
            self._pending_frame = None
            self._watermark_ns = None
            self._max_observed_ns = None
            self._not_before_ns = 0
            # A clock rewind does not discharge a physical deletion witness.

    def model_names(self, world_name, timeout_ms=1000):
        """Query scene inventory in a process isolated from the pose callback.

        :param world_name: Gazebo world whose model inventory is requested.
        :param timeout_ms: Total query budget, including process overhead, in milliseconds.
        :return: Root model names, or None for unavailable, invalid or late replies.
        """
        if self._node is None or timeout_ms <= 0:
            return None
        timeout_sec = timeout_ms / 1000.0
        deadline = time.monotonic() + timeout_sec
        try:
            from google.protobuf import text_format
            from gz.msgs10.scene_pb2 import Scene
        except ImportError:
            return None
        if time.monotonic() >= deadline:
            return None

        cmd = [
            'gz', 'service', '-s', f'/world/{world_name}/scene/info',
            '--reqtype', 'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene',
            '--timeout', str(timeout_ms), '--req', '',
        ]
        try:
            # Isolate the synchronous transport wait from high-rate pose callback
            # processing; the CLI owns its separate request connection.
            result = subprocess.run(
                cmd, capture_output=True, text=True, timeout=timeout_sec)
            if (time.monotonic() > deadline or result.returncode != 0
                    or not result.stdout.strip()):
                return None
            scene = text_format.Parse(result.stdout, Scene())
        except (OSError, subprocess.TimeoutExpired, text_format.ParseError):
            return None
        if not scene.ListFields():
            return None
        names = {model.name for model in scene.model}
        # Popen startup and protobuf parsing are not covered by run's wait timeout.
        return names if time.monotonic() <= deadline else None

    def forget(self, name):
        """Discard previous feedback before reserving an absent model name.

        :param name: Model name whose absence was confirmed by the spawn preflight.
        """
        with self._lock:
            self._samples.pop(name, None)
            # The existing authoritative scene absence preflight allows the new
            # incarnation to appear even if no intervening pose frame was read.
            self._awaiting_absence.discard(name)

    def close(self):
        """Stop the existing pose subscription at shutdown."""
        if self._node is not None:
            self._node.unsubscribe(self._topic)


class DynamicShip:
    def __init__(self, model_name, target_id, pose, half_distance, shape, speed, color,
                 mesh_profile, node, config_base_dir='', world_name='',
                 model_spec=None, is_virtual=False):
        self.model_name = model_name
        self.is_virtual = is_virtual
        self.target_id = target_id
        self.shape = shape
        self.speed = speed
        self.half_distance = half_distance
        self.color = color
        self.mesh_profile = mesh_profile
        self.node = node
        self.config_base_dir = config_base_dir
        self.world_name = world_name
        self.model_spec = model_spec
        self._fleet_turning = False

        x = pose.position.x
        y = pose.position.y

        q = pose.orientation
        spawn_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.spawn_yaw = spawn_yaw
        self.actual_yaw = spawn_yaw
        self.pose_tracker = PoseTracker()
        self.feedback_fresh = False

        total_dist = 2.0 * half_distance
        self.waypoint_a = (x, y)
        self.waypoint_b = (
            x + total_dist * math.cos(spawn_yaw),
            y + total_dist * math.sin(spawn_yaw)
        )

        self.current_x = x
        self.current_y = y
        self.last_world_velocity = (0.0, 0.0)
        self.direction = 1
        self._turning_remaining = 0.0
        self.bridge_process = None
        self._bridge_lock = threading.Lock()
        self._publisher_lock = threading.Lock()
        self._closed = False

        self.cmd_vel_pub = None
        if not self.is_virtual:
            self.cmd_vel_pub = node.create_publisher(
                Twist, f'/model/{model_name}/cmd_vel', 10)

    def start_bridge(self):
        """Start the actual bridge executable and own its child PID."""
        if self.is_virtual:
            raise RuntimeError('virtual ships do not use a Gazebo bridge')
        with self._bridge_lock, self._publisher_lock:
            if self._closed or self.bridge_process is not None:
                raise RuntimeError('Bridge already started or ship already retired')
            executable = os.path.join(
                get_package_prefix('ros_gz_bridge'), 'lib', 'ros_gz_bridge',
                'parameter_bridge')
            cmd = [
                executable,
                f'/model/{self.model_name}/cmd_vel'
                f'@geometry_msgs/msg/Twist]gz.msgs.Twist',
            ]
            self.bridge_process = subprocess.Popen(
                cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)

    def retire(self):
        """Reject future commands, synchronized with any in-flight publication."""
        with self._publisher_lock:
            self._closed = True

    def cleanup(self):
        """Retire resources, retaining failed handles for a later bounded retry."""
        with self._bridge_lock:
            try:
                with self._publisher_lock:
                    self._closed = True
                    if self.cmd_vel_pub is not None:
                        if not self.node.destroy_publisher(self.cmd_vel_pub):
                            raise RuntimeError('Publisher destruction was not confirmed')
                        self.cmd_vel_pub = None
            finally:
                process = self.bridge_process
                if process is not None:
                    # Reap even if a signal failed (including exit-before-signal).
                    # Never hold the publisher/registry locks during child waits.
                    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                        try:
                            process.send_signal(sig)
                        except OSError:
                            pass
                        try:
                            process.wait(timeout=2)
                        except (subprocess.TimeoutExpired, OSError):
                            if sig == signal.SIGKILL:
                                raise
                        else:
                            self.bridge_process = None
                            break

    def publish_cmd_vel(self, twist):
        """Publish only while the ship owns a live publisher.

        :param twist: Body-frame command to publish.
        :return: True if published, False if the ship has retired.
        """
        with self._publisher_lock:
            if self._closed or self.is_virtual or self.cmd_vel_pub is None:
                return False
            self.cmd_vel_pub.publish(twist)
            return True

    def reset_feedback(self):
        """Reset observation history while preserving physical motion and ownership."""
        self.pose_tracker.reset()
        self.feedback_fresh = False

    def sync_from_feedback_ns(self, sample, now_ns, timeout_sec):
        """Use exact-time measured feedback for control and tracked publication.

        :param sample: World X/Y/yaw and integer observation nanoseconds, or None.
        :param now_ns: Current simulation time in nanoseconds.
        :param timeout_sec: Maximum age and velocity-history gap in seconds.
        :return: Whether measured pose feedback is usable (velocity may be bootstrapping).
        """
        if (sample is None or not all(map(math.isfinite, sample[:3])) or
                not is_feedback_fresh_ns(sample[3], now_ns, timeout_sec)):
            self.reset_feedback()
            return False
        previous = self.pose_tracker.stamp_ns
        if previous is not None and sample[3] <= previous:
            return self.feedback_fresh
        self.pose_tracker.update_ns(sample[0], sample[1], sample[3], timeout_sec)
        self.current_x, self.current_y, self.actual_yaw = sample[:3]
        self.feedback_fresh = True
        return True

    def world_twist_to_body(self, vx_world, vy_world, yaw=None):
        if yaw is None:
            yaw = self.actual_yaw
        c = math.cos(yaw)
        s = math.sin(yaw)
        twist = Twist()
        twist.linear.x = c * vx_world + s * vy_world
        twist.linear.y = -s * vx_world + c * vy_world
        twist.angular.x = 1.0
        twist.angular.y = self.spawn_yaw
        return twist

    def compute_cmd_vel(self, dt, predict=True):
        if (not self.is_virtual and self.model_spec is not None and
                self.model_spec.backend == 'fleet_sdf'):
            return self._compute_fleet_cmd_vel()
        if self._turning_remaining > 0.0:
            self._turning_remaining -= dt
            self.last_world_velocity = (0.0, 0.0)
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.x = 1.0
            twist.angular.y = self.spawn_yaw
            return twist

        target = self.waypoint_b if self.direction > 0 else self.waypoint_a
        dx = target[0] - self.current_x
        dy = target[1] - self.current_y
        dist = math.hypot(dx, dy)

        if dist < 0.5:
            self.direction *= -1
            target = self.waypoint_b if self.direction > 0 else self.waypoint_a
            dx = target[0] - self.current_x
            dy = target[1] - self.current_y
            dist = math.hypot(dx, dy)
            if dist > 0.0:
                new_heading = math.atan2(dy, dx)
                heading_error = new_heading - self.actual_yaw
                heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
                self.spawn_yaw = new_heading
                turn_rate = 0.8
                self._turning_remaining = max(
                    1.0, abs(heading_error) / turn_rate)

        if dist > 0:
            vx = (dx / dist) * self.speed
            vy = (dy / dist) * self.speed
        else:
            vx = 0.0
            vy = 0.0

        self.last_world_velocity = (vx, vy)
        if predict:
            self.current_x += vx * dt
            self.current_y += vy * dt
        return self.world_twist_to_body(vx, vy)

    def _compute_fleet_cmd_vel(self):
        # Large ships must not use a fixed one-second/0.5 m turn assumption.
        if not self.feedback_fresh:
            return Twist()
        target = self.waypoint_b if self.direction > 0 else self.waypoint_a
        dx, dy = target[0]-self.current_x, target[1]-self.current_y
        distance = math.hypot(dx, dy)
        arrival = min(max(.5, self.model_spec.length*.02), 10., self.half_distance*.25)
        if not self._fleet_turning and distance <= arrival:
            self.direction *= -1
            target = self.waypoint_b if self.direction > 0 else self.waypoint_a
            dx, dy = target[0]-self.current_x, target[1]-self.current_y
            distance = math.hypot(dx, dy)
            self._fleet_turning = True
        self.spawn_yaw = math.atan2(dy, dx)
        error = math.atan2(math.sin(self.spawn_yaw-self.actual_yaw),
                           math.cos(self.spawn_yaw-self.actual_yaw))
        if self._fleet_turning and abs(error) < .10:
            self._fleet_turning = False
        command = Twist()
        command.angular.x = 1.0
        command.angular.y = self.spawn_yaw
        if not self._fleet_turning:
            # A dimension-independent, conservative test braking acceleration;
            # not a claim of calibrated full-scale vessel manoeuvrability.
            command.linear.x = min(self.speed, math.sqrt(.2*max(distance-arrival*.5, 0.)))
        return command

    def get_current_pose(self):
        pose = Pose()
        pose.position.x = self.current_x
        pose.position.y = self.current_y
        pose.position.z = 0.0
        yaw = self.actual_yaw if self.feedback_fresh else self.spawn_yaw
        pose.orientation.w = math.cos(yaw / 2.0)
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = math.sin(yaw / 2.0)
        return pose

    def get_current_twist(self):
        if self.is_virtual:
            twist = Twist()
            twist.linear.x, twist.linear.y = self.last_world_velocity
            return twist
        if self.feedback_fresh:
            vx, vy = self.pose_tracker.velocity
            twist = Twist()
            twist.linear.x = vx
            twist.linear.y = vy
            return twist
        target = self.waypoint_b if self.direction > 0 else self.waypoint_a
        dx = target[0] - self.current_x
        dy = target[1] - self.current_y
        dist = math.hypot(dx, dy)
        if dist > 0:
            vx = (dx / dist) * self.speed
            vy = (dy / dist) * self.speed
            twist = Twist()
            twist.linear.x = vx
            twist.linear.y = vy
            return twist
        return Twist()


class DynamicShipManager(Node):
    def __init__(self):
        super().__init__('dynamic_ship_manager')
        self._retained_spawn_sdf_paths = []

        self.declare_parameter('world_name', 'sydney_regatta')
        self.declare_parameter('default_mesh_profile', '')
        self.declare_parameter('config_base_dir', '')
        self.declare_parameter('backend', 'gazebo')

        self.world_name = self.get_parameter('world_name').get_parameter_value().string_value
        self.default_mesh_profile = self.get_parameter('default_mesh_profile').get_parameter_value().string_value
        self.config_base_dir = self.get_parameter('config_base_dir').get_parameter_value().string_value
        self.backend = self.get_parameter(
            'backend').get_parameter_value().string_value.strip().lower()
        if self.backend not in ('gazebo', 'virtual'):
            raise ValueError('backend must be gazebo or virtual')

        self.declare_parameter('model_catalog', os.path.join(
            get_package_share_directory('usv_sim_full'), 'description/models/target_fleet/catalog.json'))
        self.declare_parameter('fleet_spawn_check_map', True)
        self.declare_parameter('ownship_model', 'usv_1')
        self._catalog_error = ''
        self._spawn_map = None
        self._buoy_snapshot = None
        self._last_spawn_error = ''
        self._static_scene = None
        self._static_scene_error = ''
        self.declare_parameter(
            'spawn_world_sdf', '',
            ParameterDescriptor(read_only=True, description=(
                'SDF loaded by this Gazebo world; empty selects the installed world_name file. '
                'Static collision checks are independent of the navigation map.')))
        if self.backend == 'gazebo':
            package = get_package_share_directory('usv_sim_full')
            path = self.get_parameter('spawn_world_sdf').value
            if not path:
                path = next((os.path.join(package, 'worlds', self.world_name+suffix)
                             for suffix in ('.sdf', '.world')
                             if os.path.isfile(os.path.join(package, 'worlds', self.world_name+suffix))),
                            os.path.join(package, 'worlds', self.world_name+'.sdf'))
            try:
                roots = resource_paths(package, (
                    os.path.join(get_package_share_directory('vrx_gz'), 'models'),))
                self._static_scene = StaticSpawnScene(path, roots, expected_world=self.world_name)
                self.get_logger().info(
                    f'Static spawn collision index ready: {len(self._static_scene.obstacles)} '
                    f'collision objects from {path}')
            except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError, ET.ParseError) as error:
                self._static_scene_error = str(error)
                self.get_logger().error(
                    f'Physical target spawning blocked: cannot load static scene: {error}. '
                    'Set spawn_world_sdf to the SDF actually loaded by Gazebo.')
        try:
            self.catalog = ShipCatalog(self.get_parameter('model_catalog').value)
        except (OSError, ValueError, KeyError, TypeError, ET.ParseError) as error:
            self.catalog = None
            self._catalog_error = str(error)
            self.get_logger().warning(f'Fleet catalog unavailable; legacy targets remain available: {error}')

        if not self.config_base_dir:
            self.config_base_dir = os.path.dirname(os.path.abspath(__file__))

        self.declare_parameter('heading_deg', 0.0)
        self.declare_parameter('speed', 3.0)
        self.declare_parameter('shape', 'mesh_profile')
        self._selected_model_id = {
            'mesh_profile': 'legacy_10m', 'box': 'debug_box', 'cylinder': 'debug_cylinder',
        }.get(self.get_parameter('shape').value, 'legacy_10m')
        self.declare_parameter('half_distance', 100.0)
        self.declare_parameter('pose_feedback_timeout', 1.0)
        self.declare_parameter(
            'spawn_pose_topic', '/dynamic_ship/spawn_pose',
            ParameterDescriptor(
                read_only=True,
                description='RViz dynamic ship drag input; map XY and arrow yaw select TS placement'))
        spawn_pose_topic = self.get_parameter('spawn_pose_topic').get_parameter_value().string_value
        if not spawn_pose_topic.strip():
            raise ValueError('spawn_pose_topic must be nonempty')

        self.pose_feedback_timeout = (
            self.get_parameter('pose_feedback_timeout').get_parameter_value().double_value)
        if not math.isfinite(self.pose_feedback_timeout) or self.pose_feedback_timeout <= 0:
            raise ValueError('pose_feedback_timeout must be finite and positive')
        self.declare_parameter('publish_markers', True)
        self.declare_parameter('marker_topic', '/dynamic_ship/markers')
        self.declare_parameter(
            'virtual_spawn_topic', '/dynamic_ship/virtual_clicked_point')
        self.publish_markers = (
            self.get_parameter('publish_markers').get_parameter_value().bool_value)
        self.marker_topic = self.get_parameter('marker_topic').get_parameter_value().string_value
        self.virtual_spawn_topic = (
            self.get_parameter('virtual_spawn_topic').get_parameter_value().string_value)
        if not self.marker_topic.strip() or not self.virtual_spawn_topic.strip():
            raise ValueError('marker_topic and virtual_spawn_topic must be nonempty')
        self._published_marker_ids = set()
        self._clock_reset = threading.Event()
        self._clock_jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=lambda jump: self._clock_reset.set())
        self.gz_pose_cache = None
        if self.backend == 'gazebo':
            self.gz_pose_cache = GazeboPoseCache(
                self.world_name, self.get_logger(),
                lambda: self.get_clock().now().nanoseconds,
                pose_feedback_timeout=self.pose_feedback_timeout)

        self.ships = {}
        self._ships_lock = threading.Lock()
        self._retired_ships = set()
        # Failed/dispatched creates: name -> whether creation was ever observed.
        self._pending_spawns = {}
        self._missing_model_counts = {}
        self._registry_revision = 0
        self._last_published_stamp_ns = None
        self.dt = 0.1

        # TimeSource places /clock in the default group. Keep blocking lifecycle
        # work serialized elsewhere so it cannot freeze this node's ROS clock.
        self.lifecycle_group = MutuallyExclusiveCallbackGroup()
        self.spawn_srv = self.create_service(
            SpawnDynamicShip, '/dynamic_ship/spawn', self.on_spawn,
            callback_group=self.lifecycle_group)
        self.delete_srv = self.create_service(
            DeleteDynamicShip, '/dynamic_ship/delete', self.on_delete,
            callback_group=self.lifecycle_group)
        self.clear_srv = self.create_service(
            ClearDynamicShips, '/dynamic_ship/clear', self.on_clear,
            callback_group=self.lifecycle_group)

        self.tracked_pub = self.create_publisher(
            TrackedShipList, '/dynamic_ship/tracked_ships', 10)
        self.snapshot_pub = self.create_publisher(
            DynamicShipSnapshot, '/dynamic_ship/snapshot', 10)
        self.marker_pub = None
        if self.publish_markers:
            self.marker_pub = self.create_publisher(
                MarkerArray, self.marker_topic, 10)

        # With two executor threads, control and /clock can share the available
        # worker while the other waits in the lifecycle group.
        self.control_group = MutuallyExclusiveCallbackGroup()
        self.timer = self.create_timer(
            self.dt, self.control_loop, callback_group=self.control_group)
        self.scene_timer = None
        if self.backend == 'gazebo':
            self.scene_timer = self.create_timer(
                1.0, self.reconcile_gazebo_models, callback_group=self.lifecycle_group)

        self._ship_counter = 0

        self.spawn_point_sub = self.create_subscription(
            PointStamped, '/dynamic_ship/spawn_point', self.on_spawn_point, 10,
            callback_group=self.lifecycle_group)
        self.spawn_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, spawn_pose_topic, self.on_spawn_pose, 10,
            callback_group=self.lifecycle_group)
        self.virtual_click_sub = self.create_subscription(
            PointStamped, self.virtual_spawn_topic,
            lambda msg: self.on_spawn_point(msg, virtual=True), 10,
            callback_group=self.lifecycle_group)
        self.virtual_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/dynamic_ship/virtual_spawn_pose',
            lambda msg: self.on_spawn_pose(msg, virtual=True), 10,
            callback_group=self.lifecycle_group)
        self.get_logger().info(f'RViz TS pose input: {spawn_pose_topic} (map XY and drag heading)')
        self.get_logger().info(f'Virtual TS input: {self.virtual_spawn_topic}')

        self.config_srv = self.create_service(
            SetDynamicShipConfig, '/dynamic_ship/set_config',
            self.on_set_config, callback_group=self.lifecycle_group)
        self.models_srv = self.create_service(
            ListDynamicShipModels, '/dynamic_ship/models', self.on_list_models,
            callback_group=self.lifecycle_group)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self.control_group)
        self.buoy_sub = self.create_subscription(
            BuoyArray, '/dynamic_buoy/buoys', self._on_buoys, 10,
            callback_group=self.control_group)

        self.names_pub = self.create_publisher(
            String, '/dynamic_ship/names', 10)

    def _read_config(self):
        return (
            self.get_parameter('heading_deg').get_parameter_value().double_value,
            self.get_parameter('speed').get_parameter_value().double_value,
            self._selected_model_id,
            self.get_parameter('half_distance').get_parameter_value().double_value,
        )

    def _get_model(self, model_id):
        if self.catalog is not None:
            return self.catalog.get(model_id)
        for model in LEGACY_MODELS:
            if model.model_id == model_id:
                return model
        raise ValueError(f'Unknown/unavailable vessel model: {model_id}; {self._catalog_error}')

    @staticmethod
    def _validate_motion(heading, speed, half_distance):
        if (not all(math.isfinite(v) for v in (heading, speed, half_distance)) or
                not 0 <= speed <= 20 or not 0 < half_distance <= 10000):
            raise ValueError('Need finite heading, 0..20 m/s speed and 0..10000 m half_distance')

    def on_list_models(self, request, response):
        response.success = True
        response.message = self._catalog_error or 'Installed model catalog'
        response.default_model_id = 'legacy_10m'
        models = self.catalog.models.values() if self.catalog is not None else LEGACY_MODELS
        for model in models:
            info = DynamicShipModelInfo()
            for field in ('model_id', 'display_name', 'category', 'length', 'beam', 'height', 'draft', 'recommended_speed'):
                setattr(info, field, getattr(model, field))
            response.models.append(info)
        return response

    def on_set_config(self, request, response):
        try:
            model = self._get_model(request.model_id.strip() or 'legacy_10m')
            self._validate_motion(request.heading_deg, request.speed, request.half_distance)
            result = self.set_parameters_atomically([
                rclpy.parameter.Parameter('heading_deg', value=float(request.heading_deg)),
                rclpy.parameter.Parameter('speed', value=float(request.speed)),
                rclpy.parameter.Parameter('half_distance', value=float(request.half_distance)),
                rclpy.parameter.Parameter('shape', value=model.backend),
            ])
            if not result.successful:
                raise ValueError(result.reason)
            self._selected_model_id = model.model_id
            response.success, response.message = True, 'New-spawn configuration applied'
            response.model_id = model.model_id
        except (ValueError, TypeError) as error:
            response.success, response.message = False, str(error)
        return response

    def on_spawn(self, request, response):
        try:
            model_id = request.model_id.strip() or self._selected_model_id
            self._validate_motion(0., request.speed, request.half_distance)
            p, q = request.pose.position, request.pose.orientation
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
                raise ValueError('Non-finite spawn pose')
            norm = math.hypot(q.x, q.y, q.z, q.w)
            if not math.isfinite(norm) or norm < 1e-12:
                raise ValueError('Need a finite nonzero pose quaternion')
            yaw = yaw_from_quaternion(q.x/norm, q.y/norm, q.z/norm, q.w/norm)
            if request.name.strip():
                name = request.name.strip()
            else:
                self._ship_counter += 1
                name = f'dyn_target_{self._ship_counter}'
            if not self._spawn_ship_at(name, p.x, p.y, yaw, request.half_distance,
                                       model_id, request.speed, virtual=request.virtual_ship,
                                       mesh_profile=request.mesh_profile.strip() or None):
                raise ValueError(getattr(self, '_last_spawn_error', '') or
                                 'Spawn refused or unconfirmed; see manager log')
            response.success, response.model_name, response.message = True, name, 'Ship created'
        except (ValueError, RuntimeError) as error:
            response.success, response.message = False, str(error)
        return response

    def _on_map(self, message):
        if message.header.frame_id == 'map':
            self._spawn_map = message

    def _on_buoys(self, message):
        if message.header.frame_id == 'map':
            self._buoy_snapshot = message

    @staticmethod
    def _placement_rectangle(model, x, y, yaw, bounds=None):
        if bounds is None:
            return x, y, yaw, model.length, model.beam
        low, high = bounds
        cx, cy = (low[0]+high[0])/2, (low[1]+high[1])/2
        c, s = math.cos(yaw), math.sin(yaw)
        return x+c*cx-s*cy, y+s*cx+c*cy, yaw, high[0]-low[0], high[1]-low[1]

    def _validate_fleet_placement(self, model, x, y, yaw, *, bounds=None, spawn_z=None):
        """Common preflight for every physical backend, including legacy/debug."""
        if self._static_scene is None:
            raise ValueError(f'Static spawn scene unavailable: {self._static_scene_error}')
        candidate = self._placement_rectangle(model, x, y, yaw, bounds)
        if self.get_parameter('fleet_spawn_check_map').value:
            message = self._spawn_map
            if message is None:
                raise ValueError('Map unavailable: cannot verify the full vessel footprint')
            check_water_footprint(message.info, message.data, *candidate)
        if bounds is None:
            bounds = ((-model.length/2, -model.beam/2, -model.draft),
                      (model.length/2, model.beam/2, model.height))
        self._static_scene.check(x, y, yaw, model.spawn_z if spawn_z is None else spawn_z, bounds)
        now = self.get_clock().now().nanoseconds
        with self._ships_lock:
            others = [ship for ship in self.ships.values() if not ship.is_virtual]
            if self._pending_spawns or self._clock_reset.is_set():
                raise ValueError('Await confirmed scene membership and fresh simulator feedback before spawning')
            samples, _ = self.gz_pose_cache.snapshot()
        for other in others:
            spec = other.model_spec or LEGACY_MODELS[0]
            sample = samples.get(other.model_name)
            if (sample is None or not all(map(math.isfinite, sample[:3])) or
                    not is_feedback_fresh_ns(sample[3], now, self.pose_feedback_timeout)):
                raise ValueError(f'Need fresh placement feedback for {other.model_name}')
            other_rectangle = self._placement_rectangle(
                spec, *sample[:3], getattr(other, 'placement_bounds', None))
            if rectangles_overlap(candidate, other_rectangle, margin=2.):
                raise ValueError(f'Vessel footprint overlaps dynamic target {other.model_name}')
        ownship = self.get_parameter('ownship_model').value
        if ownship:
            sample = samples.get(ownship)
            if (sample is None or not all(map(math.isfinite, sample[:3])) or
                    not is_feedback_fresh_ns(sample[3], now, self.pose_feedback_timeout)):
                raise ValueError('Ownship feedback unavailable: cannot check placement clearance')
            if rectangles_overlap(candidate, (*sample[:3], 10., 5.), margin=2.):
                raise ValueError('Vessel footprint overlaps ownship')
        buoys = self._buoy_snapshot
        if buoys is None:
            if self.count_publishers('/dynamic_buoy/buoys'):
                raise ValueError('Await the active buoy manager snapshot before checking placement')
        else:
            stamp = buoys.header.stamp
            if not is_feedback_fresh_ns(stamp.sec*1_000_000_000+stamp.nanosec, now,
                                        self.pose_feedback_timeout):
                raise ValueError('Buoy placement snapshot is stale; cannot verify clearance')
            for buoy in buoys.buoys:
                bx, by, radius = buoy.pose.position.x, buoy.pose.position.y, buoy.radius_m
                if not all(map(math.isfinite, (bx, by, radius))) or radius <= 0:
                    raise ValueError('Invalid buoy placement envelope')
                # Circumscribed square is conservative even at rotated hull edges.
                if rectangles_overlap(candidate, (bx, by, 0., radius*2, radius*2), margin=2.):
                    raise ValueError(f'Vessel footprint overlaps dynamic buoy {buoy.name}')

    def on_spawn_point(self, msg, virtual=False):
        """Validate dedicated single-click requests before using default config."""
        if msg.header.frame_id != 'map' or not all(map(
                math.isfinite, (msg.point.x, msg.point.y, msg.point.z))):
            self.get_logger().warn('Rejected TS point: require finite coordinates in map')
            return
        heading_deg, speed, model_id, half_dist = self._read_config()
        heading = math.pi / 2.0 - math.radians(heading_deg)

        self._ship_counter += 1
        name = f'dyn_target_{self._ship_counter}'

        self._spawn_ship_at(name, msg.point.x, msg.point.y, heading,
                            half_dist, model_id, speed, virtual=virtual)

    def on_spawn_pose(self, msg, virtual=False):
        """Create a target at the RViz drag pose through the existing lifecycle.

        :param msg: PoseWithCovarianceStamped in map. XY and quaternion yaw are
            used; covariance, Z and request time do not become target measurements.
        """
        pose = msg.pose.pose
        q = pose.orientation
        values = (pose.position.x, pose.position.y, pose.position.z, q.x, q.y, q.z, q.w)
        if msg.header.frame_id != 'map' or not all(map(math.isfinite, values)):
            self.get_logger().warn('Rejected TS pose: require finite coordinates in map')
            return
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norm) or norm < 1e-12:
            self.get_logger().warn('Rejected TS pose: quaternion must be finite and nonzero')
            return
        heading = yaw_from_quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm)
        _, speed, model_id, half_dist = self._read_config()
        self._ship_counter += 1
        name = f'dyn_target_{self._ship_counter}'
        self._spawn_ship_at(name, pose.position.x, pose.position.y, heading,
                            half_dist, model_id, speed, virtual=virtual)

    def _spawn_ship_at(self, name, x, y, yaw, half_dist, model_id, speed,
                       *, virtual=False, mesh_profile=None):
        virtual = virtual or self.backend == 'virtual'
        self._last_spawn_error = ''
        sdf_str, placement_bounds = None, None
        try:
            if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_.-]{0,95}', name):
                raise ValueError('Invalid instance name')
            self._validate_motion(yaw, speed, half_dist)
            if not all(math.isfinite(v) for v in (x, y)):
                raise ValueError('Non-finite spawn coordinates')
            model = self._get_model(model_id)
            if not virtual:
                if mesh_profile and model.backend != 'mesh_profile':
                    raise ValueError('mesh_profile override requires a mesh-profile model')
                if self._static_scene is None:
                    raise ValueError(f'Static spawn scene unavailable: {self._static_scene_error}')
                profile = mesh_profile or self.default_mesh_profile
                # Prepare the exact SDF before creating publishers, bridges or entities.
                # Include visual overhangs, cabins, link offsets and profile overrides.
                sdf_str = self._generate_sdf(SimpleNamespace(
                    model_spec=model, model_name=name, shape=model.backend,
                    mesh_profile=profile, color=(1.0, 0.2, 0.2)))
                placement_bounds = self._static_scene.vessel_bounds(sdf_str, self.config_base_dir)
                self._validate_fleet_placement(
                    model, x, y, yaw, bounds=placement_bounds,
                    spawn_z=self._spawn_height(model, profile))
        except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError,
                ET.ParseError, yaml.YAMLError) as error:
            self._last_spawn_error = str(error)
            self.get_logger().error(f'Spawn rejected: {error}')
            return False
        with self._ships_lock:
            if name in self.ships or any(
                    ship.model_name == name for ship in self._retired_ships):
                self._last_spawn_error = f"Ship '{name}' already exists or has cleanup pending"
                self.get_logger().error(self._last_spawn_error)
                return False
        target_id = str(uuid.uuid5(uuid.NAMESPACE_DNS, name))
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = 0.0
        pose.orientation.w = math.cos(yaw / 2.0)
        pose.orientation.z = math.sin(yaw / 2.0)

        ship = DynamicShip(
            model_name=name, target_id=target_id, pose=pose,
            half_distance=half_dist, shape=model.backend, speed=speed,
            color=(1.0, 0.2, 0.2),
            mesh_profile=mesh_profile or self.default_mesh_profile,
            node=self, config_base_dir=self.config_base_dir,
            world_name=self.world_name, model_spec=model, is_virtual=virtual,
        )
        ship.placement_bounds = placement_bounds

        if virtual:
            with self._ships_lock:
                self._pending_spawns.pop(name, None)
                self.ships[name] = ship
                self._membership_changed(virtual=True)
            self.get_logger().info(
                f'clicked at ({x:.2f},{y:.2f}) heading={math.degrees(yaw):.0f}deg '
                f'-> spawned virtual {name} speed={speed}m/s')
            return True

        try:
            # A synchronous bridge failure must not create a Gazebo entity.
            ship.start_bridge()
            self._spawn_gazebo(ship, sdf_str)
        except Exception as e:
            self._last_spawn_error = str(e)
            self._cleanup_ship(ship)
            self.get_logger().error(f'spawn failed: {e}')
            return False

        with self._ships_lock:
            self._pending_spawns.pop(name, None)
            self._membership_changed()
        self.get_logger().info(
            f'clicked at ({x:.2f},{y:.2f}) heading={math.degrees(yaw):.0f}deg '
            f'-> spawned {name} speed={speed}m/s')
        return True

    def on_delete(self, request, response):
        name = request.model_name.strip()
        with self._ships_lock:
            ship = self.ships.get(name)
        if ship is None:
            response.success = False
            response.message = f"Ship '{name}' not found"
            return response
        try:
            if not ship.is_virtual:
                self._remove_gazebo(name)
            self._forget_ship(name)
            response.success = True
            response.message = f"Ship '{name}' deleted"
            self.get_logger().info(f"Deleted dynamic ship '{name}'")
        except Exception as e:
            response.success = False
            response.message = f"Delete failed: {e}"
        return response

    def on_clear(self, request, response):
        with self._ships_lock:
            ships = list(self.ships.items())
        removed = 0
        for name, ship in ships:
            try:
                if not ship.is_virtual:
                    self._remove_gazebo(name)
                self._forget_ship(name)
                removed += 1
            except Exception as e:
                self.get_logger().warn(f"Failed to remove '{name}' during clear: {e}")
        self.get_logger().info(f"Cleared {removed} of {len(ships)} dynamic ships")
        response.success = removed == len(ships)
        response.message = f"Cleared {removed} of {len(ships)} ships"
        return response

    def _generate_sdf(self, ship):
        if ship.model_spec is not None and ship.model_spec.backend == 'fleet_sdf':
            return self.catalog.sdf(ship.model_spec.model_id, ship.model_name)
        if ship.shape == 'mesh_profile':
            return self._generate_mesh_profile_sdf(ship)
        elif ship.shape == 'box':
            return self._generate_box_sdf(ship)
        elif ship.shape == 'cylinder':
            return self._generate_cylinder_sdf(ship)
        raise ValueError(f'Unknown target geometry: {ship.shape}')

    @staticmethod
    def _environment_plugins(ship):
        return f"""
                <plugin filename="libSurface.so" name="vrx::Surface">
                    <link_name>base_link</link_name>
                    <hull_length>10.0</hull_length>
                    <hull_radius>0.55</hull_radius>
                    <fluid_level>0.0</fluid_level>
                    <points>
                        <point>2.5 1.2 0</point>
                        <point>-2.5 1.2 0</point>
                        <point>2.5 -1.2 0</point>
                        <point>-2.5 -1.2 0</point>
                    </points>
                    <wavefield>
                        <topic>/vrx/wavefield/parameters</topic>
                        <wave>
                            <model>PMS</model>
                            <period>5.0</period>
                            <direction>0.0</direction>
                            <gain>0.3</gain>
                            <steepness>0.0</steepness>
                        </wave>
                    </wavefield>
                </plugin>
                <plugin filename="gz-sim-hydrodynamics-system"
                        name="gz::sim::systems::Hydrodynamics">
                    <link_name>base_link</link_name>
                    <xU>-100</xU>
                    <xUabsU>-150</xUabsU>
                    <yV>-1200</yV>
                    <yVabsV>-1800</yVabsV>
                    <zW>-1800</zW>
                    <kP>-2500</kP>
                    <mQ>-3500</mQ>
                    <nR>-3000</nR>
                    <nRabsR>-4500</nRabsR>
                    <disable_added_mass>true</disable_added_mass>
                    <disable_coriolis>true</disable_coriolis>
                    <default_current>0 0 0</default_current>
                </plugin>
                <plugin filename="libUSVWind.so" name="vrx::USVWind">
                    <wind_obj>
                        <name>{ship.model_name}</name>
                        <link_name>base_link</link_name>
                        <coeff_vector>4.0 8.0 6.0</coeff_vector>
                    </wind_obj>
                    <wind_direction>0</wind_direction>
                    <wind_mean_velocity>0.0</wind_mean_velocity>
                    <var_wind_gain_constants>0</var_wind_gain_constants>
                    <var_wind_time_constants>2</var_wind_time_constants>
                    <update_rate>10</update_rate>
                    <topic_wind_velocity_cmd>/vrx/wind/velocity_cmd</topic_wind_velocity_cmd>
                    <topic_wind_speed>/model/{ship.model_name}/debug/wind/speed</topic_wind_speed>
                    <topic_wind_direction>/model/{ship.model_name}/debug/wind/direction</topic_wind_direction>
                </plugin>
                <plugin filename="libTargetShipController.so" name="vrx::TargetShipController">
                    <link_name>base_link</link_name>
                    <topic>/model/{ship.model_name}/cmd_vel</topic>
                    <kp_linear>5000</kp_linear>
                    <kp_heading>60000</kp_heading>
                    <kd_yaw>25000</kd_yaw>
                    <max_force>15000</max_force>
                    <max_torque>120000</max_torque>
                </plugin>"""

    def _generate_mesh_profile_sdf(self, ship):
        profile_path = _resolve_profile_path(ship.mesh_profile, self.config_base_dir)
        if not profile_path or not os.path.isfile(profile_path):
            raise FileNotFoundError(f"mesh_profile not found: {ship.mesh_profile}")

        with open(profile_path, 'r') as f:
            data = yaml.safe_load(f) or {}

        mesh = data.get('mesh') or {}
        mesh_uri = str(mesh.get('uri', '')).strip()
        mesh_scale = _as_vec(mesh.get('scale'), 3, 1.0)
        mesh_rgba = _as_vec(mesh.get('material_rgba'), 4, 1.0)
        mesh_pose = mesh.get('pose_offset') or {}
        mesh_xyz = _as_vec(mesh_pose.get('xyz'), 3, 0.0)
        mesh_rpy = _as_vec(mesh_pose.get('rpy'), 3, 0.0)

        collision_group = data.get('collision_group') or {}
        group_pose = collision_group.get('pose_offset') or {}
        group_xyz = _as_vec(group_pose.get('xyz'), 3, 0.0)
        group_rpy = _as_vec(group_pose.get('rpy'), 3, 0.0)

        collision_xml = []
        for idx, box in enumerate(data.get('boxes') or []):
            box_name = str(box.get('name') or f'collision_{idx}').strip() or f'collision_{idx}'
            size = _as_vec(box.get('size_lwh_m'), 3, 0.0)
            pose_xyz = _as_vec(box.get('pose_xyz_m'), 3, 0.0)
            pose_rpy = _as_vec(box.get('pose_rpy'), 3, 0.0)
            world_xyz = [
                group_xyz[0] + pose_xyz[0],
                group_xyz[1] + pose_xyz[1],
                group_xyz[2] + pose_xyz[2],
            ]
            world_rpy = [
                group_rpy[0] + pose_rpy[0],
                group_rpy[1] + pose_rpy[1],
                group_rpy[2] + pose_rpy[2],
            ]
            collision_xml.append(
                f"""
                    <collision name="{box_name}">
                        <pose>{_fmt_pose_xyzrpy(world_xyz, world_rpy)}</pose>
                        <geometry>
                            <box><size>{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}</size></box>
                        </geometry>
                    </collision>"""
            )

        spawn_z = float(data.get('spawn_z', 0.0))
        environment_plugins = self._environment_plugins(ship)

        r, g, b = ship.color
        a = 1.0

        sdf = f"""<?xml version="1.0" ?>
        <sdf version="1.6">
            <model name="{ship.model_name}">
                <static>false</static>
                <link name="base_link">
                    <gravity>true</gravity>
                    <visual name="visual">
                        <pose>{_fmt_pose_xyzrpy(mesh_xyz, mesh_rpy)}</pose>
                        <geometry>
                            <mesh>
                                <uri>{mesh_uri}</uri>
                                <scale>{mesh_scale[0]:.6f} {mesh_scale[1]:.6f} {mesh_scale[2]:.6f}</scale>
                            </mesh>
                        </geometry>
                        <material>
                            <ambient>{r:.6f} {g:.6f} {b:.6f} {a:.6f}</ambient>
                            <diffuse>{r:.6f} {g:.6f} {b:.6f} {a:.6f}</diffuse>
                            <specular>0.15 0.15 0.10 1.0</specular>
                        </material>
                    </visual>
                    {''.join(collision_xml)}
                    <inertial>
                        <mass>3500.0</mass>
                        <inertia>
                            <ixx>5000.0</ixx>
                            <iyy>30000.0</iyy>
                            <izz>30000.0</izz>
                        </inertia>
                    </inertial>
                </link>
                {environment_plugins}
            </model>
        </sdf>
        """
        return sdf

    def _generate_box_sdf(self, ship):
        name = ship.model_name
        r, g, b = ship.color
        geom = "<box><size>3.6 10.0 2.0</size></box>"
        environment_plugins = self._environment_plugins(ship)
        sdf = f"""<?xml version="1.0" ?>
        <sdf version="1.6">
            <model name="{name}">
                <static>false</static>
                <link name="base_link">
                    <gravity>true</gravity>
                    <visual name="visual">
                        <geometry>{geom}</geometry>
                        <material>
                            <ambient>{r:.6f} {g:.6f} {b:.6f} 1.0</ambient>
                            <diffuse>{r:.6f} {g:.6f} {b:.6f} 1.0</diffuse>
                            <emissive>{r:.6f} {g:.6f} {b:.6f} 1.0</emissive>
                        </material>
                    </visual>
                    <collision name="collision">
                        <geometry>{geom}</geometry>
                    </collision>
                    <inertial>
                        <mass>3500.0</mass>
                        <inertia>
                            <ixx>5000.0</ixx>
                            <iyy>30000.0</iyy>
                            <izz>30000.0</izz>
                        </inertia>
                    </inertial>
                </link>
                {environment_plugins}
            </model>
        </sdf>
        """
        return sdf

    def _generate_cylinder_sdf(self, ship):
        name = ship.model_name
        r, g, b = ship.color
        geom = "<cylinder><radius>4.0</radius><length>5.0</length></cylinder>"
        environment_plugins = self._environment_plugins(ship)
        sdf = f"""<?xml version="1.0" ?>
        <sdf version="1.6">
            <model name="{name}">
                <static>false</static>
                <link name="base_link">
                    <gravity>true</gravity>
                    <visual name="visual">
                        <geometry>{geom}</geometry>
                        <material>
                            <ambient>{r:.6f} {g:.6f} {b:.6f} 1.0</ambient>
                            <diffuse>{r:.6f} {g:.6f} {b:.6f} 1.0</diffuse>
                            <emissive>{r:.6f} {g:.6f} {b:.6f} 1.0</emissive>
                        </material>
                    </visual>
                    <collision name="collision">
                        <geometry>{geom}</geometry>
                    </collision>
                    <inertial>
                        <mass>3500.0</mass>
                        <inertia>
                            <ixx>5000.0</ixx>
                            <iyy>30000.0</iyy>
                            <izz>30000.0</izz>
                        </inertia>
                    </inertial>
                </link>
                {environment_plugins}
            </model>
        </sdf>
        """
        return sdf

    def _spawn_height(self, model, mesh_profile, shape=None):
        """Keep placement geometry at the exact height passed to Gazebo create."""
        backend = model.backend if model is not None else shape
        if backend == 'fleet_sdf':
            return model.spawn_z
        z = .5
        if backend == 'mesh_profile':
            profile_path = _resolve_profile_path(mesh_profile, self.config_base_dir)
            if profile_path and os.path.isfile(profile_path):
                with open(profile_path, 'r') as stream:
                    data = yaml.safe_load(stream) or {}
                profile_z = float(data.get('spawn_z', 0.0))
                if profile_z != 0.0:
                    z = profile_z
        if not math.isfinite(z):
            raise ValueError('Non-finite vessel spawn height')
        return z

    def _spawn_gazebo(self, ship, sdf_str):
        """Dispatch only for an absent name and verify creation in the scene.

        :param ship: Ship whose exact model name must be created.
        :param sdf_str: Prepared model SDF.
        :raises RuntimeError: Preflight or creation cannot be confirmed.
        """
        z = self._spawn_height(ship.model_spec, ship.mesh_profile, ship.shape)

        tmp_sdf_path = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as tmpf:
                tmpf.write(sdf_str)
                tmp_sdf_path = tmpf.name

            cmd = [
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-world', self.world_name,
                '-file', tmp_sdf_path,
                '-name', ship.model_name,
                '-x', str(ship.current_x),
                '-y', str(ship.current_y),
                '-z', str(z),
                '-Y', str(ship.spawn_yaw),
            ]
            present = self._gazebo_model_names()
            if present is None or ship.model_name in present:
                raise RuntimeError(
                    f"Cannot confirm '{ship.model_name}' is absent; create not dispatched")
            # Only dispatched attempts acquire an entity reservation. A late
            # create can outlive its CLI, so absence alone cannot release it.
            with self._ships_lock:
                self.ships[ship.model_name] = ship
                self._pending_spawns[ship.model_name] = False
                self.gz_pose_cache.forget(ship.model_name)
                self._membership_changed()
            try:
                result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
                command_ok = result.returncode == 0
                detail = f"code={result.returncode}: {(result.stderr or result.stdout or '').strip()}"
            except (subprocess.TimeoutExpired, OSError) as error:
                command_ok = False
                detail = str(error)
            created = self._wait_for_gazebo_model(ship.model_name, True)
            if created:
                with self._ships_lock:
                    self._pending_spawns[ship.model_name] = True
            # ros_gz_sim create can exit zero on timeout/rejection. Its exit
            # status or output alone is never proof that the model exists.
            if command_ok and created:
                self.get_logger().info(
                    f"Gazebo scene confirms creation of '{ship.model_name}'")
            else:
                self.get_logger().error(
                    f"Gazebo spawn failed for '{ship.model_name}': {detail}")
                raise RuntimeError(
                    f"Gazebo creation unconfirmed or command failed; name quarantined: {detail}")
        except Exception:
            raise
        finally:
            if tmp_sdf_path and os.path.exists(tmp_sdf_path):
                self._retained_spawn_sdf_paths.append(tmp_sdf_path)

    def _gazebo_model_names(self, timeout_ms=1000):
        """Read authoritative inventory without adding a pose pipeline.

        :param timeout_ms: Total scene query budget in milliseconds.
        :return: Model names, or None when inventory cannot be read.
        """
        if self.gz_pose_cache is None:
            return None
        try:
            return self.gz_pose_cache.model_names(self.world_name, timeout_ms=timeout_ms)
        except Exception as error:
            self.get_logger().warn(
                f'Cannot read Gazebo model inventory: {error}',
                throttle_duration_sec=5.0)
            return None

    def _wait_for_gazebo_model(self, model_name, expected_present):
        """Poll scene state for up to two wall-clock seconds without holding locks.

        :param model_name: Exact model name whose state must be confirmed.
        :param expected_present: True for creation, False for removal.
        :return: True only if a successful inventory confirms the requested state.
        """
        deadline = time.monotonic() + 2.0
        while True:
            timeout_ms = min(1000, int((deadline - time.monotonic()) * 1000))
            if timeout_ms <= 0:
                return False
            names = self._gazebo_model_names(timeout_ms=timeout_ms)
            remaining = deadline - time.monotonic()
            if remaining < 0.0:
                return False
            if names is not None and (model_name in names) == expected_present:
                return True
            if remaining > 0.0:
                time.sleep(min(0.05, remaining))

    def _cleanup_ship(self, ship):
        """Keep failed resource cleanup owned and isolate failures per ship.

        :param ship: Ship whose publisher and child must be released.
        """
        with self._ships_lock:
            self._retired_ships.add(ship)
        try:
            ship.cleanup()
        except Exception as error:
            self.get_logger().warn(f"Cleanup pending for '{ship.model_name}': {error}")
        else:
            with self._ships_lock:
                self._retired_ships.discard(ship)

    def _forget_ship(self, name):
        """Retire a registration only after Gazebo removal is confirmed.

        :param name: Removed model name.
        """
        with self._ships_lock:
            ship = self.ships.get(name)
            if ship is None:
                return
            ship.retire()
            del self.ships[name]
            self._retired_ships.add(ship)
            self._pending_spawns.pop(name, None)
            self._missing_model_counts.pop(name, None)
            if ship.is_virtual:
                self._membership_changed(virtual=True)
            else:
                self._membership_changed(removed_name=name)
        self._cleanup_ship(ship)

    def _membership_changed(self, removed_name=None, *, virtual=False):
        """Invalidate publication after a change; caller holds the registry lock.

        :param removed_name: Confirmed deletion requiring a root-absence witness.
        :param virtual: A registry-only change that does not alter the Gazebo scene.
        """
        self._registry_revision += 1
        if not virtual and self.gz_pose_cache is not None:
            self.gz_pose_cache.invalidate_frame(removed_name=removed_name)

    def reconcile_gazebo_models(self):
        """Retry cleanup even with zero active ships and reconcile scene deletions.

        Two successful missing inventory reads confirm deletion only after a
        model was observed. Unresolved creates remain quarantined despite absence.
        Missing pose samples or failed inventory reads never imply removal.
        """
        with self._ships_lock:
            retired = list(self._retired_ships)
        for ship in retired:
            self._cleanup_ship(ship)
        if self.backend != 'gazebo' or self.gz_pose_cache is None:
            return
        with self._ships_lock:
            names = [name for name, ship in self.ships.items() if not ship.is_virtual]
            pending = dict(self._pending_spawns)
        if not names:
            return
        present = self._gazebo_model_names()
        for name in names:
            if name in pending:
                if present is not None and name in present:
                    with self._ships_lock:
                        self._pending_spawns[name] = True
                    self._missing_model_counts.pop(name, None)
                    try:
                        self._remove_gazebo(name)
                    except Exception as error:
                        self.get_logger().warn(f"Spawn rollback pending for '{name}': {error}")
                    else:
                        self._forget_ship(name)
                    continue
                if not pending[name]:
                    # Repeated absence cannot exclude a still-queued create.
                    continue
            if present is None:
                continue
            if name in present:
                self._missing_model_counts.pop(name, None)
                continue
            missing = self._missing_model_counts.get(name, 0) + 1
            self._missing_model_counts[name] = missing
            if missing >= 2:
                self._forget_ship(name)
                self.get_logger().info(f"Removed absent Gazebo model registration '{name}'")

    def cleanup_ships(self):
        """After executor shutdown, clean all resources and retry failed handles.

        Entity registrations remain owned because shutdown does not remove models.
        Each child gets bounded attempts even when another child's cleanup fails.
        """
        with self._ships_lock:
            ships = set(self.ships.values()) | self._retired_ships
        for ship in ships:
            self._cleanup_ship(ship)
        with self._ships_lock:
            retired = list(self._retired_ships)
        for ship in retired:
            self._cleanup_ship(ship)

    def _remove_gazebo(self, model_name):
        if self.backend != 'gazebo':
            raise RuntimeError('Gazebo removal requested in virtual backend')
        with self._ships_lock:
            unresolved_create = self._pending_spawns.get(model_name) is False
        if unresolved_create:
            present = self._gazebo_model_names()
            if present is None or model_name not in present:
                raise RuntimeError(
                    f"Create for '{model_name}' is unresolved; name remains quarantined")
            with self._ships_lock:
                self._pending_spawns[model_name] = True
        cmd = [
            'gz', 'service', '-s', f'/world/{self.world_name}/remove',
            '--reqtype', 'gz.msgs.Entity',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', f'name: {json.dumps(model_name)} type: MODEL'
        ]
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            detail = f'{result.stdout} {result.stderr}'
        except (subprocess.TimeoutExpired, OSError) as error:
            detail = str(error)
        # Boolean true only acknowledges a queued remove. A timeout can also
        # follow actual removal; only a successful scene read proves absence.
        if self._wait_for_gazebo_model(model_name, False):
            return
        raise RuntimeError(f"Gazebo did not confirm removal of '{model_name}': {detail}")

    def _make_tracked_ship(self, ship):
        """Build one tracked-ship entry from the ship's current kinematic state.

        :param ship: Registered target ship.
        :return: Populated tracked-ship message.
        """
        ts = TrackedShip()
        ts.target_id.uuid = list(bytes.fromhex(ship.target_id.replace('-', '')))
        ts.pose = ship.get_current_pose()
        ts.twist = ship.get_current_twist()
        ts.radius = ship.model_spec.radius if ship.model_spec is not None else 5.0
        return ts

    def _append_observation(self, msg, snapshot, ship):
        target = self._make_tracked_ship(ship)
        spec = ship.model_spec or LEGACY_MODELS[0]
        msg.ships.append(target)
        snapshot.ships.append(DynamicShipObservation(
            target_id=target.target_id, model_name=ship.model_name, model_id=spec.model_id,
            pose=target.pose, twist=target.twist, size_l=spec.length, size_w=spec.beam,
            size_h=spec.height, radius=target.radius, ais_mmsi=target.ais_mmsi))

    @staticmethod
    def _marker_id(ship):
        return int(ship.target_id.replace('-', '')[:8], 16) % 2_000_000_000

    def _build_markers(self, virtual_ships, stamp_ns):
        """Build markers for virtual ships and delete stale ones.

        :param virtual_ships: Virtual ships present in the current snapshot.
        :param stamp_ns: Snapshot stamp in nanoseconds.
        :return: Marker array; caller checks whether publication is enabled.
        """
        stamp_sec, stamp_nsec = divmod(stamp_ns, 1_000_000_000)
        array = MarkerArray()
        active_ids = set()
        for ship in virtual_ships:
            marker_id = self._marker_id(ship)
            active_ids.add(marker_id)
            arrow = Marker()
            arrow.header.frame_id = 'map'
            arrow.header.stamp.sec = stamp_sec
            arrow.header.stamp.nanosec = stamp_nsec
            arrow.ns = 'virtual_dynamic_ship'
            arrow.id = marker_id
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = ship.get_current_pose()
            arrow.scale.x = 12.0
            arrow.scale.y = 2.0
            arrow.scale.z = 2.0
            arrow.color.r = 1.0
            arrow.color.g = 0.2
            arrow.color.b = 0.2
            arrow.color.a = 0.9
            array.markers.append(arrow)

            label = Marker()
            label.header = arrow.header
            label.ns = 'virtual_dynamic_ship_label'
            label.id = marker_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose = ship.get_current_pose()
            label.pose.position.z = 3.0
            label.scale.z = 2.5
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = ship.model_name
            array.markers.append(label)
        for stale_id in self._published_marker_ids - active_ids:
            for namespace in ('virtual_dynamic_ship', 'virtual_dynamic_ship_label'):
                stale = Marker()
                stale.ns = namespace
                stale.id = stale_id
                stale.action = Marker.DELETE
                array.markers.append(stale)
        self._published_marker_ids = active_ids
        return array

    def _publish_allowed(self, revision, frame_identity_ok, awaiting_absence,
                         stamp_ns, final_now_ns):
        """Validate the snapshot immediately before publication.

        :param revision: Registry revision sampled with the snapshot.
        :param frame_identity_ok: Whether the selected Gazebo frame is still current.
        :param awaiting_absence: Deletion witnesses that must be discharged.
        :param stamp_ns: Candidate snapshot stamp in nanoseconds.
        :param final_now_ns: Clock value read at the commit point.
        :return: True when the snapshot may be published.
        """
        if revision != self._registry_revision or self._pending_spawns:
            return False
        if not frame_identity_ok or awaiting_absence:
            return False
        if not is_feedback_fresh_ns(
                stamp_ns, final_now_ns, self.pose_feedback_timeout):
            return False
        if (self._last_published_stamp_ns is not None and
                stamp_ns <= self._last_published_stamp_ns):
            return False
        return not self._clock_reset.is_set()

    def control_loop(self):
        if self._clock_reset.is_set():
            # The clock callback only sets an Event: no cache/registry locks in
            # that callback, and only this control thread mutates tracker history.
            self._clock_reset.clear()
            with self._ships_lock:
                if self.gz_pose_cache is not None:
                    self.gz_pose_cache.reset()
                for ship in self.ships.values():
                    ship.reset_feedback()
                self._last_published_stamp_ns = None
        stale_ships = []
        names = []
        with self._ships_lock:
            revision = self._registry_revision
            pending = bool(self._pending_spawns)
            ships = [ship for name, ship in self.ships.items()
                     if name not in self._pending_spawns]
            gz_ships = [ship for ship in ships if not ship.is_virtual]
            virtual_ships = [ship for ship in ships if ship.is_virtual]
            if self.gz_pose_cache is not None:
                gz_samples, frame = self.gz_pose_cache.snapshot()
            else:
                gz_samples, frame = {}, None
        now = self.get_clock().now()
        msg = TrackedShipList()
        msg.header.frame_id = 'map'
        snapshot = DynamicShipSnapshot()

        has_gz = bool(gz_ships)
        complete = not pending
        if has_gz:
            complete = complete and frame is not None and is_feedback_fresh_ns(
                frame[0], now.nanoseconds, self.pose_feedback_timeout)

        for ship in gz_ships:
            sample = gz_samples.get(ship.model_name)
            fresh = ship.sync_from_feedback_ns(
                sample, now.nanoseconds, self.pose_feedback_timeout)
            if not fresh:
                stale_ships.append(ship.model_name)

            twist = ship.compute_cmd_vel(self.dt, predict=not fresh)
            if ship.publish_cmd_vel(twist):
                names.append(ship.model_name)

            if (not complete or not fresh or not ship.pose_tracker.ready or
                    frame is None or frame[1].get(ship.model_name) is None or
                    ship.pose_tracker.stamp_ns != frame[0] or
                    not all(map(math.isfinite, ship.pose_tracker.velocity))):
                complete = False
                continue

            self._append_observation(msg, snapshot, ship)

        for ship in virtual_ships:
            ship.compute_cmd_vel(self.dt, predict=True)
            names.append(ship.model_name)
            self._append_observation(msg, snapshot, ship)

        if stale_ships:
            self.get_logger().warn(
                'dynamic ship feedback unavailable; tracked snapshot withheld: %s'
                % ', '.join(stale_ships),
                throttle_duration_sec=5.0)

        uses_gazebo_frame = has_gz or (self.backend == 'gazebo' and not virtual_ships)
        stamp_ns = None
        if not uses_gazebo_frame:
            stamp_ns = now.nanoseconds
        elif (complete and frame is not None and
              is_feedback_fresh_ns(frame[0], now.nanoseconds,
                                   self.pose_feedback_timeout)):
            stamp_ns = frame[0]

        if stamp_ns is not None:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                stamp_ns, 1_000_000_000)
            snapshot.header = msg.header
            cache = self.gz_pose_cache
            # Lock order is registry -> cache. Only the final validation/publish
            # runs here, never scene queries or process waits. Frame identity is
            # its generation token: accepted/replaced/reset frames cannot pass as
            # the candidate selected earlier, even with an identical timestamp.
            with self._ships_lock, (cache._lock if cache is not None else nullcontext()):
                final_now_ns = self.get_clock().now().nanoseconds
                if cache is not None:
                    cache._promote_pending(final_now_ns)
                    frame_identity_ok = not uses_gazebo_frame or cache._frame is frame
                    publish_ok = self._publish_allowed(
                        revision, frame_identity_ok,
                        cache._awaiting_absence, stamp_ns, final_now_ns)
                else:
                    publish_ok = self._publish_allowed(
                        revision, True, set(), stamp_ns, final_now_ns)
                if publish_ok:
                    # This post-clock-read Event check is the commit point. The
                    # ROS jump callback only sets the Event, never takes either
                    # lock (Clock.now may hold the ROS clock mutex during it).
                    self.tracked_pub.publish(msg)
                    self.snapshot_pub.publish(snapshot)
                    self._last_published_stamp_ns = stamp_ns
        self.names_pub.publish(String(data=json.dumps(names)))
        if self.marker_pub is not None:
            self.marker_pub.publish(self._build_markers(virtual_ships, now.nanoseconds))


def main(args=None):
    rclpy.init(args=args)
    node = DynamicShipManager()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.cleanup_ships()
        if node.gz_pose_cache is not None:
            try:
                node.gz_pose_cache.close()
            except Exception as error:
                node.get_logger().warn(f'Cannot close Gazebo pose subscription: {error}')
        for p in getattr(node, '_retained_spawn_sdf_paths', []):
            if p and os.path.isfile(p):
                try:
                    os.remove(p)
                except OSError:
                    pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
