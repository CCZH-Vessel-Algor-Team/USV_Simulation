"""Exercise the real PID/control loop with mocked clocks and actuator publishers."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool


SOURCE = Path(__file__).parents[1] / 'usv_sim_full/scripts/cmd_vel_to_thruster.py'
SPEC = importlib.util.spec_from_file_location('thruster_under_test', SOURCE)
thruster = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(thruster)


class FakeTime:
    def __init__(self, seconds):
        self.nanoseconds = round(seconds * 1e9)

    def __sub__(self, other):
        return SimpleNamespace(nanoseconds=self.nanoseconds - other.nanoseconds)


def command(v=1.0, w=0.2):
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    return msg


@pytest.fixture
def controller(monkeypatch):
    # Do not initialize rclpy or create a control node/real ROS publisher.
    node = thruster.CmdVelToThruster.__new__(thruster.CmdVelToThruster)
    clock = SimpleNamespace(steady=100.0, ros=0.0)
    monkeypatch.setattr(thruster, 'monotonic', lambda: clock.steady)
    node.get_clock = lambda: SimpleNamespace(now=lambda: FakeTime(clock.ros))
    params = dict(max_reverse_thrust=-1.0,surge_linear_drag=0.0,surge_quadratic_drag=0.0,
                  yaw_linear_drag=0.0,yaw_quadratic_drag=0.0,thruster_half_separation=0.5,
                  steering_gain=0.0, steering_max_angle=0.35, steering_min_forward_speed=0.3,
                  max_thrust=1000.0, v_kp=0.0, v_ki=200.0, v_kd=50.0,
                  w_kp=0.0, w_ki=100.0, w_kd=20.0, cmd_timeout=0.5,
                  odom_timeout=0.5, thrust_rate_limit=2.0, max_turn_lateral_accel=0.0,
                  max_steer_angle=math.pi / 4, steerable_lever_arm=3.75,
                  steer_rate_limit=0.0, steerable_force_deadband=0.0)
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node._require_navigation_ready = True
    node._navigation_ready = False
    node._ready_stamp = None
    node._cmd_stamp = node._odom_stamp = None
    node._cmd_active = False
    node.desired_v = node.desired_w = node.actual_v = node.actual_w = 0.0
    node._last_left = node._last_right = 0.0
    node._last_steer = 0.0
    node._last_control = FakeTime(clock.ros)
    node.left_pub = Mock()
    node.right_pub = Mock()
    node.left_pos_pub = Mock()
    node.right_pos_pub = Mock()
    node.ready_callback(Bool(data=True))
    return node, clock


def test_vector_equal_power_common_steering_and_timeout(controller):
    node, clock = controller
    node.drive_mode = 'm5_vector'
    del node.left_pos_pub, node.right_pos_pub  # No independent steering publishers in this mode.
    node._v_pid = thruster.PID(30., 8., 0., 0., 20.)
    node._w_pid = thruster.PID(7.5, 0.7, 0., -0.48, 0.48)
    node._slew = 50.
    node.steering_pub = Mock()
    node.odom_callback(Odometry())
    node.cmd_callback(command())
    clock.ros += 0.02
    node.control_loop()
    assert node.left_pub.publish.call_args.args[0].data == pytest.approx(1.)
    assert node.right_pub.publish.call_args == node.left_pub.publish.call_args
    assert node.steering_pub.publish.call_args.args[0].data < 0.
    clock.steady += 0.6
    node.odom_callback(Odometry())
    node.control_loop()
    for publisher in (node.left_pub, node.right_pub, node.steering_pub):
        assert publisher.publish.call_args.args[0].data == 0.


def accumulate_pid_memory(node, clock):
    for _ in range(10):
        clock.steady += 0.05
        clock.ros += 0.05
        node.ready_callback(Bool(data=True))
        node.odom_callback(Odometry())
        node.cmd_callback(command())
        node.control_loop()
    assert node._v_pid.integral > 0.0 and node._w_pid.integral > 0.0
    assert not node._v_pid._first and not node._w_pid._first
    assert node._last_left != 0.0 and node._last_right != 0.0


def assert_hard_zero(node):
    for publisher in (node.left_pub, node.right_pub, node.left_pos_pub, node.right_pos_pub):
        assert publisher.publish.call_args.args[0].data == 0.0
    assert node._last_left == node._last_right == 0.0
    assert node.desired_v == node.desired_w == 0.0
    assert not node._cmd_active and node._cmd_stamp is None
    for pid in (node._v_pid, node._w_pid):
        assert pid.integral == pid.prev_error == 0.0
        assert pid._first


def test_pid_reproduces_nonzero_output_even_with_zero_tracking_error():
    pid = thruster.PID(0.0, 200.0, 0.0, -1000.0, 1000.0)
    for _ in range(10):
        pid.update(1.0, 0.05)
    assert pid.update(0.0, 0.05) == pytest.approx(100.0)
    pid.reset()
    assert pid.update(0.0, 0.05) == 0.0


@pytest.mark.parametrize('v,w,limit,expected', [
    (3.0, 0.0, 0.5, 3.0),
    (3.0, 0.8, 0.5, 0.625),
    (3.0, -0.8, 0.5, 0.625),
    (-3.0, 0.8, 0.5, -0.625),
    (3.0, 0.8, 0.0, 3.0),
    (3.0, 0.8, float('nan'), 3.0),
])
def test_turn_speed_limiter(v, w, limit, expected):
    assert thruster.limit_turn_speed(v, w, limit) == pytest.approx(expected)


def test_control_loop_uses_turn_limited_speed_for_pid_and_feedforward(controller):
    node, clock = controller
    original = node.get_parameter
    overrides = {
        'max_turn_lateral_accel': 0.5,
        'v_kp': 100.0, 'v_ki': 0.0, 'v_kd': 0.0,
        'w_kp': 0.0, 'w_ki': 0.0, 'w_kd': 0.0,
        'surge_linear_drag': 100.0, 'thrust_rate_limit': 0.0,
    }
    node.get_parameter = lambda name: (
        SimpleNamespace(value=overrides[name]) if name in overrides else original(name)
    )
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(3.0, 1.0))
    node.control_loop()
    # 0.5 m/s * 100 PID + half of 100 N/(m/s) drag feedforward.
    assert node.left_pub.publish.call_args.args[0].data == pytest.approx(75.0)
    assert node.right_pub.publish.call_args.args[0].data == pytest.approx(75.0)


@pytest.mark.parametrize('failure', ['zero_command', 'false_ready', 'stale_ready',
                                    'stale_odom', 'stale_command', 'invalid_odom'])
def test_faults_hard_zero_real_pid_and_slew_memory(controller, failure):
    node, clock = controller
    accumulate_pid_memory(node, clock)
    if failure == 'zero_command':
        node.cmd_callback(Twist())
    elif failure == 'false_ready':
        node.ready_callback(Bool(data=False))
    elif failure == 'stale_ready':
        clock.steady += 1.500001
        node.odom_callback(Odometry())
        node.cmd_callback(command())
    elif failure == 'stale_odom':
        clock.steady += 0.500001
        node.ready_callback(Bool(data=True))
        node.actual_v = 0.25
        node.cmd_callback(command())
    elif failure == 'stale_command':
        clock.steady += 0.500001
        node.ready_callback(Bool(data=True))
        node.odom_callback(Odometry())
    else:
        msg = Odometry()
        msg.twist.twist.angular.z = float('nan')
        node.odom_callback(msg)
    node.control_loop()
    assert_hard_zero(node)
    if failure == 'stale_odom':
        assert node.actual_v == 0.25  # Never substitute actual = desired.
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.control_loop()
    assert_hard_zero(node)  # Readiness recovery alone cannot replay the old command.
    node.cmd_callback(command())
    node.control_loop()
    assert node._cmd_active and node._v_pid.integral > 0.0


@pytest.mark.parametrize('age,allowed', [(1.5, True), (1.500001, False), (-0.1, False)])
def test_ready_age_uses_steady_time_with_frozen_ros_clock(controller, age, allowed):
    node, clock = controller
    clock.steady += age
    node.odom_callback(Odometry())
    node.cmd_callback(command())
    node.control_loop()
    assert node._cmd_active == allowed
    assert node._ready_stamp == 100.0
    assert clock.ros == 0.0


@pytest.mark.parametrize('stream', ['cmd', 'odom'])
@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_data_fails_closed(controller, stream, value):
    node, clock = controller
    accumulate_pid_memory(node, clock)
    if stream == 'cmd':
        msg = command()
        msg.linear.y = value
        node.cmd_callback(msg)
    else:
        msg = Odometry()
        msg.twist.twist.angular.x = value
        node.odom_callback(msg)
    node.control_loop()
    assert_hard_zero(node)


def test_true_after_heartbeat_gap_clears_old_command_without_a_control_tick(controller):
    node, clock = controller
    accumulate_pid_memory(node, clock)
    clock.steady += 1.6
    node.ready_callback(Bool(data=True))
    assert_hard_zero(node)


def test_legacy_mode_still_hard_stops_on_expired_odometry(controller):
    node, clock = controller
    node._require_navigation_ready = False
    accumulate_pid_memory(node, clock)
    clock.steady += 0.6
    node.cmd_callback(command())
    node.control_loop()
    assert_hard_zero(node)


@pytest.mark.parametrize('enabled', [False, True])
def test_constructor_has_fixed_ready_topic_readonly_guard_and_no_fallback_bypass(monkeypatch, enabled):
    params = {}

    def declare(name, default, **kwargs):
        value = enabled if name == 'require_navigation_ready' else default
        if name == 'namespace':
            value = 'boat'
        params[name] = SimpleNamespace(
            value=value, get_parameter_value=lambda: SimpleNamespace(string_value=value),
        )
        return params[name]

    monkeypatch.setattr(Node, '__init__', lambda *args, **kwargs: None)
    monkeypatch.setattr(Node, 'declare_parameter', Mock(side_effect=declare))
    monkeypatch.setattr(Node, 'get_parameter', lambda self, name: params[name])
    subscriptions = Mock(side_effect=lambda msg, topic, callback, qos:
                         SimpleNamespace(topic=topic, qos=qos, msg=msg))
    timer = Mock()
    monkeypatch.setattr(Node, 'create_subscription', subscriptions)
    monkeypatch.setattr(Node, 'create_publisher', Mock(return_value=Mock()))
    monkeypatch.setattr(Node, 'create_timer', timer)
    monkeypatch.setattr(Node, 'get_clock', lambda self: SimpleNamespace(now=lambda: FakeTime(0)))
    monkeypatch.setattr(Node, 'get_logger', Mock(return_value=Mock()))
    node = thruster.CmdVelToThruster()
    declaration = next(call for call in Node.declare_parameter.call_args_list
                       if call.args[0] == 'require_navigation_ready')
    assert declaration.args[1] is False and declaration.kwargs['descriptor'].read_only
    topics = [call.args[1] for call in subscriptions.call_args_list if call.args[0] == Twist]
    assert topics == (['/boat/control/cmd_vel'] if enabled else ['/boat/cmd_vel', '/cmd_vel'])
    if enabled:
        assert node.cmd_sub_fallback is None
        assert node.ready_sub.topic == '/boat/navigation/ready'
        assert node.ready_sub.qos.reliability == ReliabilityPolicy.RELIABLE
        assert node.ready_sub.qos.durability == DurabilityPolicy.VOLATILE
        assert timer.call_args.kwargs['clock'].clock_type == ClockType.STEADY_TIME
    else:
        assert node.ready_sub is None


def test_m10_feedforward_balances_surge_drag_at_tracking_speed(controller):
    node, clock = controller
    old = node.get_parameter
    params = dict(max_thrust=5000.0, max_reverse_thrust=1000.0,
                  v_kp=0.0,v_ki=0.0,v_kd=0.0,w_kp=0.0,w_ki=0.0,w_kd=0.0,
                  surge_linear_drag=350.0,surge_quadratic_drag=420.0,
                  thrust_rate_limit=0.0)
    node.get_parameter=lambda name:SimpleNamespace(value=params[name]) if name in params else old(name)
    clock.ros=clock.steady=0.05
    node.ready_callback(Bool(data=True))
    odom=Odometry();odom.twist.twist.linear.x=3.0;node.odom_callback(odom)
    node.cmd_callback(command(3.0,0.0));node.control_loop()
    expected=(350*3+420*3**2)/2
    assert node.left_pub.publish.call_args.args[0].data==pytest.approx(expected)
    assert node.right_pub.publish.call_args.args[0].data==pytest.approx(expected)
    node.cmd_callback(Twist());assert_hard_zero(node)


def test_m10_allocation_honors_actual_reverse_thrust_limit(controller):
    node,clock=controller
    old=node.get_parameter
    params=dict(max_thrust=5000.0,max_reverse_thrust=1000.0,w_kp=500000.0,
                w_ki=0.0,w_kd=0.0,thrust_rate_limit=0.0)
    node.get_parameter=lambda name:SimpleNamespace(value=params[name]) if name in params else old(name)
    clock.ros=clock.steady=0.05;node.ready_callback(Bool(data=True));node.odom_callback(Odometry())
    node.cmd_callback(command(0.0,0.2));node.control_loop()
    assert node.left_pub.publish.call_args.args[0].data==-1000.0
    assert node.right_pub.publish.call_args.args[0].data==5000.0


def test_coordinated_steering_is_opt_in_and_centres_when_stopped(controller):
    node, clock = controller
    old = node.get_parameter
    params = {'steering_gain': 1.0, 'steering_max_angle': 0.3}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name]) if name in params else old(name)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(1.0, 0.5))
    node.control_loop()
    assert node.left_pos_pub.publish.call_args.args[0].data == pytest.approx(-0.3)
    assert node.right_pos_pub.publish.call_args.args[0].data == pytest.approx(-0.3)

    clock.ros = clock.steady = 0.10
    node.cmd_callback(command(0.0, 0.5))
    node.control_loop()
    assert node.left_pos_pub.publish.call_args.args[0].data == 0.0
    assert node.right_pos_pub.publish.call_args.args[0].data == 0.0

    node.cmd_callback(Twist())
    assert node.left_pos_pub.publish.call_args.args[0].data == 0.0
    assert node.right_pos_pub.publish.call_args.args[0].data == 0.0


def test_coordinated_steering_rejects_invalid_configuration(controller):
    node, clock = controller
    old = node.get_parameter
    params = {'steering_gain': float('nan')}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name]) if name in params else old(name)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(1.0, 0.5))
    node.control_loop()
    assert node.left_pos_pub.publish.call_args.args[0].data == 0.0
    assert node.right_pos_pub.publish.call_args.args[0].data == 0.0


def configure_steerable(node, **overrides):
    old = node.get_parameter
    params = {
        'drive_mode': 'steerable_pair',
        'max_steer_angle': math.pi / 4,
        'steerable_lever_arm': 3.75,
        'steer_rate_limit': 0.0,
        'steerable_force_deadband': 0.0,
        'v_kp': 100.0, 'v_ki': 0.0, 'v_kd': 0.0,
        'w_kp': 1000.0, 'w_ki': 0.0, 'w_kd': 0.0,
        'surge_linear_drag': 0.0, 'surge_quadratic_drag': 0.0,
        'yaw_linear_drag': 0.0, 'yaw_quadratic_drag': 0.0,
        'thrust_rate_limit': 0.0, 'max_turn_lateral_accel': 0.0,
        'max_thrust': 5000.0, 'max_reverse_thrust': 1000.0,
        'thruster_half_separation': 0.620265628,
    }
    params.update(overrides)
    node.get_parameter = lambda name: SimpleNamespace(value=params[name]) if name in params else old(name)
    node.drive_mode = 'steerable_pair'
    node._last_steer = 0.0


def test_allocate_steerable_pair_supports_reverse_and_low_speed_yaw():
    assert thruster.allocate_steerable_pair(1000.0, 0.0, math.pi / 4, 10000.0, -2000.0) == pytest.approx((1000.0, 0.0))
    assert thruster.allocate_steerable_pair(-1000.0, 0.0, math.pi / 4, 10000.0, -2000.0) == pytest.approx((-1000.0, 0.0))
    # Positive port yaw needs negative lateral force at the aft thrusters.
    total, steer = thruster.allocate_steerable_pair(1000.0, -1000.0, math.pi / 4, 10000.0, -2000.0)
    assert steer == pytest.approx(-math.pi / 4)
    assert total == pytest.approx(math.sqrt(2.0) * 1000.0)
    # Zero forward speed still gets enough thrust and clamped deflection to
    # preserve the requested lateral/yaw force.
    total, steer = thruster.allocate_steerable_pair(0.0, -1000.0, math.pi / 4, 10000.0, -2000.0)
    assert steer == pytest.approx(-math.pi / 4)
    assert total == pytest.approx(1000.0 / math.sin(math.pi / 4))
    assert total * math.sin(steer) == pytest.approx(-1000.0)
    assert total > 0.0
    # With significant surge demand outside the steering cone, keep the
    # longitudinal force exact and saturate yaw deflection instead of boosting
    # thrust enough to accelerate the hull unexpectedly.
    total, steer = thruster.allocate_steerable_pair(
        1000.0, -10000.0, math.pi / 4, 10000.0, -2000.0,
        preferred_sign=1.0, force_deadband=300.0,
    )
    assert steer == pytest.approx(-math.pi / 4)
    assert total == pytest.approx(1000.0 / math.cos(math.pi / 4))
    assert total * math.cos(steer) == pytest.approx(1000.0)
    # Small negative surge noise inside the deadband keeps the preferred
    # forward thrust sign instead of chattering to reverse thrust.
    total, steer = thruster.allocate_steerable_pair(
        -100.0, -1000.0, math.pi / 4, 10000.0, -2000.0,
        preferred_sign=1.0, force_deadband=300.0,
    )
    assert total > 0.0
    assert steer < 0.0
    total, steer = thruster.allocate_steerable_pair(
        -100.0, -1000.0, math.pi / 4, 10000.0, -2000.0,
        preferred_sign=-1.0, force_deadband=300.0,
    )
    assert total < 0.0
    assert steer > 0.0
    # Thrust limits are enforced.
    total, steer = thruster.allocate_steerable_pair(20000.0, 0.0, math.pi / 4, 10000.0, -2000.0)
    assert total == pytest.approx(10000.0)
    total, steer = thruster.allocate_steerable_pair(-20000.0, 0.0, math.pi / 4, 10000.0, -2000.0)
    assert total == pytest.approx(-2000.0)


def test_steerable_pair_forward_drives_both_thrusters_equally(controller):
    node, clock = controller
    configure_steerable(node)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(1.0, 0.0))
    node.control_loop()
    left = node.left_pub.publish.call_args.args[0].data
    right = node.right_pub.publish.call_args.args[0].data
    assert left == pytest.approx(right)
    assert left > 0.0
    assert node.left_pos_pub.publish.call_args.args[0].data == pytest.approx(0.0)
    assert node.right_pos_pub.publish.call_args.args[0].data == pytest.approx(0.0)


def test_steerable_pair_low_speed_yaw_applies_thrust_and_same_deflection(controller):
    node, clock = controller
    configure_steerable(node, w_kp=2000.0)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(0.0, 0.5))
    node.control_loop()
    left = node.left_pub.publish.call_args.args[0].data
    right = node.right_pub.publish.call_args.args[0].data
    steer = node.left_pos_pub.publish.call_args.args[0].data
    assert left == pytest.approx(right)
    assert left > 0.0
    assert steer == pytest.approx(node.right_pos_pub.publish.call_args.args[0].data)
    assert -math.pi / 4 <= steer < 0.0


def test_steerable_pair_reverse_uses_negative_thrust(controller):
    node, clock = controller
    configure_steerable(node, v_kp=1000.0, max_reverse_thrust=1000.0)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(-1.0, 0.0))
    node.control_loop()
    left = node.left_pub.publish.call_args.args[0].data
    right = node.right_pub.publish.call_args.args[0].data
    assert left == pytest.approx(right)
    assert -1000.0 <= left < 0.0


def test_steerable_pair_zero_command_publishes_zero_and_resets_steer(controller):
    node, clock = controller
    configure_steerable(node)
    clock.ros = clock.steady = 0.05
    node.ready_callback(Bool(data=True))
    node.odom_callback(Odometry())
    node.cmd_callback(command(0.0, 0.5))
    node.control_loop()
    node.cmd_callback(Twist())
    assert node.left_pub.publish.call_args.args[0].data == 0.0
    assert node.right_pub.publish.call_args.args[0].data == 0.0
    assert node.left_pos_pub.publish.call_args.args[0].data == 0.0
    assert node.right_pos_pub.publish.call_args.args[0].data == 0.0
    assert node._last_steer == 0.0
