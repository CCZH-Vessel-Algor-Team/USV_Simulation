#!/usr/bin/env python3
import math
import json
from time import monotonic

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64


def limit_turn_speed(linear_velocity, angular_velocity, max_lateral_accel):
    """Limit commanded |v * omega|; zero or invalid limit disables the option."""
    if (not math.isfinite(max_lateral_accel) or max_lateral_accel <= 0.0
            or abs(angular_velocity) <= 1e-6):
        return linear_velocity
    limit = max_lateral_accel / abs(angular_velocity)
    return max(-limit, min(limit, linear_velocity))


class PID:
    def __init__(self, kp, ki, kd, out_min, out_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.integral = 0.0
        self.prev_error = 0.0
        self._first = True

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self._first = True

    def update(self, error, dt):
        if dt <= 0.0:
            return 0.0
        p = self.kp * error
        i_raw = self.integral + error * dt
        d = 0.0 if self._first else self.kd * (error - self.prev_error) / dt
        output = p + self.ki * i_raw + d
        if output > self.out_max:
            output = self.out_max
        elif output < self.out_min:
            output = self.out_min
        else:
            self.integral = i_raw
        self.prev_error = error
        self._first = False
        return output


class CmdVelToThruster(Node):
    def __init__(self, **kwargs):
        super().__init__('cmd_vel_to_thruster', **kwargs)

        self.declare_parameter('namespace', 'usv_1')
        ns = self.get_parameter('namespace').get_parameter_value().string_value.strip('/')
        self.namespace = ns if ns else 'usv_1'
        self._require_navigation_ready = self.declare_parameter(
            'require_navigation_ready', False,
            descriptor=ParameterDescriptor(read_only=True),
        ).value
        self._managed_output = self.declare_parameter(
            'managed_output', False, descriptor=ParameterDescriptor(read_only=True),
        ).value
        self._managed_intent = 0
        self._managed_received = None
        self._managed_boot = None
        self._managed_sequence = -1
        self._managed_deadline = float('-inf')
        self._managed_retired_boots = set()
        self._managed_identity = None
        self._berthing_output = None
        self._navigation_ready = False
        self._ready_stamp = None

        cmd_vel_topic = (
            f'/{self.namespace}/control/cmd_vel'
            if self._require_navigation_ready else f'/{self.namespace}/cmd_vel'
        )
        cmd_vel_fallback_topic = '/cmd_vel'
        if self._managed_output:
            cmd_vel_topic = f'/{self.namespace}/control/actuator_command'
        odom_topic = f'/{self.namespace}/odom'
        left_thrust_topic = f'/{self.namespace}/thrusters/left/thrust'
        right_thrust_topic = f'/{self.namespace}/thrusters/right/thrust'
        left_pos_topic = f'/{self.namespace}/thrusters/left/pos'
        right_pos_topic = f'/{self.namespace}/thrusters/right/pos'

        self.cmd_sub = None
        if self._managed_output:
            from usv_interfaces.msg import ActuatorCommand, AutonomyState, GateState, MotionPermit
            from std_msgs.msg import String
            from usv_sim_full.berthing_output import BerthingOutput
            self._berthing_output = BerthingOutput(monotonic)
            self.create_subscription(AutonomyState, f'/{self.namespace}/autonomy/state',
                lambda m: self.berthing_state(m), 1)
            self.create_subscription(MotionPermit, f'/{self.namespace}/autonomy/permit',
                lambda m: self.berthing_permit(m), 1)
            self.create_subscription(GateState, f'/{self.namespace}/autonomy/gate_state',
                lambda m: self.berthing_gate(m), 1)
            for mode in ('DOCK', 'UNDOCK'):
                operation = mode.lower() + 'ing'
                self.create_subscription(String, f'/{self.namespace}/{operation}_bridge/status',
                    lambda m, kind=mode: self.berthing_backend(kind, m), 10)
                self.create_subscription(String, f'/{self.namespace}/autonomy/{operation}/command',
                    lambda m, kind=mode: self.berthing_backend(kind, m, command=True), 1)
            self.cmd_sub = self.create_subscription(
                ActuatorCommand, f'/{self.namespace}/control/actuator_command',
                self.managed_callback, 1)
        else:
            self.cmd_sub = self.create_subscription(Twist, cmd_vel_topic, self.cmd_callback, 10)
        self.cmd_sub_fallback = None
        if not self._require_navigation_ready and not self._managed_output:
            self.cmd_sub_fallback = self.create_subscription(
                Twist, cmd_vel_fallback_topic, self.cmd_callback, 10,
            )
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)

        self.left_pub = self.create_publisher(Float64, left_thrust_topic, 10)
        self.right_pub = self.create_publisher(Float64, right_thrust_topic, 10)
        self.left_pos_pub = self.create_publisher(Float64, left_pos_topic, 10)
        self.right_pos_pub = self.create_publisher(Float64, right_pos_topic, 10)

        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('max_thrust', 1000.0)
        # Negative means retain the legacy symmetric limit.
        self.declare_parameter('max_reverse_thrust', -1.0)
        for name in ('surge_linear_drag', 'surge_quadratic_drag', 'yaw_linear_drag', 'yaw_quadratic_drag'):
            self.declare_parameter(name, 0.0)
        self.declare_parameter('thruster_half_separation', 0.5)
        self.declare_parameter('v_kp', 2000.0)
        self.declare_parameter('v_ki', 60.0)
        self.declare_parameter('v_kd', 0.0)
        self.declare_parameter('w_kp', 5000.0)
        self.declare_parameter('w_ki', 40.0)
        self.declare_parameter('w_kd', 0.0)
        # Optional coordinated outboard steering. Zero gain keeps legacy behaviour.
        self.declare_parameter('steering_gain', 0.0)
        self.declare_parameter('steering_max_angle', 0.35)
        self.declare_parameter('steering_min_forward_speed', 0.3)
        self.declare_parameter('odom_timeout', 0.5)
        self.declare_parameter('cmd_timeout', 1.0)
        self.declare_parameter('thrust_rate_limit', 0.0)
        # Commanded lateral acceleration limit; zero preserves legacy behavior.
        self.declare_parameter('max_turn_lateral_accel', 0.0)

        self.desired_v = 0.0
        self.desired_w = 0.0
        self.actual_v = 0.0
        self.actual_w = 0.0
        self._odom_stamp = None
        self._cmd_stamp = None
        self._last_control = self.get_clock().now()
        self._cmd_active = False

        rate = self.get_parameter('control_rate').value
        timer_clock = (
            Clock(clock_type=ClockType.STEADY_TIME)
            if self._require_navigation_ready or self._managed_output else self.get_clock()
        )
        self.timer = self.create_timer(1.0 / rate, self.control_loop, clock=timer_clock)

        self._last_left = 0.0
        self._last_right = 0.0
        self.ready_sub = None
        if self._require_navigation_ready:
            # No retained Bool can prove a live heartbeat; the topic is fixed
            # by the vessel namespace and cannot be changed by a ROS parameter.
            self.ready_sub = self.create_subscription(
                Bool, f'/{self.namespace}/navigation/ready', self.ready_callback,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE),
            )

        self.get_logger().info(
            f'PID cmd_vel->thruster started for {self.namespace}: '
            f'cmd={cmd_vel_topic}, odom={odom_topic}, rate={rate:.0f}Hz'
        )

    def cmd_callback(self, msg):
        if (
            not self._navigation_ready_ok()
            or not all(math.isfinite(value) for value in (
                msg.linear.x, msg.linear.y, msg.linear.z,
                msg.angular.x, msg.angular.y, msg.angular.z,
            ))
            or (self._require_navigation_ready
                and msg.linear.x == 0.0 and msg.angular.z == 0.0)
        ):
            self._publish_zero_thrust()
            return
        self.desired_v = msg.linear.x
        self.desired_w = msg.angular.z
        self._cmd_stamp = monotonic()
        self._cmd_active = True

    def berthing_fresh(self, msg, ttl):
        age = (self.get_clock().now().nanoseconds * 1e-9
               - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        return ttl - max(0., age) if math.isfinite(age) and -.05 <= age < ttl else 0.

    def berthing_state(self, msg):
        ttl = self.berthing_fresh(msg, .5)
        if ttl:
            self._berthing_output.update('state', dict(boot=msg.boot_id,
                execution=msg.execution_id, attempt=msg.attempt_id, epoch=msg.epoch,
                mode=msg.mode, runnable=msg.user_intent == 'RUN' and not msg.blockers
                    and msg.phase == 'ACTIVE'), ttl)

    def berthing_permit(self, msg):
        ttl = self.berthing_fresh(msg, min(.5, msg.valid_for.sec + msg.valid_for.nanosec * 1e-9))
        if ttl:
            self._berthing_output.update('permit', dict(boot=msg.boot_id,
                execution=msg.execution_id, attempt=msg.attempt_id, epoch=msg.epoch,
                gate_boot=msg.gate_boot_id, revision=msg.revision, active=msg.active, cap=msg.max_speed), ttl)

    def berthing_gate(self, msg):
        ttl = self.berthing_fresh(msg, .3)
        if ttl:
            self._berthing_output.update('gate', dict(boot=msg.boot_id,
                permit_boot=msg.permit_boot_id, revision=msg.permit_revision,
                epoch=msg.epoch, permitted=msg.permitted), ttl)

    def berthing_backend(self, mode, msg, command=False):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(data, dict):
            key = mode.lower() + '_command' if command else mode
            self._berthing_output.update(key, data, .15 if command else .5)
            if command and self._berthing_output.mode() == mode:
                self.control_loop()

    def managed_callback(self, msg):
        age = (self.get_clock().now().nanoseconds * 1e-9
               - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        ttl = msg.valid_for.sec + msg.valid_for.nanosec * 1e-9
        if not msg.boot_id or not -0.05 <= age < min(ttl, 0.3):
            return
        if self._managed_boot != msg.boot_id:
            retired = getattr(self, '_managed_retired_boots', set())
            if msg.boot_id in retired:
                return
            if self._managed_boot:
                retired.add(self._managed_boot)
            self._managed_retired_boots = retired
            self._publish_zero_thrust()
            self._managed_boot, self._managed_sequence = msg.boot_id, -1
        if msg.sequence <= self._managed_sequence:
            return
        command_identity = (msg.boot_id, msg.execution_id, msg.attempt_id, msg.epoch)
        if getattr(self, '_managed_identity', None) != command_identity:
            self._publish_zero_thrust()
            self._managed_identity = command_identity
        self._managed_sequence = msg.sequence
        self._managed_intent, self._managed_received = msg.intent, monotonic()
        self._managed_deadline = monotonic() + min(ttl, 0.3) - max(age, 0.0)
        if getattr(self, '_berthing_output', None) is not None:
            self._berthing_output.update('command', dict(boot=msg.boot_id,
                execution=msg.execution_id, attempt=msg.attempt_id, epoch=msg.epoch, intent=msg.intent),
                min(ttl, .3) - max(age, 0.))
            if self._berthing_output.mode() in ('DOCK', 'UNDOCK'):
                return  # Final output is selected in the steady-clock control loop.
        if msg.intent != msg.VELOCITY_CONTROL:
            # Simulated autonomous channel only. Real FCU input arbitration must
            # disable this channel rather than compete with manual thrust topics.
            self._publish_zero_thrust()
            return
        v, w = msg.velocity.linear.x, msg.velocity.angular.z
        if not all(math.isfinite(value) for value in (v, w)):
            self._publish_zero_thrust()
            return
        self.desired_v, self.desired_w = v, w
        self._cmd_stamp, self._cmd_active = monotonic(), True

    def _navigation_ready_ok(self):
        ready = not self._require_navigation_ready or (
            self._navigation_ready and self._ready_stamp is not None
            and 0.0 <= monotonic() - self._ready_stamp <= 1.5
        )
        if getattr(self, '_managed_output', False):
            return (ready and self._managed_intent == 2 and self._managed_received is not None
                    and 0.0 <= monotonic() - self._managed_received <= 0.3
                    and monotonic() <= self._managed_deadline)
        return ready

    def ready_callback(self, msg):
        berthing = (getattr(self, '_berthing_output', None) is not None
                    and self._berthing_output.mode() in ('DOCK', 'UNDOCK'))
        if not msg.data or (not berthing and not self._navigation_ready_ok()):
            self._publish_zero_thrust()
        self._navigation_ready = msg.data
        self._ready_stamp = monotonic()

    def _publish_zero_thrust(self):
        self.desired_v = self.desired_w = 0.0
        self._cmd_active = False
        self._cmd_stamp = None
        self._last_left = self._last_right = 0.0
        if hasattr(self, '_v_pid'):
            self._v_pid.reset()
        if hasattr(self, '_w_pid'):
            self._w_pid.reset()
        z = Float64(data=0.0)
        self.left_pub.publish(z)
        self.right_pub.publish(z)
        self.left_pos_pub.publish(z)
        self.right_pos_pub.publish(z)

    def odom_callback(self, msg):
        twist = msg.twist.twist
        if not all(math.isfinite(value) for value in (
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        )):
            self._odom_stamp = None
            self._publish_zero_thrust()
            return
        self.actual_v = msg.twist.twist.linear.x
        self.actual_w = msg.twist.twist.angular.z
        self.actual_speed = math.hypot(twist.linear.x, twist.linear.y)
        self._odom_stamp = monotonic()

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self._last_control).nanoseconds * 1e-9
        self._last_control = now
        dt = max(dt, 0.001)

        max_t = self.get_parameter('max_thrust').value
        if getattr(self, '_berthing_output', None) is not None:
            values = self._berthing_output.output(getattr(self, 'actual_speed', float('inf')), max_t)
            if values is not None:
                if (self._odom_stamp is None or monotonic() - self._odom_stamp > .5
                        or not (not self._require_navigation_ready or
                            self._navigation_ready and self._ready_stamp is not None
                            and monotonic() - self._ready_stamp <= 1.5)):
                    values = (0., 0., 0., 0.)
                if self._cmd_active:
                    self._publish_zero_thrust()  # Reset an old navigation PID once.
                for publisher, value in zip((self.left_pub, self.left_pos_pub,
                                            self.right_pub, self.right_pos_pub), values):
                    publisher.publish(Float64(data=float(value)))
                return

        v_kp = self.get_parameter('v_kp').value
        v_ki = self.get_parameter('v_ki').value
        v_kd = self.get_parameter('v_kd').value
        w_kp = self.get_parameter('w_kp').value
        w_ki = self.get_parameter('w_ki').value
        w_kd = self.get_parameter('w_kd').value

        cmd_timeout = self.get_parameter('cmd_timeout').value
        odom_timeout = self.get_parameter('odom_timeout').value

        steady_now = monotonic()
        if (
            not self._navigation_ready_ok()
            or not self._cmd_active
            or self._cmd_stamp is None or self._odom_stamp is None
            or not math.isfinite(cmd_timeout) or not math.isfinite(odom_timeout)
            or not 0.0 <= steady_now - self._cmd_stamp <= cmd_timeout
            or not 0.0 <= steady_now - self._odom_stamp <= odom_timeout
        ):
            self._publish_zero_thrust()
            return

        if not hasattr(self, '_v_pid') or v_kp != self._last_v_kp or v_ki != self._last_v_ki or v_kd != self._last_v_kd:
            self._v_pid = PID(v_kp, v_ki, v_kd, -max_t, max_t)
            self._last_v_kp, self._last_v_ki, self._last_v_kd = v_kp, v_ki, v_kd
        if not hasattr(self, '_w_pid') or w_kp != self._last_w_kp or w_ki != self._last_w_ki or w_kd != self._last_w_kd:
            self._w_pid = PID(w_kp, w_ki, w_kd, -max_t, max_t)
            self._last_w_kp, self._last_w_ki, self._last_w_kd = w_kp, w_ki, w_kd

        commanded_v = limit_turn_speed(
            self.desired_v, self.desired_w,
            self.get_parameter('max_turn_lateral_accel').value,
        )
        base = self._v_pid.update(commanded_v - self.actual_v, dt)
        diff = self._w_pid.update(self.desired_w - self.actual_w, dt)
        if not math.isfinite(base) or not math.isfinite(diff):
            self._publish_zero_thrust()
            return

        # Each motor supplies half the surge drag; yaw moment is 2*b*diff.
        drag = lambda linear, quadratic, velocity: linear*velocity + quadratic*velocity*abs(velocity)
        base += 0.5*drag(self.get_parameter('surge_linear_drag').value,
                         self.get_parameter('surge_quadratic_drag').value, commanded_v)
        arm = self.get_parameter('thruster_half_separation').value
        if arm > 0.0:
            diff += drag(self.get_parameter('yaw_linear_drag').value,
                         self.get_parameter('yaw_quadratic_drag').value, self.desired_w)/(2*arm)
        reverse = self.get_parameter('max_reverse_thrust').value
        min_t = -max_t if reverse < 0 else -min(reverse, max_t)
        left = base - diff
        right = base + diff

        if left > max_t:
            right -= (left - max_t)
            left = max_t
        elif left < min_t:
            right -= (left - min_t)
            left = min_t
        if right > max_t:
            left -= (right - max_t)
            right = max_t
        elif right < min_t:
            left -= (right - min_t)
            right = min_t
        left = max(min_t, min(max_t, left))
        right = max(min_t, min(max_t, right))

        rate_limit = self.get_parameter('thrust_rate_limit').value
        if rate_limit > 0.0:
            left = max(self._last_left - rate_limit, min(self._last_left + rate_limit, left))
            right = max(self._last_right - rate_limit, min(self._last_right + rate_limit, right))
        self._last_left = left
        self._last_right = right

        lt_msg = Float64(data=float(left))
        rt_msg = Float64(data=float(right))
        self.left_pub.publish(lt_msg)
        self.right_pub.publish(rt_msg)

        gain = self.get_parameter('steering_gain').value
        max_angle = self.get_parameter('steering_max_angle').value
        min_speed = self.get_parameter('steering_min_forward_speed').value
        steering = 0.0
        if (all(math.isfinite(value) for value in (gain, max_angle, min_speed)) and
                gain > 0.0 and 0.0 < max_angle <= math.pi / 2 and min_speed >= 0.0 and
                self.desired_v > min_speed):
            # Both outboards are aft of the centre of mass: negative deflection
            # produces positive (port) yaw when thrust is forward.
            steering = max(-max_angle, min(max_angle, -gain * self.desired_w))
        pos_msg = Float64(data=steering)
        self.left_pos_pub.publish(pos_msg)
        self.right_pos_pub.publish(pos_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToThruster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._publish_zero_thrust()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
