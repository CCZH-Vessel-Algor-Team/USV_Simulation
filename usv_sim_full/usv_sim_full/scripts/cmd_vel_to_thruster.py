#!/usr/bin/env python3
import math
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


def allocate_steerable_pair(fx, fy, max_angle, max_total, min_total,
                            preferred_sign=1.0, force_deadband=0.0):
    """Allocate total surge/lateral force to common thrust and deflect angle.

    Both thrusters are close together aft of the centre of mass and receive the
    same signed thrust and the same left/right deflection. Positive steering
    rotates the propeller thrust axis from +X towards +Y; at an aft thruster
    this produces a negative yaw moment for forward thrust.

    ``preferred_sign`` breaks the symmetric forward/reverse ambiguity when the
    surge demand is near zero; without it tiny force noise would chatter
    between forward and reverse thrust while producing the same yaw moment.
    """
    if not all(math.isfinite(value) for value in (
        fx, fy, max_angle, max_total, min_total,
        preferred_sign, force_deadband,
    )):
        return 0.0, 0.0
    if (max_angle <= 0.0 or max_total <= 0.0 or min_total > max_total
            or force_deadband < 0.0):
        return 0.0, 0.0
    magnitude = math.hypot(fx, fy)
    if magnitude <= 1e-9:
        return 0.0, 0.0
    angle = math.atan2(fy, fx)
    # Forward thrust can match angles in [-max_angle, max_angle], reverse thrust
    # matches the opposite cone around +/-pi.  When the requested force is
    # mostly lateral, steer to the cone boundary and scale thrust so the lateral
    # (yaw) component is preserved; braking along surge then uses thrust
    # reversal with mirrored deflection instead of cancelling the yaw demand.
    reverse_angle = angle - math.pi if angle >= 0.0 else angle + math.pi
    if abs(angle) <= max_angle:
        total = magnitude
        steer = angle
    elif abs(reverse_angle) <= max_angle:
        total = -magnitude
        steer = reverse_angle
    else:
        if abs(fx) > force_deadband:
            # Surge demand is significant: honor it with maximum deflection
            # instead of boosting thrust to satisfy an over-large lateral
            # request, which would accelerate the hull at full throttle.
            total = fx / math.cos(max_angle)
            steer = math.copysign(max_angle, fy) if fx > 0.0 else -math.copysign(max_angle, fy)
        else:
            # Near-zero surge (e.g. turn-in-place gate): prioritize yaw and
            # choose forward/reverse thrust with hysteresis to avoid chatter.
            sign = 1.0 if preferred_sign >= 0.0 else -1.0
            steer_magnitude = math.copysign(max_angle, fy)
            if sign > 0.0:
                total = abs(fy) / math.sin(max_angle)
                steer = steer_magnitude
            else:
                total = -abs(fy) / math.sin(max_angle)
                steer = -steer_magnitude
    total = max(min_total, min(max_total, total))
    return total, steer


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
        self._navigation_ready = False
        self._ready_stamp = None

        cmd_vel_topic = (
            f'/{self.namespace}/control/cmd_vel'
            if self._require_navigation_ready else f'/{self.namespace}/cmd_vel'
        )
        cmd_vel_fallback_topic = '/cmd_vel'
        odom_topic = f'/{self.namespace}/odom'
        self.drive_mode = self.declare_parameter(
            'drive_mode', 'differential', descriptor=ParameterDescriptor(read_only=True),
        ).value.strip().lower()
        if self.drive_mode not in ('differential', 'steerable_pair', 'm5_vector'):
            raise ValueError('drive_mode must be differential, steerable_pair or m5_vector')
        vector = self.drive_mode == 'm5_vector'
        channel = 'power' if vector else 'thrust'
        left_thrust_topic = f'/{self.namespace}/thrusters/left/{channel}'
        right_thrust_topic = f'/{self.namespace}/thrusters/right/{channel}'
        left_pos_topic = f'/{self.namespace}/thrusters/left/pos'
        right_pos_topic = f'/{self.namespace}/thrusters/right/pos'

        self.cmd_sub = self.create_subscription(Twist, cmd_vel_topic, self.cmd_callback, 10)
        self.cmd_sub_fallback = None
        if not self._require_navigation_ready:
            self.cmd_sub_fallback = self.create_subscription(
                Twist, cmd_vel_fallback_topic, self.cmd_callback, 10,
            )
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)

        self.left_pub = self.create_publisher(Float64, left_thrust_topic, 10)
        self.right_pub = self.create_publisher(Float64, right_thrust_topic, 10)
        if vector:
            self.steering_pub = self.create_publisher(
                Float64, f'/{self.namespace}/thrusters/steering_angle', 1)
        else:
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
        self.declare_parameter('max_steer_angle', 0.7853981633974483)
        self.declare_parameter('steerable_lever_arm', 3.75)
        self.declare_parameter('steer_rate_limit', 0.0)
        self.declare_parameter('steerable_force_deadband', 0.0)

        if vector:
            power = self.declare_parameter('max_power_kw', 20.0).value
            self._slew = self.declare_parameter('power_slew_kw_s', 50.0).value
            angle = self.get_parameter('max_steer_angle').value
            if not (0.0 < power <= 20.0 and 0.0 < angle <= math.pi / 2
                    and math.isfinite(self._slew) and self._slew > 0):
                raise ValueError('Invalid M5 vector power, slew or angle limit')
            self._v_pid = PID(*(self.get_parameter('v_' + k).value for k in ('kp', 'ki', 'kd')),
                              0.0, power)
            self._w_pid = PID(*(self.get_parameter('w_' + k).value for k in ('kp', 'ki', 'kd')),
                              -angle, angle)
        if self.drive_mode == 'steerable_pair':
            max_steer = self.get_parameter('max_steer_angle').value
            lever = self.get_parameter('steerable_lever_arm').value
            steer_rate = self.get_parameter('steer_rate_limit').value
            force_deadband = self.get_parameter('steerable_force_deadband').value
            if (not math.isfinite(max_steer) or
                    not 0.0 < max_steer <= math.pi / 2.0):
                raise ValueError(
                    'max_steer_angle must be finite and in (0, pi/2]'
                )
            if not math.isfinite(lever) or lever <= 0.0:
                raise ValueError('steerable_lever_arm must be finite and > 0')
            if not math.isfinite(steer_rate) or steer_rate < 0.0:
                raise ValueError('steer_rate_limit must be finite and >= 0')
            if not math.isfinite(force_deadband) or force_deadband < 0.0:
                raise ValueError('steerable_force_deadband must be finite and >= 0')

        self.desired_v = 0.0
        self.desired_w = 0.0
        self.actual_v = 0.0
        self.actual_w = 0.0
        self._odom_stamp = None
        self._cmd_stamp = None
        self._last_control = self.get_clock().now()
        self._cmd_active = False
        self._last_steer = 0.0

        rate = self.get_parameter('control_rate').value
        timer_clock = (
            Clock(clock_type=ClockType.STEADY_TIME)
            if self._require_navigation_ready else self.get_clock()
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
            f'mode={self.drive_mode}, cmd={cmd_vel_topic}, '
            f'odom={odom_topic}, rate={rate:.0f}Hz'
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

    def _navigation_ready_ok(self):
        return not self._require_navigation_ready or (
            self._navigation_ready and self._ready_stamp is not None
            and 0.0 <= monotonic() - self._ready_stamp <= 1.5
        )

    def ready_callback(self, msg):
        if not msg.data or not self._navigation_ready_ok():
            self._publish_zero_thrust()
        self._navigation_ready = msg.data
        self._ready_stamp = monotonic()

    def _publish_zero_thrust(self):
        self.desired_v = self.desired_w = 0.0
        self._cmd_active = False
        self._cmd_stamp = None
        self._last_left = self._last_right = 0.0
        if hasattr(self, '_last_steer'):
            self._last_steer = 0.0
        if hasattr(self, '_v_pid'):
            self._v_pid.reset()
        if hasattr(self, '_w_pid'):
            self._w_pid.reset()
        z = Float64(data=0.0)
        self.left_pub.publish(z)
        self.right_pub.publish(z)
        if getattr(self, 'drive_mode', '') == 'm5_vector':
            self.steering_pub.publish(z)
        else:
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
        self._odom_stamp = monotonic()

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self._last_control).nanoseconds * 1e-9
        self._last_control = now
        dt = max(dt, 0.001)

        max_t = self.get_parameter('max_thrust').value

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

        mode = getattr(self, 'drive_mode', 'differential')
        if mode == 'm5_vector':
            if self.desired_v < 0.0 or (self.desired_v == 0.0 and self.desired_w == 0.0):
                self._publish_zero_thrust()
                return
            # FLU: a port turn requires starboard thrust at the stern. A
            # yaw-only request describes a forward arc, never a pivot turn.
            speed = self.desired_v if self.desired_v > 0.0 else 0.6
            power = self._v_pid.update(speed - self.actual_v, dt)
            steering = -self._w_pid.update(self.desired_w - self.actual_w, dt)
            if not math.isfinite(power) or not math.isfinite(steering):
                self._publish_zero_thrust()
                return
            step = self._slew * min(dt, 0.1)
            power = max(self._last_left - step, min(self._last_left + step, power))
            self._last_left = self._last_right = power
            self.left_pub.publish(Float64(data=power))
            self.right_pub.publish(Float64(data=power))
            self.steering_pub.publish(Float64(data=steering))
            return
        reverse = self.get_parameter('max_reverse_thrust').value
        min_t = -max_t if reverse < 0 else -min(reverse, max_t)
        if mode == 'steerable_pair':
            v_out_min, v_out_max = 2.0 * min_t, 2.0 * max_t
        else:
            v_out_min, v_out_max = -max_t, max_t

        if (not hasattr(self, '_v_pid') or getattr(self, '_pid_mode', None) != mode
                or v_kp != self._last_v_kp or v_ki != self._last_v_ki or v_kd != self._last_v_kd):
            self._v_pid = PID(v_kp, v_ki, v_kd, v_out_min, v_out_max)
            self._last_v_kp, self._last_v_ki, self._last_v_kd = v_kp, v_ki, v_kd
        if (not hasattr(self, '_w_pid') or getattr(self, '_pid_mode', None) != mode
                or w_kp != self._last_w_kp or w_ki != self._last_w_ki or w_kd != self._last_w_kd):
            self._w_pid = PID(w_kp, w_ki, w_kd, -max_t, max_t)
            self._last_w_kp, self._last_w_ki, self._last_w_kd = w_kp, w_ki, w_kd
        self._pid_mode = mode

        commanded_v = limit_turn_speed(
            self.desired_v, self.desired_w,
            self.get_parameter('max_turn_lateral_accel').value,
        )
        base = self._v_pid.update(commanded_v - self.actual_v, dt)
        diff = self._w_pid.update(self.desired_w - self.actual_w, dt)
        if not math.isfinite(base) or not math.isfinite(diff):
            self._publish_zero_thrust()
            return

        drag = lambda linear, quadratic, velocity: linear*velocity + quadratic*velocity*abs(velocity)
        arm = self.get_parameter('thruster_half_separation').value
        rate_limit = self.get_parameter('thrust_rate_limit').value

        if mode == 'steerable_pair':
            max_steer = self.get_parameter('max_steer_angle').value
            lever = self.get_parameter('steerable_lever_arm').value
            steer_rate = self.get_parameter('steer_rate_limit').value
            force_deadband = self.get_parameter('steerable_force_deadband').value
            if (not math.isfinite(max_steer) or not 0.0 < max_steer <= math.pi / 2.0
                    or not math.isfinite(lever) or lever <= 0.0
                    or not math.isfinite(steer_rate) or steer_rate < 0.0
                    or not math.isfinite(force_deadband) or force_deadband < 0.0):
                self._publish_zero_thrust()
                return

            # Total surge force includes full hull drag (both motors share it).
            fx = base + drag(self.get_parameter('surge_linear_drag').value,
                             self.get_parameter('surge_quadratic_drag').value, commanded_v)
            if math.isfinite(arm) and arm > 0.0:
                # For the steerable pair the yaw moment comes from lateral
                # thrust at the fore-aft lever arm, not the small lateral
                # separation used by differential mixers.  Scale w PID output
                # and drag feedforward with the same lever so full deflection
                # can produce the torque needed by the 6.5 t hull.
                diff += drag(self.get_parameter('yaw_linear_drag').value,
                             self.get_parameter('yaw_quadratic_drag').value,
                             self.desired_w) / (2.0 * lever)
                yaw_moment = 2.0 * lever * diff
            else:
                yaw_moment = 0.0
            # Positive port yaw needs a starboard (-Y) lateral force at the aft
            # thruster; its lateral force is Fy = -Mz / lever.
            fy = -yaw_moment / lever
            total, steering = allocate_steerable_pair(
                fx, fy, max_steer, 2.0 * max_t, 2.0 * min_t,
                preferred_sign=1.0 if commanded_v >= 0.0 else -1.0,
                force_deadband=force_deadband,
            )
            each = max(min_t, min(max_t, total / 2.0))
            left = right = each
            if rate_limit > 0.0:
                left = max(self._last_left - rate_limit,
                           min(self._last_left + rate_limit, left))
                right = max(self._last_right - rate_limit,
                            min(self._last_right + rate_limit, right))
                left = max(min_t, min(max_t, left))
                right = max(min_t, min(max_t, right))
            if steer_rate > 0.0:
                steering = max(self._last_steer - steer_rate,
                               min(self._last_steer + steer_rate, steering))
                steering = max(-max_steer, min(max_steer, steering))
            self._last_steer = steering
            self.left_pub.publish(Float64(data=float(left)))
            self.right_pub.publish(Float64(data=float(right)))
            pos_msg = Float64(data=float(steering))
            self.left_pos_pub.publish(pos_msg)
            self.right_pos_pub.publish(pos_msg)
            self._last_left = left
            self._last_right = right
            return

        # Differential M5 allocation: each motor supplies half the surge drag;
        # yaw moment is 2*b*diff.
        base += 0.5*drag(self.get_parameter('surge_linear_drag').value,
                         self.get_parameter('surge_quadratic_drag').value, commanded_v)
        if arm > 0.0:
            diff += drag(self.get_parameter('yaw_linear_drag').value,
                         self.get_parameter('yaw_quadratic_drag').value, self.desired_w)/(2*arm)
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
