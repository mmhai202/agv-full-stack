"""Keyboard teleoperation node for manual AGV driving in a terminal."""

import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')

        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('max_linear', 1.2)
        self.declare_parameter('max_angular', 1.8)
        self.declare_parameter('linear_accel', 1.8)
        self.declare_parameter('angular_accel', 4.0)
        self.declare_parameter('linear_brake', 2.5)
        self.declare_parameter('angular_brake', 8.0)
        self.declare_parameter('key_timeout', 0.20)

        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.linear_accel = float(self.get_parameter('linear_accel').value)
        self.angular_accel = float(self.get_parameter('angular_accel').value)
        self.linear_brake = float(self.get_parameter('linear_brake').value)
        self.angular_brake = float(self.get_parameter('angular_brake').value)
        self.key_timeout = float(self.get_parameter('key_timeout').value)

        self.linear_intent = 0.0
        self.angular_intent = 0.0
        self.linear = 0.0
        self.angular = 0.0
        self.input_buffer = ''

        self.last_update_time = self.get_clock().now()
        self.last_linear_key_time = self.get_clock().now()
        self.last_angular_key_time = self.get_clock().now()

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / self.publish_rate, self._on_timer)

        self._print_help()

    def _print_help(self):
        help_text = (
            '\nKeyboard teleop started:\n'
            '  Hold Up/Down    : accelerate forward/reverse toward max_linear\n'
            '  Hold Left/Right : accelerate turn toward max_angular\n'
            '  Release key     : auto-brake to zero\n'
            '  Space or s      : hard stop\n'
            '  q               : quit\n'
        )
        self.get_logger().info(help_text)
        self.get_logger().info(
            f'max_linear={self.max_linear:.2f} m/s, max_angular={self.max_angular:.2f} rad/s'
        )

    def _read_input_buffer(self):
        while select.select([sys.stdin], [], [], 0.0)[0]:
            chunk = os.read(sys.stdin.fileno(), 128)
            if not chunk:
                break
            self.input_buffer += chunk.decode(errors='ignore')
            if len(chunk) < 128:
                break

    def _drain_keys(self):
        keys = []
        while self.input_buffer:
            first_char = self.input_buffer[0]

            if first_char == '\x1b':
                if len(self.input_buffer) < 3:
                    break
                if self.input_buffer[1] == '[' and self.input_buffer[2] in 'ABCD':
                    keys.append('\x1b[' + self.input_buffer[2])
                    self.input_buffer = self.input_buffer[3:]
                    continue

                # Ignore incomplete or unsupported escape sequences.
                self.input_buffer = self.input_buffer[1:]
                continue

            keys.append(first_char)
            self.input_buffer = self.input_buffer[1:]
        return keys

    def _clamp(self, value, limit):
        return max(min(value, limit), -limit)

    def _approach(self, current, target, max_delta):
        if current < target:
            return min(current + max_delta, target)
        return max(current - max_delta, target)

    def _apply_key(self, key):
        now = self.get_clock().now()

        if key == '\x1b[A':  # Up arrow
            self.linear_intent = 1.0
            self.last_linear_key_time = now
        elif key == '\x1b[B':  # Down arrow
            self.linear_intent = -1.0
            self.last_linear_key_time = now
        elif key == '\x1b[D':  # Left arrow
            self.angular_intent = 1.0
            self.last_angular_key_time = now
        elif key == '\x1b[C':  # Right arrow
            self.angular_intent = -1.0
            self.last_angular_key_time = now
        elif key in (' ', 's'):
            self.linear_intent = 0.0
            self.angular_intent = 0.0
            self.linear = 0.0
            self.angular = 0.0
        elif key in ('q', '\x03'):  # q or Ctrl+C
            self.get_logger().info('Quit requested. Stopping teleop.')
            # Exit through the shared shutdown path in main().
            raise KeyboardInterrupt

    def _update_intents_from_timeout(self):
        now = self.get_clock().now()
        linear_dt = (now - self.last_linear_key_time).nanoseconds / 1e9
        angular_dt = (now - self.last_angular_key_time).nanoseconds / 1e9

        if linear_dt > self.key_timeout:
            self.linear_intent = 0.0
        if angular_dt > self.key_timeout:
            self.angular_intent = 0.0

    def _update_smoothed_cmd(self):
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        self.last_update_time = now

        target_linear = self.linear_intent * self.max_linear
        target_angular = self.angular_intent * self.max_angular

        linear_rate = self.linear_accel if self.linear_intent != 0.0 else self.linear_brake
        angular_rate = self.angular_accel if self.angular_intent != 0.0 else self.angular_brake

        linear_delta = linear_rate * dt
        angular_delta = angular_rate * dt
        self.linear = self._approach(self.linear, target_linear, linear_delta)
        self.angular = self._approach(self.angular, target_angular, angular_delta)

    def _publish_cmd_vel(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.cmd_vel_pub.publish(msg)

    def _on_timer(self):
        # Read every pending key event before updating the command state.
        self._read_input_buffer()
        for key in self._drain_keys():
            self._apply_key(key)

        # Clear the driving intent when key-repeat stops.
        self._update_intents_from_timeout()

        # Smooth the command and publish it at a fixed rate.
        self._update_smoothed_cmd()
        self._publish_cmd_vel()


def main():
    if not sys.stdin.isatty():
        print('keyboard_teleop requires an interactive terminal.')
        return

    original_tty_settings = termios.tcgetattr(sys.stdin)

    rclpy.init()
    tty.setraw(sys.stdin.fileno())
    node = KeyboardTeleop()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = Twist()
        node.cmd_vel_pub.publish(stop_msg)
        node.destroy_node()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original_tty_settings)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
