"""
Keyboard teleop for kiapi_carla_bridge (replaces manual_control.py).

Reads raw terminal input (no pygame, works over SSH) and publishes
carla_msgs/CarlaEgoVehicleControl on /carla/<role_name>/vehicle_control_cmd.

Terminals only report key presses (with auto-repeat), not releases, so a key counts as
held while it was seen within `key_hold_time` seconds.
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from carla_msgs.msg import CarlaEgoVehicleControl

HELP = """
CARLA keyboard teleop
  W : throttle        S : brake
  A : steer left      D : steer right
  Space : hand brake  Q : toggle reverse
  Ctrl+C : quit
"""


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('carla_simple_teleop')
        self.role_name = self.declare_parameter('role_name', 'ego_vehicle').value
        rate = float(self.declare_parameter('rate', 20.0).value)
        self.max_throttle = float(self.declare_parameter('max_throttle', 0.8).value)
        self.throttle_rate = float(self.declare_parameter('throttle_rate', 1.0).value)
        self.brake_rate = float(self.declare_parameter('brake_rate', 2.0).value)
        self.steer_rate = float(self.declare_parameter('steer_rate', 1.5).value)
        self.steer_return_rate = float(self.declare_parameter('steer_return_rate', 3.0).value)
        self.key_hold_time = float(self.declare_parameter('key_hold_time', 0.5).value)

        topic = '/carla/{}/vehicle_control_cmd'.format(self.role_name)
        self.pub = self.create_publisher(CarlaEgoVehicleControl, topic, 10)

        self.throttle = 0.0
        self.brake = 0.0
        self.steer = 0.0
        self.reverse = False
        self.last_seen = {}
        self.last_update = time.monotonic()

        self.create_timer(1.0 / rate, self._on_timer)
        sys.stdout.write(HELP + 'publishing on {}\n'.format(topic))
        sys.stdout.flush()

    def _read_keys(self):
        now = time.monotonic()
        fd = sys.stdin.fileno()
        while select.select([fd], [], [], 0.0)[0]:
            chars = os.read(fd, 1024).decode(errors='ignore')
            if not chars:
                break
            for key in chars.lower():
                if key == 'q':
                    self.reverse = not self.reverse
                else:
                    self.last_seen[key] = now

    def _held(self, key, now):
        return now - self.last_seen.get(key, -1e9) < self.key_hold_time

    def _on_timer(self):
        self._read_keys()
        now = time.monotonic()
        dt = min(now - self.last_update, 0.2)
        self.last_update = now

        if self._held('w', now):
            self.throttle = min(self.max_throttle, self.throttle + self.throttle_rate * dt)
        else:
            self.throttle = max(0.0, self.throttle - 2.0 * self.throttle_rate * dt)

        if self._held('s', now):
            self.brake = min(1.0, self.brake + self.brake_rate * dt)
        else:
            self.brake = max(0.0, self.brake - 2.0 * self.brake_rate * dt)

        left = self._held('a', now)
        right = self._held('d', now)
        if left and not right:
            self.steer = max(-1.0, self.steer - self.steer_rate * dt)
        elif right and not left:
            self.steer = min(1.0, self.steer + self.steer_rate * dt)
        elif self.steer > 0.0:
            self.steer = max(0.0, self.steer - self.steer_return_rate * dt)
        else:
            self.steer = min(0.0, self.steer + self.steer_return_rate * dt)

        msg = CarlaEgoVehicleControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.throttle = self.throttle
        msg.brake = self.brake
        msg.steer = self.steer
        msg.hand_brake = self._held(' ', now)
        msg.reverse = self.reverse
        self.pub.publish(msg)

        sys.stdout.write('\rthrottle {:4.2f}  brake {:4.2f}  steer {:+5.2f}  hand_brake {:d}  {}   '.format(
            msg.throttle, msg.brake, msg.steer, msg.hand_brake, 'REVERSE' if msg.reverse else 'forward'))
        sys.stdout.flush()


def main(args=None):
    if not sys.stdin.isatty():
        sys.stderr.write('carla_simple_teleop needs an interactive terminal '
                         '(use "ros2 run kiapi_carla_bridge carla_simple_teleop")\n')
        sys.exit(1)

    old_attrs = termios.tcgetattr(sys.stdin)
    rclpy.init(args=args)
    node = None
    try:
        tty.setcbreak(sys.stdin.fileno())
        node = KeyboardTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)
        if node is not None:
            if rclpy.ok():
                node.pub.publish(CarlaEgoVehicleControl(brake=1.0))
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.stdout.write('\n')


if __name__ == '__main__':
    main()
