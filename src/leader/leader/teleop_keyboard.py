#!/usr/bin/env python3
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

HELP = """
Control UGV (skid-steer 4 ruedas)
---------------------------
        q    w    e
        a    s    d
             x

  w/x : adelante / atrás
  a/d : girar a la izquierda / derecha
  q/e : avanzar girando
  s o espacio : parar

  CTRL-C para salir
"""

MOVE_KEYS = {
    'w': (1, 0),
    'x': (-1, 0),
    'a': (0, 1),
    'd': (0, -1),
    'q': (1, 1),
    'e': (1, -1),
    's': (0, 0),
    ' ': (0, 0),
}


class TeleopKeyboard(Node):

    def __init__(self):
        super().__init__('ugv_teleop_keyboard')
        self.linear_speed = self.declare_parameter('linear_speed', 0.5).value
        self.angular_speed = self.declare_parameter('angular_speed', 1.5).value
        self.cmd_vel_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10
        )

        self.linear = 0.0
        self.angular = 0.0

    def handle_key(self, key):
        if key in MOVE_KEYS:
            lin, ang = MOVE_KEYS[key]
            self.linear = lin * self.linear_speed
            self.angular = ang * self.angular_speed

    def publish_cmd_vel(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = self.linear
        msg.twist.angular.z = self.angular
        self.cmd_vel_pub.publish(msg)

    def status(self):
        return f'\rlineal {self.linear:+.2f} m/s | angular {self.angular:+.2f} rad/s'


def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    rclpy.init()
    node = TeleopKeyboard()
    old_settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = read_key(0.1)
            if key == '\x03':  # CTRL-C
                break
            node.handle_key(key)
            node.publish_cmd_vel()
            print(node.status(), end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.linear = node.angular = 0.0
        node.publish_cmd_vel()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()