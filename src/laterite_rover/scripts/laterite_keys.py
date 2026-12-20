#!/usr/bin/env python3
"""LATERITE KEYS - drive with the keyboard while the GAZEBO WINDOW is selected.
Gazebo menu (top-right) -> Key Publisher must be added. Click the 3D view, then HOLD:
W/Up fwd, S/Down back, A/Left & D/Right skid-turn, Q/E arc fwd, Z/C arc back, SPACE/X stop,
1..5 gears (0.5 1.0 1.5 2.2 3.0 m/s), +/- speed, [ ] turn speed. Stops ~0.6 s after release."""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Int32

CMD_TOPIC = '/laterite_drive_controller/cmd_vel'
GEARS = {1: 0.5, 2: 1.0, 3: 1.5, 4: 2.2, 5: 3.0}
SPEED_MIN, SPEED_MAX = 0.2, 3.0
TURN_MIN, TURN_MAX = 0.3, 3.0
UP, DOWN, LEFT, RIGHT = 16777235, 16777237, 16777234, 16777236
MOVES = {ord('W'): (1, 0), UP: (1, 0), ord('S'): (-1, 0), DOWN: (-1, 0),
         ord('A'): (0, 1), LEFT: (0, 1), ord('D'): (0, -1), RIGHT: (0, -1),
         ord('Q'): (1, 0.6), ord('E'): (1, -0.6), ord('Z'): (-1, -0.6), ord('C'): (-1, 0.6)}
NAMES = {(1, 0): 'forward', (-1, 0): 'backward', (0, 1): 'skid left', (0, -1): 'skid right',
         (1, 0.6): 'arc left', (1, -0.6): 'arc right', (-1, -0.6): 'back left', (-1, 0.6): 'back right'}


class Keys(Node):
    def __init__(self):
        super().__init__('laterite_keys')
        self.declare_parameter('speed', 1.5)
        self.declare_parameter('turn', 1.5)
        self.declare_parameter('hold_timeout', 0.6)
        self.speed = float(self.get_parameter('speed').value)
        self.turn = float(self.get_parameter('turn').value)
        self.timeout = float(self.get_parameter('hold_timeout').value)
        self.move = (0, 0)
        self.last_key = 0.0
        self.last_active = 0.0
        self.pub = self.create_publisher(TwistStamped, CMD_TOPIC, 10)
        self.create_subscription(Int32, '/keyboard/keypress', self.key_cb, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info('Keyboard driving ready: click the Gazebo 3D view and hold W/A/S/D or the arrows')
        self.say()

    def say(self):
        self.get_logger().info(f'{NAMES.get(self.move, "stopped")}  speed {self.speed:.2f} m/s  turn {self.turn:.2f} rad/s')

    def key_cb(self, msg):
        k = msg.data
        if 97 <= k <= 122:
            k -= 32
        changed = False
        if k in MOVES:
            if MOVES[k] != self.move:
                self.move, changed = MOVES[k], True
            self.last_key = time.time()
        elif k in (32, ord('X'), ord('K')):
            self.move, changed = (0, 0), True
        elif ord('1') <= k <= ord('5'):
            self.speed, changed = GEARS[k - ord('0')], True
        elif k in (43, 61):
            self.speed, changed = min(SPEED_MAX, self.speed + 0.25), True
        elif k == 45:
            self.speed, changed = max(SPEED_MIN, self.speed - 0.25), True
        elif k == 93:
            self.turn, changed = min(TURN_MAX, self.turn + 0.25), True
        elif k == 91:
            self.turn, changed = max(TURN_MIN, self.turn - 0.25), True
        if changed:
            self.say()

    def tick(self):
        now = time.time()
        if self.move != (0, 0) and now - self.last_key > self.timeout:
            self.move = (0, 0)
            self.say()
        lin = float(self.move[0] * self.speed)
        ang = float(self.move[1] * self.turn)
        if lin != 0.0 or ang != 0.0:
            self.last_active = now
        elif now - self.last_active > 0.5:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = lin
        msg.twist.angular.z = ang
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Keys()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
