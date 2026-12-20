#!/usr/bin/env python3
"""LATERITE GAME CONTROLLER - drive the rover like a game (hold several keys at once).
DRIVE  W/Up fwd  S/Down reverse  A/Left left  D/Right right  (W+A, S+D ... combine)
       SHIFT boost  SPACE brake  1..5 gears  +/- speed  [ ] turn rate
ARM    R/F shoulder  T/G elbow  Y/H wrist  O open  P close  7 stow  8 ready  9 pick
ESC quit. Gamepad: left stick drives, RB boost, A brake."""
import math
import threading
import time

import pygame
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

CMD_TOPIC = '/laterite_drive_controller/cmd_vel'
GEARS = {1: 0.5, 2: 1.0, 3: 1.5, 4: 2.2, 5: 3.0}
SPEED_MAX, TURN_MAX = 3.0, 3.0
ACCEL, TURN_ACCEL = 3.0, 8.0
ARM = ['arm_shoulder_joint', 'arm_elbow_joint', 'arm_wrist_joint']
FINGERS = ['arm_finger_left_joint', 'arm_finger_right_joint']
LIMITS = [(-1.57, 2.0), (-2.4, 2.3), (-1.6, 1.6)]
POSES = {'stow': (-0.85, 1.43, 0.0), 'ready': (0.35, 0.75, 0.25), 'pick': (1.159, 0.140, 0.532)}
ARM_RATE = 0.8


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Rover(Node):
    def __init__(self):
        super().__init__('laterite_game')
        self.cmd = self.create_publisher(TwistStamped, CMD_TOPIC, 10)
        self.arm = self.create_publisher(JointTrajectory, '/laterite_arm_controller/joint_trajectory', 10)
        self.grip = self.create_publisher(JointTrajectory, '/laterite_gripper_controller/joint_trajectory', 10)
        self.create_subscription(Odometry, '/laterite_drive_controller/odom', self.odom_cb, 10)
        self.create_subscription(Imu, '/laterite_imu', self.imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.v_meas = 0.0
        self.heading = None
        self.joints = {}
        self.lock = threading.Lock()

    def odom_cb(self, m):
        self.v_meas = m.twist.twist.linear.x

    def imu_cb(self, m):
        self.heading = yaw_of(m.orientation)

    def js_cb(self, m):
        with self.lock:
            for n, p in zip(m.name, m.position):
                self.joints[n] = p

    def drive(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.cmd.publish(msg)

    def traj(self, pub, names, pos, secs):
        msg = JointTrajectory()
        msg.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in pos]
        pt.time_from_start = Duration(sec=int(secs), nanosec=int((secs % 1) * 1e9))
        msg.points = [pt]
        pub.publish(msg)

    def arm_now(self):
        with self.lock:
            return [self.joints.get(n) for n in ARM]


def approach(cur, target, rate, dt):
    step = rate * dt
    return target if abs(target - cur) <= step else cur + math.copysign(step, target - cur)


def main():
    rclpy.init()
    node = Rover()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    pygame.init()
    screen = pygame.display.set_mode((560, 330))
    pygame.display.set_caption('Laterite Rover Controller - click here, then hold the keys')
    font = pygame.font.SysFont(None, 26)
    big = pygame.font.SysFont(None, 40)
    clock = pygame.time.Clock()
    pygame.joystick.init()
    pad = pygame.joystick.Joystick(0) if pygame.joystick.get_count() else None
    if pad:
        pad.init()
    speed, turn = GEARS[3], 1.5
    lin = ang = 0.0
    last_active = 0.0
    arm_target = None
    last_arm_pub = 0.0
    note, note_t = '', 0.0
    running = True
    try:
        while running:
            dt = clock.tick(30) / 1000.0
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    k = e.key
                    if k == pygame.K_ESCAPE:
                        running = False
                    elif pygame.K_1 <= k <= pygame.K_5:
                        speed = GEARS[k - pygame.K_0]
                    elif k in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        speed = min(SPEED_MAX, round(speed + 0.25, 2))
                    elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        speed = max(0.2, round(speed - 0.25, 2))
                    elif k == pygame.K_RIGHTBRACKET:
                        turn = min(TURN_MAX, round(turn + 0.25, 2))
                    elif k == pygame.K_LEFTBRACKET:
                        turn = max(0.3, round(turn - 0.25, 2))
                    elif k == pygame.K_o:
                        node.traj(node.grip, FINGERS, [0.035, 0.035], 1.0); note, note_t = 'gripper OPEN', time.time()
                    elif k == pygame.K_p:
                        node.traj(node.grip, FINGERS, [0.0, 0.0], 1.0); note, note_t = 'gripper CLOSE', time.time()
                    elif k in (pygame.K_7, pygame.K_8, pygame.K_9):
                        name = {pygame.K_7: 'stow', pygame.K_8: 'ready', pygame.K_9: 'pick'}[k]
                        node.traj(node.arm, ARM, POSES[name], 2.5)
                        arm_target = list(POSES[name])
                        note, note_t = f'arm -> {name}', time.time()
            keys = pygame.key.get_pressed()
            fwd = keys[pygame.K_w] or keys[pygame.K_UP]
            rev = keys[pygame.K_s] or keys[pygame.K_DOWN]
            left = keys[pygame.K_a] or keys[pygame.K_LEFT]
            right = keys[pygame.K_d] or keys[pygame.K_RIGHT]
            boost = keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]
            brake = keys[pygame.K_SPACE]
            v = SPEED_MAX if boost else speed
            t_lin = (int(fwd) - int(rev)) * v
            t_ang = (int(left) - int(right)) * turn
            if pad:
                ax_y = -pad.get_axis(1)
                ax_x = -pad.get_axis(0)
                if abs(ax_y) > 0.12 or abs(ax_x) > 0.12:
                    pb = pad.get_numbuttons() > 5 and pad.get_button(5)
                    t_lin = (ax_y if abs(ax_y) > 0.12 else 0.0) * (SPEED_MAX if pb else speed)
                    t_ang = (ax_x if abs(ax_x) > 0.12 else 0.0) * turn
                if pad.get_numbuttons() > 0 and pad.get_button(0):
                    brake = True
            if brake:
                t_lin = t_ang = 0.0
                lin, ang = approach(lin, 0.0, ACCEL * 2.5, dt), approach(ang, 0.0, TURN_ACCEL * 2, dt)
            else:
                lin, ang = approach(lin, t_lin, ACCEL, dt), approach(ang, t_ang, TURN_ACCEL, dt)
            now = time.time()
            if lin != 0.0 or ang != 0.0 or t_lin or t_ang:
                last_active = now
            if now - last_active < 0.5:
                node.drive(lin, ang)
            arm_keys = [(pygame.K_r, pygame.K_f), (pygame.K_t, pygame.K_g), (pygame.K_y, pygame.K_h)]
            moving = [(-1 if keys[u] else 0) + (1 if keys[d] else 0) for u, d in arm_keys]
            if any(moving):
                cur = node.arm_now()
                if None not in cur:
                    if arm_target is None:
                        arm_target = list(cur)
                    for i, m in enumerate(moving):
                        if m:
                            lo, hi = LIMITS[i]
                            arm_target[i] = min(hi, max(lo, arm_target[i] + m * ARM_RATE * dt))
                    if now - last_arm_pub > 0.1:
                        node.traj(node.arm, ARM, arm_target, 0.25)
                        last_arm_pub = now
            elif arm_target is not None and now - last_arm_pub > 3.0:
                arm_target = None
            screen.fill((40, 24, 18))
            held = ' '.join(n for n, on in (('FWD', fwd), ('REV', rev), ('LEFT', left), ('RIGHT', right),
                                            ('BOOST', boost), ('BRAKE', brake)) if on) or '-'
            gear = min(GEARS, key=lambda g: abs(GEARS[g] - speed))
            hd = f'{math.degrees(node.heading):.0f} deg' if node.heading is not None else '?'
            screen.blit(big.render(f'{node.v_meas:+.2f} m/s', True, (255, 190, 120)), (20, 18))
            lines = [f'command  lin {lin:+.2f} m/s   turn {ang:+.2f} rad/s',
                     f'gear {gear}  ({speed:.2f} m/s)   SHIFT boost {SPEED_MAX:.1f}   turn rate {turn:.2f}',
                     f'heading {hd}      keys: {held}' + ('      GAMEPAD' if pad else ''),
                     'W/S/A/D or arrows: drive (combine!)  SPACE brake  1-5 gears',
                     'Arm: R/F shoulder  T/G elbow  Y/H wrist  O open  P close',
                     '     7 stow  8 ready  9 pick        ESC quit']
            for i, s in enumerate(lines):
                screen.blit(font.render(s, True, (235, 225, 215)), (20, 70 + i * 32))
            if note and now - note_t < 2.0:
                screen.blit(font.render(note, True, (120, 230, 140)), (380, 26))
            pygame.display.flip()
    finally:
        for _ in range(5):
            try:
                node.drive(0.0, 0.0)
            except Exception:
                break
            time.sleep(0.05)
        pygame.quit()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
