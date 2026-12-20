#!/usr/bin/env python3
"""
LATERITE ROVER DRIVE - type simple commands to drive the rover AND move the arm.

Run (with the simulation already running):
    source ~/laterite_rover_ws/install/setup.bash
    ros2 run laterite_rover laterite_drive.py

Commands:
    forward 2        drive forward 2 m        (forward = keep going until 'stop')
    back 1           drive backward 1 m       (back    = keep going until 'stop')
    left             skid-turn LEFT 90 deg on the spot
    left 45          skid-turn left 45 deg on the spot
    right            skid-turn RIGHT 90 deg on the spot
    right 30         skid-turn right 30 deg on the spot
    uturn            U-turn: spin 180 deg on the spot (to the left)
    uturn right      U-turn spinning to the right
    skid left        keep spinning left on the spot until 'stop'
    skid right       keep spinning right on the spot until 'stop'
    arc left 90      drive forward on a curve, turning left 90 deg
    arc right 90     drive forward on a curve, turning right 90 deg
    stop             stop
    manual           LIVE KEYBOARD DRIVING (W A S D, +/- speed, 1-5 gears, M to leave)

SPEED (range 0.1 .. 3.0 m/s, default 1.5):
    speed            show the set speed and the real measured speed
    speed 1.2        set driving speed in m/s
    faster / slower  +0.1 / -0.1 m/s          (also:  +  and  - )
    gear 1..5        1 = 0.5   2 = 1.0   3 = 1.5   4 = 2.2   5 = 3.0 m/s
    turnspeed 1.5    turning speed in rad/s   (range 0.2 .. 3.0, default 1.5)
    status           position, heading and real speed
    help             show this list
    quit             stop and exit
Short forms: f, b, l, r, u, s, q

ARM commands (angles in degrees, 0 = the pose exported from Fusion: link 1 upright,
forearm forward. POSITIVE = that part swings forward / down):
    arm stow         fold the arm over the chassis (use this while driving)
    arm ready        arm out in front, gripper level, ready to work
    arm pick         reach down to the ground in front of the rover
    arm carry        hold an object up, close to the rover
    arm up           straight up (the exported pose)
    arm 20 40 10     set shoulder, elbow, wrist together (degrees)
    shoulder 30      shoulder to 30 deg          shoulder up 10 / shoulder down 10
    elbow 45         elbow to 45 deg             elbow up 10    / elbow down 10
    wrist -20        wrist to -20 deg            wrist up 10    / wrist down 10
    open / close     open or close the gripper   (grip open, grip close)
    grip 50          gripper 50 % open
    grab             full pick-up: ready > open > pick > close > carry
    drop             put it down: pick > open > ready
    armspeed 40      arm speed in deg/s (default 30, max 60)
    joints           show all arm joint angles
    spawn table      put a 40 cm table in front of the rover   (also: spawn hammer / screwdriver / ratchet)
    pick             pick the tool up from the table           place = put it back
Limits: shoulder -90..+114, elbow -137..+131, wrist -91..+91 deg, fingers 0..35 mm
"""
import math
import os
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

CMD_TOPIC = '/laterite_drive_controller/cmd_vel'
ODOM_TOPIC = '/laterite_drive_controller/odom'
IMU_TOPIC = '/laterite_imu'
SPEED_MIN, SPEED_MAX = 0.1, 3.0          # m/s  (controller limit is 2.0)
TURN_MIN, TURN_MAX = 0.2, 3.0            # rad/s
GEARS = {1: 0.5, 2: 1.0, 3: 1.5, 4: 2.2, 5: 3.0}
ARM_TOPIC = '/laterite_arm_controller/joint_trajectory'
GRIP_TOPIC = '/laterite_gripper_controller/joint_trajectory'

ARM_JOINTS = ['arm_shoulder_joint', 'arm_elbow_joint', 'arm_wrist_joint']
FINGERS = ['arm_finger_left_joint', 'arm_finger_right_joint']
LIMITS = {'arm_shoulder_joint': (-1.57, 2.0), 'arm_elbow_joint': (-2.4, 2.3), 'arm_wrist_joint': (-1.6, 1.6)}
FINGER_OPEN = 0.035          # metres per finger
# preset poses (shoulder, elbow, wrist) in radians - checked to clear the chassis, wheels and ground
POSES = {
    'stow':  (-0.85, 1.43, 0.00),     # folded over the chassis, low centre of mass for driving
    'ready': (0.35, 0.75, 0.25),      # out in front, gripper level
    'pick':  (1.159, 0.140, 0.532),   # gripper pointing down, fingertips just above the ground ~1 m ahead
    'carry': (-0.30, 1.20, 0.60),     # object held up close to the rover
    'up':    (0.0, 0.0, 0.0),         # the exported pose
    'home':  (0.0, 0.0, 0.0),
}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class LateriteDrive(Node):
    def __init__(self):
        super().__init__('laterite_drive')
        self.pub = self.create_publisher(TwistStamped, CMD_TOPIC, 10)
        self.arm_pub = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.grip_pub = self.create_publisher(JointTrajectory, GRIP_TOPIC, 10)
        self.create_subscription(Odometry, ODOM_TOPIC, self.odom_cb, 10)
        self.create_subscription(Imu, IMU_TOPIC, self.imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.lin = 0.0
        self.ang = 0.0
        self.x = self.y = self.odom_yaw = None
        self.v_meas = 0.0                               # measured forward speed (odometry)
        self.imu_yaw = None
        self.joint_pos = {}
        self.lock = threading.Lock()
        self.create_timer(0.05, self.publish_cmd)      # 20 Hz keeps the drive controller alive

    # ---------------- callbacks
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            self.x, self.y, self.odom_yaw = p.x, p.y, yaw_of(msg.pose.pose.orientation)
            self.v_meas = msg.twist.twist.linear.x

    def imu_cb(self, msg):
        with self.lock:
            self.imu_yaw = yaw_of(msg.orientation)

    def joint_cb(self, msg):
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                self.joint_pos[n] = p

    # ---------------- drive
    def publish_cmd(self):
        now = time.time()
        if self.lin != 0.0 or self.ang != 0.0:
            self._last_active = now
        elif now - getattr(self, '_last_active', 0.0) > 0.5:
            return          # idle: stay silent so keyboard / teleop drivers are not overridden
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = self.lin
        msg.twist.angular.z = self.ang
        self.pub.publish(msg)

    def set(self, lin, ang):
        self.lin, self.ang = float(lin), float(ang)      # ROS needs floats, never ints

    def position(self):
        with self.lock:
            return self.x, self.y

    def heading(self):
        """True heading from the IMU (wheel odometry over-reports turns because the
        wheels slip during a skid turn). Falls back to odometry if no IMU."""
        with self.lock:
            if self.imu_yaw is not None:
                return self.imu_yaw, 'imu'
            return self.odom_yaw, 'odom'

    # ---------------- arm
    def joint(self, name):
        with self.lock:
            return self.joint_pos.get(name)

    def send_traj(self, pub, names, targets, seconds):
        msg = JointTrajectory()
        msg.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(t) for t in targets]
        pt.velocities = [0.0] * len(targets)
        sec = max(0.3, seconds)
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        msg.points = [pt]
        pub.publish(msg)


# ----------------------------------------------------------------------------- driving
def wait_ready(node, timeout=5.0):
    t0 = time.time()
    while node.position()[0] is None and time.time() - t0 < timeout:
        time.sleep(0.1)
    if node.position()[0] is None:
        print('  no odometry - is the simulation running and laterite_drive_controller active?')
        return False
    t0 = time.time()
    while node.heading()[1] != 'imu' and time.time() - t0 < 1.0:
        time.sleep(0.05)
    return True


def drive_distance(node, dist, speed):
    if not wait_ready(node):
        return
    x0, y0 = node.position()
    sign = 1.0 if dist >= 0 else -1.0
    target = abs(dist)
    node.set(sign * speed, 0.0)
    t_limit = time.time() + target / speed * 3 + 5
    best, t_best = 0.0, time.time()
    try:
        while time.time() < t_limit:
            x, y = node.position()
            done = math.hypot(x - x0, y - y0)
            if done >= target:
                break
            if done > best + 0.03:
                best, t_best = done, time.time()
            elif time.time() - t_best > 4.0:
                print('  rover is not moving (stuck?) - stopped')
                break
            time.sleep(0.02)
    finally:
        node.set(0.0, 0.0)
    x, y = node.position()
    print(f'  moved {math.hypot(x - x0, y - y0):.2f} m')


def turn(node, deg, turnspeed, forward=0.0):
    """Skid turn on the spot (forward=0) or an arc (forward>0). deg>0 = left."""
    if not wait_ready(node):
        return
    target = math.radians(abs(deg))
    sign = 1.0 if deg >= 0 else -1.0
    last, src = node.heading()
    turned = 0.0
    node.set(forward, sign * turnspeed)
    t_limit = time.time() + target / turnspeed * 4 + 6
    best, t_best = 0.0, time.time()
    slow_zone = math.radians(15)
    try:
        while time.time() < t_limit:
            yaw, _ = node.heading()
            turned += wrap(yaw - last) * sign
            last = yaw
            left = target - turned
            if left <= math.radians(1.5):
                break
            # slow down for the last 15 deg so it doesn't overshoot
            k = 1.0 if left > slow_zone else max(0.35, left / slow_zone)
            node.set(forward, sign * turnspeed * k)
            if turned > best + math.radians(2):
                best, t_best = turned, time.time()
            elif time.time() - t_best > 3.0:
                print('  rover is not turning (stuck on a rock / heap?) - stopped')
                break
            time.sleep(0.01)
    finally:
        node.set(0.0, 0.0)
    time.sleep(0.3)                                  # include the coast after stopping
    yaw, _ = node.heading()
    turned += wrap(yaw - last) * sign
    kind = 'arc' if forward else 'skid turn'
    print(f'  {kind} {"left" if sign > 0 else "right"} {math.degrees(turned):.0f} deg  (measured by {src})')


# ----------------------------------------------------------------------------- arm
def arm_ready_check(node, timeout=3.0):
    t0 = time.time()
    while node.joint(ARM_JOINTS[0]) is None and time.time() - t0 < timeout:
        time.sleep(0.05)
    if node.joint(ARM_JOINTS[0]) is None:
        print('  no arm joint states - is laterite_arm_controller running?  (ros2 control list_controllers)')
        return False
    return True


def show_joints(node, names=None, goal=None):
    names = names or ARM_JOINTS
    out = []
    for i, n in enumerate(names):
        p = node.joint(n)
        short = n.replace('arm_', '').replace('_joint', '')
        if p is None:
            out.append(f'{short}=?')
        elif goal:
            err = math.degrees(p - goal[i])
            out.append(f'{short}={math.degrees(p):.0f}' + ('' if abs(err) < 3 else f' (target {math.degrees(goal[i]):.0f})'))
        else:
            out.append(f'{short}={math.degrees(p):.0f}')
    print('  ' + '  '.join(out) + ' deg')


def move_arm(node, targets, deg_per_s):
    """targets: dict joint -> radians. Moves the given joints together and waits until done."""
    if not arm_ready_check(node):
        return
    names, goal, worst = [], [], 0.0
    for n, t in targets.items():
        lo, hi = LIMITS[n]
        if t < lo or t > hi:
            print(f'  {n.replace("arm_", "").replace("_joint", "")} limited to '
                  f'{math.degrees(min(max(t, lo), hi)):.0f} deg (range {math.degrees(lo):.0f}..{math.degrees(hi):.0f})')
            t = min(max(t, lo), hi)
        names.append(n)
        goal.append(t)
        worst = max(worst, abs(t - node.joint(n)))
    secs = worst / math.radians(deg_per_s) + 0.5
    node.send_traj(node.arm_pub, names, goal, secs)
    time.sleep(secs + 0.4)
    show_joints(node, names, goal)


def move_grip(node, fraction):
    if not arm_ready_check(node):
        return
    fraction = min(max(fraction, 0.0), 1.0)
    d = fraction * FINGER_OPEN
    node.send_traj(node.grip_pub, FINGERS, [d, d], 1.2)
    time.sleep(1.5)
    gap = sum(node.joint(f) or 0.0 for f in FINGERS) * 1000
    note = '' if fraction > 0 or gap < 2 else '  (holding something)'
    print(f'  gripper {fraction * 100:.0f} % open - finger gap {gap:.0f} mm{note}')


TOOLS_DIR = os.path.expanduser('~/laterite_rover_ws/tools_sdf')
SPAWN = {'table': (0.95, -0.037, 0.20), 'screwdriver': (0.95, -0.037, 0.42),
         'hammer': (0.95, -0.037, 0.42), 'ratchet': (0.95, -0.037, 0.42)}
HOVER = tuple(math.radians(a) for a in (30.0, 4.6, 70.3))
TABLE = tuple(math.radians(a) for a in (35.4, 15.8, 53.6))
_spawned = {}


def spawn_model(what):
    if what not in SPAWN:
        print('  use: spawn table | spawn screwdriver | spawn hammer | spawn ratchet')
        return
    path = os.path.join(TOOLS_DIR, what + '.sdf')
    if not os.path.exists(path):
        print(f'  {path} not found - create the tool files first')
        return
    k = _spawned.get(what, 0)
    _spawned[what] = k + 1
    name = what if k == 0 else f'{what}_{k}'
    x, y, z = SPAWN[what]
    print(f'  spawning {name} in front of the rover (rover must be at its start position)...')
    r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', path, '-name', name,
                        '-x', str(x), '-y', str(y), '-z', str(z)], capture_output=True, text=True, timeout=60)
    print(f'  {name} added' if r.returncode == 0 else '  spawn failed: ' + (r.stderr or r.stdout).strip()[-300:])


def pick_from_table(node, sp):
    steps = [('arm ready', POSES['ready'], sp), ('open', 'open', 0), ('hover above the tool', HOVER, sp),
             ('lower around the handle', TABLE, sp * 0.5), ('close', 'close', 0), ('lift', HOVER, sp * 0.5),
             ('arm carry', POSES['carry'], sp * 0.7)]
    run_steps(node, steps)


def place_on_table(node, sp):
    steps = [('hover above the table', HOVER, sp), ('lower', TABLE, sp * 0.5), ('open', 'open', 0),
             ('lift', HOVER, sp * 0.5), ('arm ready', POSES['ready'], sp)]
    run_steps(node, steps)


def run_steps(node, steps):
    for i, (label, target, sp) in enumerate(steps, 1):
        print(f'  {i}/{len(steps)} {label}')
        if target == 'open':
            move_grip(node, 1.0)
        elif target == 'close':
            move_grip(node, 0.0)
        else:
            move_arm(node, dict(zip(ARM_JOINTS, target)), sp)


def arm_command(node, cmd, rest, arm_speed):
    """Returns True if it was an arm command."""
    nums = []
    for p in rest:
        try:
            nums.append(float(p))
        except ValueError:
            pass
    words = [p for p in rest if not p.lstrip('-').replace('.', '', 1).isdigit()]
    joint_map = {'shoulder': 'arm_shoulder_joint', 'elbow': 'arm_elbow_joint', 'wrist': 'arm_wrist_joint'}

    if cmd == 'arm':
        if words and words[0] in POSES:
            print(f'  arm -> {words[0]}')
            move_arm(node, dict(zip(ARM_JOINTS, POSES[words[0]])), arm_speed)
        elif nums:
            move_arm(node, {j: math.radians(v) for j, v in zip(ARM_JOINTS, nums)}, arm_speed)
        elif words and words[0] in ('status', 'joints'):
            show_joints(node)
        else:
            print('  use: arm stow | ready | pick | carry | up    or   arm 20 40 10')
        return True
    if cmd in joint_map:
        j = joint_map[cmd]
        if not arm_ready_check(node):
            return True
        if words and words[0] in ('up', 'down') and nums:
            delta = math.radians(nums[0]) * (1 if words[0] == 'down' else -1)
            move_arm(node, {j: node.joint(j) + delta}, arm_speed)
        elif nums:
            move_arm(node, {j: math.radians(nums[0])}, arm_speed)
        else:
            print(f'  use: {cmd} 30   or   {cmd} up 10   or   {cmd} down 10')
        return True
    if cmd in ('open', 'close', 'grip', 'gripper', 'claw'):
        what = cmd if cmd in ('open', 'close') else (words[0] if words else None)
        if what == 'open':
            move_grip(node, 1.0)
        elif what == 'close':
            move_grip(node, 0.0)
        elif what == 'half':
            move_grip(node, 0.5)
        elif nums:
            move_grip(node, nums[0] / 100.0)
        else:
            print('  use: open | close | grip 50')
        return True
    if cmd == 'grab':
        print('  1/5 arm ready'); move_arm(node, dict(zip(ARM_JOINTS, POSES['ready'])), arm_speed)
        print('  2/5 open'); move_grip(node, 1.0)
        print('  3/5 arm pick'); move_arm(node, dict(zip(ARM_JOINTS, POSES['pick'])), arm_speed * 0.6)
        print('  4/5 close'); move_grip(node, 0.0)
        print('  5/5 arm carry'); move_arm(node, dict(zip(ARM_JOINTS, POSES['carry'])), arm_speed * 0.6)
        return True
    if cmd == 'drop':
        print('  1/3 arm pick'); move_arm(node, dict(zip(ARM_JOINTS, POSES['pick'])), arm_speed * 0.6)
        print('  2/3 open'); move_grip(node, 1.0)
        print('  3/3 arm ready'); move_arm(node, dict(zip(ARM_JOINTS, POSES['ready'])), arm_speed)
        return True
    if cmd == 'spawn':
        spawn_model(words[0] if words else '')
        return True
    if cmd in ('pick', 'place') and (not words or words[0] in ('tool', 'table')):
        if cmd == 'pick':
            pick_from_table(node, arm_speed)
        else:
            place_on_table(node, arm_speed)
        return True
    if cmd == 'joints':
        show_joints(node)
        fing = [node.joint(f) for f in FINGERS]
        if None not in fing:
            print(f'  finger gap {sum(fing) * 1000:.0f} mm')
        return True
    return False


# ----------------------------------------------------------------------------- speed
def gear_of(speed):
    return min(GEARS, key=lambda g: abs(GEARS[g] - speed))


def speed_text(node, st):
    return (f"set {st['speed']:.1f} m/s (gear {gear_of(st['speed'])})   "
            f"measured {node.v_meas:+.2f} m/s   turn {st['turn']:.1f} rad/s")


def set_speed(node, st, value):
    st['speed'] = round(min(max(value, SPEED_MIN), SPEED_MAX), 2)
    if node.lin != 0.0 and node.ang == 0.0:            # already driving straight: apply at once
        node.set(math.copysign(st['speed'], node.lin), 0.0)
    print(f"  speed {st['speed']:.1f} m/s  (gear {gear_of(st['speed'])}, range {SPEED_MIN}..{SPEED_MAX})")


MANUAL_HELP = '''  MANUAL DRIVING - keys act immediately (no Enter):
    W / Up      forward          S / Down   backward
    A / Left    skid-turn left   D / Right  skid-turn right
    Q / E       arc left / right forward    Z / C  arc left / right backward
    SPACE or X  stop
    + / -       faster / slower (0.1 m/s)   1..5  gears (0.5 1.0 1.5 2.2 3.0 m/s)
    [ / ]       turn slower / faster        H  this help
    M or Esc    leave manual mode'''


def manual_mode(node, st):
    import os
    import select
    import sys
    import termios
    import tty
    if not sys.stdin.isatty():
        print('  manual mode needs a real terminal')
        return
    print(MANUAL_HELP)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    motion = 'stopped'
    MOVES = {'w': 'forward', 's': 'backward', 'a': 'skid left', 'd': 'skid right',
             'q': 'arc left', 'e': 'arc right', 'z': 'back left', 'c': 'back right'}
    ARROWS = {'A': 'w', 'B': 's', 'C': 'd', 'D': 'a'}

    def apply():
        v, t = st['speed'], st['turn']
        cmd = {'stopped': (0, 0), 'forward': (v, 0), 'backward': (-v, 0), 'skid left': (0, t), 'skid right': (0, -t),
               'arc left': (v, 0.6 * t), 'arc right': (v, -0.6 * t), 'back left': (-v, -0.6 * t), 'back right': (-v, 0.6 * t)}
        node.set(*cmd[motion])

    try:
        tty.setcbreak(fd)
        attrs = termios.tcgetattr(fd)
        attrs[3] &= ~termios.ISIG                      # Ctrl+C = a key here, not a crash
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        last = 0.0
        while True:
            r, _, _ = select.select([fd], [], [], 0.1)
            leave = False
            if r:
                data = os.read(fd, 32).decode(errors='ignore')       # raw read: arrow keys arrive as ESC [ A
                keys, i = [], 0
                while i < len(data):
                    if data[i] == '\x1b':
                        if data[i + 1:i + 2] == '[' and i + 2 < len(data):
                            keys.append(ARROWS.get(data[i + 2], ''))
                            i += 3
                            continue
                        keys.append('esc')
                    else:
                        keys.append(data[i].lower())
                    i += 1
                for ch in keys:
                    if ch in ('m', 'esc', '\x03', '\x04'):
                        leave = True
                        break
                    if ch in MOVES:
                        motion = MOVES[ch]
                    elif ch in (' ', 'x'):
                        motion = 'stopped'
                    elif ch in ('+', '='):
                        st['speed'] = min(SPEED_MAX, round(st['speed'] + 0.1, 2))
                    elif ch in ('-', '_'):
                        st['speed'] = max(SPEED_MIN, round(st['speed'] - 0.1, 2))
                    elif ch and ch in '12345':
                        st['speed'] = GEARS[int(ch)]
                    elif ch == ']':
                        st['turn'] = min(TURN_MAX, round(st['turn'] + 0.1, 2))
                    elif ch == '[':
                        st['turn'] = max(TURN_MIN, round(st['turn'] - 0.1, 2))
                    elif ch == 'h':
                        print('\n' + MANUAL_HELP)
                if leave:
                    break
                apply()
            if time.time() - last > 0.2:
                h, _ = node.heading()
                hd = f'{math.degrees(h):4.0f}' if h is not None else '   ?'
                import shutil
                line = (f"[MANUAL] {motion:10s} set {st['speed']:.1f} m/s g{gear_of(st['speed'])}  "
                        f"real {node.v_meas:+.2f}  turn {st['turn']:.1f}  hdg {hd.strip()}")
                width = shutil.get_terminal_size((80, 20)).columns - 1
                sys.stdout.write('\r\x1b[K' + line[:width])       # one line, cleared, never wraps
                sys.stdout.flush()
                last = time.time()
    finally:
        node.set(0.0, 0.0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('\n  left manual mode (rover stopped)')


HELP = __doc__.split('Commands:')[1]


def main():
    rclpy.init()
    node = LateriteDrive()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    st = {'speed': GEARS[3], 'turn': 1.5}               # 0.9 m/s, 1.0 rad/s
    arm_speed = 30.0                                   # deg/s
    print('LATERITE ROVER DRIVE\nCommands:' + HELP)
    print('Ready. Type a command:')
    try:
        while True:
            parts = input('laterite> ').strip().lower().split()
            if not parts:
                continue
            cmd, rest = parts[0], parts[1:]
            word = rest[0] if rest and not rest[0].replace('.', '', 1).lstrip('-').isdigit() else None
            nums = [p for p in rest if p.replace('.', '', 1).lstrip('-').isdigit()]
            try:
                arg = float(nums[0]) if nums else None
            except ValueError:
                arg = None

            if cmd in ('q', 'quit', 'exit'):
                break
            elif cmd == 'armspeed' and arg is not None:
                arm_speed = max(5.0, min(arg, 60.0))
                print(f'  arm speed = {arm_speed:.0f} deg/s')
            elif arm_command(node, cmd, rest, arm_speed):
                pass
            elif cmd in ('manual', 'drive', 'keys', 'm'):
                manual_mode(node, st)
            elif cmd in ('faster', '+', 'fast'):
                set_speed(node, st, st['speed'] + 0.1 * (arg or 1))
            elif cmd in ('slower', '-', 'slow'):
                set_speed(node, st, st['speed'] - 0.1 * (arg or 1))
            elif cmd == 'gear':
                if arg is not None and int(arg) in GEARS:
                    set_speed(node, st, GEARS[int(arg)])
                else:
                    print('  gears: ' + '  '.join(f'{g}={v} m/s' for g, v in GEARS.items()))
            elif cmd in ('speed', 'maxspeed', 'minspeed') and arg is None:
                print(f"  {speed_text(node, st)}   (range {SPEED_MIN}..{SPEED_MAX} m/s)")
            elif cmd in ('s', 'stop'):
                node.set(0.0, 0.0)
                print('  stopped')
            elif cmd in ('f', 'forward', 'fwd', 'b', 'back', 'backward', 'reverse'):
                sign = 1 if cmd.startswith('f') else -1
                if arg is None:
                    node.set(sign * st['speed'], 0.0)
                    print(f"  driving at {st['speed']:.1f} m/s... type 'stop' to stop ('faster' / 'slower' work while driving)")
                else:
                    drive_distance(node, sign * arg, st['speed'])
            elif cmd in ('l', 'left', 'r', 'right'):
                sign = 1 if cmd.startswith('l') else -1
                turn(node, sign * (arg if arg is not None else 90.0), st['turn'])
            elif cmd in ('u', 'uturn', 'u-turn', 'uturnleft', 'uturnright'):
                sign = -1 if (word in ('right', 'r') or cmd.endswith('right')) else 1
                turn(node, sign * 180.0, st['turn'])
            elif cmd in ('skid', 'spin'):
                if word in ('left', 'l', 'right', 'r'):
                    sign = 1 if word.startswith('l') else -1
                    if arg is None:
                        node.set(0.0, sign * st['turn'])
                        print(f"  skidding {'left' if sign > 0 else 'right'}... type 'stop' to stop")
                    else:
                        turn(node, sign * arg, st['turn'])
                else:
                    print('  use: skid left   or   skid right   (optionally a number of degrees)')
            elif cmd == 'arc':
                if word in ('left', 'l', 'right', 'r'):
                    sign = 1 if word.startswith('l') else -1
                    turn(node, sign * (arg if arg is not None else 90.0), st['turn'] * 0.6, forward=st['speed'])
                else:
                    print('  use: arc left 90   or   arc right 90')
            elif cmd in ('speed', 'maxspeed') and arg is not None:
                set_speed(node, st, arg)
            elif cmd == 'turnspeed' and arg is not None:
                st['turn'] = round(max(TURN_MIN, min(arg, TURN_MAX)), 2)
                print(f"  turn speed {st['turn']:.1f} rad/s  (range {TURN_MIN}..{TURN_MAX})")
            elif cmd == 'status':
                x, y = node.position()
                h, src = node.heading()
                if x is None:
                    print('  no odometry yet')
                else:
                    print(f'  x={x:.2f} m  y={y:.2f} m  heading={math.degrees(h):.0f} deg ({src})')
                    print(f'  {speed_text(node, st)}')
            elif cmd == 'help':
                print('Commands:' + HELP)
            else:
                print("  unknown command - type 'help'")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        try:
            node.set(0.0, 0.0)
            if rclpy.ok():
                node.publish_cmd()
                time.sleep(0.2)
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        print('stopped.')


if __name__ == '__main__':
    main()
