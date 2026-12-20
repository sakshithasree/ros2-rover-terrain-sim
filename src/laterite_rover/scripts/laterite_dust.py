#!/usr/bin/env python3
"""
LATERITE DUST - makes the wheels throw red soil dust.

Reads wheel speeds (/joint_states) and the real turn rate (/laterite_imu) and turns the two
dust emitters on the rover (one per side) off / light / medium / heavy:
  * driving: dust grows with that side's wheel speed
  * skid turning / wheel slip: lots of extra dust (sides spinning against each other)
Started automatically by laterite_field.launch.py (dust:=false to switch it off).

It talks to Gazebo directly (gz.msgs.ParticleEmitter). It uses the gz-transport Python
bindings when they are installed, otherwise the `gz topic` command.
"""
import math
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

WHEEL_R = 0.1513
LEFT = ['wheel_rear_left_joint', 'wheel_mid_left_joint', 'wheel_front_left_joint']
RIGHT = ['wheel_rear_right_joint', 'wheel_mid_right_joint', 'wheel_front_right_joint']
TOPIC = '/model/{model}/link/rocker_{side}/particle_emitter/dust_{side}/cmd'
# level -> particles per second (0 = off)
LEVELS = [0, 14, 40, 95]


class GzSender:
    """Sends ParticleEmitter commands to Gazebo; python bindings if present, else the gz CLI."""
    def __init__(self, log):
        self.log = log
        self.pubs = {}
        self.mode = None
        try:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.particle_emitter_pb2 import ParticleEmitter
            self.gz_node, self.Msg, self.mode = GzNode(), ParticleEmitter, 'python'
        except Exception:
            if shutil.which('gz'):
                self.mode = 'cli'
        self.log(f'dust: talking to Gazebo via {self.mode or "NOTHING (gz not found) - dust disabled"}')

    def send(self, topic, rate):
        on = rate > 0
        if self.mode == 'python':
            if topic not in self.pubs:
                self.pubs[topic] = self.gz_node.advertise(topic, self.Msg)
                time.sleep(0.2)                       # let the subscriber connect
            msg = self.Msg()
            msg.emitting.data = on
            if on:
                msg.rate.data = float(rate)
            self.pubs[topic].publish(msg)
        elif self.mode == 'cli':
            payload = f'emitting: {{data: {"true" if on else "false"}}}' + (f' rate: {{data: {rate}}}' if on else '')
            threading.Thread(target=subprocess.run, daemon=True,
                             args=(['gz', 'topic', '-t', topic, '-m', 'gz.msgs.ParticleEmitter', '-p', payload],),
                             kwargs=dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)).start()


class Dust(Node):
    def __init__(self):
        super().__init__('laterite_dust')
        self.declare_parameter('model', 'laterite_rover')
        self.declare_parameter('gain', 1.0)            # >1 = more dust
        model = self.get_parameter('model').value
        self.gain = float(self.get_parameter('gain').value)
        self.topics = {s: TOPIC.format(model=model, side=s) for s in ('left', 'right')}
        self.vel = {}
        self.yaw_rate = 0.0
        self.level = {'left': -1, 'right': -1}
        self.last_sent = {'left': 0.0, 'right': 0.0}
        self.gz = GzSender(self.get_logger().info)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.create_subscription(Imu, '/laterite_imu', self.imu_cb, 10)
        self.create_timer(0.2, self.update)

    def js_cb(self, msg):
        for n, v in zip(msg.name, msg.velocity):
            self.vel[n] = v

    def imu_cb(self, msg):
        self.yaw_rate = msg.angular_velocity.z

    def side_speed(self, names):
        v = [self.vel.get(n) for n in names]
        v = [x for x in v if x is not None]
        return (sum(v) / len(v) * WHEEL_R) if v else 0.0

    def update(self):
        if self.gz.mode is None or not self.vel:
            return
        vl, vr = self.side_speed(LEFT), self.side_speed(RIGHT)
        # skid / scrub: sides turning against each other, or wheels spinning while the body doesn't turn
        scrub = abs(vr - vl) / 2.0
        # a normal skid turn scrubs at ~0.65 m per rad (0.815 m track x 1.6 / 2); anything above that = slipping
        slip = max(0.0, scrub - abs(self.yaw_rate) * 0.65)
        now = time.time()
        for side, v in (('left', vl), ('right', vr)):
            x = self.gain * (abs(v) + 0.9 * scrub + 1.5 * slip)
            lvl = 0 if x < 0.08 else 1 if x < 0.45 else 2 if x < 1.0 else 3
            # change level at most every 0.4 s (avoids flicker and command spam)
            if lvl != self.level[side] and now - self.last_sent[side] > 0.4:
                self.gz.send(self.topics[side], LEVELS[lvl])
                self.level[side] = lvl
                self.last_sent[side] = now


def main():
    rclpy.init()
    node = Dust()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for side in ('left', 'right'):
            node.gz.send(node.topics[side], 0)
        time.sleep(0.3)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
