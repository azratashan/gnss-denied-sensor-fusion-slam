"""Fixed warehouse presentation sequences, starting at the robot station."""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Metres and signed quarter turns. The return leg uses corridor 04.
ROUTES = {
    'short': [('drive', 1.0), ('turn', 1), ('drive', .65), ('turn', -1)],
    'loop': [('drive', 26), ('turn', 1), ('drive', 3.6), ('turn', 1)] * 2,
}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Demo(Node):
    def __init__(self):
        super().__init__('warehouse_demo')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.route = self.declare_parameter('route', 'short').value
        self.speed = self.declare_parameter('speed', .24).value
        if self.route not in ROUTES or not .05 <= self.speed <= .26:
            raise ValueError('route: short/loop, speed: 0.05–0.26 m/s')
        self.command = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.samples = {}
        self.active = False
        self.last_clock = (0., time.monotonic())

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def record(self, key, msg):
        stamp = msg.header.stamp
        self.samples[key] = (stamp.sec + stamp.nanosec*1e-9, time.monotonic())

    def odometry(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        self.x, self.y = pose.position.x, pose.position.y
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if not all(map(math.isfinite, (self.x, self.y, self.yaw))):
            raise RuntimeError('Geçersiz odometri')
        self.record('odom', msg)

    def scan(self, msg):
        front = [r for i, r in enumerate(msg.ranges)
                 if abs(wrap(msg.angle_min+i*msg.angle_increment)) <= .44]
        if not front or any(math.isnan(r) or r < msg.range_min for r in front):
            raise RuntimeError('Geçersiz ön tarama')
        self.distance = min(front)
        self.clearance = min(msg.ranges)
        self.record('scan', msg)

    def step(self):
        # Use wall time for the watchdog even when Gazebo pauses /clock.
        rclpy.spin_once(self, timeout_sec=.02)
        now = self.now()
        if self.count_publishers('/cmd_vel') > 1:
            raise RuntimeError('Başka bir /cmd_vel yayıncısı var')
        if now != self.last_clock[0]:
            self.last_clock = (now, time.monotonic())
        if self.active:
            if time.monotonic()-self.last_clock[1] > .75:
                raise RuntimeError('Simülasyon saati durdu')
            for key, (stamp, received) in self.samples.items():
                if not -.25 <= now-stamp <= .65 or time.monotonic()-received > .75:
                    raise RuntimeError('Veri zaman aşımı: ' + key)
            if self.distance < .55:
                raise RuntimeError('Ön engel: %.2f m' % self.distance)
            if self.clearance < .34:
                raise RuntimeError('Çevre açıklığı yetersiz')
        return now

    def send(self, linear=0., angular=0.):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.command.publish(msg)

    def segment(self, kind, amount):
        drive = kind == 'drive'
        # Allow for the stock simulated tyre scrub during in-place turns.
        target = amount if drive else amount * math.pi/2 * 1.0555
        x, y, yaw = self.x, self.y, self.yaw
        start = last_progress = last_command = self.now()
        best = abs(target)
        limit = 5 + (1.6*target/self.speed if drive else 6)
        while True:
            now = self.step()
            if now < start or now-start > limit or now-last_progress > 2:
                raise RuntimeError('Süre aşıldı veya ilerleme durdu')
            if now-last_command < .045:
                continue
            last_command = now
            error = wrap(self.yaw-yaw)
            remaining = target-(math.hypot(self.x-x, self.y-y) if drive else error)
            reached = remaining <= .008 if drive else abs(remaining) < .004
            if reached:
                break
            if abs(remaining) < best-.003:
                best, last_progress = abs(remaining), now
            if drive:
                self.send(min(self.speed, max(.035, 1.6*remaining)),
                          max(-.12, min(.12, -1.5*error)))
            else:
                self.send(angular=max(-.65, min(.65, 2.4*remaining)))
        self.send()
        while self.step()-now < .35:
            pass
        self.get_logger().info('%s tamamlandı, odom (%.3f, %.3f, %.3f)' %
                               (kind, self.x, self.y, self.yaw))

    def run(self):
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            now = self.step()
            if len(self.samples) == 2 and now > 0 and self.count_subscribers('/cmd_vel'):
                break
        else:
            raise RuntimeError('Sensörler, saat veya sürücü hazır değil')
        if math.hypot(self.x, self.y) > .05 or abs(self.yaw) > .03:
            raise RuntimeError('Başlangıç için depo simülasyonunu yeniden açın')
        self.active = True
        for kind, amount in ROUTES[self.route]:
            self.segment(kind, amount)
        self.get_logger().info('Demo tamamlandı')


def main(args=None):
    rclpy.init(args=args)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = Demo()
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().info('Demo iptal edildi')
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        if node.active and rclpy.ok():
            for _ in range(3):
                node.send()
                time.sleep(.04)
        node.destroy_node()
        rclpy.shutdown()
