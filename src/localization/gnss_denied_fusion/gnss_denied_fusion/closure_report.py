"""Rota sonunda ham odometri ile filtrelerin kapanış hatasını raporlar.

`filters` parametresi, aynı koşuda karşılaştırılacak filtre topic'lerini listeler.

/ground_truth/odom burada YALNIZCA değerlendirme için dinlenir; bu düğüm hiçbir
şey yayınlamaz, dolayısıyla referans bilgisi filtreye geri dönmez.

Robot harekete geçtikten sonra `idle` saniye (simülasyon zamanı) duruyorsa rota
bitmiş sayılır. Demo segmentleri arasındaki duraklama 1 s'den kısadır.
"""

import csv
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(start, pose):
    """Pozu başlangıç pozunun çerçevesine taşır.

    Referans world çerçevesinde (-13, 0)'dan, kestirimler odom'da (0, 0)'dan
    başlar; hepsi kendi başlangıcına göre ifade edilince karşılaştırılabilir olur.
    """
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c*dx + s*dy, -s*dx + c*dy, wrap(pose[2] - start[2])


def closure(track, truth):
    """(başlangıca dönüş mesafesi, referansa göre bitiş hatası, yaw hatası).

    Robot gerçekte de tam başladığı yere dönmez. Bu yüzden asıl ölçüt, kestirilen
    bitiş ile referans bitiş arasındaki farktır; ilk değer tek başına yanıltabilir.
    """
    end, ref = relative(track[0], track[-1]), relative(truth[0], truth[-1])
    return (math.hypot(end[0], end[1]),
            math.hypot(end[0]-ref[0], end[1]-ref[1]),
            wrap(end[2]-ref[2]))


class ClosureReport(Node):
    def __init__(self):
        super().__init__('closure_report')
        self.idle = self.declare_parameter('idle', 5.0).value
        self.csv = self.declare_parameter('csv', '').value
        filters = self.declare_parameter('filters', ['/odometry/filtered']).value
        # Tablo satırı topic'in son parçasıyla adlandırılır.
        topics = {'truth': '/ground_truth/odom', 'odom': '/odom'}
        topics.update({topic.rsplit('/', 1)[-1]: topic for topic in filters})
        if len(topics) != len(filters) + 2:
            raise ValueError('Filtre topic adlarının son parçaları farklı olmalı')
        self.tracks = {key: [] for key in topics}
        self.length = 0.0
        self.last_motion = None
        for key, topic in topics.items():
            self.create_subscription(
                Odometry, topic, lambda msg, key=key: self.record(key, msg), 100)

    def record(self, key, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        track = self.tracks[key]
        if key == 'truth' and track:
            self.length += math.hypot(p.x-track[-1][0], p.y-track[-1][1])
            if (math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y) > .01
                    or abs(msg.twist.twist.angular.z) > .02):
                self.last_motion = stamp
        track.append((p.x, p.y, yaw, stamp))

    def finished(self):
        return (self.last_motion is not None
                and self.tracks['truth'][-1][3]-self.last_motion > self.idle)

    def report(self):
        truth = self.tracks['truth']
        if not all(self.tracks.values()):
            missing = [k for k, v in self.tracks.items() if not v]
            print('Rapor yok, veri gelmeyen kaynak: ' + ', '.join(missing))
            return False
        end = relative(truth[0], truth[-1])
        print('Referans: yol %.1f m, süre %.1f s, bitiş (%.3f, %.3f) m, yaw %.3f rad' %
              (self.length, truth[-1][3]-truth[0][3], *end))
        print('%-18s %18s %18s %14s' %
              ('kaynak', 'başlangıca uzaklık', 'referansa hata', 'yaw hatası'))
        for key in self.tracks:
            back, error, yaw = closure(self.tracks[key], truth)
            print('%-18s %16.3f m %16.3f m %10.4f rad' % (key, back, error, yaw))
        if self.csv:
            with open(self.csv, 'w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['source', 'stamp', 'x', 'y', 'yaw'])
                for key, track in self.tracks.items():
                    writer.writerows([key, t, x, y, yaw] for x, y, yaw, t in track)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ClosureReport()
    try:
        while rclpy.ok() and not node.finished():
            rclpy.spin_once(node, timeout_sec=.5)
    except KeyboardInterrupt:
        print('Rota bitmeden durduruldu; değerler kısmi.')
    done = node.report()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0 if done else 1
