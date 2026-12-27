"""RViz için üç iz yayınlar: ham odometri, EKF ve gerçek konum.

/ground_truth/odom burada YALNIZCA görselleştirme için dinlenir. Düğüm sadece
nav_msgs/Path yayınlar; TF ya da Odometry yayınlamadığı için referans bilgisi
hiçbir filtreye geri dönemez.

Neden üç iz de `odom` çerçevesinde?
Kestirimler zaten odom'da tanımlıdır. SLAM düzeltme yaptıkça map → odom değişir;
gerçek konum map'te, EKF odom'da çizilseydi SLAM'in düzeltmesi EKF'nin hatası
gibi görünürdü. Ortak çerçevede üç iz birlikte kayar, aralarındaki fark bozulmaz.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node

from gnss_denied_fusion.closure_report import relative


class Trail:
    """Bir kaynağın izi; noktalar `spacing` metrede bir seyreltilir."""

    def __init__(self, spacing, align=False):
        self.spacing = spacing
        self.align = align
        self.start = None      # ilk poz (x, y, yaw), kaynağın kendi çerçevesinde
        self.points = []
        self.latest = None

    def add(self, x, y, yaw):
        if self.start is None:
            self.start = (x, y, yaw)
        if self.align:
            # world → odom: ilk pozun tersiyle çarpılır. Yalnızca (-13, 0) ötelemesi
            # değil, varsa başlangıç yönü de çıkarılır.
            x, y, _ = relative(self.start, (x, y, yaw))
        self.latest = (x, y)
        if not self.points or math.dist(self.points[-1], self.latest) >= self.spacing:
            self.points.append(self.latest)

    def line(self):
        """Seyreltilmiş noktalar ve izin ucunun robotta kalması için son konum."""
        if self.latest is None or self.points[-1] == self.latest:
            return list(self.points)
        return self.points + [self.latest]


class PathNode(Node):
    def __init__(self):
        super().__init__('path_node')
        self.frame = self.declare_parameter('frame', 'odom').value
        spacing = self.declare_parameter('spacing', 0.05).value
        rate = self.declare_parameter('publish_rate', 5.0).value
        self.trails = {}
        # Topic adları görelidir ve launch dosyasından remap edilebilir.
        # Yalnızca gerçek konum hizalanır: kestirimler zaten (0, 0)'dan başlar ve
        # olası bir başlangıç hatasını gizlememek için olduğu gibi çizilir.
        for name, topic, align in [('odom', 'odom', False),
                                   ('ekf', 'odometry/filtered', False),
                                   ('ground_truth', 'ground_truth/odom', True)]:
            trail = Trail(spacing, align)
            self.trails[name] = (trail, self.create_publisher(Path, 'viz/path/' + name, 1))
            self.create_subscription(
                Odometry, topic,
                lambda msg, name=name, trail=trail: self.record(name, trail, msg), 50)
        self.create_timer(1.0/rate, self.publish)

    def record(self, name, trail, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        first = trail.start is None
        trail.add(p.x, p.y, yaw)
        if first and not trail.align and math.hypot(p.x, p.y) > .05:
            self.get_logger().warning(
                '%s izi (%.2f, %.2f) noktasından başlıyor: robot hareket ettikten sonra '
                'açıldıysa izler hizalı olmaz' % (name, p.x, p.y))

    def publish(self):
        # Üçü aynı anda yayınlanır ki map → odom değişince RViz'de birlikte kaysınlar.
        for trail, publisher in self.trails.values():
            path = Path()
            # Damga bilerek 0 ("en son TF"): böylece RViz, henüz gelmemiş bir
            # map → odom dönüşümünü beklemez.
            path.header.frame_id = self.frame
            for x, y in trail.line():
                pose = PoseStamped()
                pose.header.frame_id = self.frame
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            if path.poses:
                publisher.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = PathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
