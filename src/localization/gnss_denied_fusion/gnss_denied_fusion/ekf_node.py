"""Kendi EKF'imizin ROS 2 düğümü; robot_localization ile aynı arayüz.

Girdi : odom (yalnızca twist), imu (yalnızca angular_velocity.z)
Çıktı : odometry/filtered ve odom → base_footprint TF'i

Topic isimleri görelidir, launch dosyasından ya da --ros-args -r ile değiştirilir.
/imu orientation, /encoder/odom ve /ground_truth/odom hiçbir yerde okunmaz.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from gnss_denied_fusion.ekf import (DEFAULT_DISTANCE_NOISE, DEFAULT_Q, OMEGA, THETA,
                                    V, X, Y, Ekf)

# Durumda olmayan eksenler (z, roll, pitch, vy ...) düzlem varsayımıyla sıfırdır.
# Kovaryansta 0 "bilinmiyor" diye yorumlanabildiği için küçük bir değer yazılır.
PLANAR_VARIANCE = 1e-6


def variance(message_value, fallback):
    """R: ölçüm gürültüsü, mesajın kendi kovaryansından alınır.

    Böylece noise_profile değişince R de kendiliğinden değişir. Normal profilde:
        /odom vx   1e-5 (m/s)²   → σ ≈ 0,003 m/s
        /odom vyaw 1e-3 (rad/s)² → σ ≈ 0,032 rad/s
        /imu  ωz   4e-8 (rad/s)² → σ = 0,0002 rad/s  (high_noise'da 4e-6)
    Tekerlek vyaw değeri gerçekçidir: dönüşte kayma yüzünden ölçülen fazlalık
    0,65 rad/s'nin yaklaşık %5,5'i, yani 0,036 rad/s'dir. Jiroskop çok daha küçük R
    taşıdığı için ω'yı o belirler; tekerlek vyaw /imu kesilince devreye girer.

    Mesaj 0 ya da geçersiz verirse (ROS'ta 0 = bilinmiyor) fallback kullanılır;
    R = 0 ölçüme sonsuz güvenmek olurdu.
    """
    return message_value if math.isfinite(message_value) and message_value > 0 else fallback


class EkfNode(Node):
    NAME = 'ekf_node'

    def __init__(self):
        super().__init__(self.NAME)
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        rate = self.declare_parameter('publish_rate', 50.0).value
        if not rate > 0:
            raise ValueError('publish_rate pozitif olmalı')
        self.period = 1.0/rate
        # Bu süreden daha geç gelen ölçüm atılır (s).
        self.max_delay = self.declare_parameter('max_delay', 0.1).value
        self.filter = self.make_filter(
            self.declare_parameter('process_noise', list(DEFAULT_Q)).value,
            self.declare_parameter('distance_noise', DEFAULT_DISTANCE_NOISE).value)
        self.stamp = None            # filtrenin bulunduğu an (s, ölçüm damgası)
        self.published = -math.inf

        self.output = self.create_publisher(Odometry, 'odometry/filtered', 10)
        self.tf = (TransformBroadcaster(self)
                   if self.declare_parameter('publish_tf', True).value else None)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(Imu, 'imu', self.on_imu, 200)

    def make_filter(self, q, distance_noise):
        """Filtre çekirdeği; UKF düğümü yalnızca bunu değiştirir."""
        return Ekf(q, distance_noise)

    def advance(self, header):
        """Filtreyi ölçüm anına ilerletir; ölçüm kullanılamayacaksa False döner.

        Zaman, düğümün saatinden değil mesaj damgasından alınır. /clock 10 Hz
        olduğu için saatle çalışan filtre 10 Hz'e düşer; damgayla çalışan düşmez.
        """
        stamp = header.stamp.sec + header.stamp.nanosec*1e-9
        if self.stamp is None:
            self.stamp = stamp
        if stamp < self.stamp - self.max_delay:
            self.get_logger().warning(
                'Ölçüm %.3f s geç geldi, atlandı (simülasyon yeniden açıldıysa '
                'filtreyi de yeniden başlatın)' % (self.stamp-stamp),
                throttle_duration_sec=5.0)
            return False
        # /odom ve /imu ayrı yollardan geldiği için sıra birkaç ms bozulabilir.
        # Az geciken ölçüm geri sarılmadan şimdiki duruma uygulanır: hız ölçümü
        # olduğu için birkaç ms'lik fark önemsizdir.
        if stamp > self.stamp:
            self.filter.predict(stamp-self.stamp)
            self.stamp = stamp
        return True

    def on_odom(self, msg):
        # msg.pose bilerek kullanılmaz: tekerlek hızlarının integralidir ve
        # dönüşlerdeki kaymanın birikmiş hatasını taşır.
        twist, cov = msg.twist.twist, msg.twist.covariance
        vx, vyaw = twist.linear.x, twist.angular.z
        if math.isfinite(vx) and math.isfinite(vyaw) and self.advance(msg.header):
            self.filter.update_wheel(vx, vyaw, variance(cov[0], 1e-5),
                                     variance(cov[35], 1e-3))
            self.publish()

    def on_imu(self, msg):
        # imu_link ile base_footprint arasında dönme yok; gövde z ekseni aynıdır.
        # İvme kullanılmaz: yanlılığı ve titreşimi bildirilen σ'nın çok üstünde.
        rate = msg.angular_velocity.z
        if math.isfinite(rate) and self.advance(msg.header):
            self.filter.update_gyro(
                rate, variance(msg.angular_velocity_covariance[8], 4e-8))
            self.publish()

    def publish(self):
        # Yarım ms pay, 5 ms'lik IMU adımlarında yuvarlama yüzünden atlamayı önler.
        if self.stamp - self.published < self.period - 5e-4:
            return
        self.published = self.stamp
        state, P = self.filter.state, self.filter.P
        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=round(self.stamp*1e9)).to_msg()
        msg.header.frame_id, msg.child_frame_id = self.odom_frame, self.base_frame
        msg.pose.pose.position.x = float(state[X])
        msg.pose.pose.position.y = float(state[Y])
        # Yalnızca z ekseni etrafında dönme: q = (0, 0, sin(θ/2), cos(θ/2))
        msg.pose.pose.orientation.z = math.sin(state[THETA]/2)
        msg.pose.pose.orientation.w = math.cos(state[THETA]/2)
        msg.twist.twist.linear.x = float(state[V])
        msg.twist.twist.angular.z = float(state[OMEGA])
        msg.pose.covariance = ros_covariance(P, {0: X, 1: Y, 5: THETA})
        msg.twist.covariance = ros_covariance(P, {0: V, 5: OMEGA})
        self.output.publish(msg)
        if self.tf:
            tf = TransformStamped()
            tf.header, tf.child_frame_id = msg.header, msg.child_frame_id
            tf.transform.translation.x = msg.pose.pose.position.x
            tf.transform.translation.y = msg.pose.pose.position.y
            tf.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(tf)


def ros_covariance(P, axes):
    """5x5 P'den ROS'un 6x6 (x, y, z, roll, pitch, yaw) satır dizisini kurar."""
    result = [0.0]*36
    for i in range(6):
        result[7*i] = PLANAR_VARIANCE
    for i, a in axes.items():
        for j, b in axes.items():
            result[6*i+j] = float(P[a, b])
    return result


def run(node_class, args=None):
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    run(EkfNode, args)
