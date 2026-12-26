"""EKF ile UKF'yi aynı rosbag kaydı üzerinde, zor senaryolarda karşılaştırır.

    ros2 run gnss_denied_fusion filter_scenarios /ws/bags/loop_normal

Kayıt doğrudan dosyadan okunur ve ölçümler damga sırasıyla iki filtreye verilir;
sonuç zamanlamadan etkilenmez, her çalıştırmada aynıdır. Referans yalnızca
değerlendirmede kullanılır.

Senaryolar:
  1. normal       : bütün veri, bilinen başlangıç
  2. imu kesintisi: /imu 90-150 s arasında yok (ilk iki dönüşü kapsar)
  3. yön belirsiz : başlangıç yönelimi σ = 30° ile bilinmiyor
Son tablo, mesafe gürültüsü kapalı ve açıkken NEES tutarlılığını verir.
"""

import argparse
import math
import sqlite3
from pathlib import Path

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

from gnss_denied_fusion.closure_report import relative
from gnss_denied_fusion.ekf import THETA, Ekf
from gnss_denied_fusion.ekf_node import variance
from gnss_denied_fusion.ukf import Ukf

IMU_GAP = (90.0, 150.0)
HEADING_SIGMA = math.radians(30)


def seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def load(folder):
    """Kaydı okur: ([(t, tür, değerler)], referans [(t, x, y, yaw)])."""
    files = sorted(Path(folder).glob('*.db3'))
    if len(files) != 1:
        raise SystemExit('Klasörde tek bir .db3 dosyası bekleniyor: %s' % folder)
    db = sqlite3.connect('file:%s?mode=ro' % files[0], uri=True)

    def read(topic, kind):
        rows = db.execute('select m.data from messages m join topics t on '
                          'm.topic_id = t.id where t.name = ?', (topic,))
        return [deserialize_message(row[0], kind) for row in rows]

    events, truth = [], []
    for m in read('/odom', Odometry):
        cov = m.twist.covariance
        events.append((seconds(m), 'wheel', (
            m.twist.twist.linear.x, m.twist.twist.angular.z,
            variance(cov[0], 1e-5), variance(cov[35], 1e-3))))
    for m in read('/imu', Imu):
        events.append((seconds(m), 'gyro', (
            m.angular_velocity.z, variance(m.angular_velocity_covariance[8], 4e-8))))
    for m in read('/ground_truth/odom', Odometry):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        truth.append((seconds(m), p.x, p.y,
                      math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    if not events or not truth:
        raise SystemExit('Kayıtta /odom, /imu veya /ground_truth/odom yok')
    events.sort(key=lambda e: e[0])
    truth.sort()
    start = events[0][0]
    return ([(t-start, kind, data) for t, kind, data in events],
            np.array([(t-start, *relative(truth[0][1:], p)) for t, *p in truth]))


def run(estimator, events, gap=None, heading_sigma=0.0):
    """Filtreyi kayıt boyunca çalıştırır; her /odom anında (t, s, P) saklar."""
    if heading_sigma:
        estimator.P[THETA, THETA] = heading_sigma**2
    now, history = events[0][0], []
    for t, kind, data in events:
        if kind == 'gyro' and gap and gap[0] <= t < gap[1]:
            continue
        estimator.predict(t-now)
        now = t
        if kind == 'gyro':
            estimator.update_gyro(*data)
        else:
            estimator.update_wheel(*data)
            history.append((t, estimator.state.copy(), estimator.P.copy()))
    return history


def nees(history, truth):
    """Konum NEES'i (d = 2): eᵀ·P⁻¹·e. Tutarlı bir filtrede ortalaması 2'dir.

    Çok büyükse filtre aşırı güvenli (P gerçek hatadan küçük), çok küçükse fazla
    temkinlidir.
    """
    result = []
    for t, s, P in history:
        e = s[:2] - [np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2)]
        result.append(e @ np.linalg.solve(P[:2, :2], e))
    return np.array(result)


def heading_truth(point, sigma, count=200001):
    """Yön belirsizken konumun gerçek dağılımı: (ortalama, kovaryans, örnekler).

    Başlangıç yönelimi δ kadar yanlışsa bütün rota başlangıç çevresinde δ döner.
    δ ~ N(0, σ²) için bu dönmüş konumlar doğrudan hesaplanır (referans çözüm).
    """
    delta = np.random.default_rng(14).normal(0, sigma, count)
    c, s = np.cos(delta), np.sin(delta)
    samples = np.column_stack([c*point[0]-s*point[1], s*point[0]+c*point[1]])
    return samples.mean(axis=0), np.cov(samples.T), samples


def main():
    parser = argparse.ArgumentParser(description='EKF / UKF senaryo karşılaştırması')
    parser.add_argument('bag', help='rosbag2 klasörü')
    parser.add_argument('--distance-noise', type=float, default=.01,
                        help='NEES tablosunda denenecek değer, m²/m')
    args = parser.parse_args()
    events, truth = load(args.bag)

    print('%-14s %-5s %14s %12s %14s %12s' % (
        'senaryo', '', 'bitiş hatası', 'yaw hatası', 'en büyük hata', 'son σ_yaw'))
    for name, gap in [('normal', None), ('imu kesintisi', IMU_GAP)]:
        ends = []
        for label, kind in [('EKF', Ekf), ('UKF', Ukf)]:
            history = run(kind(), events, gap)
            t = np.array([h[0] for h in history])
            s = np.array([h[1] for h in history])
            ref = np.column_stack([np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2)])
            error = np.hypot(*(s[:, :2]-ref).T)
            yaw = s[-1, THETA] - truth[-1, 3]
            ends.append(s[-1])
            print('%-14s %-5s %12.4f m %8.4f rad %12.4f m %8.4f rad' % (
                name, label, error[-1], math.atan2(math.sin(yaw), math.cos(yaw)),
                error.max(), math.sqrt(history[-1][2][THETA, THETA])))
        print('%-14s EKF-UKF bitiş farkı: %.4f m' % (
            '', math.hypot(*(ends[0]-ends[1])[:2])))

    # Yön belirsizliğinin etkisi uzaklıkla büyür; en uzak noktada karşılaştırılır.
    histories = [run(kind(), events, heading_sigma=HEADING_SIGMA) for kind in (Ekf, Ukf)]
    far = truth[np.argmax(np.hypot(truth[:, 1], truth[:, 2]))]
    mean, cov, samples = heading_truth(far[1:3], HEADING_SIGMA)
    print('\nyön belirsiz (σ = 30°), en uzak nokta: t = %.0f s, %.1f m' % (
        far[0], math.hypot(far[1], far[2])))
    print('%-14s %9s %9s %9s %9s %18s %12s' % (
        '', 'x (m)', 'y (m)', 'σ_x (m)', 'σ_y (m)', 'ortalama hatası', 'RMS hata'))
    rows = [('gerçek dağılım', mean, cov)]
    for label, history in zip(('EKF', 'UKF'), histories):
        _, s, P = min(history, key=lambda h: abs(h[0]-far[0]))
        rows.append((label, s[:2], P[:2, :2]))
    for label, m, P in rows:
        print('%-14s %9.2f %9.2f %9.2f %9.2f %16.2f m %10.2f m' % (
            label, m[0], m[1], math.sqrt(P[0, 0]), math.sqrt(P[1, 1]),
            math.hypot(*(m-mean)), math.sqrt(((samples-m)**2).sum(axis=1).mean())))

    print('\nNEES (d = 2, beklenen ortalama 2, tek örnek için %95 üst sınır 5,99)')
    print('%-5s %14s %10s %10s %10s %16s %14s' % (
        '', 'distance_noise', 'ortalama', 'ortanca', 'en büyük', 'sınır altında', 'bitiş hatası'))
    for label, kind in [('EKF', Ekf), ('UKF', Ukf)]:
        for k in (0.0, args.distance_noise):
            history = run(kind(distance_noise=k), events)
            values = nees(history, truth)
            print('%-5s %14g %10.2f %10.2f %10.2f %14.1f %% %12.4f m' % (
                label, k, values.mean(), np.median(values), values.max(),
                100*np.mean(values <= 5.991),
                math.hypot(*(history[-1][1][:2]-truth[-1, 1:3]))))
    return 0
