# gnss_denied_fusion

`/odom` ve `/imu` verisini birleştirip `/odometry/filtered` ile
`odom → base_footprint` TF'ini yayınlayan füzyon paketi. Şu an hazır
`robot_localization` EKF'ini kullanır; kendi EKF/UKF düğümlerimiz aynı arayüzle
eklenecek.

| Arayüz | Açıklama |
|---|---|
| `/odom` (girdi) | Yalnızca twist: vx, vy (= 0, yana kaymama kısıtı), vyaw |
| `/imu` (girdi) | Yalnızca `angular_velocity.z` |
| `/odometry/filtered` (çıktı) | `nav_msgs/Odometry`, `odom → base_footprint` |
| `/tf` (çıktı) | `odom → base_footprint`; tek sahibi bu düğüm |

Kullanılmayanlar: `/imu` orientation, `/encoder/odom`, `/ground_truth/odom`.
Referansı yalnızca `closure_report` değerlendirme için dinler; bu düğüm yayın yapmaz.
İvme girdisi de kapalıdır; gerekçesi `config/robot_localization_ekf.yaml` içinde.

## Çalıştırma

Her komut ayrı terminalde, repo kökünden:

```bash
docker/run.sh colcon
docker/run.sh sim gui:=true rviz:=true publish_odom_tf:=false noise_profile:=normal
docker/run.sh exec ros2 launch gnss_denied_fusion robot_localization.launch.py
docker/run.sh exec ros2 run gnss_denied_fusion closure_report --ros-args -p csv:=/ws/loop.csv
docker/run.sh exec ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26
```

Rapor, robot 5 s durunca yazdırılır. `/ws`, ana sistemde `.foxy_ws/` klasörüdür.
Dropout testi: `odom_topic:=/faulted/odom imu_topic:=/faulted/imu`.

## Sonuç: loop rotası (2026-12-24)

Profil başına bir canlı koşu, 0,26 m/s, arayüzsüz. "Referansa hata", başlangıç
pozları hizalandıktan sonra kestirilen ve gerçek bitiş konumları arasındaki
uzaklıktır. Robot gerçekte de tam başladığı yere dönmediği için (0,17 / 0,15 m)
asıl ölçüt budur.

| Profil | Kaynak | Başlangıca uzaklık | Referansa hata | Yaw hatası |
|---|---|---:|---:|---:|
| normal | `/odom` | 4,376 m | 4,545 m | +0,349 rad |
| normal | `/odometry/filtered` | 0,662 m | **0,492 m** | −0,034 rad |
| high_noise | `/odom` | 4,372 m | 4,524 m | +0,348 rad |
| high_noise | `/odometry/filtered` | 0,658 m | **0,507 m** | −0,032 rad |

- Ham odometrinin hatası dönüşlerden gelir: tekerlek kayması her 90° dönüşte
  yaklaşık +0,087 rad ekler. Jiroskop kaymadan etkilenmez.
- Filtrede kalan hata jiroskop verisinin kendisindedir: jiroskop doğrudan integre
  edilince de −0,034 rad çıkar (dönülen açının yaklaşık %0,5'i, dönüşlerde birikir).
  Q/R ayarı bunu düzeltemez.
- Kapalı rotada bitiş hatası `high_noise` profilindeki %2 mesafe yanlılığını büyük
  ölçüde gizler (gidiş ve dönüş birbirini götürür). Bunun için ATE gerekir.

Aynı `normal` kaydı filtreye farklı girdilerle yeniden oynatıldı:

| Girdi | Referansa hata |
|---|---:|
| Seçilen ayar | 0,492 m |
| + IMU ax | 0,492 m |
| Tekerlek vyaw kapalı | 0,497 m |
| Jiroskop kapalı (yalnız tekerlek) | 4,544 m |

## Bilinen sınırlama: çıktı 10 Hz

`frequency: 50` olmasına rağmen `/odometry/filtered` ve TF 10 Hz gelir, çünkü
filtre simülasyon zamanıyla çalışır ve `/clock` 10 Hz yayınlanır. 5 Hz LiDAR için
yeterlidir: tarama damgasındaki TF en geç 0,09 s sonra hazırdı (SLAM'in
`transform_timeout` değeri 0,2 s). Aynı nedenle `imu0_queue_size` 100'dür; her
adımda yaklaşık 20 IMU mesajı birikir.
