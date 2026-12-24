# gnss_denied_fusion

`/odom` ve `/imu` verisini birleştirip `/odometry/filtered` ile
`odom → base_footprint` TF'ini yayınlayan füzyon paketi. Aynı arayüzle iki seçenek
vardır; aynı anda yalnızca biri TF yayınlamalıdır:

- `ekf.launch.py`: kendi EKF'imiz (`ekf.py` matematik, `ekf_node.py` ROS düğümü)
- `robot_localization.launch.py`: hazır paket, karşılaştırma ve yedek için

| Arayüz | Açıklama |
|---|---|
| `/odom` (girdi) | Yalnızca twist: vx, vyaw ve vy = 0 (yana kaymama kısıtı; kendi EKF'imizde hareket modelinin içinde) |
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
docker/run.sh exec ros2 launch gnss_denied_fusion ekf.launch.py
docker/run.sh exec ros2 run gnss_denied_fusion closure_report --ros-args -p csv:=/ws/loop.csv
docker/run.sh exec ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26
```

Rapor, robot 5 s durunca yazdırılır. `/ws`, ana sistemde `.foxy_ws/` klasörüdür.
Dropout testi: `odom_topic:=/faulted/odom imu_topic:=/faulted/imu`.

İki filtreyi aynı koşuda karşılaştırmak için `robot_localization` TF'siz ve başka
bir topic'le açılır, rapora iki topic de verilir:

```bash
docker/run.sh exec ros2 launch gnss_denied_fusion robot_localization.launch.py \
  output_topic:=/odometry/robot_localization publish_tf:=false
docker/run.sh exec ros2 run gnss_denied_fusion closure_report --ros-args \
  -p "filters:=['/odometry/robot_localization','/odometry/filtered']"
```

## Kendi EKF'imiz

Durum `[x, y, θ, v, ω]`. Tahmin adımı unicycle modeli, güncellemeler `/odom`
(vx, vyaw) ve `/imu` (ωz). Model, Jacobian ve Q/R gerekçeleri `ekf.py` ile
`ekf_node.py` yorumlarındadır.

- Durumda yanal hız olmadığı için vy = 0 ayrı bir ölçüm değildir; model bunu kesin
  olarak uygular. Ölçüm satırı eklense Jacobian'ı ve kazancı sıfır olurdu.
- Q, `robot_localization` ayarıyla aynıdır; R mesaj kovaryansından okunur.
- Filtre saatle değil ölçüm damgasıyla ilerler. Bu yüzden 10 Hz `/clock` ile bile
  50 Hz yayın yapar. Karşılığında `/odom` ve `/imu` birlikte kesilirse yayın da
  durur (`robot_localization` tahminle sürdürür); biri kesilirse devam eder.

## Sonuç: kendi EKF'imiz (loop rotası, 2026-12-24)

Profil başına bir canlı koşu, 0,26 m/s, arayüzsüz; iki filtre aynı koşuda aynı
veriyi aldı. Sütunların anlamı bir sonraki bölümde.

| Profil | Kaynak | Başlangıca uzaklık | Referansa hata | Yaw hatası |
|---|---|---:|---:|---:|
| normal | `/odom` | 4,362 m | 4,586 m | +0,351 rad |
| normal | robot_localization | 0,782 m | 0,556 m | −0,034 rad |
| normal | kendi EKF'imiz | 0,782 m | **0,556 m** | −0,034 rad |
| high_noise | `/odom` | 4,376 m | 4,565 m | +0,350 rad |
| high_noise | robot_localization | 0,727 m | 0,538 m | −0,034 rad |
| high_noise | kendi EKF'imiz | 0,727 m | **0,537 m** | −0,034 rad |

İki filtrenin aynı sonucu vermesi beklenir: girdiler, Q ve R aynıdır, kalan hata
da jiroskop verisinden gelir. Fark yayın hızındadır (50 Hz / 10 Hz); LiDAR
taramasının TF'i beklemesi en çok 0,022 s ölçüldü.

## İlk robot_localization koşusu (2026-12-24)

Profil başına ayrı bir canlı koşu, 0,26 m/s, arayüzsüz. "Referansa hata", başlangıç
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

## Bilinen sınırlama: robot_localization çıktısı 10 Hz

`frequency: 50` olmasına rağmen `/odometry/filtered` ve TF 10 Hz gelir, çünkü
filtre simülasyon zamanıyla çalışır ve `/clock` 10 Hz yayınlanır. 5 Hz LiDAR için
yeterlidir: tarama damgasındaki TF en geç 0,09 s sonra hazırdı (SLAM'in
`transform_timeout` değeri 0,2 s). Aynı nedenle `imu0_queue_size` 100'dür; her
adımda yaklaşık 20 IMU mesajı birikir.
