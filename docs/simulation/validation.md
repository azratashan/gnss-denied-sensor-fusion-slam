# Teknik doğrulama simülasyonu

Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11, gazebo_ros_pkgs 3.5.3,
turtlebot3_gazebo 2.2.3 ve turtlebot3_description 2.1.1 ile denendi.
Repo kökünden çalıştırın. Derleme çıktıları simulation/ altında yok sayılır.

```bash
source /opt/ros/foxy/setup.bash
cd simulation
colcon build --base-paths . --executor sequential
source install/setup.bash
ros2 launch gnss_denied_simulation validation.launch.py gui:=true
```

Sunucu tek başına çalışacaksa gui:=true seçeneğini kaldırın.
Durdurmak için Ctrl+C kullanın. SDF veya launch değiştikten sonra yeniden derleyin.
Launch, kurulu Waffle ve Waffle Pi mesh yollarını çözer ve kullanılan dünyayı
ROS launch günlük dizinine yazar. Dünya dosyasını tek başına açmak robotu yüklemez.

İkinci terminalde klavye kontrolü için aşağıdaki komutları çalıştırın.

```bash
source /opt/ros/foxy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
ros2 run turtlebot3_teleop teleop_keyboard
```

## Veri sınırları

- Diff drive, odometry_source=0 ile tekerlek eklem hızlarından düzlemsel
  /encoder/odom üretir. wheel_measurement tek /odom ve odometri TF yayıncısıdır. Encoder kuantalaması modellenmez. Varsayılan TF
  odom → base_footprint dönüşümüdür. Başka bir yayıncı bu dönüşümü
  üstlendiğinde publish_odom_tf:=false kullanın. /odom yayını sürer.
- P3D, aynı base_footprint linkinin world içindeki 3B pozunu
  /ground_truth/odom üzerinden verir. Ek TF yoktur. Düzlemsel karşılaştırma
  için x, y ve yaw kullanın ve başlangıç pozlarını hizalayın. Referansta
  yaklaşık 8 mm z ofseti ve küçük eğimler görüldü.
- Yalnızca değerlendirme için /ground_truth/odom kullanın. Doğrulama
  dünyasındaki /gazebo/model_states ve /gazebo/link_states da gerçek
  durum içerir. Bunları konum kestirimine bağlamayın.
- robot_state_publisher simülasyon zamanı kullanır. Diğer ROS düğümlerinde
  de use_sim_time:=true seçin. Frekansları mesaj zaman damgalarıyla ölçün.

## IMU uyarısı

/imu içindeki orientation dünya referanslıdır. Dönüş sonunda quaternion
z bileşeni IMU için 0.56378, P3D için 0.56372 ölçüldü. SDF'de yönelim için
bağımsız bir hata modeli yoktur. Bu alanı filtreye vermek simülatörün
ideal yönelim bilgisini sızdırabilir. Filtre girişinde orientation alanını
devre dışı bırakın. Kaynak mesaj değiştirilmedi.

Foxy sensor_msgs/msg/Imu tanımına göre sıfır orientation_covariance
belirsizliğin bilinmediği anlamına gelir. Ölçülen açısal hız kovaryansı
köşegenleri 4e-8 (rad/s)², doğrusal ivme köşegenleri 2.89e-4 (m/s²)².
İvmede yerçekimi ve fizik motoru kaynaklı titreşimler görülebilir.

## Kısa kontrol

Boş zeminde önce 0.15 m/s ile 2 s ilerleyin, durun, ardından 0.6 rad/s
ile 2 s dönüp durun. Her iki pozun ilerleme ve dönüş yönünü karşılaştırın.
Yalnızca doğrulama dünyasında /gazebo/set_entity_state ile
turtlebot3_waffle_pi modelini world içinde P3D pozundan x yönünde 2 m
öteye alın. Diğer poz bileşenlerini koruyun ve hızı sıfırlayın.
Referans x yaklaşık 2 m sıçramalı, /odom sabit kalmalı. /joint_states
ile tekerleklerin kayda değer hareket yapmadığını kontrol edin.

## Kurulum ve arayüzler

Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11, gazebo_ros_pkgs,
turtlebot3_gazebo, turtlebot3_description, robot_state_publisher,
tf2_ros, rclpy, colcon, Python YAML ve Tk gerekir. Görselleştirme için
rviz2, özgün klavye aracı için turtlebot3_teleop kullanılır.
[Depo kurulumu](warehouse.md) ve [manuel sürüş, kamera ve demo](amr.md).

| Konu | ROS 2 mesajı | Yaklaşık Hz |
|---|---|---:|
| /scan | sensor_msgs/msg/LaserScan | 5 |
| /imu | sensor_msgs/msg/Imu | 200 |
| /encoder/odom, /odom, /ground_truth/odom | nav_msgs/msg/Odometry | 29,41 |
| /joint_states | sensor_msgs/msg/JointState | 29,41 |
| /camera/image_raw | sensor_msgs/msg/Image | hedef 30 |
| /camera/camera_info | sensor_msgs/msg/CameraInfo | görüntüye bağlı |
| /cmd_vel | geometry_msgs/msg/Twist | manuel hedef 40 |
| /tf, /tf_static | tf2_msgs/msg/TFMessage | dinamik / sabit |
| /clock | rosgraph_msgs/msg/Clock | 10 |

Sensörler, odometri, /cmd_vel ve dinamik TF için Reliable ve Volatile,
sabit TF ve /clock için Reliable ve Transient Local kullanılır.
robot_state_publisher robot içi dönüşümleri sağlar. Dropout çalışmasında
/scan, /imu ve /odom kaynaklarını ayrı bir düğümde /faulted/... konularına
aktararak tüketicileri yeniden eşleyin. Ham encoder ve referansı filtreye
bağlamayın. Referans ve orijinal konu yayıncılarını değiştirmeyin.

## Ölçüm profilleri

Başlatırken noise_profile:=normal (varsayılan), ideal veya high_noise seçin.
config/sensor_profiles.yaml değişirse yeniden derleyip başlatın.

| Profil | LiDAR σ (m) | Jiroskop σ (rad/s) | İvme σ (m/s²) | Mesafe yanlılığı |
|---|---:|---:|---:|---:|
| ideal | 0 | 0 | 0 | 0 |
| normal | 0,01 | 0,0002 | 0,017 | 0 |
| high_noise | 0,05 | 0,002 | 0,085 | +%2 |

Bunlar deneysel değerlerdir. Normal profilde mevcut demo davranışı korunur.
Doğal kayma ve fizik titreşimleri ideal profilde de bulunur. Sıfırdan
başlayan encoder x/y konumu ve doğrusal hızına 1 + wheel_bias çarpanı
uygulanır. Düz hatta hata mesafeyle büyür, geri dönüşte azalabilir.
Yönelim değişmez. Bu sistematik hata rastgele yürüyüş değildir.
P3D'ye ek gürültü verilmez. Kamera gürültüsü profillerden bağımsızdır.

## EKF ile entegrasyon ve TF sahipliği

- EKF girdileri: /odom (yalnızca twist, isteğe bağlı konum), /imu (yalnızca
  angular_velocity ve linear_acceleration; orientation kullanılmaz).
- EKF `odom → base_footprint` dönüşümünü yayınlayacaksa simülasyonu
  `publish_odom_tf:=false` ile açın. Aksi halde wheel_measurement bu
  dönüşümü yayınlar. İki yayıncı aynı anda bulunmamalıdır.
- /ground_truth/odom çerçevesi `world`, çocuk çerçevesi `base_footprint`tır.
  TF yayınlanmaz. Robot world içinde (-13, 0) m'de başlar, /odom (0, 0)'da.
- Frame ve zaman: /scan `base_scan`, /imu `imu_link`, kamera
  `camera_rgb_optical_frame`. Tüm damgalar simülasyon zamanıdır
  (`use_sim_time:=true`).
- Dropout için /scan, /imu ve /odom kaynak konularını değiştirmeyin.
  Kesintiyi ayrı bir düğümle /faulted/... konularına aktarıp tüketicileri
  yeniden eşleyin. Sensör konularında Reliable QoS yayınlanır. Best Effort
  abone de bağlanabilir.

## Gerçek test sonuçları (bağımsız denetim, 2026-12-13)

Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11.11. Frekanslar mesaj
damgalarından (simülasyon zamanı) hesaplandı.

| Ölçüm | Sonuç |
|---|---|
| Derleme, SDF/world doğrulaması, depo geometri denetimi | Başarılı |
| Birim testleri | 10/10 başarılı |
| /scan, /imu, /odom, /encoder/odom, /ground_truth/odom, /joint_states | 5, 200, 29,41, 29,41, 29,41, 29,41 Hz |
| /camera/image_raw (gzclient açık) | 28,0 Hz (nominal 30) |
| Gerçek zaman faktörü (arayüzsüz / arayüzlü) | 0,986–0,996 / 0,984 |
| gzserver CPU (kapalı rota, 13 örnek) | ortalama %78 tek çekirdek, yaklaşık 330 MB |
| Kısa demo, normal ve high_noise | Tamamlandı |
| high_noise: /odom = /encoder/odom × 1,02 | Doğrulandı (0,933 / 0,915) |
| Tek /odom yayıncısı, tek odom→base_footprint TF yayıncısı | Doğrulandı |
| Ctrl+C ile kapanış (arayüzlü, RViz2 açık) | Tüm süreçler temiz kapandı |

Kapalı rota (`loop`, 0,26 m/s, normal profil, arayüzsüz, iki bağımsız
koşu): 59,2 m rota tamamlandı (yaklaşık 287 s simülasyon zamanı). world
bitiş konumu (−13,025, 0,198) m, yani başlangıçtan yaklaşık 20 cm. /odom
bitiş konumu (0,96, −4,26) m, yani başlangıçtan 4,36 m. Fark odometri
kaymasıdır. Dönüşlerde tekerlek kayması encoder yönelimini bozar
(son yönelim +0,336 rad). Demo bu hatayı gizlemek için ground-truth
kullanmaz. Diğer profillerde uzun rota denenmedi.

## Bilinen sınırlamalar

- ROS 2 Foxy ve Gazebo Classic desteği sona ermiştir. Sürüm yükseltilmedi.
- `gui:=false` iken Gazebo kamera görüntüsü üretmez (/camera/image_raw
  boş kalır). Kamera için `gui:=true` kullanın. LiDAR ve IMU etkilenmez.
- Kamera 30 Hz yerine yaklaşık 28 Hz çalışır.
- /imu orientation alanı simülatörün ideal yönelimini taşır. Kullanmayın.
- Demo dönüş katsayısı (1,0555) bu zeminde gözlemle ayarlıdır.
- RViz2 başlangıçta TF oluşmadan önce geçici "odom" uyarısı verebilir.
- Programatik manuel kontrol denemesi (tuş, rampa, odak kaybı, kapanış
  mantığı) insan kullanılabilirlik testinin yerine geçmez. Pencere odağı
  pencere yöneticisine bağlıdır ve gerçek masaüstünde elle denenmelidir.
- Test edilmedi: sıfırdan yeni Ubuntu kurulumu, saatler süren çalışma,
  high_noise ve ideal profillerde uzun rota.
- Bir önceki test koşusundan kalan ikinci bir wheel_measurement süreci
  /odom ve TF'yi çiftler. Başlatmadan önce `ros2 node list` ile kontrol edin.
