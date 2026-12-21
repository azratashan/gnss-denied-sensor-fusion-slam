# GNSS-Denied Localization with Multi-Sensor Fusion and SLAM

### Simulation Environment, Sensor Models & Integration

![Python](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo%20Classic-11-FF6F00)
![RViz2](https://img.shields.io/badge/RViz2-visualization-1f6feb)
![TurtleBot3](https://img.shields.io/badge/TurtleBot3-Waffle%20Pi-00979D)
![Tests](https://img.shields.io/badge/unit%20tests-10%2F10-success)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

![Endüstriyel depo ortamı](docs/simulation/warehouse.jpg)

| | |
| :--- | :--- |
| **Üniversite** | Bursa Uludağ Üniversitesi |
| **Bölüm** | Bilgisayar Mühendisliği |
| **Ders** | Robot Tasarımı ve Uygulamaları |
| **Dönem** | 2026–2027 |
| **Grup / Konu** | 14 / GNSS Sinyalinin Bulunmadığı Ortamlarda Çoklu Sensör Füzyonu ve SLAM ile Konumlandırma |
| **Geliştiriciler** | Sudem Kırmız; Zeynep Zümral Kılıç |
| **Sorumluluklar** | Üye 1: Simulation & Sensor Integration; Üye 3: SLAM, Loop Closure & Mapping |

Bu branch, simülasyon altyapısı ile Üye 3'ün SLAM/loop-closure entegrasyonunu bir araya getirir. EKF/UKF füzyonu ile ATE/RPE/NEES hesaplamaları ayrı ekip modülleridir.

---

## 1. Projenin amacı

Proje, GNSS sinyalinin bulunmadığı ve birbirine benzeyen koridorlara sahip endüstriyel bir ortamda mobil robotun sensör füzyonu ve SLAM ile konumlandırılmasını inceler. Bu modül, diğer ekip üyelerinin algoritmalarını üzerinde çalıştıracağı **tekrarlanabilir simülasyon altyapısını** sağlar:

- tekrarlanan koridorlara sahip bir endüstriyel depo,
- LiDAR, IMU, kamera ve encoder odometrisine sahip mobil robot,
- ayarlanabilir sensör gürültü profilleri,
- değerlendirme için algoritmalardan ayrı tutulan ground-truth,
- ROS 2 Foxy arayüzleri, RViz2 yapılandırması ve belgeler.

Odometry drift, false data association, sensor noise, sensor dropout, loop closure ve localization uncertainty deneyleri için gereken ortam budur. EKF/UKF, SLAM ve ATE/RPE/NEES hesapları bu modülün kapsamında **değildir**.

## 2. Endüstriyel depo ortamı

| Özellik | Değer |
| :--- | :--- |
| İç alan | 32 × 24 m |
| Raf sırası | 6 adet (her biri 22 × 1,2 × 2,4 m) |
| Koridor | 5 adet, merkezleri y = −7,2, −3,6, 0, 3,6, 7,2 m |
| Üretim | Deterministik: `simulation/tools/generate_warehouse.py` |
| Doğrulama | `simulation/tools/check_warehouse.py` (koridor genişliği ve rota açıklığı) |

Raf sıraları ve koridorlar birbirine çok benzer. Bu durum, LiDAR ve kamera tabanlı eşleştirmede algısal benzerlik ve yanlış veri eşleştirme (false data association) senaryoları için bilinçli olarak tasarlanmıştır. Tabelalar, çizgiler ve oklar yalnızca görseldir.

![Depodaki robot istasyonu](docs/simulation/station.jpg)

## 3. AMR-01 mobil robot

AMR-01, TurtleBot3 Waffle Pi modelinden türetilmiş, endüstriyel görünümlü bir differential drive robottur. Fiziksel parametreler ve sensör yerleşimi Waffle Pi ile aynıdır, değişiklik yalnızca görsel mesh ve odometri/ground-truth altyapısındadır.

![AMR-01](docs/simulation/amr.jpg)

| Bileşen | Uygulama |
| :--- | :--- |
| Sürüş | `libgazebo_ros_diff_drive` (tekerlek ekleminden encoder odometrisi) |
| LiDAR | 2B ray sensörü, `base_scan` |
| IMU | `libgazebo_ros_imu_sensor`, `imu_link` |
| Kamera | `libgazebo_ros_camera`, `camera_rgb_optical_frame` |
| Ground-truth | `libgazebo_ros_p3d` (bağımsız referans) |

## 4. Sistem mimarisi

```mermaid
flowchart LR
    subgraph GZ["Gazebo Classic 11"]
        W["Tekerlek eklemleri<br/>diff_drive, odometry_source=0"]
        L["LiDAR"]
        I["IMU"]
        C["Kamera"]
        P["P3D ground-truth"]
    end

    W -->|/encoder/odom| WM["wheel_measurement<br/>odometri ölçüm hata modeli<br/>1 + wheel_bias"]
    WM -->|/odom + TF odom→base_footprint| IF
    L -->|/scan| IF["ROS 2 arayüzü"]
    I -->|/imu| IF
    C -->|/camera/image_raw| IF
    W -->|/joint_states| IF
    P -->|/ground_truth/odom| EV["Yalnızca değerlendirme"]

    IF -.-> FUS["EKF / UKF / SLAM<br/>(diğer üyeler, henüz entegre değil)"]
    FUS -.-> EV
    CMD["manual / demo<br/>/cmd_vel"] --> W
    IF -->|/odom, /scan| CMD
    IF --> RV["RViz2"]
```

- `/odom`, tekerlek hareketinden üretilen `/encoder/odom` verisinin ölçüm hata modelinden geçmiş halidir. Fiziksel hareketi değiştirmez.
- Ground-truth, kontrol ve lokalizasyon girdisi değildir. Demo yalnızca `/odom` ve `/scan` kullanır.
- Kesikli oklar, gelecekte diğer ekip üyelerinin modülleriyle yapılacak entegrasyonu gösterir. Bu modüller bu branch'te yoktur.

## 5. Sensörler ve ROS 2 arayüzleri

Frekanslar mesaj zaman damgalarından (simülasyon zamanı) ölçülmüştür. Tüm düğümlerde `use_sim_time:=true` kullanılmalıdır.

| Topic | Mesaj tipi | Frame | Frekans | Kullanım |
| :--- | :--- | :--- | ---: | :--- |
| `/scan` | `sensor_msgs/LaserScan` | `base_scan` | 5 Hz | LiDAR, SLAM / scan matching |
| `/imu` | `sensor_msgs/Imu` | `imu_link` | 200 Hz | Açısal hız ve ivme (orientation kullanılmaz) |
| `/odom` | `nav_msgs/Odometry` | `odom` → `base_footprint` | 29,41 Hz | Hata modelli encoder odometrisi |
| `/encoder/odom` | `nav_msgs/Odometry` | `odom` → `base_footprint` | 29,41 Hz | Ham encoder odometrisi (girdi) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | `world` → `base_footprint` | 29,41 Hz | Yalnızca değerlendirme |
| `/joint_states` | `sensor_msgs/JointState` | | 29,41 Hz | Tekerlek eklemleri |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_rgb_optical_frame` | ~28 Hz (yalnızca GUI açıkken) | Görsel girdi |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `camera_rgb_optical_frame` | görüntüye bağlı | Kamera kalibrasyonu |
| `/cmd_vel` | `geometry_msgs/Twist` | | manuel hedef 40 Hz | Hız komutu |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | | dinamik / sabit | Dönüşümler |
| `/clock` | `rosgraph_msgs/Clock` | | 10 Hz | Simülasyon zamanı |

Sensör, odometri ve `/cmd_vel` topic'leri Reliable ve Volatile QoS ile yayınlanır. Best Effort aboneler de bağlanabilir.

## 6. Sensör gürültü profilleri

Profiller `simulation/config/sensor_profiles.yaml` içindedir. Başlatırken `noise_profile:=ideal|normal|high_noise` ile seçilir (varsayılan: `normal`).

| Profil | LiDAR σ (m) | Gyroscope σ (rad/s) | Accelerometer σ (m/s²) | Odometri mesafe ölçeği |
| :--- | ---: | ---: | ---: | ---: |
| `ideal` | 0 | 0 | 0 | 0 |
| `normal` | 0,01 | 0,0002 | 0,017 | 0 |
| `high_noise` | 0,05 | 0,002 | 0,085 | +%2 |

Bu değerler **deneysel simülasyon parametreleridir**, gerçek donanım kalibrasyonu değildir. Odometri hatası fiziksel tekerlek yapısını değiştirmeyen, mesafeye orantılı sistematik bir ölçek hatasıdır. Yönelim değişmez. Kamera gürültüsü profillerden bağımsızdır.

## 7. Robot kontrolü ve deney senaryoları

![Gazebo takip kamerası](docs/simulation/follow.png)

| Özellik | Açıklama |
| :--- | :--- |
| Manuel kontrol | Tk penceresi: `W/↑` ileri, `S/↓` geri, `A/←` sol, `D/→` sağ, aynı anda ileri ve dönüş |
| Hız ayarı | Sürgü 0,01–0,26 m/s, `turn_speed` 0,1–1,82 rad/s |
| Durma | `Space` ve DUR düğmesi. Odak kaybı veya pencere kapanınca sıfır hız gönderilir |
| Kamera görünümü | `view:=overview` (varsayılan), `top`, `close`, `follow` |
| Kısa demo | 1 m ileri, sola dönüş, 0,65 m ilerleme, sağa dönüş |
| Kapalı rota demosu | 59,2 m, 03 ve 04 numaralı koridorlar |
| Güvenlik | Ön engel (< 0,55 m), yakın çevre (< 0,34 m), veri/saat zaman aşımı ve ikinci `/cmd_vel` yayıncısı durumunda duruş |
| Görselleştirme | RViz2: robot modeli, `/scan`, TF ve `/odom` izi |

## 8. Kurulum ve çalıştırma

Gereksinimler: Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11, Python 3.8.

```bash
# Bağımlılıklar (ROS 2 Foxy kurulu olmalıdır)
sudo apt update
sudo apt install ros-foxy-gazebo-ros-pkgs ros-foxy-turtlebot3-gazebo \
  ros-foxy-turtlebot3-description ros-foxy-robot-state-publisher \
  ros-foxy-rviz2 ros-foxy-tf2-ros python3-tk python3-yaml python3-colcon-common-extensions

# Repository ve branch
git clone https://github.com/azratashan/gnss-denied-sensor-fusion-slam.git
cd gnss-denied-sensor-fusion-slam
git checkout sudem/simulation-sensor-integration

# Build
source /opt/ros/foxy/setup.bash
cd simulation
colcon build --base-paths . --executor sequential
source install/setup.bash

# Gazebo + RViz2, normal profil
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true rviz:=true view:=follow noise_profile:=normal
```

Aşağıdaki komutları ayrı terminallerde, önce `source /opt/ros/foxy/setup.bash` ve `source simulation/install/setup.bash` çalıştırarak (repo kökünden) verin. Aynı anda yalnızca bir hız yayıncısı çalıştırın.

```bash
# Manuel kontrol
ros2 run gnss_denied_simulation manual --ros-args -p speed:=0.18 -p turn_speed:=0.9

# Otomatik demolar (her deneme için simülasyonu yeniden başlatın)
ros2 run gnss_denied_simulation demo --ros-args -p route:=short -p speed:=0.24
ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26

# Profil seçimi, örnek
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true noise_profile:=high_noise

# Birim testleri
cd simulation && python3 -m pytest test -q
```

`gui:=false` ile arayüzsüz çalıştırılabilir, ancak bu modda kamera görüntüsü üretilmez. Ayrıntılar için [teknik dokümantasyona](#12-teknik-dokümantasyon) bakın.

## 9. Test ve doğrulama sonuçları

Bağımsız denetimde (Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11.11) elde edilen sonuçlar:

| Ölçüm | Sonuç |
| :--- | :--- |
| Birim testleri | 10/10 başarılı |
| LiDAR / IMU | 5 Hz / 200 Hz |
| Odometri / ground-truth | 29,41 Hz / 29,41 Hz |
| Kamera (GUI açık) | yaklaşık 28 Hz (nominal 30 Hz) |
| Real-time factor, headless | 0,986–0,996 |
| Real-time factor, GUI | 0,984 |
| Kapalı rota (normal profil, 0,26 m/s, 59,2 m, ~287 s simülasyon zamanı) | Tamamlandı, iki bağımsız koşu |
| Kapanış mesafesi, fiziksel (world) | yaklaşık 20 cm |
| Kapanış mesafesi, encoder (`/odom`) | 4,36 m |
| Ctrl+C ile kapanış (GUI + RViz2) | Tüm süreçler temiz kapandı |

Kapanış mesafeleri tek rotanın başlangıç-bitiş farkıdır. **ATE veya ölçülmüş lokalizasyon doğruluğu değildir.** Encoder farkı, dönüşlerdeki tekerlek kaymasından kaynaklanan odometry drift'in bir örneğidir ve ground-truth ile düzeltilmemiştir. Diğer profillerde uzun rota denenmemiştir.

## 10. Diğer ekip üyeleri için entegrasyon

- **EKF / UKF:** Girdi olarak `/odom` (twist), `/imu` (`angular_velocity`, `linear_acceleration`) ve gerekirse `/scan` kullanılabilir. Filtre `odom → base_footprint` dönüşümünü yayınlayacaksa simülasyonu `publish_odom_tf:=false` ile başlatın. Varsayılanda bu TF'yi `wheel_measurement` yayınlar. İki yayıncı bir arada bulunmamalıdır.
- **SLAM:** `/scan`, `/odom` ve `base_scan` frame'i kullanılır. Robot world içinde (−13, 0) m'de, `/odom` ise (0, 0)'da başlar.
- **Değerlendirme (ATE/RPE/NEES):** `/ground_truth/odom` yalnızca karşılaştırma içindir. Başlangıç pozlarını hizalayın. TF yayınlanmaz.
- **Sensor dropout:** Kaynak topic'leri değiştirmeyin. Kesintiyi ayrı bir düğümle `/faulted/...` topic'lerine aktarıp tüketicileri yeniden eşleyin.

### SLAM / loop closure (Zeynep Zümral Kılıç)

Tam sistem arayüzü: Azra'nın EKF/UKF düğümü `/odom` ve `/imu` girdilerinden `/odometry/filtered` üretir ve `odom → base_footprint` TF'sini tek başına yayınlar. Simülasyon `publish_odom_tf:=false` ile çalıştırılır. `src/localization/gnss_denied_slam` `/scan` ve bu TF'yi kullanarak `/map` ile `map → odom` üretir; `/ground_truth/odom` yalnız değerlendirme içindir. Ayrıntılar ve tek başına SLAM deneme seçeneği [`docs/slam.md`](docs/slam.md) içinde.

## 11. Klasör yapısı

```text
gnss-denied-sensor-fusion-slam/
├── README.md
├── docs/simulation/                 # Teknik dokümantasyon ve görseller
│   ├── validation.md, warehouse.md, amr.md
│   └── warehouse.jpg, amr.jpg, station.jpg, follow.png
├── simulation/                      # ROS 2 paketi: gnss_denied_simulation
│   ├── config/sensor_profiles.yaml
│   ├── gnss_denied_simulation/      # manual.py, demo.py, wheel_measurement.py
│   ├── launch/                      # warehouse.launch.py, validation.launch.py
│   ├── models/waffle_pi/            # AMR-01 SDF ve mesh dosyaları
│   ├── worlds/                      # industrial_warehouse.world, validation.world, mesh'ler
│   ├── rviz/warehouse.rviz
│   ├── test/                        # Birim testleri
│   ├── tools/                       # Depo/robot üretim ve denetim betikleri
│   ├── package.xml, setup.py, setup.cfg, LICENSE
├── src/                             # Diğer üyelerin modülleri için ayrılmış klasörler
│   └── localization/gnss_denied_slam/ # LiDAR SLAM launch ve parametreleri
├── docs/slam.md                     # SLAM/loop closure tasarımı ve deney akışı
└── experiments/
```

## 12. Teknik dokümantasyon

- [Doğrulama, arayüzler, profiller ve test sonuçları](docs/simulation/validation.md)
- [Depo ortamı ve yeniden üretim](docs/simulation/warehouse.md)
- [AMR-01, manuel sürüş, kamera ve demo](docs/simulation/amr.md)

## 13. Bilinen teknik sınırlamalar

- ROS 2 Foxy ve Gazebo Classic desteği sona ermiştir. Sürüm yükseltilmedi.
- `gui:=false` modunda kamera görüntüsü üretilmez. Kamera yaklaşık 28 Hz çalışır.
- `/imu` içindeki `orientation` alanı simülatörün ideal yönelimini taşır. Füzyon girdisi olarak kullanılmamalıdır.
- Gürültü parametreleri deneysel değerlerdir, donanım kalibrasyonu değildir.
- Demo dönüş katsayısı (1,0555) bu zeminde gözlemle kalibre edilmiştir.
- Demoda aralıklı odometri zaman aşımı hatası (`Veri zaman aşımı: odom`) bir kez gözlendi, tekrarlanamadı. Yeniden başlatma yeterli oldu.
- RViz2 başlangıçta geçici bir `odom` TF uyarısı verebilir.
- Manuel kontrolün gerçek masaüstünde insan kullanılabilirlik testi, temiz Ubuntu kurulumu ve uzun süreli çalışma doğrulanmamıştır.

## 14. Kaynaklar ve lisans

- Robot modeli ve mesh dosyaları, ROBOTIS TurtleBot3 `turtlebot3_gazebo` 2.2.3 (Apache-2.0) üzerinden türetilmiştir: [ROBOTIS-GIT/turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations).
- Bu modül Apache License 2.0 altındadır: [simulation/LICENSE](simulation/LICENSE).
- Thrun, S., Burgard, W., Fox, D. *Probabilistic Robotics*. MIT Press.
- Barfoot, T. D. *State Estimation for Robotics*. Cambridge University Press.
