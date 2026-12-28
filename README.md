# GNSS-Denied Localization with Multi-Sensor Fusion and SLAM

![Course](https://img.shields.io/badge/Ders-Robot%20Tasar%C4%B1m%C4%B1%20ve%20Uygulamalar%C4%B1-blue)
![Group](https://img.shields.io/badge/Grup-G14-informational)
![Topic](https://img.shields.io/badge/Konu%20No-14-success)
![ROS 2](https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo%20Classic-11-FF6F00)
![Docker](https://img.shields.io/badge/Docker-Foxy%20imaj%C4%B1-2496ED?logo=docker&logoColor=white)
![Status](https://img.shields.io/badge/Durum-Proje%20Tamamland%C4%B1-brightgreen)

**Üniversite:** Bursa Uludağ Üniversitesi — Bilgisayar Mühendisliği
**Dönem:** 2026–2027 | **Grup ID:** G14 | **Konu No:** 14

GNSS sinyalinin bulunmadığı, birbirine benzeyen koridorlara sahip bir endüstriyel depoda mobil bir robotun konumunu teker odometrisi, IMU ve 2B LiDAR ile kestiren bütünleşik bir sistem. Kendi yazdığımız EKF ve UKF yerel ve sürekli bir poz kestirimi üretir, `slam_toolbox` tabanlı SLAM bunun üzerine harita ve küresel düzeltme ekler, değerlendirme hattı da her yöntemi simülatörün gerçek konumuyla karşılaştırır.

**Ana sonuç:** 59,2 m'lik kapalı rotada ham teker odometrisinin konum hatası (ATE RMSE) 2,20 m iken, EKF/UKF füzyonu bunu 0,22 m'ye indirmektedir (yaklaşık %90 iyileşme).

**Sunum:** [docs/G14_sunum.pdf](docs/G14_sunum.pdf) | **Demo videoları:** [Bölüm 8](#8-demo-videoları)

---

## Grup Üyeleri

| Ad Soyad | Öğrenci No | Sorumluluk Alanı | CV |
| :--- | :--- | :--- | :--- |
| Sudem Kırmız | 032390102 | Simülasyon Ortamı, Sensör Modelleri & Entegrasyon | [CV](cvs/Sudem_Kirmiz_CV.pdf) |
| Azra Taşhan | 032490092 | EKF / UKF Durum Kestirimi, Sensör Füzyonu & Docker Altyapısı | [CV](cvs/Azra_Tashan_CV.pdf) |
| Zeynep Zümral Kılıç | 032390021 | SLAM, Loop Closure & Haritalama | [CV](cvs/Zeynep_Zumral_Kilic_CV.pdf) |
| Kerem Bilgiç | 032490001 | Hata/Belirsizlik Analizi, Sensör Arızaları, Deneyler & Raporlama | [CV](cvs/Kerem_Bilgic_CV.pdf) |

---

## İçindekiler

1. [Problem Tanımı ve Kapsam](#1-problem-tanımı-ve-kapsam)
2. [Sistem Mimarisi](#2-sistem-mimarisi)
3. [Modüller](#3-modüller)
4. [Simülasyon Ortamı ve Sensörler](#4-simülasyon-ortamı-ve-sensörler)
5. [Kurulum ve Çalıştırma](#5-kurulum-ve-çalıştırma)
6. [Deney Senaryoları](#6-deney-senaryoları)
7. [Sonuçlar](#7-sonuçlar)
8. [Demo Videoları](#8-demo-videoları)
9. [Klasör Yapısı](#9-klasör-yapısı)
10. [Dokümantasyon](#10-dokümantasyon)
11. [İlerleme Kaydı](#11-ilerleme-kaydı)
12. [Kaynaklar](#12-kaynaklar)

---

## 1. Problem Tanımı ve Kapsam

GPS'in çekmediği kapalı ortamlarda robot konumunu yalnızca kendi sensörleriyle kestirmek zorundadır ve tek bir sensöre dayalı kestirim zamanla bozulur. Proje kapsamında şu problemler deneysel ve kuramsal olarak incelenmiştir:

- **Sürüklenme (drift):** Teker odometrisinde dönüşlerdeki kayma nedeniyle zamanla biriken konum ve yönelim hatası.
- **Yanlış veri eşleştirme (perceptual aliasing):** Birbirine benzeyen koridorların tarama eşleştirmeyi ve döngü kapatmayı yanıltması.
- **Kısmi sensör kaybı (dropout):** Bir sensörün geçici olarak kesilmesi veya gürültünün artması durumunda kestirimin davranışı.
- **Belirsizlik tutarlılığı:** Kestiricinin bildirdiği kovaryansın gerçek hatayla uyumlu olup olmadığı (NEES).

Kapsam dışında bırakılanlar: gerçek donanım, dinamik engeller ve 3B hareket. Tüm deneyler Gazebo Classic 11 simülasyonunda yapılmıştır.

---

## 2. Sistem Mimarisi

```mermaid
flowchart LR
    SIM["Simülasyon (Üye 1)<br/>gnss_denied_simulation<br/>Gazebo depo + AMR-01"]
    FAULT["Sensör arızaları (Üye 4)<br/>gnss_denied_faults<br/>/faulted/... (isteğe bağlı)"]
    FUS["Sensör füzyonu (Üye 2)<br/>gnss_denied_fusion<br/>kendi EKF + UKF"]
    SLAM["SLAM (Üye 3)<br/>gnss_denied_slam<br/>slam_toolbox"]
    EVAL["Değerlendirme (Üye 4)<br/>src/evaluation<br/>ATE / RPE / NEES"]

    SIM -- "/odom, /imu" --> FUS
    SIM -- "/scan" --> SLAM
    SIM -. "kesinti senaryosu" .-> FAULT
    FAULT -. "/faulted/odom, /faulted/imu, /faulted/scan" .-> FUS
    FAULT -.-> SLAM
    FUS -- "odom → base_footprint TF" --> SLAM
    FUS -- "/odometry/filtered, /odometry/filtered_ukf" --> EVAL
    SLAM -- "map → odom TF, /map" --> EVAL
    SIM -- "/ground_truth/odom (yalnızca değerlendirme)" --> EVAL
```

**Dönüşüm (TF) zinciri ve sahiplik:** Her dönüşümün tek bir yayıncısı vardır, böylece çakışma olmaz.

| Dönüşüm | Yayınlayan | Açıklama |
| :--- | :--- | :--- |
| `map → odom` | `slam_toolbox` (Üye 3) | Harita üzerinden küresel düzeltme, döngü kapatma |
| `odom → base_footprint` | `ekf_node` (Üye 2) | Sürekli, pürüzsüz yerel poz kestirimi (50 Hz) |
| `base_footprint → sensörler` | `robot_state_publisher` (Üye 1) | Robotun sabit geometrisi |

Simülasyon bu yüzden `publish_odom_tf:=false` ile açılır: ham odometrinin TF'i kapanır ve `odom → base_footprint`'i yalnızca füzyon düğümü yayınlar.

**Veri sızıntısı yok:** `/ground_truth/odom` yalnızca kayıt ve değerlendirme için kullanılır. Hiçbir kestirici ona veya IMU'nun ideal `orientation` alanına abone olmaz.

---

## 3. Modüller

### 3.1 Simülasyon ve sensör modelleri — Üye 1 (`simulation/`)

- 32 × 24 m'lik, 6 raf sırası ve 5 özdeş koridordan oluşan endüstriyel depo (`simulation/worlds/industrial_warehouse.world`).
- TurtleBot3 Waffle Pi tabanlı AMR-01 robot modeli: 2B LiDAR, IMU, teker enkoderleri ve kamera.
- Teker odometrisi için hata modeli (`wheel_measurement.py`) ve üç gürültü profili: `ideal`, `normal`, `high_noise`.
- Tekrarlanabilir deneyler için otomatik sürüş (`demo route:=loop`, 59,2 m kapalı tur, 0,26 m/s) ve manuel sürüş arayüzü.
- 10/10 birim testi. Ayrıntılar: [docs/simulation/README.md](docs/simulation/README.md), [docs/simulation/validation.md](docs/simulation/validation.md).

### 3.2 EKF / UKF sensör füzyonu ve Docker altyapısı — Üye 2 (`src/localization/gnss_denied_fusion/`, `docker/`)

- Sıfırdan yazılmış düzlemsel **EKF** ve **UKF**. Durum vektörü `[x, y, θ, v, ω]`, tahmin adımında unicycle hareket modeli.
- Girdiler: `/odom`'dan yalnızca hızlar (`vx`, `vyaw`) ve `/imu`'dan yalnızca açısal hız (`ωz`). Ölçüm gürültüsü (R) mesajların kendi kovaryansından okunur.
- Çıktılar: kovaryanslı `/odometry/filtered` (UKF için `/odometry/filtered_ukf`) ve `odom → base_footprint` TF'i, 50 Hz.
- EKF modeli Jacobian ile doğrusallaştırır. UKF doğrusallaştırmaz, 11 sigma noktasını gerçek modelden geçirir (α = 1, β = 2, κ = 0).
- İsteğe bağlı `distance_noise` parametresi: yolla biriken tekerlek ölçek hatası için süreç gürültüsü ekler, `high_noise`'taki aşırı güveni giderir.
- Karşılaştırma ve yedek olarak `robot_localization` yapılandırması da pakette bulunur.
- `docker/`: Ubuntu 22.04 gibi farklı sistemlerde ana sisteme kurulum yapmadan ROS 2 Foxy + Gazebo 11 + `slam_toolbox` ortamı.
- 36/36 birim testi (Jacobian sayısal türevle doğrulanır). Ayrıntılar: [paket README'si](src/localization/gnss_denied_fusion/README.md), [docker/README.md](docker/README.md).

### 3.3 SLAM ve döngü kapatma — Üye 3 (`src/localization/gnss_denied_slam/`)

- `slam_toolbox` (`async_slam_toolbox_node`) ile 2B LiDAR SLAM ve 5 cm çözünürlüklü `/map`.
- Füzyon düğümünün `odom → base_footprint` TF'ini odometri girdisi olarak kullanır, `map → odom` yayınlar.
- Yanlış döngü kapatmayı önlemek için sıkı doğrulama eşikleri (`loop_match_minimum_chain_size: 10`, `loop_match_minimum_response_fine: 0.45`).
- `do_loop_closing:=true/false` ile döngü kapatmalı ve kapatmasız kıyas. Ayrıntılar: [docs/slam.md](docs/slam.md).

### 3.4 Değerlendirme, sensör arızaları ve raporlama — Üye 4 (`src/evaluation/`, `src/sensor_faults/`, `experiments/`)

- `gnss_denied_faults`: Orijinal topic'lere dokunmadan `/faulted/odom`, `/faulted/imu` ve `/faulted/scan` üzerinden zamanlı sensör kesintisi uygular.
- `src/evaluation/`: Bag kayıtlarını CSV'ye çevirir (`map → odom → base_footprint` TF bileşimi dahil), başlangıç pozlarını hizalar, ATE, RPE ve NEES hesaplar, grafikleri üretir.
- 13/13 değerlendirme ve arıza testi. Teknik rapor: [docs/technical_report.md](docs/technical_report.md).

---

## 4. Simülasyon Ortamı ve Sensörler

| Topic | Frekans | Kullanım |
| :--- | ---: | :--- |
| `/odom` | 29,41 Hz | Hata modelli teker odometrisi (füzyon girdisi) |
| `/imu` | 200 Hz | Açısal hız ve ivme (füzyon girdisi, `orientation` kullanılmaz) |
| `/scan` | 5 Hz | 360 ışınlı 2B LiDAR, 3,5 m menzil (SLAM girdisi) |
| `/ground_truth/odom` | 29,41 Hz | Gerçek konum, yalnızca değerlendirme |
| `/camera/image_raw` | ~28 Hz | Kamera (yalnızca arayüz açıkken) |

Gürültü profilleri (`simulation/config/sensor_profiles.yaml`, `noise_profile:=...` ile seçilir):

| Profil | LiDAR σ (m) | Jiroskop σ (rad/s) | İvmeölçer σ (m/s²) | Odometri mesafe ölçeği |
| :--- | ---: | ---: | ---: | ---: |
| `ideal` | 0 | 0 | 0 | 0 |
| `normal` | 0,01 | 0,0002 | 0,017 | 0 |
| `high_noise` | 0,05 | 0,002 | 0,085 | +%2 |

Bu değerler deneysel simülasyon parametreleridir, gerçek donanım kalibrasyonu değildir.

---

## 5. Kurulum ve Çalıştırma

Simülasyon Ubuntu 20.04 / ROS 2 Foxy / Gazebo Classic 11 için yazılmıştır. Farklı bir sistemde (ör. Ubuntu 22.04) en kolay yol Docker'dır. Gereksinimler: Docker (kullanıcı `docker` grubunda) ve X11 masaüstü oturumu.

### 5.1 Kurulum

```bash
git clone https://github.com/azratashan/gnss-denied-sensor-fusion-slam.git
cd gnss-denied-sensor-fusion-slam
docker/run.sh build     # Foxy + Gazebo 11 + slam_toolbox imajı (ilk seferde ~3–4 GB indirir)
docker/run.sh colcon    # dört ROS 2 paketini derler; çıktılar git dışındaki .foxy_ws/ klasörüne gider
```

### 5.2 Tam sistemi çalıştırma

Her komut ayrı bir terminalde, repo kökünden çalıştırılır:

```bash
# 1. Simülasyon (ham odometri TF'i kapalı)
docker/run.sh sim gui:=true rviz:=true publish_odom_tf:=false noise_profile:=normal

# 2. Sensör füzyonu: EKF TF sahibi, UKF yanında TF'siz
docker/run.sh exec ros2 launch gnss_denied_fusion ekf.launch.py
docker/run.sh exec ros2 launch gnss_denied_fusion ukf.launch.py output_topic:=/odometry/filtered_ukf publish_tf:=false

# 3. SLAM
docker/run.sh exec ros2 launch gnss_denied_slam slam.launch.py do_loop_closing:=true

# 4. Otomatik loop rotası (59,2 m)
docker/run.sh exec ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26
```

`high_noise` profilinde füzyonun belirsizliğini gerçekçi tutmak için EKF/UKF'yi `distance_noise:=0.01` ile başlatabilirsiniz.

### 5.3 Sensör kesintisi senaryosu (S3)

```bash
docker/run.sh exec ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3
docker/run.sh exec ros2 launch gnss_denied_fusion ekf.launch.py odom_topic:=/faulted/odom imu_topic:=/faulted/imu
```

Ayrıntılı kesinti pencereleri ve SLAM'in `/faulted/scan`'e bağlanması: [src/sensor_faults/README.md](src/sensor_faults/README.md).

### 5.4 Kayıt ve değerlendirme

```bash
# Simülasyon konteynerinde kayıt (loop rotası bitince Ctrl+C)
docker/run.sh exec bash /repo/scripts/record_ros2_bags.sh s1_normal

# Ana sistemde değerlendirme
pip install -r requirements.txt
python -m src.evaluation.rosbag_to_csv path/to/bag --scenario s1 --slam-key slam
python -m src.evaluation.run_benchmark    # ATE, RPE, NEES tabloları ve grafikler
```

### 5.5 Testler

```bash
pytest tests/test_evaluation.py tests/test_sensor_faults.py -v                        # 13 test
docker/run.sh shell   # konteynerde: colcon test --base-paths /repo/simulation /repo/src  # 46 test
```

---

## 6. Deney Senaryoları

Tüm senaryolarda robot aynı 59,2 m'lik kapalı loop rotasını 0,26 m/s ile döner. EKF ve UKF aynı koşuda, aynı `/odom` + `/imu` akışıyla eşzamanlı çalıştırılır.

| Senaryo | Koşul | İncelenen problem |
| :--- | :--- | :--- |
| **S1** | `normal` profil | Temel performans, füzyon kazancı |
| **S2** | `high_noise` profil (+%2 teker ölçek hatası, 5× LiDAR gürültüsü) | Gürültü ve sistematik hata altında kestirim ve belirsizlik tutarlılığı |
| **S3** | `gnss_denied_faults` ile 15 s LiDAR ve 13 s IMU kesintisi | Kısmi sensör kaybı |
| **S4** | `do_loop_closing` açık ve kapalı | Döngü kapatmanın etkisi, benzer koridorlar |

---

## 7. Sonuçlar

ATE RMSE (m) ve ortalama NEES (ANEES; 2 boyutlu konum için beklenen değer 2, %95 aralığı [0,051, 7,378]):

| Yöntem | S1 ATE | S1 ANEES | S2 ATE | S2 ANEES | S3 ATE | S3 ANEES |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| Ham teker odometrisi (`/odom`) | 2,199 | 483 634 | 2,168 | 451 793 | 2,271 | 515 819 |
| **EKF** (`/odometry/filtered`) | **0,221** | 0,13 | 0,383 | 7,17 | **0,252** | 0,17 |
| **UKF** (`/odometry/filtered_ukf`) | **0,220** | 0,13 | 0,381 | 7,02 | **0,251** | 0,16 |
| `slam_toolbox` (LC açık) | 1,489 | — | 1,915 | — | 1,632 | — |

S4 döngü kapatma kıyası: `slam_toolbox` LC kapalı **1,306 m**, LC açık **1,489 m**.

Tam tablo (ATE ortalama/maksimum, yaw hatası, RPE): [experiments/results_summary.md](experiments/results_summary.md). Grafikler: `experiments/figures_gazebo/`.

**Bulgular:**

1. **Füzyon kazancı:** Ham odometri dönüşlerdeki tekerlek kayması yüzünden yönelimde hata biriktirir. Jiroskop kaymadan etkilenmediği için EKF/UKF bu hatayı düzeltir ve konum hatasını yaklaşık %90 azaltır.
2. **EKF ≈ UKF:** Bilinen başlangıç pozu ve bu sensörlerle yönelim belirsizliği küçük kalır (σ_yaw ≈ 0,05 rad). Model bu aralıkta neredeyse doğrusal olduğu için iki filtre aynı sonucu verir. Başlangıç yönelimi 30° belirsiz olduğunda fark ortaya çıkar: 26 m sonra ortalama konum hatası EKF'te 3,39 m, UKF'te 0,17 m (`filter_scenarios`, [paket README'si](src/localization/gnss_denied_fusion/README.md)).
3. **Belirsizlik tutarlılığı:** Ham odometri sabit ve çok küçük bir kovaryans bildirdiği için tehlikeli biçimde aşırı güvenlidir. EKF/UKF S1'de kabul aralığında ama temkinli taraftadır. S2'de +%2 ölçek hatası yolla biriktiği ve modelde olmadığı için ikisi birlikte aşırı güvene kayar; `distance_noise:=0.01` ile ANEES 0,58'e iner, konum kestirimi değişmez.
4. **Gözlemlenemezlik:** Mesafe ölçek hatasını hiçbir sensör doğrudan ölçmediği için füzyon onu düzeltemez (S2'de ATE 0,22 → 0,38 m). Bu tür küresel hataları gidermek için harita tabanlı düzeltme gerekir.
5. **SLAM ve koridor dejenerasyonu:** 3,5 m menzilli LiDAR 22 m'lik düz koridorlarda uç duvarları göremez ve koridor boyunca ilerlemeyi eksik kestirir. Bu yüzden `slam_toolbox` bu depoda yerel EKF/UKF'ten daha yüksek hata verir.
6. **Döngü kapatma tek başına yeterli değil:** Birbirine benzeyen koridorlarda döngü kapatma açıkken hata daha yüksek çıkmıştır (1,489 m, kapalıyken 1,306 m). Tek koşuya dayanan bu sonuç, algısal belirsizlik riskini doğrulamaktadır.

---

## 8. Demo Videoları

Her iki videoda robot aynı 59,2 m'lik loop rotasını döner. Solda Gazebo, sağda RViz'de oluşan SLAM haritası ve üç iz görünür: **kırmızı** ham teker odometrisi, **yeşil** EKF, **beyaz** gerçek konum. Videolar 3,2 kat hızlandırılmıştır.

| Video | Süre | İçerik | Tur sonu hatası (ham / EKF) |
| :--- | ---: | :--- | ---: |
| [demo_normal_1080p.mp4](docs/demo/demo_normal_1080p.mp4) | 86 s | Normal koşul: ham odometri dönüşlerdeki kayma yüzünden raflardan saparken EKF gerçek yola yakın kalır. | 4,3 m / 0,4 m |
| [demo_imu_kesinti_1080p.mp4](docs/demo/demo_imu_kesinti_1080p.mp4) | 89 s | İlk iki dönüş boyunca IMU 60 s kesilir: EKF yalnızca tekerleğe kalır ve ham odometri kadar sapar. IMU geri gelse de biriken yön hatası kalır. | 4,6 m / 4,6 m |

İki video birlikte, EKF'in başarısının dönüşlerde jiroskoptan gelen yön bilgisine dayandığını gösterir. Videolardaki değerler tek bir turun yalnızca son noktasındaki hatadır; Bölüm 7'deki ATE değerleri ise tüm yol boyunca hesaplanmıştır.

Demoyu canlı çalıştırmak için repo kökünden, iki ayrı terminalde:

```bash
docker/run.sh demo      # Gazebo + EKF + SLAM + izler + RViz, pencereler yan yana
docker/run.sh loop      # loop rotasını başlatır

# IMU kesintili sürüm
docker/run.sh demo odom_topic:=/faulted/odom imu_topic:=/faulted/imu path_frame:=map
docker/run.sh loop-imu
```

Rotayı tekrarlamak için demoyu kapatıp yeniden açın.

---

## 9. Klasör Yapısı

```text
gnss-denied-sensor-fusion-slam/
├── README.md
├── requirements.txt              # Değerlendirme hattının Python bağımlılıkları
├── cvs/                          # Grup üyelerinin CV'leri
├── docker/                       # Foxy + Gazebo 11 Docker imajı ve run.sh yardımcı betiği
├── simulation/                   # gnss_denied_simulation paketi (Üye 1)
│   ├── worlds/                   # Endüstriyel depo dünyası
│   ├── models/                   # AMR-01 (Waffle Pi) robot modeli
│   ├── config/                   # Sensör gürültü profilleri
│   ├── launch/                   # Simülasyon launch dosyaları
│   ├── gnss_denied_simulation/   # Teker hata modeli, demo ve manuel sürüş
│   ├── rviz/, tools/, test/
├── src/
│   ├── localization/
│   │   ├── gnss_denied_fusion/   # Kendi EKF ve UKF düğümleri (Üye 2)
│   │   └── gnss_denied_slam/     # slam_toolbox yapılandırması (Üye 3)
│   ├── sensor_faults/            # gnss_denied_faults kesinti düğümü (Üye 4)
│   └── evaluation/               # ATE / RPE / NEES değerlendirme hattı (Üye 4)
├── scripts/                      # Bag kayıt betiği
├── tests/                        # Değerlendirme ve arıza testleri
├── experiments/                  # Deney verileri (CSV), grafikler, haritalar ve sonuç tabloları
└── docs/                         # Sunum, teknik rapor, simülasyon ve SLAM dokümanları
    └── demo/                     # Demo videoları
```

---

## 10. Dokümantasyon

| Doküman | İçerik |
| :--- | :--- |
| [docs/G14_sunum.pdf](docs/G14_sunum.pdf) | Final sunumu (23 slayt): problem, sistem, yöntemler, deneyler ve sonuçlar |
| [docs/technical_report.md](docs/technical_report.md) | Teknik rapor: kuramsal çerçeve, yöntem seçimleri, deneyler, F1–F6 başarısızlık analizi |
| [docs/simulation/README.md](docs/simulation/README.md) | Simülasyon ortamı, robot, sensörler ve kurulum |
| [docs/simulation/validation.md](docs/simulation/validation.md) | Simülasyonun teknik doğrulaması ve ölçülen frekanslar |
| [src/localization/gnss_denied_fusion/README.md](src/localization/gnss_denied_fusion/README.md) | EKF/UKF tasarımı, parametre seçimleri ve senaryo sonuçları |
| [docs/slam.md](docs/slam.md) | SLAM modülü, parametreler ve EKF–SLAM arayüzü |
| [src/sensor_faults/README.md](src/sensor_faults/README.md) | Sensör kesintisi düğümü ve kullanımı |
| [docker/README.md](docker/README.md) | Docker ortamı ve GPU notları |
| [experiments/results_summary.md](experiments/results_summary.md) | Tüm senaryoların sonuç tablosu ve grafik listesi |

---

## 11. İlerleme Kaydı

| Tarih | Ne Yapıldı? | Durum | Sonraki Adım |
| :--- | :--- | :--- | :--- |
| 22.11.2026 | GitHub reposu, klasör iskeleti ve README oluşturuldu. | Başlangıç kurulumu tamamlandı. | Modüllerin geliştirilmesi. |
| 13.12.2026 | Üye 1: ROS 2 Foxy + Gazebo 11 depo simülasyonu, AMR-01 modeli ve gürültü profilleri (10/10 test). | Simülasyon altyapısı doğrulandı. | Füzyon ve SLAM entegrasyonu. |
| 21.12.2026 | Üye 3: `slam_toolbox` tabanlı `gnss_denied_slam` paketi ve EKF–SLAM arayüz tanımı. | SLAM modülü hazır. | Füzyon düğümüyle birlikte deneme. |
| 22.12.2026 | Üye 2: Ubuntu 22.04 için Foxy + Gazebo 11 Docker ortamı; simülasyon frekansları doğrulama değerleriyle birebir aynı. | Ortam hazır. | Füzyon düğümlerinin geliştirilmesi. |
| 24.12.2026 | Üye 2: `robot_localization` yapılandırması, kendi EKF ve UKF düğümleri, `distance_noise`; SLAM ve değerlendirme hattıyla uyum testi. Üye 4: değerlendirme motoru ve ilk canlı deneyler. | Füzyon tamamlandı. | Ekibin kendi kodlarıyla tam deneyler. |
| 25.12.2026 | Üye 4: `gnss_denied_faults` düğümü; dört paketle S1–S4 canlı deneyleri ve teknik rapor. Üye 3: döngü kapatma parametre düzeltmesi. | Tam entegre sistem doğrulandı. | Branch'lerin birleştirilmesi. |
| 26.12.2026 | Tüm branch'ler `main`'e birleştirildi, dört paket birlikte derlendi, CV'ler eklendi, README güncellendi. | Entegrasyon tamamlandı. | Demo videosu ve final sunumu. |
| 27.12.2026 | Üye 2: RViz iz düğümü, tek komutla demo düzeni ve iki demo videosu (normal ve IMU kesintili loop). | Demo hazır. | Final sunumu. |
| 28.12.2026 | Final sunumu (`docs/G14_sunum.pdf`) eklendi, README'ye demo bölümü yazıldı. | Proje tamamlandı. | Sunum ve demo gösterimi. |

---

## 12. Kaynaklar

1. Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
2. Barfoot, T. D. (2017). *State Estimation for Robotics*. Cambridge University Press.
3. Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation*. Wiley-Interscience.
4. Wan, E. A., & Van Der Merwe, R. (2000). The Unscented Kalman Filter for Nonlinear Estimation. *IEEE AS-SPCC Symposium*, 153–158.
5. Cadena, C., et al. (2016). Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age. *IEEE Transactions on Robotics*, 32(6), 1309–1332.
6. Macenski, S., & Jambrecic, I. (2021). SLAM Toolbox: SLAM for the Dynamic World. *Journal of Open Source Software*, 6(61), 2783.
7. Moore, T., & Stouch, D. (2016). A Generalized Extended Kalman Filter Implementation for the Robot Operating System. *Intelligent Autonomous Systems 13*, 335–348.
8. Sturm, J., et al. (2012). A Benchmark for the Evaluation of RGB-D SLAM Systems. *IEEE/RSJ IROS*, 573–580.

Simülasyondaki robot modeli ROBOTIS TurtleBot3 simülasyon paketlerinden uyarlanmıştır, lisansı: [simulation/LICENSE](simulation/LICENSE).
