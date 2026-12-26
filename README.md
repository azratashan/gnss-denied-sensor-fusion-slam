# GNSS-Denied Localization with Multi-Sensor Fusion and SLAM

![Course](https://img.shields.io/badge/Ders-Robot%20Tasar%C4%B1m%C4%B1%20ve%20Uygulamalar%C4%B1-blue)
![Group](https://img.shields.io/badge/Grup-G14-informational)
![Topic](https://img.shields.io/badge/Konu%20No-14-success)
![Domain](https://img.shields.io/badge/Alan-Localization%20%7C%20SLAM%20%7C%20Sensor%20Fusion-orange)
![Status](https://img.shields.io/badge/Durum-Kurulum%20Tamamland%C4%B1-yellow)

**Üniversite:** Bursa Uludağ Üniversitesi — Bilgisayar Mühendisliği  
**Dönem:** 2026–2027 | **Grup ID:** G14 | **Konu No:** 14  

---

## Grup Üyeleri

| Ad Soyad | Öğrenci No | Sorumluluk Alanı | CV |
| :--- | :--- | :--- | :--- |
| Sudem Kırmız | 032390102 | Simülasyon Ortamı, Sensör Modelleri & Entegrasyon | [CV](cvs/Sudem_Kirmiz_CV.pdf) |
| Azra Taşhan | 032490092 | EKF / UKF State Estimation & Sensör Füzyonu | [CV](cvs/Azra_Tashan_CV.pdf) |
| Zeynep Zümral Kılıç | 032390021 | SLAM, Loop Closure & Haritalama | [CV](cvs/Zeynep_Zumral_Kilic_CV.pdf) |
| Kerem Bilgiç | 032490001 | Hata/Belirsizlik Analizi, Deneyler & Raporlama | [CV](cvs/Kerem_Bilgic_CV.pdf) |

---

## 1. Amaç, Problem Tanımı ve Kapsam

GNSS sinyalinin bulunmadığı, birbirine benzeyen koridorlara sahip endüstriyel bir yapıda uzun süre gezinen mobil robotlarda tek bir sensöre dayalı konum kestirimi zamanla bozulmaktadır. Bu projede; **teker odometrisi (wheel odometry)**, **ataletsel ölçüm birimi (IMU)** ve **çevresel sensörleri (LiDAR / kamera)** birleştiren bütünleşik bir durum kestirimi (*state estimation*) ve eşzamanlı konumlandırma-haritalama (*SLAM*) sistemi geliştirilecektir.

Proje kapsamında aşağıdaki temel problemler deneysel ve kuramsal olarak incelenecektir:
- **Sürüklenme (Drift):** Tek sensör veya salt odometri kullanımında zamanla biriken konum/yönelim hatası,
- **Yanlış Veri Eşleştirme (False Data Association):** Tekrarlanan endüstriyel koridorlarda algısal belirsizliklerin haritalamaya etkisi,
- **Kısmi Sensör Kaybı (Sensor Dropout):** Sensörlerden birinin geçici olarak devre dışı kalması veya gürültünün artması durumunda kalan kaynakların kestirime etkisi,
- **Global Poz Düzeltmesi ve Belirsizlik:** Döngü kapatma (*loop closure*) anındaki harita/yörünge düzeltmeleri ve tahmin edilen belirsizlik (kovaryans) ile gerçek konum hatası (*ground-truth*) arasındaki tutarlılık.

---

## 2. İş Paketleri

| İş Paketi | Kapsam |
| :--- | :--- |
| **İP-1** | Tekrarlanan koridorlara sahip sanal endüstriyel ortamın ve gürültülü sensör modellerinin kurulması |
| **İP-2** | Çoklu sensör füzyonu (Filtering vs. Smoothing) ve SLAM mimarisinin entegrasyonu |
| **İP-3** | Sensör kaybı, yüksek gürültü, tekrarlanan koridor ve loop closure deney senaryolarının kurgulanması |
| **İP-4** | Ground-truth referans verisiyle karşılaştırmalı performans, kovaryans tutarlılığı ve başarısızlık analizi |
| **İP-5** | Teorik araştırma raporu, mimari dokümantasyon ve nihai sunum |

---

## 3. Yöntemler, Algoritmalar ve Değerlendirme

- **Durum Kestirimi & Optimizasyon:** Bayesian Filtering, Extended Kalman Filter (EKF), Unscented Kalman Filter (UKF), Particle Filter, Factor Graph Optimization
- **Odometri & Haritalama:** Wheel Odometry, IMU, LiDAR / Visual Odometry, Loop Closure
- **Kuramsal & Deneysel Analiz:**
  - *Filtering* ve *Smoothing* yaklaşımlarının kuramsal ve deneysel karşılaştırması
  - Gürültü modeli (*noise model*) varsayımları ve *Observability* analizi
  - **Metrikler:** Absolute Trajectory Error (ATE), Relative Pose Error (RPE) ve kovaryans tutarlılığı (NEES)

---

## 4. Klasör Yapısı

```text
gnss-denied-sensor-fusion-slam/
├── README.md                 # Proje tanıtımı, kurulum, mimari ve ilerleme kaydı
├── cvs/                      # Tüm grup üyelerinin PDF formatındaki CV dosyaları
├── src/                      # Kaynak kodlar
│   ├── localization/         # EKF/UKF, Particle Filter, Factor Graph ve SLAM düğümleri
│   ├── sensor_faults/        # Gürültü enjeksiyonu ve kısmi sensör kaybı senaryoları
│   └── evaluation/           # Ground-truth karşılaştırma, ATE/RPE ve belirsizlik analizleri
├── simulation/               # Sanal endüstriyel ortam ve robot yapılandırması
│   ├── worlds/               # Tekrarlanan koridorlar içeren endüstriyel haritalar
│   ├── models/               # Robot ve sensör (IMU, LiDAR, Odometri) tanımları (URDF/SDF)
│   ├── config/               # Filtre ve SLAM parametre dosyaları (.yaml)
│   └── launch/               # Sistemi başlatan launch dosyaları
├── experiments/              # Karşılaştırmalı deney çıktıları, grafikler ve başarısızlık kayıtları
└── docs/                     # Teorik araştırma raporu, sistem mimarisi şemaları ve sunumlar
```

---

## 5. Kurulum, Simülasyon ve Değerlendirme Hattı

- **Üye 1 (`sudem/simulation-sensor-integration`):** Ubuntu 20.04, ROS 2 Foxy, Gazebo Classic 11, AMR-01, `32 × 24 m` 5 koridorlu depo.
- **Üye 2 (`azra/ekf-ukf`):** `osrf/ros:foxy-desktop` Docker altyapısı + `gnss_denied_fusion` (50 Hz kendi EKF & UKF düğümleri, `/odometry/filtered`, `/odometry/filtered_ukf`, `odom → base_footprint` TF, `distance_noise` desteği).
- **Üye 3 (`zeynep-zumral-slam`):** `gnss_denied_slam` (`slam_toolbox` `async_slam_toolbox_node`), `5 cm` `/map`, `map → odom` TF, `do_loop_closing:=true/false`.
- **Üye 4 (`kerem/evaluation-analysis` — Kerem Bilgiç):** `src/sensor_faults/` (`gnss_denied_faults` `/faulted/...` kesinti düğümü) + `src/evaluation/` (`/tf` bileşimi, ATE/RPE/NEES, 300 DPI grafikler).

### Kurulum ve Çalıştırma

```bash
git clone https://github.com/azratashan/gnss-denied-sensor-fusion-slam.git
cd gnss-denied-sensor-fusion-slam
pip install -r requirements.txt

# 1. Değerlendirme ve arıza enjeksiyonu birim testlerini çalıştır (13/13)
pytest tests/test_evaluation.py tests/test_sensor_faults.py -v

# 2. (ROS 2 Foxy Docker içi) S3 sensör kesintisi düğümünü başlat
ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3

# 3. Canlı ROS 2 Foxy bag (.db3/.mcap) dosyasını /tf (slam_toolbox) dahil 8 sütunlu CSV'ye çevir
python -m src.evaluation.rosbag_to_csv path/to/live_bag --scenario s4 --slam-key slam

# 4. Canlı Gazebo 11 CSV'leri üzerinden S1–S4 benchmark metriklerini (ATE, RPE, NEES) ve 300 DPI grafikleri üret
python -m src.evaluation.run_benchmark
```

---

## 6. Sistem Mimarisi, Deneyler ve Sonuçlar

Detaylı kuramsal çerçeve ($SE(2)$, Filtering vs. Smoothing, Gürültü Modelleri, Observability), yöntem seçim gerekçeleri, elenen alternatifler ve F1–F6 başarısızlık analizi için bkz. [docs/technical_report.md](docs/technical_report.md).

- **Karşılaştırmalı Deney Özet Tablosu (Canlı Gazebo 11):** [experiments/results_summary.md](experiments/results_summary.md)
- **Canlı Gazebo 11 300 DPI Grafikleri & 5 cm `slam_toolbox` Haritaları:** `experiments/figures_gazebo/` (`s1`–`s4` yörünge/ATE/RPE/NEES + `gazebo_slam_toolbox_maps.png`)
- **Tamamlayıcı F6 ($L_2$ vs. Cauchy) Ablasyonu & Sunum Akışı:** `experiments/figures/s4_f6_false_loop_closure.png`, [docs/presentation_outline.md](docs/presentation_outline.md)

---

## 7. Sürekli İlerleme Kaydı

| Tarih | Ne Yapıldı? | Mevcut Durum | Sonraki Adım |
| :--- | :--- | :--- | :--- |
| 22.11.2026 | GitHub reposu oluşturuldu, klasör iskeleti ve `README.md` hazırlandı. | Başlangıç kurulumu tamamlandı. | Grup üyelerinin CV'leri `cv/` klasörüne eklenecek ve literatür taramasına başlanacak. |
| 13.12.2026 | Üye 1 (`sudem/simulation-sensor-integration`) ROS 2 Foxy + Gazebo Classic 11 endüstriyel depo simülasyonunu, AMR-01 modelini ve gürültü profillerini tamamladı (10/10 test). | Simülasyon altyapısı doğrulandı. | EKF/UKF ve SLAM düğümlerinin entegrasyonu yapılacak. |
| 16.12.2026 | Üye 4 değerlendirme motoru (`src/evaluation/`), S1–S4 benchmark hattı ve ilk teknik rapor oluşturuldu. | Temel değerlendirme hattı kuruldu. | Ekip branch'lerinin arayüzlerine göre entegrasyon revizyonu yapılacak. |
| 22.12.2026 | Üye 2 (`azra/ekf-ukf`) ROS 2 Foxy + Gazebo 11 Docker altyapısını Ubuntu 22.04 üzerinde doğruladı; Üye 3 (`zeynep-zumral-slam`) `slam_toolbox` tabanlı `gnss_denied_slam` paketini ve EKF→SLAM arayüzünü tamamladı. | Simülasyon, Docker ve SLAM modülleri hazır. | Aşama 4 değerlendirme motoru ve rapor yeni arayüzlere göre revize edilecek. |
| 25.12.2026 | Üye 2'nin yeni `gnss_denied_fusion` (kendi 50 Hz EKF & UKF) paketi + Üye 4'ün yeni `src/sensor_faults/` (`gnss_denied_faults` `/faulted/...`) paketi + Üye 1 ve Üye 3 paketleri birlikte derlenip (`46/46` ROS 2 testi + `13/13` değerlendirme/arıza testi) 4 tam 59.2 m canlı Gazebo 11 bag'i (`185,977` mesaj) kaydedildi; final rapor ([docs/technical_report.md](docs/technical_report.md)) ve sunum planı ([docs/presentation_outline.md](docs/presentation_outline.md)) tamamen ekibin kendi kodlarının sonuçlarıyla güncellendi. | 4 üyeli tam entegre canlı sistem doğrulandı ve `kerem/evaluation-analysis` güncellendi. | Tüm branch'ler `main` üzerinde birleştirilecek ve CV PDF'leri eklenecek. |

---

## 8. Kaynaklar

- Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
- Barfoot, T. D. (2017). *State Estimation for Robotics*. Cambridge University Press.
- Cadena, C., et al. (2016). Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age. *IEEE Transactions on Robotics*, 32(6), 1309–1332.
- Sturm, J., et al. (2012). A Benchmark for the Evaluation of RGB-D SLAM Systems. *IEEE/RSJ IROS*, 573–580.
- Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation*. Wiley-Interscience.
