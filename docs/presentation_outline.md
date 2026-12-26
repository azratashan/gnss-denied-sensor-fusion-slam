# Grup G14 — Final Sunum Akışı, Slayt Planı ve Konuşma Notları

**Ders:** Robot Tasarımı ve Uygulamaları (2026–2027) — Bursa Uludağ Üniversitesi, Bilgisayar Mühendisliği  
**Konu No:** 14 | **Proje:** GNSS-Denied Localization with Multi-Sensor Fusion and SLAM  
**Önerilen Süre:** 10–12 dakika (12 Slayt + Soru-Cevap)

---

## Ekip Sunum Dağılımı

| Bölüm | Slaytlar | Sunucu | Süre |
| :--- | :---: | :--- | :---: |
| Problem, Kuram & Simülasyon | Slayt 1–4 | Üye 1 (Sudem Kırmız) | ~3 dk |
| EKF / UKF Füzyon & Docker Altyapısı | Slayt 5–6 | Üye 2 (Azra Taşhan) | ~2 dk |
| `slam_toolbox`, Loop Closure & Haritalama | Slayt 7 | Üye 3 (Zeynep Zümral Kılıç) | ~2 dk |
| Canlı Deney Sonuçları, F1–F6 & Sonuç | Slayt 8–12 | **Üye 4 (Kerem Bilgiç)** | ~4 dk |

---

## Slayt Bazlı İçerik ve Görsel Eşleştirmesi

### Slayt 1 — Kapak
* **Başlık:** GNSS Sinyalinin Bulunmadığı Endüstriyel Ortamlarda Çoklu Sensör Füzyonu ve SLAM ile Konumlandırma
* **Alt Bilgi:** Grup G14 (Sudem Kırmız, Azra Taşhan, Zeynep Zümral Kılıç, Kerem Bilgiç) — BUÜ Bilgisayar Mühendisliği
* **Görsel:** `docs/simulation/warehouse.jpg` (Endüstriyel depo genel görünümü)

### Slayt 2 — Problem Tanımı ve 4 Çekirdek Mühendislik Sorunu
* **Vurgu:** GNSS yokken birbirinin aynısı raf koridorlarında tek sensörlü konumlandırma başarısız olur.
* **4 Problem:** (1) Odometri & IMU sürüklenmesi (*drift*), (2) Tekrarlanan koridorlarda yanlış veri eşleştirme (*perceptual aliasing*), (3) Kısmi sensör kaybı (*dropout*), (4) Döngü kapatma ve kovaryans tutarlılığı (NEES).
* **Kritik Akademik Not:** Simülasyon ideal `/ground_truth/odom` gösterimi değildir; tüm kestiriciler gürültülü sensörlerden beslenir, referans yalnızca çevrimdışı ölçüm içindir.

### Slayt 3 — Kuramsal Arka Plan ($SE(2)$, Filtering vs. Smoothing, Observability)
* **Denklemler:** $SE(2)$ poz matrisi, Filtering ($p(x_t \mid u_{1:t}, z_{1:t})$: EKF vs. UKF) vs. Smoothing ($p(x_{0:t}, m \mid u_{1:t}, z_{1:t})$: Factor Graph + robust kernel $\rho$).
* **3 Varsayım İhlali:** IMU bias random walk, teker patinajı (ağır kuyruklu Gauss dışı hata), çok modlu algısal belirsizlik.
* **Observability:** GNSS yokken $(x, y, \theta)$ gözlenemez; düz raf koridorlarında 2B LiDAR boyuna eksende zayıf gözlenebilir (F5).

### Slayt 4 — Simülasyon Ortamı ve AMR-01 (Üye 1)
* **Altyapı:** ROS 2 Foxy + Gazebo Classic 11, `32 × 24 m` depo, 6 raf sırası, 5 özdeş koridor (`59.2 m` kapalı `route:=loop`, `0.26 m/s`).
* **Sensörler:** `/odom` (29.41 Hz), `/imu` (199.9 Hz — ideal `orientation` yasak), `/scan` (5.00 Hz, 360 ışın), `/ground_truth/odom` (`world` başlangıcı `(-13, 0)`).
* **Görsel:** `docs/simulation/amr.jpg` + `docs/simulation/station.jpg`
* **Kanıt:** Ham `/odom` tek turda **`4.36 m`** (`+0.336 rad`) sürüklenir; `10/10` birim testi geçti.

### Slayt 5 — Entegre Sistem Mimarisi ve TF Sahipliği (Üye 2)
* **Görsel:** `docs/technical_report.md` Bölüm 3.1'deki Mermaid mimari diyagramı.
* **TF Sözleşmesi:** Simülasyon `publish_odom_tf:=false` ile açılır → `odom → base_footprint` tek sahibi EKF/UKF (`/odometry/filtered`), `map → odom` tek sahibi `slam_toolbox` (`/map`, `5 cm`).
* **Docker Doğrulaması:** `osrf/ros:foxy-desktop` konteyneri ile Ubuntu 22.04 ve Windows Docker Desktop (WSL2) üzerinde tekrarlanabilir `RTF ≈ 1.00`.

### Slayt 6 — Kendi EKF & UKF Füzyonumuz ve Elenen Alternatifler (Üye 2)
* **Girdiler:** `/odom` twist (`vx, vyaw`) + `/imu` `angular_velocity.z` (ideal `orientation` kesinlikle kapalı); `gnss_denied_fusion` (50 Hz).
* **Neden EKF & UKF?** Sürekli yüksek frekanslı lokal katman; AMCL/Particle Filter statik harita gerektirdiği için elendi.
* **Kovaryans Bulgusu:** Nominal S1'de kendi EKF/UKF'miz tutarlı (`ANEES = 0.13`); `high_noise` S2'de `+2%` teker yanlılığıyla `ANEES = 7.17 / 7.02`'ye çıkar, `distance_noise:=0.01` ile `0.58`'e dengelenir. Ham `/odom` ise sabit kovaryansla aşırı iyimserdir (`ANEES > 480,000`).

### Slayt 7 — 2B LiDAR SLAM ve Döngü Kapatma (Üye 3)
* **Modül:** `gnss_denied_slam` (`slam_toolbox` `async_slam_toolbox_node`, `5 cm` çözünürlük, gerçek LDS-01 menzili `3.5 m`).
* **Doğrulama Eşikleri:** `loop_search_maximum_distance: 3.0 m`, `chain_size: 10`, `response_coarse: 0.35`, `response_fine: 0.45`.
* **Görsel:** **`experiments/figures_gazebo/gazebo_slam_toolbox_maps.png`** (Canlı Gazebo 11 `do_loop_closing:=false` vs. `true` yan yana 5 cm depo haritası!).

### Slayt 8 — Değerlendirme Motoru, Arıza Aktarıcısı ve Deney Protokolü (Üye 4 — Kerem)
* **Boru Hattı (`src/evaluation/` & `src/sensor_faults/`):** `gnss_denied_faults` (`/faulted/...` kesinti düğümü) + `rosbag_to_csv.py` (`/tf` `T_map_base = T_map_odom · T_odom_base`) → `(-13, 0) ↔ (0, 0)` $SE(2)$ hizalama → **ATE, RPE, NEES** (`13/13` değerlendirme/arıza testi + `46/46` ROS 2 testi).
* **4 Standart Canlı Gazebo 11 Senaryosu (`~158 MiB`, `185,977` mesaj — 4 ekip paketi birlikte):**
  * **S1:** Nominal (`normal`) | **S2:** `high_noise` (`+2%` wheel bias, `5×` LiDAR gürültüsü) | **S3:** `gnss_denied_faults` (`15 s` LiDAR + `13 s` IMU kesintisi) | **S4:** `do_loop_closing` Açık vs. Kapalı + F6 ablasyonu.

### Slayt 9 — Tam Entegre Canlı Gazebo 11 Karşılaştırmalı Sonuçlar (Üye 4 — Kerem)
* **Görsel (Ana Grafik):** **`experiments/figures_gazebo/s4_trajectory_2d.png`** (Tüm 5 yöntem + depo rafları tek karede!).
* **Vurgu Sayıları (Canlı Gazebo 11 `59.2 m` döngü — Ekibin Kendi Kodlarıyla):**
  * Ham `/odom`: **2.199 m** RMSE (`Max 4.434 m`) — raf sırasını kesip `y = -4.26 m`'ye kayar.
  * Kendi **EKF / UKF**'imiz (`gnss_denied_fusion`): **0.221 / 0.220 m (`-%90.0`, `0.82°` yaw, `ANEES = 0.13`, Consistent)**.
  * `slam_toolbox` `LC Off` (doğrulanmış `False`): **1.306 m** (`Yaw 2.90°`) vs. `LC On`: **1.489 m** (`Yaw 3.79°`) — simetrik koridorlarda tek başına LC'nin iyileşme garantilemediğini kanıtlar!

### Slayt 10 — Gürültü (S2) ve Sensör Kesintisi (S3) Dayanıklılığı (Üye 4 — Kerem)
* **Görsel:** `experiments/figures_gazebo/s2_ate_over_time.png` ve `experiments/figures_gazebo/s3_ate_over_time.png` (gri gölgeli kesinti pencereleriyle).
* **Bulgular:**
  * **S2 (`high_noise`):** `+2%` teker yanlılığı EKF/UKF ATE'sini `0.220 → 0.381 m` (`+%73`), ANEES'i `7.17 / 7.02` düzeyine çıkardı (`distance_noise:=0.01` ile `0.58`'e çekilir); `slam_toolbox` ATE'si `1.915 m` oldu.
  * **S3 (Dropout):** `gnss_denied_faults` kesintisinde EKF/UKF **`0.252 / 0.251 m`** (Consistent) ve `slam_toolbox` **`1.632 m`** ile sürüşü kesintisiz tamamladı.

### Slayt 11 — Başarısızlık Analizi: F1–F6 ve İki Çarpıcı Kanıt (Üye 4 — Kerem)
* **Görsel:** **`experiments/figures/s4_f6_false_loop_closure.png`** (F6 $L_2$ harita katlanması `2.68 m` / Max `4.47 m`) + F1–F6 özet tablosu.
* **İki Çarpıcı Bulgu:**
  1. **Canlı F5 & Simetrik Koridor LC Sınırı:** `22 m` düz raf koridorlarında `3.5 m` menzilli LiDAR uç duvarları göremediğinden `slam_toolbox` boyuna hareketi eksik kestirdi (`1.306–1.489 m` vs. kendi EKF/UKF `0.220 m`), ayrıca doğrulanmış `LC Off` (`1.306 m`) tek turda `LC On`'dan (`1.489 m`) hafif daha iyi kaldı!
  2. **F3 & F6 (Kovaryans & Yanlış Kapanış):** Statik kovaryanslı `/odom` (`ANEES = 483,634`) tehlikeli biçimde aşırı iyimser; S2'de `k=0` iken hem EKF (`7.17`) hem UKF (`7.02`) birlikte aşırı güvene kayar (`distance_noise:=0.01` ile düzelir); robust olmayan $L_2$ yanlış loop closure haritayı `2.68 m` (Max `4.47 m`, ANEES `312.15`) katlıyor.

### Slayt 12 — Sonuç, Sim-to-Real Boşluğu ve Gelecek Çalışmalar (Üye 4 — Kerem)
* **Ana Çıkarım:** Güvenilir GNSS'siz navigasyon tek algoritma değil, **kalibre edilmiş lokal UKF (`odom → base_footprint`) + robust döngü kapatmalı SLAM (`map → odom`)** hiyerarşisidir.
* **Gelecek İyileştirmeler:** `slam_toolbox` `distance_variance_penalty` ayarıyla F5 koridor sıkışmasının azaltılması, marjinal SLAM kovaryans yayını, dinamik engel filtreleme ve 3B ($SE(3)$) genişleme.

---

## Jüri / Hoca İçin Olası Soru-Cevap (Q&A) Hazırlığı

1. **Soru: *"Canlı Gazebo'da `slam_toolbox` neden EKF/UKF'den (`0.220 m`) daha yüksek ATE (`1.489 m`) üretti?"***
   * **Cevap:** Bu bir kod hatası değil, endüstriyel depolarda çok iyi bilinen **F5 boyuna geometrik dejenerasyon** fenomenidir. AMR-01'in `model.sdf`'deki gerçek LiDAR menzili `3.5 m` olduğundan (`slam_toolbox` logunda `12.0 m`'den `3.5 m`'ye kırpıldığı görülür), `22 m`'lik tamamen düz, özelliksiz raf koridorlarında 2B LiDAR uç duvarları göremez ve yalnızca paralel düz raf duvarlarını görür; tarama eşleştirici boyuna ilerlemeyi eksik kestirir. Bu bulgu [s4_trajectory_2d.png](../experiments/figures_gazebo/s4_trajectory_2d.png) üzerinde doğrudan kanıtlanmıştır.
2. **Soru: *"S1'de EKF (`0.221 m`) ile UKF (`0.220 m`) neden neredeyse aynı sonucu verdi, S2'de ANEES neden `7.17`'ye çıktı?"***
   * **Cevap:** Yönelim belirsizliğinin küçük olduğu nominal rejimde (`σ_yaw ≈ 0.05 rad`) doğrusal yaklaşım geçerli olduğundan EKF ve UKF aynı sonuca yakınsar (büyük başlangıç yönelim belirsizliğinde `σ = 30°` UKF üstünlüğü Üye 2'nin `filter_scenarios.py` testinde gösterilmiştir). S2'de `+2%` tekerlek ölçek hatası zamanla değil yolla biriktiği için varsayılan `distance_noise=0` ayarında ANEES `7.17`'ye çıkar; Üye 2'nin `distance_noise:=0.01` terimi açıldığında ANEES `0.58` ile güvenli aralığa çekilir.
3. **Soru: *"Simülatörün ideal ground-truth verisinin algoritmalara sızmadığını nasıl garanti ettiniz?"***
   * **Cevap:** `/ground_truth/odom` yalnızca `ros2 bag record` tarafından kaydedilir; ne `ekf_node`/`ukf_node` ne de `slam_toolbox` bu topic'e abone olur. Ayrıca `/imu` mesajının ideal `orientation` alanı `imu0_config` içinde açıkça `false` yapılmıştır.
