# GNSS Sinyalinin Bulunmadığı Endüstriyel Ortamlarda Çoklu Sensör Füzyonu ve SLAM ile Konumlandırma — Teknik Araştırma, Mimari Entegrasyon ve Değerlendirme Raporu

**Üniversite:** Bursa Uludağ Üniversitesi — Bilgisayar Mühendisliği  
**Ders:** Robot Tasarımı ve Uygulamaları (2026–2027)  
**Grup ID:** G14 | **Konu No:** 14 | **Rapor Tarihi:** 25.12.2026  

| Üye | Ad Soyad | Öğrenci No | Sorumluluk Alanı | Aktif Branch / Modül |
| :--- | :--- | :--- | :--- | :--- |
| **Üye 1** | Sudem Kırmız | 032390102 | Simülasyon Ortamı, Sensör Modelleri & Entegrasyon | `sudem/simulation-sensor-integration` (`simulation/`) |
| **Üye 2** | Azra Taşhan | 032490092 | EKF / UKF State Estimation, Sensör Füzyonu & Docker | `azra/ekf-ukf` (`docker/`, `src/localization/gnss_denied_fusion/`) |
| **Üye 3** | Zeynep Zümral Kılıç | 032390021 | SLAM, Loop Closure & Haritalama | `zeynep-zumral-slam` (`src/localization/gnss_denied_slam/`) |
| **Üye 4** | **Kerem Bilgiç** | **032490001** | **Hata/Belirsizlik Analizi, Deneyler & Raporlama** | `kerem/evaluation-analysis` (`src/evaluation/`, `src/sensor_faults/`, `experiments/`, `docs/`) |

---

## 1. Özet ve Problem Tanımı

GNSS sinyalinin ulaşamadığı, birbirine görsel ve geometrik olarak benzeyen raf koridorlarına sahip kapalı endüstriyel depolarda otonom mobil robotların (AMR) uzun süreli konumlandırılması, tek bir sensörle çözülemeyen çok boyutlu bir kestirim problemidir. Teker odometrisi zemin sürtünmesi, lastik kayması (*tyre scrub*) ve kalibrasyon yanlılığı nedeniyle zamanla sınır tanımayan sürüklenme (*drift*) üretir; IMU jiroskopu yönelimde *bias random walk* kaynaklı sapma biriktirir; 2B LiDAR ise uzun, simetrik koridorlarda boyuna eksende geometrik dejenerasyona ve tekrarlanan raf yapılarında yanlış veri eşleştirmeye (*perceptual aliasing*) maruz kalır.

Bu çalışma; **teker odometrisi (`/odom`)**, **IMU (`/imu`, ideal `orientation` hariç)** ve **2B LiDAR (`/scan`)** sensörlerini ROS 2 Foxy + Gazebo Classic 11 üzerinde iki katmanlı bir mimaride (**EKF/UKF lokal füzyon** + **`slam_toolbox` küresel poz grafiği SLAM**) birleştiren sistemin kuramsal çerçevesini, entegre veri/TF sözleşmesini, **ATE, RPE ve NEES** tabanlı değerlendirme motorunu ve **F1–F6 başarısızlık analizini** sunmaktadır.

### Araştırma Soruları

1. **AS-1 (Sürüklenme ve Katmanlı Füzyon Kazancı):** `32 × 24 m` endüstriyel deponun `59,2 m`'lik kapalı döngü rotasında (`route:=loop`) salt `/odom` ile karşılaştırıldığında, lokal EKF/UKF füzyonu ve küresel `slam_toolbox` (döngü kapatma açık/kapalı) global konum hatasını (ATE) ve lokal sürüklenme hızını (RPE) ne ölçüde iyileştirmektedir?
2. **AS-2 (Gauss Dışı Gürültü, Sensör Kaybı ve Kovaryans Tutarlılığı):** Yüksek gürültü + teker patinajı (S2) ve geçici LiDAR/IMU kesintisi (S3) altında kestiricilerin bildirdiği belirsizlik kovaryansı gerçek konum hatasıyla istatistiksel olarak tutarlı ($\chi^2$ / NEES) kalabilmekte midir?
3. **AS-3 (Algısal Belirsizlik ve Loop Closure Etkisi):** Birbirine özdeş 5 depo koridorunda (`y = -7.2, -3.6, 0, 3.6, 7.2 m`) `do_loop_closing:=true` ile `do_loop_closing:=false` arasındaki nicel fark nedir ve yanlış bir döngü kapatma kısıtı (F6) robust çekirdek olmadan haritayı nasıl bozmaktadır?

---

## 2. Kuramsal Çerçeve

### 2.1. Düzlemsel Durum Uzayı: $SE(2)$

Düzlemsel endüstriyel depo zemininde robotun pozu $x_k = [p_{x,k},\; p_{y,k},\; \theta_k]^T$ olarak tanımlanır ve özel Öklid grubu $SE(2)$ içinde $3 \times 3$ homojen dönüşüm matrisiyle temsil edilir:

$$T_k = \begin{bmatrix} \cos\theta_k & -\sin\theta_k & p_{x,k} \\ \sin\theta_k & \cos\theta_k & p_{y,k} \\ 0 & 0 & 1 \end{bmatrix} \in SE(2)$$

Tüm açı farkları ve yönelim artıkları $[-\pi, \pi]$ aralığında süreksizlik oluşturmamak için birim çember üzerinde sarılır:

$$\Delta\theta = \operatorname{atan2}\!\big(\sin(\theta_{\text{gt}} - \hat{\theta}),\; \cos(\theta_{\text{gt}} - \hat{\theta})\big)$$

### 2.2. Filtering vs. Smoothing

Olasılıksal durum kestirimi iki temel paradigmaya dayanır:

* **Filtering — $p(x_t \mid u_{1:t}, z_{1:t})$:** Yalnızca anlık durumu (*Prediction* + *Correction*) kestirir ve geçmiş durumları marjinalize eder. Sabit zamanlıdır ($O(1)$) ancak geçmişteki doğrusallaştırma hatalarını sonradan düzeltemez.
  * **EKF:** Doğrusal olmayan kinematik modeli 1. derece Taylor/Jacobian ile anlık tahmin etrafında doğrusallaştırır. Büyük yönelim hatası veya patinajda hatalı çalışma noktası etrafında alınan Jacobian, kovaryansın küçülmesine ve filtrenin **aşırı iyimser (*overconfident*)** olmasına yol açar.
  * **UKF:** *Unscented Transform* (sigma noktaları) ile doğrusal olmayan dönüşümü doğrudan örnekler; Jacobian gerektirmez, kovaryans propagasyonunda EKF'den daha tutarlıdır, ancak tek modlu Gauss varsayımını korur.
  * **Particle Filter:** Çok modlu dağılımları temsil edebilir; ancak yüksek boyutlu sürekli durum uzayında boyut laneti ve parçacık tükenmesi (*particle depletion*) nedeniyle tam haritalama katmanında verimsizdir.
* **Smoothing — $p(x_{0:t}, m \mid u_{1:t}, z_{1:t})$ (Pose-Graph / Factor Graph Optimization):** `slam_toolbox` düğümünün temel aldığı bu yaklaşım, tüm anahtar kare (*keyframe*) pozlarını ardışık tarama eşleştirme (*scan matching*) ve döngü kapatma (*loop closure*) kenarlarıyla seyrek bir doğrusal olmayan en küçük kareler problemi olarak optimize eder:

$$X^* = \arg\min_{X} \sum_{(i,j) \in \mathcal{E}} \rho\!\left(\big\| e_{ij}(x_i, x_j, z_{ij}) \big\|_{\Omega_{ij}}^2\right), \qquad \|e\|_{\Omega}^2 = e^T \Omega e$$

Burada $e_{ij} = \operatorname{t2v}(Z_{ij}^{-1} T_i^{-1} T_j)$ göreli $SE(2)$ artığı, $\Omega_{ij} = \Sigma_{ij}^{-1}$ bilgi matrisi ve $\rho(\cdot)$ aykırı döngü kapatma kenarlarının etkisini sınırlayan robust maliyet fonksiyonudur (Huber/Cauchy; standart $L_2$'de $\rho(s)=s$).

### 2.3. Gürültü Modelleri ve Varsayım İhlalleri

Klasik Kalman filtrelerinin $w_t \sim \mathcal{N}(0, Q)$ ve $v_t \sim \mathcal{N}(0, R)$ sıfır ortalamalı beyaz Gauss gürültüsü varsayımı üç durumda kırılır:

1. **IMU Jiroskop Bias Random Walk:** $\tilde{\omega}(t) = \omega(t) + b_g(t) + \eta_g(t)$, $\dot{b}_g(t) = \eta_{bg}(t)$. Ayrıştırılamayan $b_g(t)$ sapması zamanla yönelimde doğrusal ($\propto t$), konumda parabolik ($\propto t^2$) sürüklenme oluşturur.
2. **Gauss Dışı Ağır Kuyruklu Teker Kayması (Wheel Slip):** Yerinde dönüşlerdeki lastik sürtünmesi (*tyre scrub*) ve kalibrasyon ölçek yanlılığı (`wheel_bias = +2%`, `high_noise` profili) ağır kuyruklu aykırı değerler üretir. Bu durum yalnızca kuramsal değil; Üye 1'in Gazebo 11 doğrulamasında `normal` profilde bile `59,2 m` döngü sonunda `/odom`'un `4,36 m` konum ve `+0,336 rad` yönelim kayması biriktirdiği doğrudan ölçülmüştür.
3. **Çok Modlu Algısal Belirsizlik (Perceptual Aliasing):** Depodaki 6 özdeş raf sırası (`22 × 1,2 × 2,4 m`) ve 5 paralel koridor nedeniyle farklı koridorlardan alınan 2B LiDAR taramaları yüksek benzerlik gösterir; bu da yanlış loop closure riskini artırır.

### 2.4. Observability (Gözlenebilirlik) Analizi

* **GNSS Yokluğunda Global Poz:** Yalnızca `/odom` ve `/imu` ile mutlak $(x, y, \theta)$ gözlenebilir değildir; belirsizlik zamanla sınırsız büyür.
* **Yaw Gözlenemezliği:** İvmeölçer yerçekimi üzerinden *roll* ve *pitch*'i gözlemleyebilir, ancak *yaw* açısı gözlenemezdir. Bu nedenle Üye 1'in simülasyonunda `/imu`'nun ideal `orientation` alanı özellikle yasaklanmıştır.
* **Koridor Boyuna Dejenerasyonu:** Uzun düz raf koridorlarında 2B LiDAR yalnızca koridora dik eksende (yanal) güçlü geometrik kısıt üretir; koridor boyunca (boyuna) bilgi matrisi zayıf gözlenebilir (*degenerate*) kalır.
* **Bias Ayrıştırılabilirliği:** Jiroskop bias'ı ancak yeterli hareket uyarımı (*persistent excitation*) ve dış referans (LiDAR tarama eşleştirme / loop closure) birlikte mevcut olduğunda kararlı biçimde ayrıştırılabilir.

---

## 3. Entegre Sistem Mimarisi ve Yöntem Seçim Gerekçeleri

### 3.1. Gerçek Ekip Mimarisi, ROS 2 Topic ve TF Sahipliği

Aşağıdaki diyagram, reponun 4 aktif dalının (`sudem/simulation-sensor-integration`, `azra/ekf-ukf`, `zeynep-zumral-slam` ve Aşama 4 `src/evaluation/`) gerçek ROS 2 Foxy arayüzlerini ve TF sahipliği sözleşmesini göstermektedir:

```mermaid
flowchart LR
    subgraph SIM["Üye 1: gnss_denied_simulation (ROS 2 Foxy / Gazebo 11 / AMR-01)"]
        ENC["diff_drive<br/>/encoder/odom"] --> WM["wheel_measurement<br/>1 + wheel_bias<br/>(publish_odom_tf:=false)"]
        LID["2B LiDAR (360 ışın)<br/>/scan (5.00 Hz, base_scan)"]
        IMU["IMU<br/>/imu (199.9 Hz, imu_link)<br/>orientation KULLANILMAZ"]
        P3D["P3D Referans<br/>/ground_truth/odom (29.41 Hz)<br/>world → base_footprint, (-13, 0)"]
    end

    WM -->|/odom 29.41 Hz| FAULT["Arıza Enjeksiyonu (S2/S3)<br/>/faulted/odom, /faulted/imu, /faulted/scan"]
    IMU --> FAULT
    LID --> FAULT

    FAULT --> FUS["Üye 2: gnss_denied_fusion (azra/ekf-ukf)<br/>Kendi EKF (50 Hz, /odometry/filtered) + UKF (/odometry/filtered_ukf)<br/>Tek TF Sahibi: odom → base_footprint"]

    FUS -->|"TF: odom → base_footprint"| SLAM["Üye 3: gnss_denied_slam (zeynep-zumral-slam)<br/>slam_toolbox (async_slam_toolbox_node)<br/>Yayın: /map (5 cm)<br/>Tek TF Sahibi: map → odom"]
    FAULT -->|/scan| SLAM

    WM --> BAG["ros2 bag record (.db3/.mcap)<br/>/ground_truth/odom, /odom,<br/>/odometry/filtered, /map, /tf"]
    FUS --> BAG
    SLAM --> BAG
    P3D -.->|"Algoritmalardan İzole<br/>Yalnızca Çevrimdışı Değerlendirme"| BAG

    BAG --> EVAL["Üye 4: src/evaluation/ (Kerem Bilgiç)<br/>rosbag_to_csv.py (TF: map→odom→base_footprint)<br/>SE(2) Başlangıç Hizalama (-13,0 ↔ 0,0)<br/>ATE / RPE / NEES + 300 DPI Grafikler"]
```

**Ekip İçi Kesin Arayüz Kuralları:**
1. **Tek TF Sahipliği:** Tam füzyon koşusunda simülasyon mutlaka `publish_odom_tf:=false` ile açılır. `odom → base_footprint` TF'sinin tek sahibi Üye 2'nin EKF/UKF düğümü, `map → odom` TF'sinin tek sahibi Üye 3'ün `slam_toolbox` düğümüdür.
2. **Ground-Truth İzolasyonu:** `/ground_truth/odom` (`world → base_footprint`) hiçbir filtre veya SLAM düğümüne bağlanmaz; yalnızca `rosbag2` kaydı ve çevrimdışı değerlendirme için kullanılır.
3. **SLAM Pozunun `/tf`'den Geri Çatılması:** `slam_toolbox` doğrudan `/slam/odom` yayınlamak yerine `map → odom` dönüşümünü `/tf` üzerinden verir. Bu nedenle `src/evaluation/rosbag_to_csv.py`, her `odom → base_footprint` zaman damgasında en güncel `map → odom` dönüşümünü $SE(2)$ matris çarpımıyla birleştirerek küresel SLAM yörüngesini oluşturur:
   $$T_{\text{map} \to \text{base\_footprint}}(t) = T_{\text{map} \to \text{odom}}(t) \cdot T_{\text{odom} \to \text{base\_footprint}}(t)$$
4. **Başlangıç Koordinat Hizalaması:** Robot `world` çerçevesinde `(-13.0, 0.0, 0.0)` istasyonunda başlarken `/odom` ve `map` yerel `(0.0, 0.0, 0.0)` noktasında başlar. `src/evaluation/preprocess.py`, ilk poz üzerinden sabit $SE(2)$ dönüşümü ($T_{\text{align}} = Q_0 P_0^{-1}$) uygular ve 2×2 konum kovaryansını $R_{\text{align}} \Sigma_{xy} R_{\text{align}}^T$ ile döndürür.

### 3.2. Yöntem Seçim Gerekçeleri ve Elenen Alternatifler

| Bileşen | Seçilen Çözüm | Bilimsel & Mühendislik Gerekçesi | Elenen Alternatif & Elenme Nedeni |
| :--- | :--- | :--- | :--- |
| **Simülasyon & Konteyner** | ROS 2 Foxy + Gazebo Classic 11 + Docker (`osrf/ros:foxy-desktop`) | AMR-01'in gerçekçi fiziksel teker kayması ve 360 ışınlı LiDAR üretimi; Docker sayesinde Ubuntu 22.04 ana sistemlerde dahi RTF = `1.00` ile tekrarlanabilirlik | **Salt kinematik 2B oyuncak simülatör:** Lastik sürtünmesi ve gerçek ROS 2 TF/QoS davranışını yansıtmaz. |
| **Lokal Durum Kestirimi** | EKF ve UKF (`/odom` + `/imu`) | Sürekli yüksek frekanslı `odom → base_footprint` kestirimi; doğrusal olmayan dönüşlerde Jacobian hatası (EKF) ile sigma-nokta tutarlılığının (UKF) doğrudan kıyaslanabilmesi | **Particle Filter (AMCL):** Önceden bilinen statik harita gerektirir; bilinmeyen ortamda eşzamanlı haritalama için uygun değildir. |
| **Küresel SLAM** | `slam_toolbox` (`async_slam_toolbox_node`) | ROS 2 Foxy ile yerel entegrasyon, `5 cm` çözünürlüklü `/map`, `do_loop_closing:=true/false` anahtarı ile kontrollü deney olanağı ve Karto/Ceres poz grafiği optimizasyonu | **GMapping / EKF-SLAM:** GMapping parçacık tükenmesine açıktır ve `do_loop_closing` poz-grafiği kıyaslaması sunmaz; EKF-SLAM $O(N^2)$ ölçeklenir. |
| **Değerlendirme Motoru** | Saf Python (`src/evaluation/` + `rosbags`) | ROS 2 kurulumundan bağımsız `.db3`/`.mcap` + `/tf` okuma, deterministik ATE/RPE/NEES ve 300 DPI grafik üretimi | **Canlı düğüm içi hata hesabı:** Tekrarlanabilirliği zayıflatır ve `/ground_truth/odom` izolasyonunu riske atar. |

---

## 4. Simülasyon Doğrulaması, SLAM Parametreleri ve Deney Protokolü

### 4.1. Gerçek Gazebo 11 ve Docker Doğrulama Bulguları (Üye 1 & Üye 2)

Ekibin gerçek ROS 2 Foxy + Gazebo Classic 11 ortamında (hem yerel Ubuntu 20.04 hem de Ubuntu 22.04 üzerinde `docker/run.sh` ile 22.12.2026 tarihinde) doğruladığı ölçümler aşağıdadır:

| Ölçüm / Arayüz | Gerçek Doğrulama Sonucu | Kaynak Modül |
| :--- | :--- | :--- |
| Depo Geometrisi | `32 × 24 m` iç alan, `6` raf sırası (`22 × 1,2 × 2,4 m`), `5` özdeş koridor (`y = -7.2, -3.6, 0, 3.6, 7.2 m`) | `simulation/tools/check_warehouse.py` |
| Sensör Frekansları (Sim. Zamanı) | `/scan`: `5.00 Hz` (360 ışın), `/imu`: `199.9 Hz`, `/odom`: `29.41 Hz`, `/ground_truth/odom`: `29.41 Hz` | `docs/simulation/validation.md` & `docker/README.md` |
| Gerçek Zaman Faktörü (RTF) | Yerel Ubuntu 20.04: `0.984–0.996`; Docker (Ubuntu 22.04, `gui:=true rviz:=true`): `1.00` | `docker/README.md` |
| Kapalı Döngü Ham Odometri Sapması (`route:=loop`, `59.2 m`, `~287 s`, `normal`) | `world` bitişi: `(-13.025, 0.198) m` (~`20 cm` kapanış); `/odom` bitişi: `(0.96, -4.26) m` → **`4.36 m` konum ve `+0.336 rad` (`19.25°`) yönelim drift'i** | `docs/simulation/validation.md` |
| Gürültü Profilleri (`sensor_profiles.yaml`) | `ideal` (`0`), `normal` (LiDAR `0.01 m`, gyro `0.0002 rad/s`, accel `0.017 m/s²`), `high_noise` (LiDAR `0.05 m`, gyro `0.002 rad/s`, accel `0.085 m/s²`, `wheel_bias: +2%`) | `simulation/config/sensor_profiles.yaml` |

> **Simülatör İdeal Referans Ayrımı:** Yukarıdaki `4.36 m` deneysel fark, simülasyonun ideal poz görselleştirmesinden ibaret olmadığını açıkça göstermektedir. `/ground_truth/odom` yalnızca değerlendirmede referans alınmakta; robotun kendi `/odom` ve sensör verileri fiziksel kayma ve gürültü içermektedir.

### 4.2. Üye 3 (`gnss_denied_slam`) Kritik `slam_toolbox` Parametreleri

`src/localization/gnss_denied_slam/config/mapper_params.yaml` içinde sabitlenen kritik parametreler:
* **Harita & Hareket Eşikleri:** `resolution: 0.05 m` (5 cm), `max_laser_range: 12.0 m` (çalışma anında AMR-01 `model.sdf`'deki gerçek LDS-01 sensör limiti olan **`3.5 m`**'ye kırpılır), `minimum_travel_distance: 0.25 m`, `minimum_travel_heading: 0.20 rad`, `map_update_interval: 2.0 s`.
* **Döngü Kapatma Doğrulama Eşikleri:** `do_loop_closing: true` (kıyas koşusunda `false`), `loop_search_maximum_distance: 3.0 m`, `loop_match_minimum_chain_size: 10`, `loop_match_minimum_response_coarse: 0.35`, `loop_match_minimum_response_fine: 0.45`, `loop_search_space_dimension: 8.0 m`.

### 4.3. Deney Senaryoları (S1–S4) ve Değerlendirme Metrikleri

| Kod | Senaryo | Profil & Enjekte Edilen Koşul | Test Edilen Temel Fenomen |
| :--- | :--- | :--- | :--- |
| **S1** | Nominal (Baseline) | `normal`, tüm sensörler aktif, `route:=loop` (`59.2 m`) | Temel doğrulama ve uzun dönem drift |
| **S2** | Yüksek Gürültü & Patinaj | `high_noise` (`+2%` wheel bias) + `65–95 s`, `175–205 s` patinaj | Gauss dışı aykırı değerler, EKF vs. UKF kovaryans tutarlılığı |
| **S3** | Kısmi Sensör Kaybı (Dropout) | `normal` + `/faulted/...` üzerinden `15 s` LiDAR (bag zamanı `103–118 s`) ve `13 s` IMU (`188–201 s`) kesintisi | Arıza dayanıklılığı, dead reckoning ve kovaryans davranışı |
| **S4** | Tekrarlanan Koridor & Döngü | `normal`, `145–165 s` simetrik koridor geçişi, `235 s` başlangıca dönüş; `do_loop_closing` **true vs. false** | Geometrik dejenerasyon (F5), loop closure düzeltmesi ve yanlış veri eşleştirme (F6) |

**Metrik Formülleri (`src/evaluation/metrics.py`):**
* **ATE (Global Konum Doğruluğu):**
  $$e_{\text{ATE},k} = \sqrt{(x_k - \hat{x}_k)^2 + (y_k - \hat{y}_k)^2}, \qquad \text{ATE}_{\text{RMSE}} = \sqrt{\frac{1}{N} \sum_{k=1}^{N} e_{\text{ATE},k}^2}$$
* **RPE (Lokal Sürüklenme Hızı, $\Delta = 1.0\text{ s}$):**
  $$E_k = \left(Q_k^{-1} Q_{k+\Delta}\right)^{-1} \left(P_k^{-1} P_{k+\Delta}\right), \qquad \text{RPE}_{\text{RMSE}} = \sqrt{\frac{1}{N-\Delta} \sum_{k=1}^{N-\Delta} \|\operatorname{trans}(E_k)\|_2^2}$$
* **NEES / ANEES (Kovaryans Tutarlılığı, $d = 2$):**
  $$\epsilon_k = e_k^T \Sigma_k^{-1} e_k, \qquad \text{ANEES} = \frac{1}{N} \sum_{k=1}^{N} \epsilon_k$$
  Tutarlı 2B Gauss kestiriminde $\epsilon_k \sim \chi^2_2$, beklenen değer $E[\text{NEES}] = 2.00$ ve %95 çift yönlü güven aralığı $[0.051,\; 7.378]$'dir. $\text{ANEES} > 7.378 \implies$ **Aşırı İyimser (*Overconfident*)**; aralık içi $\implies$ **Tutarlı (*Consistent*)**; $\text{ANEES} < 0.051 \implies$ **Aşırı Temkinli (*Pessimistic*)**.

---

## 5. Karşılaştırmalı Deney Sonuçları (4 Üyeli Tam Entegre Canlı Gazebo Classic 11)

> **Canlı Simülasyon Veri Kaynağı ve Doğrulama Zinciri:** Aşağıdaki birincil deney tablosu ve 17 adet 300 DPI grafik, **`osrf/ros:foxy-desktop` + Gazebo Classic 11.11** Docker konteyneri içinde **ekibin 4 gerçek ROS 2 paketinin tamamı** (`gnss_denied_simulation` — Üye 1, `gnss_denied_fusion` — Üye 2'nin kendi 50 Hz EKF ve UKF düğümleri, `gnss_denied_slam` — Üye 3'ün `slam_toolbox` düğümü, `gnss_denied_faults` — Üye 4'ün `/faulted/...` kesinti aktarıcısı; toplam `46/46` ROS 2 testi + `13/13` Python değerlendirme/arıza testi) birlikte derlenip koşturularak kaydedilen **4 adet canlı ROS 2 Foxy `.db3` bag** dosyasından (`~158 MiB`, `185,977` mesaj, her biri tam `59,2 m` kapalı `route:=loop`, `speed:=0.26 m/s`) elde edilmiştir. Her senaryoda Üye 2'nin EKF'si (`/odometry/filtered`, `publish_tf:=true`) ve UKF'si (`/odometry/filtered_ukf`, `publish_tf:=false`) **aynı canlı koşuda birebir aynı `/odom` + `/imu` akışı üzerinde** eşzamanlı çalıştırılmıştır. Kayıtlar `src/evaluation/rosbag_to_csv.py` (`/tf` `map → odom → base_footprint` bileşimi dahil) ile `experiments/data_gazebo_live/` altına çıkarılıp `src/evaluation/run_benchmark.py` ile değerlendirilmiştir.

### 5.1. Tam Entegre Canlı Gazebo 11 S1–S4 Performans Tablosu (`experiments/data_gazebo_live/`)

| Senaryo | Yöntem (Ekibin Gerçek ROS 2 Düğümü) | ATE RMSE [m] | ATE Mean [m] | ATE Max [m] | Yaw RMSE [°] | RPE Trans [m] | RPE Rot [°] | ANEES | %95 İçinde [%] | Tutarlılık |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **S1** | Wheel Odometry (`/odom` — Üye 1) | 2.199 | 1.398 | 4.434 | 8.38 | 0.000 | 0.58 | 483,634.32 | 1.2 | **Overconfident** |
| **S1** | Kendi EKF'imiz (`/odometry/filtered` — Üye 2) | 0.221 | 0.132 | 0.490 | **0.82** | 0.001 | **0.08** | **0.13** | 40.9 | **Consistent** |
| **S1** | Kendi UKF'imiz (`/odometry/filtered_ukf` — Üye 2) | **0.220** | **0.132** | **0.489** | **0.82** | 0.001 | **0.08** | **0.13** | 39.0 | **Consistent** |
| **S1** | `slam_toolbox` (`LC On` — Üye 3) | 1.489 | 1.262 | 2.478 | 3.79 | 0.054 | 0.23 | — | — | N/A (`/tf`) |
| **S2** | Wheel Odometry (`/odom`, `high_noise`) | 2.168 | 1.481 | 4.396 | 8.35 | 0.005 | 0.59 | 451,792.84 | 0.6 | **Overconfident** |
| **S2** | Kendi EKF'imiz (`high_noise`, `k=0`) | 0.383 | 0.355 | 0.540 | **0.80** | 0.008 | **0.08** | 7.17 | 57.7 | Consistent* |
| **S2** | Kendi UKF'imiz (`high_noise`, `k=0`) | **0.381** | **0.353** | **0.532** | **0.80** | 0.008 | **0.08** | **7.02** | **58.0** | Consistent* |
| **S2** | `slam_toolbox` (`high_noise`, `LC On`) | 1.915 | 1.712 | 3.007 | 5.06 | 0.057 | 0.40 | — | — | N/A (`/tf`) |
| **S3** | Wheel Odometry (`/odom`) | 2.271 | 1.449 | 4.573 | 8.65 | 0.000 | 0.58 | 515,818.98 | 1.4 | **Overconfident** |
| **S3** | Kendi EKF'imiz (`/faulted/...`, IMU dropout) | 0.252 | 0.164 | **0.507** | **0.92** | 0.001 | **0.07** | **0.17** | **52.1** | **Consistent** |
| **S3** | Kendi UKF'imiz (`/faulted/...`, IMU dropout) | **0.251** | **0.164** | 0.508 | **0.92** | 0.001 | **0.07** | **0.16** | 49.1 | **Consistent** |
| **S3** | `slam_toolbox` (`/faulted/scan`, LiDAR dropout) | 1.632 | 1.479 | 2.416 | 3.14 | 0.060 | 0.26 | — | — | N/A (`/tf`) |
| **S4** | Wheel Odometry (`/odom`) | 2.199 | 1.398 | 4.434 | 8.38 | 0.000 | 0.58 | 483,634.32 | 1.2 | **Overconfident** |
| **S4** | Kendi EKF'imiz (`/odometry/filtered`) | 0.221 | 0.132 | 0.490 | **0.82** | 0.001 | **0.08** | **0.13** | 40.9 | **Consistent** |
| **S4** | Kendi UKF'imiz (`/odometry/filtered_ukf`) | **0.220** | **0.132** | **0.489** | **0.82** | 0.001 | **0.08** | **0.13** | 39.0 | **Consistent** |
| **S4** | `slam_toolbox` (`do_loop_closing:=false`*) | **1.306** | **1.151** | **2.066** | **2.90** | **0.051** | **0.23** | — | — | N/A (`/tf`) |
| **S4** | `slam_toolbox` (`do_loop_closing:=true`) | 1.489 | 1.262 | 2.478 | 3.79 | 0.054 | **0.23** | — | — | N/A (`/tf`) |

*\*Not (S2 NEES & S4 LC Off): (1) S2'de varsayılan `distance_noise:=0.0` ayarında EKF (`7.17`) ve UKF (`7.02`), çift yönlü %95 üst sınırına (`7.378`) dayanmakta ve tek yönlü %95 sınırını (`5.991`) aşmaktadır; Üye 2'nin mesafe-tabanlı süreç gürültüsü (`distance_noise:=0.01`, $k = b^2 L$) açıldığında ANEES değeri `0.58–0.59` aralığına çekilmektedir. (2) S4 `LC Off` koşusu, `mapper_params.yaml` ilk satırı `/**:` yapılarak ve çalışma anında `ros2 param get /slam_toolbox do_loop_closing → False` doğrulanarak kaydedilmiştir.*

### 5.2. Canlı Gazebo 11 Senaryo Bulguları ve Grafikler

1. **S1 — Ekibin Kendi EKF & UKF Kazancı ve EKF≈UKF Yakınsaması:**
   * Canlı Gazebo'da ham `/odom` dönüşlerdeki teker kaymasıyla **`2.199 m` ATE RMSE (`4.434 m` max, `8.38°` yaw)** üretirken sabit küçük kovaryansı nedeniyle **`ANEES = 483,634`** (*Overconfident*) olmuştur.
   * Üye 2'nin sıfırdan yazdığı 5 durumlu (`[x, y, θ, v, ω]`) **EKF (`0.221 m`)** ve **UKF (`0.220 m`)** düğümleri hatayı **`%90,0`** azaltarak `0.82°` yaw RMSE ve `ANEES = 0.13` (**Consistent**) değerine indirmiştir. Yönelim belirsizliğinin küçük olduğu nominal rejimde (`σ_yaw ≈ 0.05 rad`) EKF ve UKF'nin yalnızca `1 mm` farkla aynı sonuca yakınsaması, kuramsal olarak beklenen davranışın birebir deneysel teyididir (yüksek başlangıç yönelim belirsizliğinde `σ = 30°` UKF farkı Üye 2'nin `filter_scenarios.py` testinde gösterilmiştir).
   * Grafikler: [s1_trajectory_2d.png](../experiments/figures_gazebo/s1_trajectory_2d.png), [s1_ate_over_time.png](../experiments/figures_gazebo/s1_ate_over_time.png), [s1_rpe_over_time.png](../experiments/figures_gazebo/s1_rpe_over_time.png), [s1_nees_over_time.png](../experiments/figures_gazebo/s1_nees_over_time.png)
2. **S2 — `high_noise` Profili (`+2% wheel_bias`, `0.05 m` LiDAR, `0.002 rad/s` Gyro):**
   * `+2%` sistematik tekerlek mesafe yanlılığı nedeniyle EKF ve UKF'nin ATE RMSE'si `%73` artarak **`0.383 / 0.381 m`**, öteleme RPE'si `0.001 → 0.008 m` olmuş; varsayılan `distance_noise:=0.0` ile ANEES `0.13`'ten **`7.17 / 7.02`** düzeyine fırlayarak tek yönlü %95 sınırını (`5.991`) aşmıştır (**F3 aşırı güven eşiği**). `5×` yüksek LiDAR gürültüsünde `slam_toolbox` ATE'si `1.489 → 1.915 m` ve yaw hatası `3.79° → 5.06°` olmuştur.
   * Grafikler: [s2_trajectory_2d.png](../experiments/figures_gazebo/s2_trajectory_2d.png), [s2_ate_over_time.png](../experiments/figures_gazebo/s2_ate_over_time.png), [s2_rpe_over_time.png](../experiments/figures_gazebo/s2_rpe_over_time.png), [s2_nees_over_time.png](../experiments/figures_gazebo/s2_nees_over_time.png)
3. **S3 — Canlı `gnss_denied_faults` (`/faulted/...`) Sensör Kesintisi (Bag Zamanı `103–118 s` LiDAR, `188–201 s` IMU):**
   * `src/sensor_faults/` (`gnss_denied_faults` düğümü) üzerinden `/faulted/odom`, `/faulted/imu` ve `/faulted/scan` ile beslenen EKF (`0.252 m`, `ANEES = 0.17`) ve UKF (`0.251 m`, `ANEES = 0.16`), 13 sn'lik IMU kesintisinde `/faulted/odom` açısal hızına otomatik yaslanarak kararlılığını korumuştur. `slam_toolbox` ise 15 sn'lik LiDAR kesintisinde EKF'nin `odom → base_footprint` TF'si ile kesintisiz devam edip **`1.632 m`** ATE RMSE (`Max 2.416 m`) ile toparlanmıştır.
   * Grafikler: [s3_trajectory_2d.png](../experiments/figures_gazebo/s3_trajectory_2d.png), [s3_ate_over_time.png](../experiments/figures_gazebo/s3_ate_over_time.png), [s3_rpe_over_time.png](../experiments/figures_gazebo/s3_rpe_over_time.png), [s3_nees_over_time.png](../experiments/figures_gazebo/s3_nees_over_time.png)
4. **S4 — Canlı `slam_toolbox` (`do_loop_closing:=false` vs. `true`), Canlı F5 Dejenerasyonu ve Simetrik Koridor Etkisi:**
   * [s4_trajectory_2d.png](../experiments/figures_gazebo/s4_trajectory_2d.png) grafiğinde görüldüğü üzere, AMR-01'in `model.sdf`'deki gerçek 2B LiDAR menzili **`3.5 m`** olduğundan (`slam_toolbox` `12.0 m` ayarını otomatik `3.5 m`'ye kırpmıştır), `22 m`'lik özelliksiz düz raf koridorlarının orta `15 m`'lik kesiminde LiDAR iki uç duvarı göremez ve yalnızca paralel düz raf duvarlarını algılar (**canlı F5 boyuna geometrik dejenerasyon**). Bu nedenle düz koridorlarda `slam_toolbox` ATE'si (`1.306–1.489 m`) alttaki EKF/UKF'den (`0.220–0.221 m`) yüksek çıkmıştır.
   * Çalışma anında `ros2 param get /slam_toolbox do_loop_closing → False` ile doğrulanan `LC Off` koşusunda **`1.306 m`** ATE RMSE (`Max 2.066 m`, `Yaw 2.90°`) elde edilirken; `LC On` koşusunda **`1.489 m`** ATE RMSE (`Max 2.478 m`, `Yaw 3.79°`) ölçülmüştür. Bu sonuç, Üye 3'ün `docs/slam.md`'deki *"tekrarlanan koridorlarda tek başına döngü kapatmanın başarı kanıtı olmadığı"* uyarısını deneysel olarak doğrulamaktadır: `3.5 m` menzille zaten boyuna sıkışma (**F5**) birikmiş simetrik koridorlarda tek tur sonunda eklenen döngü kısıtı, haritayı iyileştirmek yerine hafif açısal sapma (`+0.89°` yaw, `+0.18 m` ATE) yaratabilmektedir.
   * Canlı Gazebo 11 `nav2_map_server` 5 cm harita kıyası: [gazebo_slam_toolbox_maps.png](../experiments/figures_gazebo/gazebo_slam_toolbox_maps.png)
   * Yörünge & metrik grafikleri: [s4_trajectory_2d.png](../experiments/figures_gazebo/s4_trajectory_2d.png), [s4_ate_over_time.png](../experiments/figures_gazebo/s4_ate_over_time.png), [s4_rpe_over_time.png](../experiments/figures_gazebo/s4_rpe_over_time.png), [s4_nees_over_time.png](../experiments/figures_gazebo/s4_nees_over_time.png)

### 5.3. Kontrollü F6 (Yanlış Loop Closure / Perceptual Aliasing) Ablasyonu

Üye 3'ün `slam_toolbox` yapılandırması yüksek doğrulama eşikleri (`loop_match_minimum_response_fine: 0.45`, `chain_size: 10`) sayesinde canlı koşularda yanlış koridor kapanışını başarıyla engellemiştir. Bu doğrulama veya robust çekirdek devre dışı kaldığında oluşacak **F6 harita katlanması (*map tearing*)** senaryosunun nicel etkisini göstermek amacıyla `src/evaluation/synthetic_data.py` ve `src/evaluation/plotting.py` ile S4 üzerinde kontrollü bir F6 vaka karşılaştırması üretilmiştir ([s4_f6_false_loop_closure.png](../experiments/figures/s4_f6_false_loop_closure.png)): paralel koridorlar (`y = 0.0` ve `y = 3.6 m`) arasında `t = 160 s`'de kabul edilen tek bir yanlış $L_2$ döngü kenarı yörüngeyi komşu koridora çekerek ATE RMSE'yi **`2.68 m`**'ye (Max **`4.47 m`**, ANEES **`312.15`**) sıçratmaktadır.

---

## 6. Başarısızlık Analizi (F1–F6 — Tam Entegre Canlı Gazebo 11 İmzalarıyla)

### 6.1. Başarısızlık Modları Matrisi

| Kod | Arıza Modu | Tetikleyici | Gözlenen Semptom | Gerçek Sayısal İmza | Teorik Kök Neden | Çözüm / Önlem |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **F1** | Teker Kayması & Patinaj | Canlı Gazebo dönüşleri + S2 `high_noise` | `/odom` raf sırasını kesip `y = -4.26 m`'ye kayar | Canlı `/odom` ATE Max `4.434 m` (`8.38°`), `high_noise` RPE `0.000 → 0.005 m` | Lastik sürtünmesi (*tyre scrub*) + `+2%` ölçek yanlılığı | Üye 2 EKF/UKF (`0.220 m`, `-%90.0`) + IMU füzyonu |
| **F2** | IMU Bias & Gözlenemezlik | Canlı S1–S4 & `high_noise` | Global poz/ölçek hatası sadece hızla gözlenemez | `high_noise` EKF/UKF ATE `%73` artış (`0.220 → 0.381 m`) | GNSS yokken global poz ve ölçek yanlılığı gözlenemezliği | Mesafe-tabanlı $Q$ (`distance_noise:=0.01`) + dış LiDAR/loop closure |
| **F3** | Kovaryans Aşırı İyimserliği | Canlı `/odom` + S2 `high_noise` (`k=0`) | Yüksek hataya rağmen dar belirsizlik elipsi | Canlı `/odom` **`ANEES = 483,634`**; S2 EKF/UKF **`ANEES = 7.17 / 7.02`** (`> 5.99`) | Sabit statik odometri kovaryansı / ölçek hatasını modellemeyen $Q$ | `distance_noise:=0.01` (ANEES `→ 0.58`) + dış gözlem |
| **F4** | Kısmi Sensör Kaybı | Canlı S3 `gnss_denied_faults` (`/faulted/...`) | Kesintide dead reckoning, sensör dönüşünde toparlanma | Canlı `slam_toolbox` ATE `1.489 → 1.632 m`; EKF/UKF `0.252 / 0.251 m` | Correction adımının geçici durması | `/faulted/...` yedekli mimari + EKF/UKF TF katmanı |
| **F5** | Geometrik Dejenerasyon | Canlı Gazebo S1/S4 (`22 m` düz koridor, `3.5 m` LiDAR) | `slam_toolbox` koridor boyunca boyuna ilerlemeyi eksik kestirir | Canlı `slam_toolbox` (`1.306–1.489 m`) düz koridorda EKF/UKF'den (`0.220 m`) yüksek | `3.5 m` menzille uç duvarların görülmemesi; boyuna bilgi matrisi tekilliği | `distance_variance_penalty` artırımı + EKF/UKF odometri önceliği + koridor işaretçileri |
| **F6** | Yanlış Veri Eşleştirme | S4 paralel koridorlar (`y = 0` ↔ `y = 3.6 m`, $L_2$) | Paralel koridorun haritada üst üste katlanması (*map tearing*) | Kontrollü F6 ablasyonu: ATE `2.68 m`, Max `4.47 m`, ANEES `312.15` | Perceptual aliasing + $L_2$ aykırı değer hassasiyeti | Yüksek tarama eşiği (`fine: 0.45`, `chain: 10`) + Huber/Cauchy robust kernel |

---

## 7. Tartışma, Sınırlamalar ve Sim-to-Real Boşluğu

1. **Tam Entegre Canlı Gazebo 11'den Çıkan En Kritik Mühendislik Dersi (F5 vs. Füzyon ve Loop Closure Sınırları):** Ekibin kendi kodlarıyla yapılan canlı deneyler, `22 m`'lik özelliksiz raf koridorlarında `3.5 m` menzilli 2B LiDAR tarama eşleştirmenin boyuna eksende geometrik dejenerasyona (**F5**) uğradığını (`1.306–1.489 m` RMSE), buna karşın Üye 2'nin 50 Hz EKF/UKF düğümlerinin **`0.220–0.221 m` RMSE** ve **`ANEES = 0.13` (Consistent)** ile çok daha yüksek yerel doğruluk sağladığını kanıtlamıştır. Üstelik doğrulanan `LC Off` (`1.306 m`) vs. `LC On` (`1.489 m`) kıyası, kısa menzilli LiDAR ile simetrik koridorlarda döngü kapatmanın tek turda otomatik iyileşme garantilemediğini, ancak uzun süreli haritalamada sıkı doğrulama eşikleriyle birlikte kullanılması gerektiğini göstermektedir.
2. **4 Üyeli Docker + ROS 2 Foxy Tekrarlanabilirlik Doğrulaması:** `gnss_denied_simulation`, `gnss_denied_fusion`, `gnss_denied_slam` ve `gnss_denied_faults` paketlerinin tamamı tek `colcon build` (`15.8 s`) ile derlenmiş, `46/46` ROS 2 testi + `13/13` değerlendirme/arıza testi geçmiş ve 4 canlı 59,2 m kapalı döngü bag kaydı (`185,977` mesaj) alınmıştır.
3. **Sim-to-Real Boşluğu:** Gerçek endüstriyel depolarda dinamik engeller (forklift/personel), metal raflarda LiDAR çoklu yansıması (*multipath*), zaman damgası kayması (*clock skew*) ve 3B ($SE(3)$) zemin eğimleri bulunur. Ayrıca `slam_toolbox`'un `/tf` üzerinden kovaryans yayınlamaması nedeniyle küresel belirsizlik kalibrasyonu için poz grafiği marjinal kovaryansının (`PoseWithCovarianceStamped`) dışa aktarılması gelecek iyileştirme olarak önerilmektedir.

---

## 8. Sonuç ve Kaynakça

Bu çalışmada Grup G14'ün 4 bileşenli (`gnss_denied_simulation` Gazebo 11 deposu, `gnss_denied_fusion` 50 Hz kendi EKF/UKF düğümleri, `gnss_denied_slam` `slam_toolbox` haritalaması ve `gnss_denied_faults` + `src/evaluation/` `/tf` destekli ATE/RPE/NEES değerlendirme motoru) GNSS'siz konumlandırma mimarisi kuramsal ve deneysel olarak bütünleştirilmiştir. Canlı Gazebo 11 deneyleri şu temel sonuçları ortaya koymuştur:

* **Füzyon Kazancı ve EKF vs. UKF:** Tek sensörlü ham `/odom` (`2.199 m` RMSE, `ANEES = 483,634`) kabul edilemez sürüklenme ve aşırı güven üretirken, Üye 2'nin EKF (`0.221 m`, `ANEES = 0.13`) ve UKF (`0.220 m`, `ANEES = 0.13`) düğümleri hatayı `%90` azaltmıştır. Yönelim belirsizliğinin küçük olduğu nominal rejimde EKF ve UKF neredeyse özdeş performans vermekte, `high_noise` (`+2%` teker yanlılığı, `distance_noise=0`) koşulunda ise **her ikisi birlikte** aşırı güven sınırına (`ANEES = 7.17 / 7.02`, tek yönlü `5.99` sınırının üzerinde) çıkmakta ve `distance_noise:=0.01` terimiyle birlikte dengelenmektedir. UKF'nin EKF'ye karşı belirgin üstünlüğü yalnızca başlangıç yöneliminin çok belirsiz olduğu yüksek doğrusal-olmayan rejimde (`σ = 30°`, `filter_scenarios.py`) ortaya çıkmaktadır.
* **Kısmi Kesinti ve Koridor Dejenerasyonu:** `gnss_denied_faults` ile uygulanan S3 kesintisinde EKF/UKF (`0.252 / 0.251 m`) ve `slam_toolbox` (`1.632 m`) kesintisiz çalışmıştır. Buna karşın `3.5 m` menzilli 2B LiDAR'ın `22 m` düz raf koridorlarında boyuna eksende dejenere olması (**F5**) nedeniyle `slam_toolbox` tek turda yerel EKF/UKF'nin gerisinde kalmış (`1.306–1.489 m`), doğrulanmış `do_loop_closing=False` (`1.306 m`) ile `True` (`1.489 m`) kıyası ise simetrik koridorlarda döngü kapatmanın tek başına doğruluk garantisi olmadığını deneysel olarak kanıtlamıştır.

### Kaynakça

1. Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
2. Barfoot, T. D. (2017). *State Estimation for Robotics*. Cambridge University Press.
3. Cadena, C., Carlone, L., Carrillo, H., Latif, Y., Scaramuzza, D., Neira, J., Reid, I., & Leonard, J. J. (2016). Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age. *IEEE Transactions on Robotics*, 32(6), 1309–1332.
4. Sturm, J., Engelhard, N., Endres, F., Burgard, W., & Cremers, D. (2012). A Benchmark for the Evaluation of RGB-D SLAM Systems. *IEEE/RSJ IROS*, 573–580.
5. Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation*. Wiley-Interscience.
6. Macenski, S., & Jambrecic, I. (2021). SLAM Toolbox: SLAM for the Dynamic World. *Journal of Open Source Software*, 6(61), 2783.
7. Moore, T., & Stouch, D. (2016). A Generalized Extended Kalman Filter Implementation for the Robot Operating System. *Intelligent Autonomous Systems 13*, 335–348.
