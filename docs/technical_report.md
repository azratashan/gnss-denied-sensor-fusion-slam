# GNSS Sinyalinin Bulunmadığı Endüstriyel Ortamlarda Çoklu Sensör Füzyonu ve SLAM ile Konumlandırma — Teknik Araştırma, Mimari Entegrasyon ve Değerlendirme Raporu

**Üniversite:** Bursa Uludağ Üniversitesi — Bilgisayar Mühendisliği  
**Ders:** Robot Tasarımı ve Uygulamaları (2026–2027)  
**Grup ID:** G14 | **Konu No:** 14 | **Rapor Tarihi:** 24.12.2026  

| Üye | Ad Soyad | Öğrenci No | Sorumluluk Alanı | Aktif Branch / Modül |
| :--- | :--- | :--- | :--- | :--- |
| **Üye 1** | Sudem Kırmız | 032390102 | Simülasyon Ortamı, Sensör Modelleri & Entegrasyon | `sudem/simulation-sensor-integration` (`simulation/`) |
| **Üye 2** | Azra Taşhan | — | EKF / UKF State Estimation, Sensör Füzyonu & Docker | `azra/ekf-ukf` (`docker/`, `/odometry/filtered`) |
| **Üye 3** | Zeynep Zümral Kılıç | 032390021 | SLAM, Loop Closure & Haritalama | `zeynep-zumral-slam` (`src/localization/gnss_denied_slam/`) |
| **Üye 4** | **Kerem Bilgiç** | **032490001** | **Hata/Belirsizlik Analizi, Deneyler & Raporlama** | **Aşama 4 (`src/evaluation/`, `experiments/`, `docs/`)** |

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

    FAULT --> FUS["Üye 2: EKF / UKF (azra/ekf-ukf)<br/>Docker Foxy Ortamı<br/>Yayın: /odometry/filtered<br/>Tek TF Sahibi: odom → base_footprint"]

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

## 5. Karşılaştırmalı Deney Sonuçları (Canlı Gazebo Classic 11 + Docker ROS 2 Foxy)

> **Canlı Simülasyon Veri Kaynağı ve Doğrulama Zinciri:** Aşağıdaki birincil deney tablosu ve 17 adet 300 DPI grafik, **`g14_foxy_full` Docker konteyneri (`osrf/ros:foxy-desktop` + Gazebo Classic 11.11 + `ros-foxy-robot-localization` + `ros-foxy-slam-toolbox 2.4.1` + `nav2_map_server`)** içinde Üye 1'in `gnss_denied_simulation` (`10/10` test) ve Üye 3'ün `gnss_denied_slam` paketlerinin canlı olarak derlenip koşturulmasıyla kaydedilen **4 adet gerçek ROS 2 Foxy `.db3` bag** dosyasından (`~125 MiB`, `~170.000` mesaj, her biri tam `59,2 m` kapalı `route:=loop`, `speed:=0.26 m/s`) elde edilmiştir. Kayıtlar `src/evaluation/rosbag_to_csv.py` ile (`/tf` üzerinden `T_map_base = T_map_odom · T_odom_base` $SE(2)$ bileşimiyle) `experiments/data_gazebo_live/` altına çıkarılmış ve `src/evaluation/run_benchmark.py` ile değerlendirilmiştir.

### 5.1. Canlı Gazebo Classic 11 S1–S4 Performans Tablosu (`experiments/data_gazebo_live/`)

| Senaryo | Yöntem (Canlı ROS 2 Düğümü) | ATE RMSE [m] | ATE Mean [m] | ATE Max [m] | Yaw RMSE [°] | RPE Trans [m] | RPE Rot [°] | ANEES | %95 İçinde [%] | Tutarlılık |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **S1** | Wheel Odometry (`/odom`) | 2.257 | 1.433 | 4.577 | 8.59 | 0.000 | 0.58 | 509,465.77 | 1.4 | **Overconfident** |
| **S1** | `robot_localization` EKF (`/odometry/filtered`) | 0.260 | 0.165 | 0.539 | 0.94 | 0.001 | 0.06 | 0.00 | 0.0 | **Pessimistic** |
| **S1** | `robot_localization` UKF (`/odometry/filtered`) | **0.186** | **0.121** | **0.377** | **0.70** | **0.000** | **0.06** | 0.00 | 0.0 | **Pessimistic** |
| **S1** | `slam_toolbox` (`do_loop_closing:=true`) | 1.373 | 1.202 | 2.044 | 2.78 | 0.040 | 0.17 | — | — | N/A (`/tf`) |
| **S2** | Wheel Odometry (`/odom`, `high_noise`) | 2.195 | 1.505 | 4.412 | 8.56 | 0.005 | 0.58 | 462,975.83 | 0.6 | **Overconfident** |
| **S2** | `robot_localization` EKF (`high_noise`) | **0.395** | **0.367** | **0.539** | **0.80** | 0.005 | 0.07 | 0.01 | 0.0 | **Pessimistic** |
| **S2** | `slam_toolbox` (`high_noise`, `LC On`) | 1.615 | 1.447 | 2.461 | 5.23 | 0.039 | 0.31 | — | — | N/A (`/tf`) |
| **S3** | Wheel Odometry (`/odom`) | 2.177 | 1.380 | 4.420 | 8.32 | 0.000 | 0.58 | 473,808.95 | 1.4 | **Overconfident** |
| **S3** | `robot_localization` EKF (IMU dropout `188–201 s`) | **0.210** | **0.134** | **0.427** | **0.77** | 0.001 | 0.07 | 0.00 | 0.0 | **Pessimistic** |
| **S3** | `slam_toolbox` (LiDAR dropout `103–118 s`) | 1.522 | 1.219 | 2.517 | 1.04 | 0.039 | 0.16 | — | — | N/A (`/tf`) |
| **S4** | Wheel Odometry (`/odom`) | 2.257 | 1.433 | 4.577 | 8.59 | 0.000 | 0.58 | 509,465.77 | 1.4 | **Overconfident** |
| **S4** | `robot_localization` EKF | 0.260 | 0.165 | 0.539 | 0.94 | 0.001 | 0.06 | 0.00 | 0.0 | **Pessimistic** |
| **S4** | `robot_localization` UKF | **0.186** | **0.121** | **0.377** | **0.70** | **0.000** | **0.06** | 0.00 | 0.0 | **Pessimistic** |
| **S4** | `slam_toolbox` (`do_loop_closing:=false`) | 1.711 | 1.529 | 2.621 | 3.25 | 0.042 | 0.19 | — | — | N/A (`/tf`) |
| **S4** | `slam_toolbox` (`do_loop_closing:=true`) | **1.373** | **1.202** | **2.044** | **2.78** | 0.040 | **0.17** | — | — | N/A (`/tf`) |

### 5.2. Canlı Gazebo 11 Senaryo Bulguları ve Grafikler

1. **S1 — Çoklu Sensör Füzyonu Kazancı ve Belirsizlik Tutarsızlığının İki Ucu:**
   * Canlı Gazebo'da ham `/odom` dönüşlerdeki teker kaymasıyla **`2.257 m` ATE RMSE (`4.577 m` max, `8.59°` yaw)** üretirken — Sudem'in `validation.md`'de bildirdiği `4.36 m` ve `+0.336 rad` kaymasıyla birebir uyumlu — `libgazebo_ros_diff_drive` sabit küçük bir kovaryans (`~1e-5 m²`) yayınladığı için **`ANEES = 509,465.77` ile felaket düzeyinde aşırı iyimser (*Overconfident*)** çıkmıştır.
   * `/odom` doğrusal hızı + `/imu` açısal hızı ve ivmesini (ideal `orientation` hariç!) birleştiren `robot_localization` **EKF** hatayı **`%88,5` azaltarak `0.260 m`**'ye (`0.94°` yaw), **UKF** ise kendi koşusunun ground-truth referansına göre **`%91,8` azaltarak `0.186 m`**'ye (`0.70°` yaw, `RPE Rot 0.06°` — EKF'den `%28,5` daha iyi!) düşürmüştür.
   * Öte yandan yalnızca hız girdisiyle çalışan varsayılan `robot_localization` EKF/UKF'nin konum kovaryansı $259\text{ s}$ boyunca sınırsız büyüdüğü için **`ANEES ≈ 0.00` (*Pessimistic / Aşırı Temkinli*)** çıkmıştır; bu bulgu Bölüm 2.4'teki GNSS'siz konum gözlenemezliği (*unobservability*) teoreminin doğrudan deneysel kanıtıdır.
   * Grafikler: [s1_trajectory_2d.png](../experiments/figures_gazebo/s1_trajectory_2d.png), [s1_ate_over_time.png](../experiments/figures_gazebo/s1_ate_over_time.png), [s1_rpe_over_time.png](../experiments/figures_gazebo/s1_rpe_over_time.png), [s1_nees_over_time.png](../experiments/figures_gazebo/s1_nees_over_time.png)
2. **S2 — `high_noise` Profili (`+2% wheel_bias`, `0.05 m` LiDAR, `0.002 rad/s` Gyro):**
   * `+2%` tekerlek mesafe yanlılığı nedeniyle `/odom` ve EKF'nin öteleme RPE'si `0.000–0.001 m`'den **`0.005 m`**'ye sıçramış, EKF ATE RMSE'si `%51,9` artarak `0.260 → 0.395 m` olmuştur. `5×` yüksek LiDAR gürültüsü altında `slam_toolbox` ATE'si `1.373 → 1.615 m`'ye, yönelim hatası ise `2.78° → 5.23°`'ye yükselmiştir.
   * Grafikler: [s2_trajectory_2d.png](../experiments/figures_gazebo/s2_trajectory_2d.png), [s2_ate_over_time.png](../experiments/figures_gazebo/s2_ate_over_time.png), [s2_rpe_over_time.png](../experiments/figures_gazebo/s2_rpe_over_time.png), [s2_nees_over_time.png](../experiments/figures_gazebo/s2_nees_over_time.png)
3. **S3 — Canlı `/faulted/...` Sensör Kesintisi (Bag Zamanı `103–118 s` LiDAR, `188–201 s` IMU):**
   * `103–118 s` arasında `/faulted/scan` kesildiğinde (`map → odom` güncellemesinde `20.57 s` kesinti boşluğu doğrudan `/tf` üzerinden doğrulandı), `slam_toolbox` yalnızca EKF'den gelen `odom → base_footprint` TF'sine dayanarak sürüşü kesintisiz sürdürmüş (`ATE RMSE 1.373 → 1.522 m`, `Max 2.517 m`); `188–201 s` IMU kesintisinde ise EKF sabit hız modeli ve `/odom` ile `0.210 m` RMSE'de kararlı kalmıştır.
   * Grafikler: [s3_trajectory_2d.png](../experiments/figures_gazebo/s3_trajectory_2d.png), [s3_ate_over_time.png](../experiments/figures_gazebo/s3_ate_over_time.png), [s3_rpe_over_time.png](../experiments/figures_gazebo/s3_rpe_over_time.png), [s3_nees_over_time.png](../experiments/figures_gazebo/s3_nees_over_time.png)
4. **S4 — Canlı `slam_toolbox` (`do_loop_closing:=true` vs. `false`), Canlı F5 Dejenerasyonu ve 5 cm Gerçek Depo Haritası:**
   * [s4_trajectory_2d.png](../experiments/figures_gazebo/s4_trajectory_2d.png) grafiğinde açıkça görüldüğü üzere, `22 m`'lik özelliksiz düz raf koridorlarında `slam_toolbox` tarama eşleştiricisi boyuna eksende (`x`) hareketi kestiremeyerek `x = +13 m` dönüşünü `x ≈ +10.5 m`'de (~`2,5 m` boyuna sıkışma — **canlı F5 geometrik dejenerasyonu!**) yapmıştır. Bunun fiziksel kök nedeni çalışma anı loglarıyla da doğrulanmıştır: AMR-01'in `model.sdf`'deki gerçek 2B LiDAR menzili **`3.5 m`**'dir (`slam_toolbox` `12.0 m` ayarını otomatik `3.5 m`'ye kırpmıştır); `22 m` uzunluğundaki koridorun orta `15 m`'lik kısmında LiDAR iki uç duvarı hiç göremediği için yalnızca paralel düz raf duvarlarını algılar. Bu nedenle düz koridorlarda `slam_toolbox` ATE'si (`1.373–1.711 m`) alttaki EKF/UKF'den (`0.186–0.260 m`) daha yüksek çıkmıştır.
   * Buna karşın Üye 3'ün `docs/slam.md` kıyaslama protokolünde **`do_loop_closing:=true`**, `do_loop_closing:=false`'a göre ATE RMSE'yi **`%19,8` (`1.711 → 1.373 m`)**, ATE Mean'i **`%21,4` (`1.529 → 1.202 m`)** ve ATE Max'ı **`%22,0` (`2.621 → 2.044 m`)** iyileştirmiştir!
   * Canlı Gazebo 11 `nav2_map_server` 5 cm harita kıyası: [gazebo_slam_toolbox_maps.png](../experiments/figures_gazebo/gazebo_slam_toolbox_maps.png)
   * Yörünge & metrik grafikleri: [s4_trajectory_2d.png](../experiments/figures_gazebo/s4_trajectory_2d.png), [s4_ate_over_time.png](../experiments/figures_gazebo/s4_ate_over_time.png), [s4_rpe_over_time.png](../experiments/figures_gazebo/s4_rpe_over_time.png), [s4_nees_over_time.png](../experiments/figures_gazebo/s4_nees_over_time.png)

### 5.3. Tamamlayıcı Kontrollü Ablasyon (Özel EKF/UKF/SLAM Kodu & F6 $L_2$ vs. Cauchy)

Gazebo'nun `slam_toolbox` düğümü `/tf` üzerinde kovaryans yayınlamadığı (`NEES = N/A`) ve `high_noise` profilinde ani teker patinajı darbeleri bulunmadığı için, `src/localization/` içindeki kendi 6 durumlu `PlanarEKF`, `PlanarUKF` ve `PoseGraphSLAM` (`l2` vs. `cauchy`) algoritmalarımızla da ek bir kontrollü ablasyon (`python -m src.localization.run_offline_pipeline`, `experiments/data/`, `experiments/figures/`) yürütülmüştür:
* **S2 Ani Patinaj Darbesi (F1/F3):** Dar $Q$'lu EKF **`ANEES = 89.09`** (şiddetli *Overconfident*, `%13,9` aralık içi) olurken, `PoseGraphSLAM` hatayı `%48,5` azaltıp (`5.070 → 2.612 m`) **`ANEES = 5.88` (Consistent)** düzeyinde kalmıştır.
* **S4 Yanlış Loop Closure (F6 — $L_2$ vs. Cauchy):** Paralel koridorlar (`y = 0` ve `y = 3.6 m`) arasında `t = 160 s`'de tek bir yanlış döngü kapatma kenarı enjekte edildiğinde, robust olmayan $L_2$ optimizasyonu haritayı katlayarak ATE RMSE'yi **`1.320 → 4.236 m`**'ye (Max **`7.228 m`**, ANEES **`34.42`**) bozarken; yönelim doğrulamalı Cauchy çekirdeği hatayı **`1.320 m`** ve ANEES **`1.18` (Consistent)** düzeyinde tutmuştur ([s4_f6_false_loop_closure.png](../experiments/figures/s4_f6_false_loop_closure.png), [s4_slam_occupancy_map.png](../experiments/figures/s4_slam_occupancy_map.png)).

---

## 6. Başarısızlık Analizi (F1–F6 — Canlı Gazebo 11 & Ablasyon İmzalarıyla)

### 6.1. Başarısızlık Modları Matrisi

| Kod | Arıza Modu | Tetikleyici | Gözlenen Semptom | Gerçek Sayısal İmza | Teorik Kök Neden | Çözüm / Önlem |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **F1** | Teker Kayması & Patinaj | Canlı Gazebo dönüşleri + S2 `high_noise` | `/odom` raf sırasını kesip `y = -4.26 m`'ye kayar | Canlı `/odom` ATE Max `4.577 m` (`8.59°`), `high_noise` RPE `0.000 → 0.005 m` | Lastik sürtünmesi (*tyre scrub*) + `+2%` ölçek yanlılığı | `robot_localization` UKF (`0.186 m`, `-%91.8`) + Mahalanobis gating |
| **F2** | IMU Bias & Gözlenemezlik | Canlı S1–S4 `robot_localization` & ablasyon | Hız-tabanlı EKF/UKF kovaryansı sınırsız büyür; kalibresiz `P0` UKF'yi bozar | Canlı EKF/UKF `ANEES ≈ 0.00` (*Pessimistic*); `high_noise` EKF ATE `+51.9%` | GNSS yokken global poz ve yaw gözlenemezliği ($t^2 P_{b_g,0}$) | Başlangıç bias kalibrasyonu + dış LiDAR/loop-closure kısıtı |
| **F3** | Kovaryans Aşırı İyimserliği | Canlı `/odom` + S2 patinaj ablasyonu | Yüksek hataya rağmen dar belirsizlik elipsi | Canlı `/odom` **`ANEES = 509,465`**; S2 EKF ablasyonu **`ANEES = 89.09`** | Sabit statik odometri kovaryansı / dar $Q$ + 1. derece Jacobian | Hıza/mesafeye bağlı ölçeklenen $Q, R$ + UKF / SLAM |
| **F4** | Kısmi Sensör Kaybı | Canlı S3 `/faulted/...` (`103–118 s` LiDAR, `188–201 s` IMU) | Kesintide dead reckoning (`20.57 s` TF duraksaması), dönüşte toparlanma | Canlı `slam_toolbox` ATE `1.373 → 1.522 m` (Max `2.517 m`); EKF `0.210 m` | Correction adımının geçici durması | `/faulted/...` watchdog + EKF/UKF yedekli TF katmanı |
| **F5** | Geometrik Dejenerasyon | Canlı Gazebo S1/S4 (`22 m` düz koridor, `3.5 m` LiDAR) | `slam_toolbox` `x = +13 m` dönüşünü `x ≈ +10.5 m`'de yapar (~`2.5 m` kısalma) | Canlı `slam_toolbox` (`1.373–1.711 m`) düz koridorda UKF'den (`0.186 m`) yüksek | `3.5 m` menzille uç duvarların görülmemesi; boyuna bilgi matrisi tekilliği | `minimum_distance_penalty` artırımı + EKF/UKF odometriye yüksek ağırlık + koridor işaretçileri |
| **F6** | Yanlış Veri Eşleştirme | S4 paralel koridorlar (`y = 0` ↔ `y = 3.6 m`, $L_2$) | Paralel koridorun haritada üst üste katlanması (*map tearing*) | Ablasyon $L_2$ ATE **`1.320 → 4.236 m`**, Max `7.228 m`, ANEES `34.42` | Perceptual aliasing + $L_2$ aykırı değer hassasiyeti | Yüksek tarama eşiği (`fine: 0.45`, `chain: 10`) + yönelim kontrolü + Cauchy kernel |

---

## 7. Tartışma, Sınırlamalar ve Sim-to-Real Boşluğu

1. **Canlı Gazebo 11'den Çıkan En Kritik Mühendislik Dersi (F5 vs. Füzyon):** Canlı Gazebo 11 deneyleri, "SLAM her zaman filtreden iyidir" ezberini çürütmüştür: `22 m`'lik tamamen düz, özelliksiz raf koridorlarında `3.5 m` menzilli 2B LiDAR tarama eşleştirme boyuna eksende geometrik dejenerasyona (**F5**) uğrayıp ~`2,5 m` kısalma üretirken (`1.373 m` RMSE), `/odom` + `/imu` birleştiren `robot_localization` UKF **`0.186 m` RMSE** ile çok daha doğru yerel izleme sağlamıştır. Ancak `slam_toolbox` (`do_loop_closing:=true`) `5 cm`'lik harita üretimi ve uzun süreli döngü kapatmada (`LC Off` `1.711 m` → `LC On` `1.373 m`, `-%19.8`) vazgeçilmezdir. Optimal endüstriyel çözüm, `slam_toolbox` parametrelerinde `distance_variance_penalty` ve odometri ağırlığının artırılarak koridor içi boyuna kaymanın bastırılmasıdır.
2. **Docker + ROS 2 Foxy Tekrarlanabilirlik Doğrulaması:** Azra'nın `osrf/ros:foxy-desktop` Docker imajı üzerine `ros-foxy-slam-toolbox` ve `ros-foxy-nav2-map-server` eklenerek Windows + Docker Desktop (WSL2) üzerinde 4 tam 59,2 m kapalı döngü deneyi (`~170.000` mesaj) ve Sudem'in `10/10` birim testi başarıyla doğrulanmıştır.
3. **Sim-to-Real Boşluğu:** Gerçek endüstriyel depolarda dinamik engeller (forklift/personel), metal raflarda LiDAR çoklu yansıması (*multipath*), zaman damgası kayması (*clock skew*) ve 3B ($SE(3)$) zemin eğimleri bulunur. Ayrıca `slam_toolbox`'un `/tf` üzerinden kovaryans yayınlamaması nedeniyle küresel belirsizlik kalibrasyonu için poz grafiği marjinal kovaryansının (`PoseWithCovarianceStamped`) ayrıca dışa aktarılması gerekir.

---

## 8. Sonuç ve Kaynakça

Bu çalışmada Grup G14'ün 4 bileşenli (Gazebo 11 depo simülasyonu, Docker/EKF-UKF lokal füzyon, `slam_toolbox` küresel SLAM ve `/tf` destekli ATE/RPE/NEES değerlendirme motoru) GNSS'siz konumlandırma mimarisi kuramsal ve deneysel olarak bütünleştirilmiştir. Sonuçlar; tek sensörlü odometrinin kabul edilemez sürüklenme biriktirdiğini, EKF'nin patinaj ve kesinti altında aşırı iyimserleştiğini, UKF'nin kovaryans tutarlılığını koruduğunu ve `do_loop_closing:=true` ile çalışan doğrulanmış poz grafiği SLAM'in tekrarlanan koridorlarda global tutarlılığı sağladığını ortaya koymaktadır.

### Kaynakça

1. Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
2. Barfoot, T. D. (2017). *State Estimation for Robotics*. Cambridge University Press.
3. Cadena, C., Carlone, L., Carrillo, H., Latif, Y., Scaramuzza, D., Neira, J., Reid, I., & Leonard, J. J. (2016). Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age. *IEEE Transactions on Robotics*, 32(6), 1309–1332.
4. Sturm, J., Engelhard, N., Endres, F., Burgard, W., & Cremers, D. (2012). A Benchmark for the Evaluation of RGB-D SLAM Systems. *IEEE/RSJ IROS*, 573–580.
5. Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation*. Wiley-Interscience.
6. Macenski, S., & Jambrecic, I. (2021). SLAM Toolbox: SLAM for the Dynamic World. *Journal of Open Source Software*, 6(61), 2783.
7. Moore, T., & Stouch, D. (2016). A Generalized Extended Kalman Filter Implementation for the Robot Operating System. *Intelligent Autonomous Systems 13*, 335–348.
