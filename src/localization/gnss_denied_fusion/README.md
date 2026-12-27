# gnss_denied_fusion

`/odom` ve `/imu` verisini birleştirip `/odometry/filtered` ile
`odom → base_footprint` TF'ini yayınlayan füzyon paketi. Aynı arayüzle üç seçenek
vardır; aynı anda yalnızca biri TF yayınlamalıdır:

- `ekf.launch.py`: kendi EKF'imiz (`ekf.py` matematik, `ekf_node.py` ROS düğümü)
- `ukf.launch.py`: kendi UKF'imiz (`ukf.py` matematik; düğüm `ekf_node.py`'den türer)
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

## Sunum demosu

```bash
docker/run.sh colcon    # ilk sefer ya da kod değişince
docker/run.sh demo      # Gazebo, EKF, SLAM, izler ve RViz; pencereler yan yana dizilir
docker/run.sh loop      # ayrı terminalde: loop rotası (yaklaşık 4,5 dakika)
```

RViz'de kırmızı ham odometri, yeşil EKF, beyaz gerçek konumdur. `path_node` gerçek
konumu yalnızca çizim için dinler ve sadece `/viz/path/...` yayınlar. Üç iz de `odom`
çerçevesindedir; SLAM `map → odom`'u düzelttikçe haritaya göre birlikte kayarlar.
Rotayı tekrarlamak için demoyu yeniden açın.

IMU kesintisi demosu: EKF `/faulted/...` topic'lerini dinler, `loop-imu` arıza düğümünü
ve rotayı başlatır. IMU, ilk iki dönüşü kapsayacak şekilde yaklaşık 60 s kesilir.
Arıza düğümü başlayana kadar EKF'ye veri gelmez, RViz'de harita ve robot görünmez.
`path_frame:=map` izleri başlangıç noktasına sabitler. EKF çok saptığı için `odom`'da
gerçek konum haritanın dışına taşmış görünürdü. Sarı ok SLAM'in düzelttiği konumdadır.

```bash
docker/run.sh demo odom_topic:=/faulted/odom imu_topic:=/faulted/imu path_frame:=map
docker/run.sh loop-imu
```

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

## Kendi UKF'imiz

Durum, hareket modeli, Q, R ve düğüm mantığı EKF ile aynıdır; yalnızca belirsizliğin
modelden geçirilme biçimi farklıdır (Jacobian yerine 11 sigma noktası). Parametreler
α = 1, β = 2, κ = 0; gerekçeleri `ukf.py` başındadır. Ölçüm modeli doğrusal olduğu
için güncelleme adımı EKF ile aynı sonucu verir, fark yalnızca tahmin adımından gelir.

## Sonuç: EKF ve UKF (loop rotası, 2026-12-24)

Profil başına bir canlı koşu; üç filtre aynı koşuda aynı veriyi aldı.

| Profil | Kaynak | Başlangıca uzaklık | Referansa hata | Yaw hatası |
|---|---|---:|---:|---:|
| normal | `/odom` | 4,365 m | 4,578 m | +0,351 rad |
| normal | robot_localization | 0,766 m | 0,554 m | −0,034 rad |
| normal | EKF | 0,767 m | 0,554 m | −0,034 rad |
| normal | UKF | 0,766 m | 0,554 m | −0,034 rad |
| high_noise | `/odom` | 4,371 m | 4,582 m | +0,351 rad |
| high_noise | robot_localization | 0,827 m | 0,616 m | −0,035 rad |
| high_noise | EKF | 0,828 m | 0,617 m | −0,035 rad |
| high_noise | UKF | 0,827 m | 0,616 m | −0,035 rad |

EKF ve UKF'nin bitiş konumları 1,6 cm ayrıdır, ama referansa hataları aynıdır.
UKF düğümü bir çekirdeğin yaklaşık %32'sini, EKF %26'sını kullandı; ikisi de 50 Hz.

### Farkın görüldüğü senaryolar

`docker/run.sh exec ros2 run gnss_denied_fusion filter_scenarios /ws/bags/loop_normal`
kaydı doğrudan okur. Aşağıdaki değerler `loop_normal` kaydındandır; `loop_high_noise`
aynı sonuca götürür.

| Senaryo | EKF bitiş hatası | UKF bitiş hatası | Son σ_yaw |
|---|---:|---:|---:|
| Bütün veri | 0,492 m | 0,492 m | 0,052 rad |
| `/imu` 90-150 s arası kesik (iki dönüş) | 4,542 m | 4,536 m | 0,069 rad |

IMU kesintisi iki filtreyi aynı ölçüde bozar: ikisi de kayan tekerleğin açısını alır.
Bu bir veri sorunudur, doğrusallaştırma sorunu değil; UKF çözmez.

Başlangıç yönelimi σ = 30° ile bilinmediğinde (en uzak nokta, 26,3 m):

| | x | y | σ_x | σ_y | Ortalama hatası | RMS hata |
|---|---:|---:|---:|---:|---:|---:|
| Gerçek dağılım (örnekleme) | 22,68 | 3,12 | 4,69 | 11,97 | 0 | 12,85 m |
| EKF | 26,03 | 3,59 | 1,88 | 13,64 | 3,39 m | 13,29 m |
| UKF | 22,85 | 3,14 | 1,52 | 10,74 | **0,17 m** | 12,85 m |

- Bu senaryoda yalnızca filtreye verilen başlangıç belirsizliği değişir; gerçek
  dağılım, referans rotanın rastgele başlangıç yönleriyle döndürülmesiyle bulunur.
- Yön belirsizse olası konumlar bir yay üzerinde dağılır ve ortalamaları içeri
  çekilir: E[cos θ] = exp(−σ²/2) = 0,87. EKF teğet doğru boyunca baktığı için bunu
  göremez; UKF sigma noktalarını gerçekten döndürdüğü için görür.
- UKF'nin kovaryansı ise daha iyi değildir. İkisi de σ_x'i gerçeğin çok altında
  verir; UKF σ_y'yi de küçük tahmin eder, EKF büyük. Yay biçimli dağılım tek bir
  Gauss ile her adımda yeniden özetlenince bu bilgi kaybolur.
- Tek bir koşudaki beklenen kazanç da küçüktür (RMS %3): `/odom` ve `/imu` yönü
  mutlak olarak ölçmediği için iki filtre de başlangıç hatasını düzeltemez.

Bu sensörlerle ve bilinen başlangıçla σ_yaw ≈ 0,05 rad kalır; EKF yeterlidir.

## Mesafeyle büyüyen süreç gürültüsü (`distance_noise`)

Varsayılan Q yalnızca zamanla büyür. `high_noise` profilindeki %2 tekerlek ölçek
hatası ise yolla birikir; filtre bunu bilmediği için düz koridorda aşırı güvenli
kalır. `distance_noise` (k, m²/m) her adımda ilerleme doğrultusundaki konum
varyansına k·|v|·dt ekler. EKF ve UKF'de ortaktır, **varsayılan 0'dır (kapalı)**:

```bash
docker/run.sh exec ros2 launch gnss_denied_fusion ekf.launch.py distance_noise:=0.01
```

k = b²·L ile seçildi: ölçek hatası b = 0,02, en uzun düz yol L = 26 m → k ≈ 0,01.
Değer referans hatasına göre ayarlanmadı.

Aynı kayıt filtreye iki kez verildi (`filter_scenarios`, d = 2; tutarlı filtrede
ortalama 2 beklenir, tek örneklerin %95'i 5,99'un altında kalmalıdır):

| Kayıt | Filtre | k | Ortalama NEES | En büyük | 5,99 altında | Bitiş hatası |
|---|---|---:|---:|---:|---:|---:|
| loop_high_noise | EKF | 0 | 7,99 | 24,47 | %52,8 | 0,507 m |
| loop_high_noise | EKF | 0,01 | **0,59** | 1,10 | %100 | 0,507 m |
| loop_high_noise | UKF | 0 | 7,84 | 23,81 | %53,0 | 0,507 m |
| loop_high_noise | UKF | 0,01 | **0,58** | 1,07 | %100 | 0,507 m |
| loop_normal | EKF | 0 | 0,17 | 0,42 | %100 | 0,492 m |
| loop_normal | EKF | 0,01 | 0,13 | 0,37 | %100 | 0,492 m |
| loop_normal | UKF | 0 | 0,17 | 0,41 | %100 | 0,492 m |
| loop_normal | UKF | 0,01 | 0,13 | 0,37 | %100 | 0,492 m |

- Terim aşırı güveni giderir ama filtreyi bu kez temkinli yapar (0,59 < 2). Güvenli
  taraftadır, ancak "tam tutarlı" değildir.
- Konum kestirimi değişmez; terim yalnızca bildirilen belirsizliği düzeltir. Ölçek
  hatasını gidermek için mutlak konum ya da ölçek bilgisi veren bir ölçüm gerekir.
- `normal` profilde ölçek hatası yoktur ve filtre zaten temkinlidir; terim orada
  gereksizdir. Varsayılanın kapalı olmasının nedeni budur.
- Terim rastgele yürüyüştür: varyans dönüş yolunda da büyür. Gerçek ölçek hatası
  ise dönüşte azalır, bu yüzden rota sonunda belirsizlik fazla büyük kalır.
- Profil başına tek kayıt kullanıldı; NEES değerleri koşudan koşuya değişir.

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
