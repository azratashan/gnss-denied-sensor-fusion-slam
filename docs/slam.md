# SLAM ve döngü kapatma modülü

Bu modül, depo simülasyonundaki 2B LiDAR ve tekerlek odometrisini kullanarak çevrimiçi harita ve robot yörüngesi üretir. ROS 2 Foxy için `slam_toolbox`'ın asenkron eşzamanlı haritalama düğümünü kullanır. Bu seçim, SLAM uygulamasını simülasyon mesajları ve TF ağacıyla bağlar; EKF/UKF füzyonunu içermez.

## Girdiler ve çıktılar

| Arayüz | Kaynak / hedef | Amaç |
| :--- | :--- | :--- |
| `/scan` (`sensor_msgs/LaserScan`) | `base_scan` | Ardışık taramaları eşleştirme ve harita güncelleme |
| `odom → base_footprint` TF | Tam sistemde EKF/UKF | Tarama eşleştirmesine hareket başlangıç kestirimi |
| `/odometry/filtered` (`nav_msgs/Odometry`) | EKF/UKF | Filtrelenmiş poz/hız ve değerlendirme kaydı |
| `/map` (`nav_msgs/OccupancyGrid`) | SLAM | 5 cm çözünürlüklü 2B olasılıksal doluluk haritası |
| `map → odom` TF | SLAM | Döngü kapatma sonrası küresel yörünge düzeltmesi |

`/ground_truth/odom` SLAM düğümüne bağlanmaz; yalnızca bağımsız değerlendirme için ayrılmıştır. Arayüz kararı: simülasyonun hata modelli `/odom` ve `/imu` topic'leri EKF/UKF girdileridir; filtre `/odometry/filtered` yayınlar ve `odom → base_footprint` TF'sinin tek sahibi olur. Simülasyon `publish_odom_tf:=false` ile başlatılmalıdır. SLAM düğümü `/scan`'i ve TF'yi kullanır; `map → odom` yayınlayan tek düğüm odur. Böylece `/odom` ham ölçüm topic'i olarak kalır ve TF çakışması önlenir. `slam_toolbox` taramayı ve gerekli TF'yi kullanır; topic seçimi `/scan`, poz çerçeveleri `odom`/`base_footprint` olarak kalır.

## Algoritma ve döngü kapatma

1. Her LiDAR taraması zaman damgası ve frame'iyle alınır. SLAM, `odom → base_footprint` TF'sinden ilk poz tahminini elde eder.
2. Tam füzyon kurulumunda EKF/UKF'den gelen TF, tarama eşleştirmeye hareket başlangıç tahminini sağlar. Tarama eşleştirme, taramaları yerel alt harita/poz grafiğine bağlar; eşikler düşük kaliteli bağlantıları elemek için yapılandırılmıştır.
3. `do_loop_closing:=true` iken geçmişteki yakın poz düğümleri tekrar gözden geçirilir. Döngü adayı, tarama yanıt eşikleri ve zincir uzunluğu ile doğrulanır; kabul edilen kısıtlar poz grafiği optimizasyonuna girer.
4. Optimizasyonun sonucu `map → odom` dönüşümü ve `/map` üzerinde görünür. Yanlış kapanış olasılığı tekrarlanan koridorlarda yüksektir; tek başına bir döngü algılama mesajı başarı kanıtı değildir.

## Çalıştırma

`mapper_params.yaml`, ROS 2 Foxy'de düğüm adı eşleştirmesinden etkilenmemesi için `/**` seçicisini kullanır. Böylece parametre dosyası `slam_toolbox` düğümüne uygulanır; launch dosyasındaki `do_loop_closing:=...` değeri de YAML'daki varsayılanı geçersiz kılar.

Ubuntu 20.04 / ROS 2 Foxy / Gazebo Classic 11 ortamında repo kökünden:

```bash
source /opt/ros/foxy/setup.bash
sudo apt install ros-foxy-slam-toolbox ros-foxy-nav2-map-server
colcon build --base-paths simulation src/localization/gnss_denied_slam --executor sequential
source install/setup.bash
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true rviz:=true view:=follow noise_profile:=normal publish_odom_tf:=false
```

Bu tam füzyon ayarında önce Azra'nın EKF/UKF düğümünü başlatın. Düğüm `/odom` ve `/imu` girdilerini almalı, `/odometry/filtered` yayınlamalı, `odom → base_footprint` TF'sini yayınlamalı (`publish_tf: true`) ve çerçeveleri `odom` ile `base_footprint` olarak kullanmalıdır. Simülasyonun ham wheel odom TF'si kapalı olmalıdır. Ardından ayrı terminalde SLAM'i çalıştırın:

```bash
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch gnss_denied_slam slam.launch.py do_loop_closing:=true
```

Azra'nın filtresi hazır değilse, SLAM modülünü tek başına denemek için simülasyonu `publish_odom_tf:=true` (varsayılan) ile açın. Bu durumda `/odom` ham ölçüm TF'si yalnız geçici test girdisidir; sonuçları tam sensör füzyonu sonucu diye raporlamayın.

Kıyas için yeni simülasyon oturumuyla aynı rota ve gürültü profilini kullanıp `do_loop_closing:=false` çalıştırın. Aynı oturumda iki SLAM düğümü başlatmayın. Rota tekrarlanabilirliği için simülasyonun `demo` `route:=loop` sürüşünü kullanın.

Haritayı kaydetmek için SLAM çalışırken:

```bash
ros2 run nav2_map_server map_saver_cli -f experiments/loop_closure_map
```

## Deney kaydı ve değerlendirme

Her koşuda şunları kaydedin: SLAM parametre dosyası ve loop kapanış durumu, gürültü profili, rota, simülasyon zamanı, `/map`, `/odometry/filtered`, `/ground_truth/odom` ve `/tf` rosbag'i. `map` pozlarını `ground_truth` ile karşılaştırmadan önce başlangıç koordinatlarını hizalayın. ATE/RPE hesaplamasını ekipte değerlendirme sorumlusu yapar; bu modül o metrikleri hesapladığını iddia etmez.

Loop closure açık/kapalı karşılaştırmasında harita kapanış farkını ve hizalanmış ATE/RPE'yi raporlayın. Tekrarlanan koridor nedeniyle yanlış kapanış görülebileceği için aynı senaryoyu en az birkaç kez çalıştırın ve başarısız koşuları da saklayın.

## Kapsam ve sınırlamalar

- Bu entegrasyon 2B LiDAR SLAM'dir; kamera ve IMU girdilerini kullanmaz.
- Odometrinin kalitesi hareket başlangıç kestirimini etkiler; SLAM, ölçüm gürültüsü parametrelerini kalibre etmez.
- Bu kodun ROS 2 Foxy/Gazebo çalışma ortamında çalıştırma doğrulaması henüz yapılmamıştır. Sonuç tablolarına gerçek deney çıktısı olmadan başarı sayısı eklenmemelidir.
- Loop closure kapalı/açık farkı, aynı başlangıç, rota, hız ve gürültü ayarlarıyla ölçülmelidir.
