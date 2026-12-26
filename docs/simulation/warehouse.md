# Endüstriyel Lojistik Deposu

![Gazebo Classic ortamının kamera görüntüsü](warehouse.jpg)

## Çalıştırma

Repo kökünden, ROS 2 Foxy ve Gazebo Classic 11 ile çalıştırın.

```bash
source /opt/ros/foxy/setup.bash
cd simulation
colcon build --base-paths . --executor sequential
source install/setup.bash
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true
```

Arayüzsüz çalıştırmak için gui:=true seçeneğini kaldırın (bu modda /camera/image_raw yayınlanmaz). show_lidar:=true ve
show_camera:=true yalnızca Gazebo görselleştirmesini açar. publish_odom_tf:=false
ile odom → base_footprint yayınını başka bir düğüme bırakabilirsiniz.
Klavye kontrolü ve veri sınırları için [doğrulama kılavuzuna](validation.md) bakın.

Robotun başlangıç konumu world içinde (-13, 0) m ve yönü +X'tir. Encoder
odometrisi (0, 0) noktasından başlar. Karşılaştırmada başlangıç dönüşümünü
hesaba katın. Ground-truth yalnızca değerlendirme içindir.

## Yerleşim ve rotalar

32 × 24 m iç alanda altı adet 22 × 1,2 × 2,4 m raf sırası bulunur.
Her rafın tabanındaki 24 cm yüksekliğinde kapalı koruyucu etek tarama
düzlemini keser. Çarpışma kutuları rafın dış sınırını temsil eder.
Üst raf boşlukları modellenmez. Tabela, çizgi ve oklar yalnızca görseldir.
Acil çıkış dekoratiftir. Ön duvarlar genel görünüm için 72 cm yüksekliğindedir.

Koridor 01–05 merkezlerinin y değerleri sırasıyla −7,2, −3,6, 0, 3,6 ve 7,2 m.
Raf uçlarında 5 m ayrıldı. Yükleme ve bakım donanımı doğuda bu alanın
bir bölümünü kullanır. Dönüşleri x = ±13 m üzerinde yapın. Örneğin 01–02
ve 03–04 koridor çiftlerinin her biri 59,2 m uzunluğunda dikdörtgen
oluşturur. İki tur 118,4 m eder. Bunlar geometrik rotalardır.

## Tekrar üretim

Hazır dünya ve iki yerel mesh paketle kurulur. Sadece ortamı görmek için
simulation/worlds dizininde `gazebo -s libgazebo_ros_init.so industrial_warehouse.world`
kullanılabilir. Robotu launch ekler.

Depo tasarımını değiştirmek için simulation dizininde aşağıdaki komutları
çalıştırın ve tekrar derleyin. İlk komut üç üretilmiş dosyanın üzerine yazar.
Yalnızca üretim için Python Cairo ve DejaVu Sans Bold gerekir. Harfler
mesh içinde üçgenlere dönüştürüldüğünden çalıştırırken yazı tipi aranmaz.

```bash
python3 tools/generate_warehouse.py
python3 tools/check_warehouse.py
```

İkinci komut, çarpışma kutularından koridor genişliğini ve dört rotanın
merkez çizgisi boyunca en fazla 5 cm aralıklı örneklerin açıklığını kontrol eder.

## RViz2 ve profiller

```bash
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true rviz:=true noise_profile:=normal
```

RViz2 varsayılan olarak kapalıdır. Sabit çerçeve odom, robot modeli
URDF, iz ise son 150 odometri işaretidir. Harita ve dünya referansı
eklenmez. Odometri TF kapatılırsa aynı dönüşümü başka bir düğüm sağlamalıdır.
[Ölçüm profilleri ve konu sözleşmesi](validation.md) · [Sürüş](amr.md)
