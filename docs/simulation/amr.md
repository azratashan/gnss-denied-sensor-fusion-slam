# AMR-01 sunum ve doğrulama kılavuzu

![AMR-01 yakın görünüm](amr.jpg)

[Depodaki istasyon görünümü](station.jpg)
 · [Gazebo takip kamerası](follow.png)

## Başlatma

Repo kökünden ilk terminalde çalıştırın.

```bash
source /opt/ros/foxy/setup.bash
cd simulation
colcon build --base-paths . --executor sequential
source install/setup.bash
ros2 launch gnss_denied_simulation warehouse.launch.py gui:=true view:=overview
```

Gazebo Classic'in kullanıcı kamerası için `view` seçenekleri aşağıdadır.
Robotun ROS kamerası ve LiDAR verileri bu ayardan bağımsızdır.

| Seçenek | Kullanım |
|---|---|
| `overview` | Varsayılan depo görünümü |
| `top` | Merkezden zemine bakan perspektif görünümü |
| `close` | Robot istasyonuna yakın sabit başlangıç görünümü |
| `follow` | Gazebo'nun yerleşik `track_visual` ayarıyla arkadan takip |

Takip başlamazsa sol panelden `Models → turtlebot3_waffle_pi` üzerinde
sağ tıklayıp **Follow** seçeneğini kullanın. Kamerayı serbest bırakmak
için **Esc** tuşuna basın. Takip kamerası duvar ve raflardan kaçınmaz.
Arayüzsüz sürüş için `gui:=false` kullanın. Bu modda Gazebo kamera görüntüsü üretmez; /camera/image_raw için `gui:=true` gerekir.

## Sürüş

Her denemeye yeni açılmış depoda, robot istasyonunda başlayın. İkinci
terminalde repo kökünden ortamı yükleyin.

```bash
source /opt/ros/foxy/setup.bash
source simulation/install/setup.bash
```

**Aynı anda tek bir hız yayıncısı çalıştırın.** Klavye düğümünü Ctrl+C ile
kapatmadan demo başlatmayın. Demoyu sonlandırmadan teleop açmayın.
Yayıncı kontrolü ROS keşfine bağlıdır ve komut kilidi sağlamaz.

### Basılı tutarak sürüş

Bu komutu çalıştırıp küçük sürüş penceresine odaklanın. Gazebo'yu
`gui:=true view:=follow` ile açabilir, iki pencereyi yan yana koyabilirsiniz.

```bash
ros2 run gnss_denied_simulation manual --ros-args -p speed:=0.18 -p turn_speed:=0.9
```

| Tuş | Hareket |
|---|---|
| W veya ↑ | İleri |
| S veya ↓ | Geri |
| A veya ← | Sola dön |
| D veya → | Sağa dön |
| Boşluk | Hemen sıfır hız gönder |

İleri ve dönüş tuşlarını birlikte kullanabilirsiniz. Hareket tuşu bırakılınca
hız kademeli azalır. Odak kaybı, pencerenin kapanması veya boşluk tuşu
doğrudan durma komutu gönderir. Motorların durması fizik adımlarına bağlıdır.
Tekrar hareket için tuşu bırakıp yeniden basın. Hız sürgüsü 0,01–0,26 m/s,
`turn_speed` 0,1–1,82 rad/s aralığındadır. Bu pencere Python'un Tk
arayüzünü kullanır. Manuel sürüşte engellerden operatör sorumludur.

### Alternatif klavye kontrolü

Orijinal TurtleBot3 teleop farklı tuş davranışına sahiptir. Bu araçta
S durdurur, X geri hızı artırır.

```bash
TURTLEBOT3_MODEL=waffle_pi ros2 run turtlebot3_teleop teleop_keyboard
```

### Demo

Demo varsayılan olarak başlamaz. Aşağıdaki komutlardan birini seçin.

```bash
ros2 run gnss_denied_simulation demo --ros-args -p route:=short -p speed:=0.24
ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26
```

- `short` ile 1 m ileri hareket, sola dönüş, 0,65 m ilerleme ve sağa dönüş yapılır.
- `loop` ile 03 ve 04 koridorlarından geçilir. Düz parçalar 26 m, 3,6 m,
  26 m ve 3,6 m uzunluğundadır. Her parçayı sola çeyrek tur izler.
- `speed` için 0,05–0,26 m/s aralığında ondalıklı sayı kullanın. Açısal
  hız 0,65 rad/s ile sınırlıdır. Ctrl+C demo düğümünden sıfır hız gönderir.

## Sınırlar

Sabit hareket dizisi yalnızca bu simülasyona yöneliktir. Mesafe ve yön
değişimi /odom ile izlenir. Ön sektörde 0,55 m veya çevrede 0,34 m altındaki
bir ölçüm sürüşü iptal eder. Algılanan engelin çevresinden dolaşılmaz.
Duruştan sonra simülasyonu yeniden başlatın. Sensör zaman damgaları,
duvar saati, simülasyon saati ve hareket ilerlemesi izlenir. Süreç zorla
öldürülürse son komutu göndermesi garanti edilemez.

Başlangıç denetimi encoder sıfırına bakar. Gazebo içinde elle taşınan
robotun dünya konumunu doğrulayamaz. /ground_truth/odom yalnızca ayrı
değerlendirme sürecinde kullanılmalıdır. Kayma ve zamanlama farkları
rotanın bitiş noktasını değiştirebilir.

## Görseller

`simulation/tools/generate_amr.py` üç görsel DAE dosyasını üretir.
Hazır dosyalar paketle kurulur. Yeniden üretim için depo üreticisindeki
Python Cairo ve DejaVu Sans Bold kullanılır. Görsel değişiklik Gazebo
SDF'sindedir. ROS tarafındaki URDF ve RViz modeli korunmuştur.

## Dönüş kalibrasyonu ve test notu

Sabit çeyrek dönüşler için encoder hedefi, bu zeminde yapılan kısa
kare sürüşündeki kayma gözlemiyle 1,0555 × π/2 radyana ayarlandı.
Bu katsayı yalnızca demo komutunu etkiler. Fizik, tekerlek ölçüleri
ve yayımlanan odometri değişmez. Farklı sürtünme veya fizik ayarlarında
aynı bitiş konumu beklenmemelidir.

0,26 m/s ile 59,2 m tur arayüzsüz iki kez yinelendi. Tur bitişinde world
konumu (−13,025, 0,198) m, encoder konumu (0,96, −4,26) m idi. Farklı
başlangıç koordinatlarını dikkate alın. Ayrıntılar ve diğer ölçümler için
[doğrulama kılavuzundaki test sonuçlarına](validation.md) bakın.

## Çalışırken görünüm değiştirme

Gazebo penceresine odaklanıp Esc ile takipten çıkın. Üst araç çubuğundaki
ev simgesi başlangıç görünümünü geri çağırır. Küpün görünüm menüsünden
üst yüzü seçin. Robota yaklaşmak için modeli çift tıklayıp tekerlekle
yakınlaştırın. Takibe dönmek için modele sağ tıklayıp Follow seçin.
Sürüşe devam etmek için kontrol penceresine yeniden odaklanın.
