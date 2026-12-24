# Docker'da ROS 2 Foxy + Gazebo Classic 11

Simülasyon Ubuntu 20.04 / ROS 2 Foxy / Gazebo Classic 11 için yazılıp doğrulandı.
Bu klasör, aynı ortamı Ubuntu 22.04 gibi farklı bir bilgisayarda ana sisteme ROS
veya Gazebo kurmadan çalıştırmak içindir. `simulation/` içindeki hiçbir dosya
değiştirilmez; derleme çıktıları repo kökündeki `.foxy_ws/` klasörüne yazılır
(git'e girmez).

Gereksinim: Docker (kullanıcı `docker` grubunda) ve X11 masaüstü oturumu.

```bash
docker/run.sh build     # imajı derler (ilk sefer ~4,7 GB, temel imaj osrf/ros:foxy-desktop)
docker/run.sh colcon    # simulation/ ve src/ paketlerini derler
docker/run.sh sim gui:=true rviz:=true view:=follow noise_profile:=normal
```

Simülasyon açıkken ikinci bir terminalden aynı konteynere komut gönderilir:

```bash
docker/run.sh exec ros2 topic list
docker/run.sh exec ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26
docker/run.sh exec ros2 run gnss_denied_simulation manual
```

Kapatmak için simülasyon terminalinde Ctrl+C (ya da `docker stop g14_foxy`).
Yeni bir kabuk için `docker/run.sh shell`.

## Grafik ve GPU

- Gazebo ve RViz pencereleri X11 soketi paylaşılarak ana masaüstünde açılır.
  Betik yalnızca aynı kullanıcıya izin verir: `xhost +SI:localuser:$USER`.
- Varsayılan `G14_GPU=intel`, Intel tümleşik GPU'yu `/dev/dri` ile verir. Ekranı
  NVIDIA sürüyorsa Mesa yazılımsal çizime (llvmpipe) düşer. Ubuntu 22.04 + RTX 4060
  dizüstünde bu durumda da gerçek zaman faktörü 1,00 ölçüldü (gzserver + gzclient +
  RViz2 ≈ 4 çekirdek).
- `G14_GPU=nvidia`, ana sistemde `nvidia-container-toolkit` kurulu olmasını ister.

## Doğrulama (2026-12-22, Ubuntu 22.04 ana sistem, konteyner içi Foxy)

`noise_profile:=normal`, `gui:=true rviz:=true`, mesaj zaman damgalarından
(simülasyon zamanı) ölçüldü. Değerler `docs/simulation/validation.md` ile aynıdır.

| Topic | Frekans | Frame |
|---|---:|---|
| `/odom` | 29,41 Hz | `odom` → `base_footprint` |
| `/imu` | 199,9 Hz | `imu_link` |
| `/ground_truth/odom` | 29,41 Hz | `world` → `base_footprint`, başlangıç (−13, 0) |
| `/scan` | 5,00 Hz | `base_scan`, 360 ışın |

## Notlar

- `--net=host --ipc=host` kullanılır. Ana sistemdeki Humble düğümleri topic'leri
  görebilir, ancak Foxy ↔ Humble DDS iletişimi resmi olarak desteklenmez. Filtre ve
  değerlendirme düğümlerini aynı konteynerde çalıştırmak önerilir.
- Foxy desteği bittiği için imajdaki eski ROS apt anahtarı derlemede yenilenir.
