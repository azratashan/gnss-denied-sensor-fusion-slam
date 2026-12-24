# gnss_denied_faults (`src/sensor_faults/`)

Üye 1'in (`docs/simulation/validation.md`) arayüz sözleşmesine uygun olarak orijinal `/odom`, `/imu`, `/scan` ve `/ground_truth/odom` yayıncılarını değiştirmeden `/faulted/odom`, `/faulted/imu` ve `/faulted/scan` konularına aktaran ROS 2 Foxy sensör kesintisi (dropout) ve arıza enjeksiyon paketi.

## Derleme ve Çalıştırma (Docker / ROS 2 Foxy)

```bash
# 1. Paketi derle (simulation, fusion, slam ile birlikte)
colcon build --base-paths simulation src/localization/gnss_denied_fusion src/localization/gnss_denied_slam src/sensor_faults --executor sequential
source install/setup.bash

# 2. S3 sensör kesintisi aktarıcısını başlat (varsayılan: LiDAR 110–125 s, IMU 195–208 s)
ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3

# 3. Özel kesinti pencereleri ile (örn. 90–150 s IMU kesintisi)
ros2 run gnss_denied_faults fault_injector --ros-args \
  -p scenario:=s3 -p lidar_drop_start:=0.0 -p lidar_drop_end:=0.0 \
  -p imu_drop_start:=90.0 -p imu_drop_end:=150.0

# 4. EKF/UKF ve SLAM düğümlerini /faulted/... konularına yönlendir
ros2 launch gnss_denied_fusion ekf.launch.py odom_topic:=/faulted/odom imu_topic:=/faulted/imu
ros2 launch gnss_denied_fusion ukf.launch.py odom_topic:=/faulted/odom imu_topic:=/faulted/imu output_topic:=/odometry/filtered_ukf publish_tf:=false
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file install/gnss_denied_slam/share/gnss_denied_slam/config/mapper_params.yaml \
  -p use_sim_time:=true -p do_loop_closing:=true -r /scan:=/faulted/scan
```
