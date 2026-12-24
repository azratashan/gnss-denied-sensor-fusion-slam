# Karşılaştırmalı Deney Sonuçları Özeti (Grup G14)

> **Veri Kaynağı:** CSV veri dizini: `experiments/data_gazebo_live`  
> **NEES Boyutu:** $d = 2$ (Beklenen: 2.0, %95 çift yönlü aralık: [0.051, 7.378])

| Senaryo | Yöntem | ATE RMSE [m] | ATE Mean [m] | ATE Max [m] | Yaw RMSE [°] | RPE Trans [m] | RPE Rot [°] | ANEES | %95 İçinde [%] | Tutarlılık |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| S1 | Wheel Odometry (/odom) | 2.257 | 1.433 | 4.577 | 8.59 | 0.000 | 0.58 | 509465.77 | 1.4 | Overconfident |
| S1 | EKF (/odometry/filtered) | 0.260 | 0.165 | 0.539 | 0.94 | 0.001 | 0.06 | 0.00 | 0.0 | Pessimistic |
| S1 | UKF (Odom + IMU) | 0.186 | 0.121 | 0.377 | 0.70 | 0.000 | 0.06 | 0.00 | 0.0 | Pessimistic |
| S1 | slam_toolbox (LC On) | 1.373 | 1.202 | 2.044 | 2.78 | 0.040 | 0.17 | — | — | N/A |
| S2 | Wheel Odometry (/odom) | 2.195 | 1.505 | 4.412 | 8.56 | 0.005 | 0.58 | 462975.83 | 0.6 | Overconfident |
| S2 | EKF (/odometry/filtered) | 0.395 | 0.367 | 0.539 | 0.80 | 0.005 | 0.07 | 0.01 | 0.0 | Pessimistic |
| S2 | slam_toolbox (LC On) | 1.615 | 1.447 | 2.461 | 5.23 | 0.039 | 0.31 | — | — | N/A |
| S3 | Wheel Odometry (/odom) | 2.177 | 1.380 | 4.420 | 8.32 | 0.000 | 0.58 | 473808.95 | 1.4 | Overconfident |
| S3 | EKF (/odometry/filtered) | 0.210 | 0.134 | 0.427 | 0.77 | 0.001 | 0.07 | 0.00 | 0.0 | Pessimistic |
| S3 | slam_toolbox (LC On) | 1.522 | 1.219 | 2.517 | 1.04 | 0.039 | 0.16 | — | — | N/A |
| S4 | Wheel Odometry (/odom) | 2.257 | 1.433 | 4.577 | 8.59 | 0.000 | 0.58 | 509465.77 | 1.4 | Overconfident |
| S4 | EKF (/odometry/filtered) | 0.260 | 0.165 | 0.539 | 0.94 | 0.001 | 0.06 | 0.00 | 0.0 | Pessimistic |
| S4 | UKF (Odom + IMU) | 0.186 | 0.121 | 0.377 | 0.70 | 0.000 | 0.06 | 0.00 | 0.0 | Pessimistic |
| S4 | slam_toolbox (LC Off) | 1.711 | 1.529 | 2.621 | 3.25 | 0.042 | 0.19 | — | — | N/A |
| S4 | slam_toolbox (LC On) | 1.373 | 1.202 | 2.044 | 2.78 | 0.040 | 0.17 | — | — | N/A |

## Üretilen Grafikler

### S1: Nominal (Baseline)
- `experiments/figures_gazebo/s1_trajectory_2d.png`
- `experiments/figures_gazebo/s1_ate_over_time.png`
- `experiments/figures_gazebo/s1_rpe_over_time.png`
- `experiments/figures_gazebo/s1_nees_over_time.png`

### S2: High Noise & Wheel Slip
- `experiments/figures_gazebo/s2_trajectory_2d.png`
- `experiments/figures_gazebo/s2_ate_over_time.png`
- `experiments/figures_gazebo/s2_rpe_over_time.png`
- `experiments/figures_gazebo/s2_nees_over_time.png`

### S3: Partial Sensor Dropout
- `experiments/figures_gazebo/s3_trajectory_2d.png`
- `experiments/figures_gazebo/s3_ate_over_time.png`
- `experiments/figures_gazebo/s3_rpe_over_time.png`
- `experiments/figures_gazebo/s3_nees_over_time.png`

### S4: Repeated Corridors & Loop Closure
- `experiments/figures_gazebo/s4_trajectory_2d.png`
- `experiments/figures_gazebo/s4_ate_over_time.png`
- `experiments/figures_gazebo/s4_rpe_over_time.png`
- `experiments/figures_gazebo/s4_nees_over_time.png`
