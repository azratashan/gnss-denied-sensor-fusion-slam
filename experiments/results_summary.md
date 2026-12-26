# Karşılaştırmalı Deney Sonuçları Özeti (Grup G14)

> **Veri Kaynağı:** CSV veri dizini: `experiments/data_gazebo_live`  
> **NEES Boyutu:** $d = 2$ (Beklenen: 2.0, %95 çift yönlü aralık: [0.051, 7.378])

| Senaryo | Yöntem | ATE RMSE [m] | ATE Mean [m] | ATE Max [m] | Yaw RMSE [°] | RPE Trans [m] | RPE Rot [°] | ANEES | %95 İçinde [%] | Tutarlılık |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| S1 | Wheel Odometry (/odom) | 2.199 | 1.398 | 4.434 | 8.38 | 0.000 | 0.58 | 483634.32 | 1.2 | Overconfident |
| S1 | EKF (/odometry/filtered) | 0.221 | 0.132 | 0.490 | 0.82 | 0.001 | 0.08 | 0.13 | 40.9 | Consistent |
| S1 | UKF (Odom + IMU) | 0.220 | 0.132 | 0.489 | 0.82 | 0.001 | 0.08 | 0.13 | 39.0 | Consistent |
| S1 | slam_toolbox (LC On) | 1.489 | 1.262 | 2.478 | 3.79 | 0.054 | 0.23 | — | — | N/A |
| S2 | Wheel Odometry (/odom) | 2.168 | 1.481 | 4.396 | 8.35 | 0.005 | 0.59 | 451792.84 | 0.6 | Overconfident |
| S2 | EKF (/odometry/filtered) | 0.383 | 0.355 | 0.540 | 0.80 | 0.008 | 0.08 | 7.17 | 57.7 | Consistent |
| S2 | UKF (Odom + IMU) | 0.381 | 0.353 | 0.532 | 0.80 | 0.008 | 0.08 | 7.02 | 58.0 | Consistent |
| S2 | slam_toolbox (LC On) | 1.915 | 1.712 | 3.007 | 5.06 | 0.057 | 0.40 | — | — | N/A |
| S3 | Wheel Odometry (/odom) | 2.271 | 1.449 | 4.573 | 8.65 | 0.000 | 0.58 | 515818.98 | 1.4 | Overconfident |
| S3 | EKF (/odometry/filtered) | 0.252 | 0.164 | 0.507 | 0.92 | 0.001 | 0.07 | 0.17 | 52.1 | Consistent |
| S3 | UKF (Odom + IMU) | 0.251 | 0.164 | 0.508 | 0.92 | 0.001 | 0.07 | 0.16 | 49.1 | Consistent |
| S3 | slam_toolbox (LC On) | 1.632 | 1.479 | 2.416 | 3.14 | 0.060 | 0.26 | — | — | N/A |
| S4 | Wheel Odometry (/odom) | 2.199 | 1.398 | 4.434 | 8.38 | 0.000 | 0.58 | 483634.32 | 1.2 | Overconfident |
| S4 | EKF (/odometry/filtered) | 0.221 | 0.132 | 0.490 | 0.82 | 0.001 | 0.08 | 0.13 | 40.9 | Consistent |
| S4 | UKF (Odom + IMU) | 0.220 | 0.132 | 0.489 | 0.82 | 0.001 | 0.08 | 0.13 | 39.0 | Consistent |
| S4 | slam_toolbox (LC Off) | 1.306 | 1.151 | 2.066 | 2.90 | 0.051 | 0.23 | — | — | N/A |
| S4 | slam_toolbox (LC On) | 1.489 | 1.262 | 2.478 | 3.79 | 0.054 | 0.23 | — | — | N/A |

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
