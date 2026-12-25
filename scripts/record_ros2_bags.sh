#!/usr/bin/env bash
# Group G14 — Automated ROS 2 Foxy Bag Recording Helper (for Ubuntu / Docker)
#
# Records the exact topics mandated by Member 1 (Sudem), Member 2 (Azra),
# and Member 3 (Zeynep, docs/slam.md):
#   /ground_truth/odom       (isolated ground-truth reference)
#   /odom                    (raw wheel_measurement odometry)
#   /odometry/filtered       (Member 2 EKF filtered odometry)
#   /odometry/filtered_ukf   (Member 2 UKF filtered odometry)
#   /map                     (5 cm slam_toolbox OccupancyGrid)
#   /tf /tf_static           (map -> odom -> base_footprint TF tree)
#
# Usage (inside ROS 2 Foxy container via `docker/run.sh exec ...`):
#   bash scripts/record_ros2_bags.sh s1_normal
#   bash scripts/record_ros2_bags.sh s4_lc_on
#   bash scripts/record_ros2_bags.sh s4_lc_off

set -euo pipefail

SCENARIO_TAG="${1:-s1_normal}"
OUT_DIR="experiments/rosbags/${SCENARIO_TAG}"
mkdir -p "$(dirname "${OUT_DIR}")"

echo "[G14] Recording ROS 2 Foxy bag to ${OUT_DIR} ..."
echo "[G14] Topics: /ground_truth/odom /odom /odometry/filtered /odometry/filtered_ukf /map /tf /tf_static"
echo "[G14] Press Ctrl+C after 'demo route:=loop' finishes."

ros2 bag record \
  -o "${OUT_DIR}" \
  /ground_truth/odom \
  /odom \
  /odometry/filtered \
  /odometry/filtered_ukf \
  /map \
  /tf \
  /tf_static
