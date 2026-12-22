#!/bin/bash
# Konteyner girişi: Foxy ortamını ve (derlendiyse) çalışma alanını yükler.
set -e
source /opt/ros/foxy/setup.bash
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi
# Gazebo Classic model önbelleği ve ROS logları yazılabilir bir HOME ister.
mkdir -p "$HOME"
exec "$@"
