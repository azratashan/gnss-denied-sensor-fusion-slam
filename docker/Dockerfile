# G14 simülasyon ortamı: Ubuntu 20.04 + ROS 2 Foxy + Gazebo Classic 11.
#
# Amaç: Sudem'in simülasyonunu doğrulandığı ortamın aynısında (Foxy, Gazebo 11)
# Ubuntu 22.04 bilgisayarda, ana sisteme paket kurmadan çalıştırmak.
# Repo imaja kopyalanmaz; çalışma anında /repo olarak bağlanır (docker/run.sh).
FROM osrf/ros:foxy-desktop

ENV DEBIAN_FRONTEND=noninteractive

# Foxy desteği bittiği için imajdaki eski ROS anahtarının süresi dolmuş olabilir;
# güncel anahtarı rosdistro deposundan alıp apt kaynağını onunla yeniden yazıyoruz.
# (Önce ROS kaynağını kaldırıyoruz ki curl kurulurken yalnızca Ubuntu depoları okunsun.)
RUN rm -f /etc/apt/sources.list.d/ros2*.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends curl ca-certificates \
 && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu focal main" \
      > /etc/apt/sources.list.d/ros2.list \
 && rm -rf /var/lib/apt/lists/*

# Simülasyon bağımlılıkları (README §8 ve docs/simulation/validation.md ile aynı),
# füzyon için robot_localization, Zümral'ın SLAM paketi için slam_toolbox ve harita
# kaydı için nav2_map_server, testler için pytest, GL tanısı için mesa-utils.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-foxy-gazebo-ros-pkgs \
      ros-foxy-turtlebot3-gazebo \
      ros-foxy-turtlebot3-description \
      ros-foxy-turtlebot3-teleop \
      ros-foxy-robot-state-publisher \
      ros-foxy-tf2-ros \
      ros-foxy-rviz2 \
      ros-foxy-robot-localization \
      ros-foxy-slam-toolbox ros-foxy-nav2-map-server \
      python3-tk python3-yaml python3-pytest python3-numpy \
      python3-colcon-common-extensions \
      mesa-utils libgl1-mesa-dri \
 && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /entrypoint.sh
RUN chmod 755 /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
