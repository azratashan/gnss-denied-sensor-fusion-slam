#!/bin/bash
# G14 Foxy konteyner yardımcı betiği. Repo kökünden ya da herhangi bir yerden çalışır.
#
#   docker/run.sh build            İmajı derler (g14/foxy-sim)
#   docker/run.sh colcon           simulation/ ve src/ paketlerini konteynerde derler (çıktı: .foxy_ws/)
#   docker/run.sh sim [arg:=değer] Depo simülasyonunu açar (warehouse.launch.py)
#                                  ör. docker/run.sh sim gui:=true rviz:=true noise_profile:=high_noise
#   docker/run.sh demo [arg:=değer] Sunum demosu: Gazebo + EKF + SLAM + izler + RViz, yan yana
#   docker/run.sh loop             Açık demoda loop rotasını başlatır (ayrı terminalde)
#   docker/run.sh loop-imu         Aynı rota, ilk iki dönüşte ~60 s IMU kesintisiyle; demo şöyle açılmalı:
#                                  docker/run.sh demo odom_topic:=/faulted/odom imu_topic:=/faulted/imu path_frame:=map
#   docker/run.sh shell            Yeni bir konteynerde etkileşimli kabuk
#   docker/run.sh exec <komut>     Çalışan simülasyon konteynerine komut gönderir
#                                  ör. docker/run.sh exec ros2 topic hz /imu
#
# Ortam değişkenleri:
#   G14_GPU=intel (varsayılan)  Intel tümleşik GPU'yu /dev/dri üzerinden verir, ek kurulum gerekmez.
#                               Not: ekranı NVIDIA sürüyorsa Mesa llvmpipe'a (yazılımsal) düşer;
#                               bu makinede yine de RTF 1,00 ölçüldü.
#   G14_GPU=nvidia              --gpus all; ana sistemde nvidia-container-toolkit gerektirir
#   G14_GPU=none                Yazılımsal OpenGL (llvmpipe), en yavaş ama her yerde çalışır
#   ROS_DOMAIN_ID               Ayarlıysa konteynere aktarılır
set -euo pipefail

IMAGE=g14/foxy-sim
NAME=g14_foxy
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
WS=$REPO/.foxy_ws   # derleme çıktıları, loglar ve konteyner HOME'u; git'e girmez

common_args() {
  mkdir -p "$WS/home"
  ARGS=(--rm
        --user "$(id -u):$(id -g)"
        --net=host --ipc=host          # DDS keşfi ve paylaşımlı bellek taşıması için
        -e HOME=/ws/home
        -e DISPLAY="${DISPLAY:-:0}"
        -e QT_X11_NO_MITSHM=1
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw
        -v "$REPO":/repo
        -v "$WS":/ws
        -w /ws)
  case "${G14_GPU:-intel}" in
    intel)
      # Yalnızca Intel iGPU'yu (PCI 00:02.0) ver; NVIDIA düğümü Mesa'yı şaşırtmasın.
      local card render
      card=$(readlink -f /dev/dri/by-path/pci-0000:00:02.0-card)
      render=$(readlink -f /dev/dri/by-path/pci-0000:00:02.0-render)
      ARGS+=(--device "$card" --device "$render"
             --group-add "$(stat -c %g "$card")" --group-add "$(stat -c %g "$render")") ;;
    nvidia)
      ARGS+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all) ;;
    none)
      ARGS+=(-e LIBGL_ALWAYS_SOFTWARE=1) ;;
    *) echo "Bilinmeyen G14_GPU: ${G14_GPU}" >&2; exit 1 ;;
  esac
}

allow_x() {
  # X sunucusuna yalnızca aynı kullanıcının (aynı UID) erişmesine izin ver.
  command -v xhost >/dev/null && xhost +SI:localuser:"$(id -un)" >/dev/null || true
}

cmd=${1:-help}; shift || true
case "$cmd" in
  build)
    docker build -t "$IMAGE" "$REPO/docker" ;;
  colcon)
    common_args
    docker run "${ARGS[@]}" "$IMAGE" \
      colcon build --base-paths /repo/simulation /repo/src --executor sequential "$@" ;;
  sim)
    common_args; allow_x
    # Terminalden açılınca -it ile Ctrl+C launch'a iletilir; betikten açılınca tty olmadan çalışır.
    tty=(); [ -t 0 ] && tty=(-it)
    docker run "${ARGS[@]}" --name "$NAME" "${tty[@]}" "$IMAGE" \
      ros2 launch gnss_denied_simulation warehouse.launch.py "$@" ;;
  demo)
    common_args; allow_x
    # Pencereler açılınca ana sistemde yan yana dizilir; olmazsa demo yine çalışır.
    python3 "$REPO/scripts/place_demo_windows.py" &
    tty=(); [ -t 0 ] && tty=(-it)
    docker run "${ARGS[@]}" --name "$NAME" "${tty[@]}" "$IMAGE" \
      ros2 launch gnss_denied_fusion demo.launch.py "$@" ;;
  loop)
    tty=(); [ -t 0 ] && tty=(-it)
    docker exec "${tty[@]}" "$NAME" /entrypoint.sh \
      ros2 run gnss_denied_simulation demo --ros-args -p route:=loop -p speed:=0.26 "$@" ;;
  loop-imu)
    # Pencereler arıza düğümünün ilk mesajından sayılır. Rota ondan ~11 s sonra harekete
    # geçer; dönüşler hareketin 101-105. ve 120-125. saniyelerindedir, kesinti ikisini de
    # kapsar. LiDAR penceresi (0, 0) = kapalı.
    docker exec -d "$NAME" /entrypoint.sh bash -c \
      'exec ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3 \
         -p lidar_drop_start:=0.0 -p lidar_drop_end:=0.0 \
         -p imu_drop_start:=96.0 -p imu_drop_end:=156.0 > /ws/fault_injector.log 2>&1'
    sleep 10
    exec "${BASH_SOURCE[0]}" loop "$@" ;;
  shell)
    common_args; allow_x
    docker run "${ARGS[@]}" -it "$IMAGE" bash ;;
  exec)
    tty=(); [ -t 0 ] && tty=(-it)
    docker exec "${tty[@]}" "$NAME" /entrypoint.sh "$@" ;;
  *)
    sed -n '2,22p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ;;
esac
