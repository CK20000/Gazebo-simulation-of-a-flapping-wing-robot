#!/usr/bin/env bash
# ROS 2 Jazzy + Gazebo Harmonic for bird2 on Ubuntu 24.04 (WSL 2 on Windows, or a native install).
#
#   bash tools/wsl_setup.sh            install the packages (asks for the sudo password), copy the
#                                      repository into the workspace, build it, say how to start it
#   bash tools/wsl_setup.sh install    packages only
#   bash tools/wsl_setup.sh sync       copy the repository into the workspace again (after edits)
#   bash tools/wsl_setup.sh build      build only
#   bash tools/wsl_setup.sh test       unit tests of the physics library from the workspace build
#   bash tools/wsl_setup.sh run        how to start the simulation
#
# Options (environment variables):
#   DESKTOP=1     ros-jazzy-desktop (RViz, demos) instead of ros-jazzy-ros-base
#   JOBS=4        parallel compile jobs (default 1: about 2 GB of memory are enough)
#   WORKSPACE=... colcon workspace (default ~/bird2_ws)
#
# From Windows the repository is reached under /mnt/<drive>/..., for example
#   bash /mnt/c/Users/you/bird2/tools/wsl_setup.sh
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="${WORKSPACE:-${HOME:-/root}/bird2_ws}"
jobs="${JOBS:-1}"
sudo_command=""
if [ "$(id -u)" -ne 0 ]; then
  sudo_command="sudo"
fi

say() { printf '\n==== %s ====\n' "$*"; }

stage_install() {
  . /etc/os-release
  if [ "${VERSION_CODENAME:-}" != "noble" ]; then
    echo "ROS 2 Jazzy needs Ubuntu 24.04 (noble); this is ${PRETTY_NAME:-unknown}."
    exit 1
  fi
  export DEBIAN_FRONTEND=noninteractive

  say "apt: basics"
  # Finish whatever an interrupted earlier run left unpacked or half installed.
  $sudo_command dpkg --configure -a || true
  $sudo_command apt-get --fix-broken install -y
  $sudo_command apt-get update
  $sudo_command apt-get install -y software-properties-common curl ca-certificates
  $sudo_command add-apt-repository -y universe

  say "apt: ROS 2 package source"
  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    version="$(curl -fsSL -o /dev/null -w '%{url_effective}' \
        https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')"
    curl -fL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb"
    $sudo_command dpkg -i /tmp/ros2-apt-source.deb
  fi
  $sudo_command apt-get update

  local ros_variant="ros-jazzy-ros-base"
  if [ "${DESKTOP:-0}" = "1" ]; then
    ros_variant="ros-jazzy-desktop"
  fi
  say "apt: ${ros_variant}, Gazebo Harmonic (ros-jazzy-ros-gz), build tools, Qt 5 and QCustomPlot for the control panel"
  $sudo_command apt-get install -y "${ros_variant}" ros-jazzy-ros-gz \
      python3-colcon-common-extensions build-essential cmake rsync \
      qtbase5-dev libqcustomplot-dev
  say "installed"
  dpkg -l | grep -cE '^ii +(ros-jazzy-|gz-|libgz-)' | sed 's/^/ROS and Gazebo packages: /'
}

stage_sync() {
  mkdir -p "${workspace}/src"
  case "${repo_root}" in
    /mnt/*)
      # A Windows folder: build from a copy on the Linux file system (faster, and the Windows
      # folder stays free of build output).  Run "sync" again after editing on Windows.
      say "copy ${repo_root} -> ${workspace}/src/bird2"
      rsync -a --delete \
          --exclude 'build/' --exclude 'build-*/' --exclude 'install/' --exclude 'log/' \
          --exclude 'results/' --exclude '.tools/' --exclude '.git/' --exclude 'dashboard/progress/' \
          "${repo_root}/" "${workspace}/src/bird2/"
      ;;
    *)
      if [ "${repo_root}" != "${workspace}/src/bird2" ]; then
        say "link ${repo_root} -> ${workspace}/src/bird2"
        ln -sfn "${repo_root}" "${workspace}/src/bird2"
      fi
      ;;
  esac
}

load_ros() {
  set +u   # the ROS setup files read variables that may be unset
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
}

stage_build() {
  load_ros
  say "colcon build in ${workspace} (${jobs} compile job(s))"
  cd "${workspace}"
  MAKEFLAGS="-j${jobs}" colcon build --packages-select bird2 --parallel-workers 1 \
      --event-handlers console_cohesion+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release
}

stage_test() {
  say "unit tests of the physics library"
  cd "${workspace}/build/bird2/core"
  ./ornithopter_tests | grep -E 'FAILED|\[ FAIL \]|SUMMARY'
}

stage_run() {
  cat <<EOF

To start the simulation (Gazebo opens paused; "Start" in the control panel launches the bird and
the camera of the Gazebo window follows it from behind):

  source /opt/ros/jazzy/setup.bash
  source ${workspace}/install/setup.bash
  ros2 launch bird2 bird2.launch.py gui:=true

Fly with W/S (nose up/down), A/D (turn) and Up/Down (flapping frequency) while the control panel
has the keyboard.  Options: world:=simple.sdf (plain world), chase:=false (free camera).

Without the control panel:      ros2 launch bird2 bird2.launch.py
The panel on the built-in simulator, no Gazebo:   ros2 run bird2 bird2_panel_standalone
EOF
}

case "${1:-all}" in
  install) stage_install ;;
  sync)    stage_sync ;;
  build)   stage_build ;;
  test)    stage_test ;;
  run)     stage_run ;;
  all)     stage_install; stage_sync; stage_build; stage_test; stage_run ;;
  *)       echo "usage: bash tools/wsl_setup.sh [install|sync|build|test|run]"; exit 1 ;;
esac
