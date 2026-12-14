#!/bin/bash
# Makes this directory a workspace to deploy: src/ with what it builds.
# usage: setup.sh <CROM> <EasyNavigation> <easynav_plugins>
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
abs() { (cd "${1:?}" && pwd); }
CROM=$(abs "${1:?the CROM checkout}")
NAV=$(abs "${2:?the EasyNavigation checkout (branch crom)}")
PLUGINS=$(abs "${3:?the easynav_plugins checkout (branch crom)}")
mkdir -p "$HERE/src"
# Links: crom deploy sends what they point to.
ln -sfn "$CROM" "$HERE/src/CROM"
ln -sfn "$NAV" "$HERE/src/EasyNavigation"
ln -sfn "$PLUGINS" "$HERE/src/easynav_plugins"
ln -sfn "$HERE/icreate3_nav" "$HERE/src/icreate3_nav"
# The driver of the RPLIDAR S2, not in RoboStack: built from its sources, at a known
# commit, with patches/sllidar_ros2.patch (Rolling no longer has ament_target_dependencies).
SLLIDAR_COMMIT=34300099fadfc772965962dec837bf436706188f
if [ ! -d "$HERE/src/sllidar_ros2" ]; then
  git clone https://github.com/Slamtec/sllidar_ros2.git "$HERE/src/sllidar_ros2"
  git -C "$HERE/src/sllidar_ros2" checkout -q "$SLLIDAR_COMMIT"
  git -C "$HERE/src/sllidar_ros2" apply "$HERE/patches/sllidar_ros2.patch"
fi
cd "$HERE" && pixi lock
echo "workspace ready: crom doctor, then crom deploy"
