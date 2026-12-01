#!/usr/bin/env bash
# Called after loading Jazzy. Read-only package and overlay verification.
set -e
test "$ROS_DISTRO" = jazzy
for pkg in nav2-controller nav2-regulated-pure-pursuit-controller nav2-costmap-2d; do
  version="$(dpkg-query -W -f='${Version}' "ros-jazzy-$pkg")"
  [[ "$version" == 1.3.14-* ]] || { printf 'Review %s version: %s\n' "$pkg" "$version"; exit 1; }
  test "$(ros2 pkg prefix "${pkg//-/_}")" = /opt/ros/jazzy
  printf '%s %s\n' "$pkg" "$version"
done
test -x /opt/ros/jazzy/lib/nav2_controller/controller_server
