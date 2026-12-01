#!/usr/bin/env bash
set -eo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${V01_ROS_DOMAIN_ID:-61}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
gazebo_config="$(ros2 pkg prefix --share ur_simulation_gz)/config/ur_controllers.yaml"
arm_config="${V01_ARM_CONFIG:-$HOME/ur5e_ws/config/ur5e-gazebo-controllers.yaml}"
if [ -z "${V01_ARM_CONFIG:-}" ] && [ ! -f "$arm_config" ]; then
  arm_config="$gazebo_config"
fi

temp_dir="$(mktemp -d)"
trap 'rm -f "$temp_dir/controllers.yaml"; rmdir "$temp_dir"' EXIT
/usr/bin/python3 - "$arm_config" "$repo_dir/config/v01-gripper-controllers.yaml" "$temp_dir/controllers.yaml" <<'PY'
import sys
from pathlib import Path

import yaml

base, overlay, target = map(Path, sys.argv[1:])
arm = yaml.safe_load(base.read_text())
gripper = yaml.safe_load(overlay.read_text())
arm["controller_manager"]["ros__parameters"].update(gripper.pop("controller_manager")["ros__parameters"])
arm.update(gripper)
target.write_text(yaml.safe_dump(arm, sort_keys=False))
PY

ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e \
  "description_file:=$repo_dir/urdf/ur5e_v01.urdf.xacro" \
  "controllers_file:=$temp_dir/controllers.yaml" \
  initial_joint_controller:=joint_trajectory_controller launch_rviz:=false \
  "gazebo_gui:=${V01_GAZEBO_GUI:-true}" "world_file:=${V01_WORLD:-empty.sdf}"
