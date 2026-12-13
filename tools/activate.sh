#!/usr/bin/env bash
# Activate the Isaac hardware, then the trajectory controller. Run ONLY after Isaac is in Play
# and /robot1/joint_states is flowing (activation is refused without fresh feedback, by design).
# NOTE: hardware_spawner exits 0 even when activation fails, so the state is checked explicitly.
set -eo pipefail
ros2 run controller_manager hardware_spawner --activate IsaacRobot1
hw_list="$(ros2 control list_hardware_components)"
if ! printf '%s\n' "$hw_list" | grep -q 'label=active\|state: active'; then
  echo "IsaacRobot1 is NOT active (no fresh /robot1/joint_states, another joint_command publisher, ...)." >&2
  echo "Check the ros2_control_node log. Controller not started." >&2
  exit 1
fi
ctrl_list="$(ros2 control list_controllers)"
if printf '%s\n' "$ctrl_list" | grep -qE '^arm_controller\b.*\bactive\b'; then
  exit 0
elif printf '%s\n' "$ctrl_list" | grep -qE '^arm_controller\b'; then
  ros2 control set_controller_state arm_controller active
else
  ros2 run controller_manager spawner arm_controller
fi
