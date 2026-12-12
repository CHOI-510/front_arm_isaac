#!/usr/bin/env bash
# Activate the Isaac hardware, then the trajectory controller. Run ONLY after Isaac is in Play
# and /robot1/joint_states is flowing (activation fails without fresh feedback by design).
set -eo pipefail
ros2 run controller_manager hardware_spawner --activate IsaacRobot1
ros2 run controller_manager spawner arm_controller
