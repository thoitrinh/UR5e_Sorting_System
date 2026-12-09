#!/usr/bin/env bash
set -euo pipefail
BACKUP="/home/vothoitrinh/ur5e_ws/.backup_ur5e_integrated_fix_20261208_014325"
WS="/home/vothoitrinh/ur5e_ws"
for rel in   "src/ur5e_pick_control/src/moveit_connection.cpp"   "src/ur_gripper_gz/config/ur_gz_2f85_controllers.yaml"   "src/ur5e_simulation/launch/simulation.launch.py"; do
  cp -a "${BACKUP}/${rel}" "${WS}/${rel}"
  echo "Restored: ${WS}/${rel}"
done
echo "Rollback complete. Rebuild the workspace."
