#!/usr/bin/env bash
# Reinstalls everything this project adds to Yahboom's dofbot_ai container.
# Run inside the container after it has been recreated:
#   bash /root/colcon_ws/src/fyp_teleop/tools/container_setup.sh
# Add a line here whenever something is installed in the container.
set -euo pipefail

apt-get update
# --no-upgrade keeps Yahboom's existing ROS packages at their shipped versions
apt-get install -y --no-upgrade ros-humble-foxglove-bridge

# Let tools/monitor.sh keep Yahboom's app from starting in new shells while the arm driver owns
# the arm. Yahboom's .bashrc starts YahboomArm.pyc whenever an interactive shell opens.
if ! grep -q fyp_arm_owns_arm /root/.bashrc; then
  sed -i 's|^if pgrep -f "YahboomArm.pyc" > /dev/null;then|if [ -f /root/colcon_ws/.fyp_arm_owns_arm ]; then\n    echo "Yahboom app off: the fyp_arm driver owns the arm (tools/monitor.sh yahboom gives it back)"\nelif pgrep -f "YahboomArm.pyc" > /dev/null;then|' /root/.bashrc
fi
