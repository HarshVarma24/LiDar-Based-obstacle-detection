#!/usr/bin/env bash
# health_check.sh - READ-ONLY check that the simulation is healthy.
# It changes nothing. Safe to run at any time.

source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger

echo "=== 1. Gazebo processes ==="
pgrep -af "gz sim" || echo "(no gz sim processes found)"
SERVERS=$(pgrep -fc "^gz sim .*-s")
echo "Gazebo SERVER processes: $SERVERS (expected: 1)"

echo
echo "=== 2. /scan rate (8 second sample, expected ~5 Hz) ==="
SCAN=$(PYTHONUNBUFFERED=1 timeout -s INT 8 ros2 topic hz /scan 2>&1 | grep "average rate" | tail -n 1)
echo "${SCAN:-NO /scan MESSAGES RECEIVED}"

echo
echo "=== 3. /odom rate (4 second sample, expected ~50 Hz) ==="
ODOM=$(PYTHONUNBUFFERED=1 timeout -s INT 4 ros2 topic hz /odom 2>&1 | grep "average rate" | tail -n 1)
echo "${ODOM:-NO /odom MESSAGES RECEIVED}"

echo
echo "=== 4. /cmd_vel info (expected: TwistStamped, 1 subscriber) ==="
ros2 topic info /cmd_vel

echo
echo "=== VERDICT ==="
if [ "$SERVERS" -eq 1 ] && [ -n "$SCAN" ] && [ -n "$ODOM" ]; then
    echo "HEALTHY - simulation is ready."
else
    echo "NOT HEALTHY - paste this whole output to your mentor."
fi
