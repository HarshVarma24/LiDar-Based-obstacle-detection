#!/usr/bin/env bash
# start_sim.sh - start Gazebo + TurtleBot3 world ONCE, safely.
#
# Usage (run in Terminal 1; it stays busy while Gazebo runs):
#   ./start_sim.sh          start only if a healthy sim is NOT already running
#   ./start_sim.sh --force  stop all old sim processes and start fresh
# Ctrl+C in this terminal stops Gazebo.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"

# Process patterns that belong to the simulation
STALE_PATTERNS=("gz sim" "parameter_bridge" "turtlebot3_world.launch.py" "robot_state_publisher")

server_count() {
    pgrep -fc "^gz sim .*-s"
}

any_stale() {
    local p
    for p in "${STALE_PATTERNS[@]}"; do
        pgrep -f "$p" > /dev/null && return 0
    done
    return 1
}

list_stale() {
    local p
    for p in "${STALE_PATTERNS[@]}"; do
        pgrep -af "$p"
    done
}

scan_alive() {
    timeout -s INT 6 ros2 topic echo --once /scan --field header.frame_id > /dev/null 2>&1
}

kill_stale() {
    local p i
    echo "Old simulation processes found:"
    list_stale
    echo "Stopping them politely (SIGINT)..."
    for p in "${STALE_PATTERNS[@]}"; do
        pkill -INT -f "$p"
    done
    for i in 1 2 3 4 5; do
        any_stale || break
        sleep 1
    done
    if any_stale; then
        echo "Some did not stop - forcing (SIGKILL)..."
        for p in "${STALE_PATTERNS[@]}"; do
            pkill -9 -f "$p"
        done
        sleep 1
    fi
    if any_stale; then
        echo "ERROR: these processes could not be stopped:"
        list_stale
        exit 1
    fi
    echo "All old simulation processes stopped."
}

FORCE=0
[ "$1" = "--force" ] && FORCE=1

N=$(server_count)

if [ "$FORCE" -eq 0 ] && [ "$N" -eq 1 ]; then
    echo "One Gazebo server is already running. Checking /scan (up to 6 s)..."
    if scan_alive; then
        echo "Simulation is already running and HEALTHY - not starting another one."
        echo "(To restart it anyway: $0 --force)"
        exit 0
    fi
    echo "Gazebo is running but /scan is SILENT."
    echo " - If you paused Gazebo, press the play button (bottom-left) and run this again."
    echo " - Otherwise restart cleanly with:  $0 --force"
    exit 1
fi

if [ "$N" -gt 1 ]; then
    echo "WARNING: $N Gazebo servers running (duplicate problem)."
fi

if any_stale; then
    kill_stale
fi

echo "Launching Gazebo + TurtleBot3 world. Press Ctrl+C here to stop it."
exec ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
