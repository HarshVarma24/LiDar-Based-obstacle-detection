#!/usr/bin/env bash
# demo.sh - guided, repeatable obstacle-detection demo.
#
# Gazebo must already be running in Terminal 1 (./start_sim.sh).
# Run in Terminal 3:
#   ./demo.sh             full demo with RViz2
#   ./demo.sh --no-rviz   same, without RViz2
#
# Stages: checks -> reset robot + spawn box -> start detector -> robot stops
#         -> (you press Enter) -> remove box -> robot resumes -> safe stop
#         -> /odom confirms the robot is stationary.
# Each stage prints PASS/FAIL. Full output is saved in logs/.
# Ctrl+C at any time stops the detector safely.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"
cd "$SCRIPT_DIR" || exit 1

RVIZ=true
[ "$1" = "--no-rviz" ] && RVIZ=false

mkdir -p logs
LOG="$SCRIPT_DIR/logs/demo_$(date +%Y%m%d_%H%M%S).log"
: > "$LOG"
LAUNCH_PID=""
FAILS=0

say()   { echo ">>> $*"; }
stage() { echo; echo ">>> ===== $* ====="; }
pass()  { echo ">>> [PASS] $*"; }
fail()  { echo ">>> [FAIL] $*"; FAILS=$((FAILS + 1)); }

log_lines() { wc -l < "$LOG"; }

# wait_for PATTERN TIMEOUT_S FROM_LINE
# Prints the first log line after FROM_LINE that contains PATTERN.
wait_for() {
    local pattern=$1 timeout=$2 from=$3 i line
    for ((i = 0; i < timeout * 5; i++)); do
        line=$(tail -n +"$((from + 1))" "$LOG" | grep -m1 -- "$pattern")
        if [ -n "$line" ]; then
            echo "$line"
            return 0
        fi
        kill -0 "$LAUNCH_PID" 2>/dev/null || return 1
        sleep 0.2
    done
    return 1
}

# Last-resort stop: publish zero velocity straight to /cmd_vel
emergency_stop() {
    say "Sending zero velocity directly to /cmd_vel..."
    timeout 10 ros2 topic pub --times 3 -r 10 --max-wait-time-secs 3 \
        /cmd_vel geometry_msgs/msg/TwistStamped "{}" > /dev/null 2>&1
}

# Stop the launch exactly like Ctrl+C; escalate if it hangs
stop_launch() {
    local i
    [ -n "$LAUNCH_PID" ] || return 0
    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
        say "Stopping detector and RViz2 (same as Ctrl+C)..."
        kill -INT "$LAUNCH_PID"
        for ((i = 0; i < 75; i++)); do          # wait up to 15 s
            kill -0 "$LAUNCH_PID" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$LAUNCH_PID" 2>/dev/null; then
            say "Launch did not stop in time - forcing it."
            kill -TERM "$LAUNCH_PID"
            sleep 2
            pkill -f "python3 .*obstacle_detector\.py"
            emergency_stop
        fi
    fi
    wait "$LAUNCH_PID" 2>/dev/null
    LAUNCH_PID=""
}

cleanup() {
    trap - INT TERM EXIT
    stop_launch
}
trap 'echo; say "Interrupted by user."; cleanup; exit 130' INT TERM
trap cleanup EXIT

# ---------------------------------------------------------------------------
stage "0. Pre-flight checks"
N=$(pgrep -fc "^gz sim .*-s")
if [ "$N" -ne 1 ]; then
    fail "expected 1 Gazebo server, found $N - run ./start_sim.sh in Terminal 1"
    exit 1
fi
pass "one Gazebo server running"
if ! timeout -s INT 6 ros2 topic echo --once /scan --field header.frame_id > /dev/null 2>&1; then
    fail "/scan is silent - is Gazebo paused?"
    exit 1
fi
pass "/scan is publishing"
if pgrep -f "python3 .*obstacle_detector\.py" > /dev/null; then
    fail "a detector is already running - stop it first (Ctrl+C in its terminal):"
    pgrep -af "python3 .*obstacle_detector\.py"
    exit 1
fi
pass "no other detector running"
if [ "$RVIZ" = true ] && pgrep -x rviz2 > /dev/null; then
    say "Note: RViz2 is already open elsewhere - you will get a second window."
fi

# ---------------------------------------------------------------------------
stage "1. Set the scene"
./box.sh remove > /dev/null
if ./box.sh reset; then pass "robot at start pose"; else fail "reset failed"; exit 1; fi
if ./box.sh spawn; then pass "box placed on the robot's path"; else fail "spawn failed"; exit 1; fi
sleep 1

# ---------------------------------------------------------------------------
stage "2. Start detector + RViz2"
say "Log file: $LOG"
PYTHONUNBUFFERED=1 setsid env --default-signal=INT \
    ros2 launch "$SCRIPT_DIR/bringup.launch.py" rviz:="$RVIZ" \
    < /dev/null > "$LOG" 2>&1 &
LAUNCH_PID=$!
tail -n +1 -f --pid="$LAUNCH_PID" "$LOG" &
if wait_for "Detector started" 20 0 > /dev/null; then
    pass "detector running"
else
    fail "detector did not start - see $LOG"
    exit 1
fi

# ---------------------------------------------------------------------------
stage "3. Robot approaches the box"
if LINE=$(wait_for "OBSTACLE DETECTED" 40 0); then
    pass "robot stopped: obstacle $(echo "$LINE" | grep -o 'at [0-9.]* m')"
else
    fail "no OBSTACLE DETECTED within 40 s"
    exit 1
fi

# ---------------------------------------------------------------------------
stage "4. SCREENSHOT TIME"
say "Robot is stopped in front of the red box."
say "Capture now: Gazebo window, RViz2 window, this terminal."
read -r -p ">>> Press Enter to REMOVE the box... "

# ---------------------------------------------------------------------------
stage "5. Remove the box"
FROM=$(log_lines)
if ./box.sh remove; then pass "box removed"; else fail "remove failed"; fi
if LINE=$(wait_for "PATH CLEAR" 15 "$FROM"); then
    pass "robot resumed: path clear $(echo "$LINE" | grep -o 'at [0-9.]* m')"
else
    fail "robot did not resume within 15 s"
fi
say "Letting the robot drive for 5 s..."
sleep 5

# ---------------------------------------------------------------------------
stage "6. Safe shutdown"
FROM=$(log_lines)
stop_launch
if tail -n +"$((FROM + 1))" "$LOG" | grep -q "stop command sent"; then
    pass "detector sent zero velocity on exit"
else
    fail "no 'stop command sent' in log"
    emergency_stop
fi
sleep 1
VX=$(timeout -s INT 6 ros2 topic echo --once /odom --field twist.twist.linear.x 2>/dev/null | head -n 1)
if [ -n "$VX" ] && awk -v v="$VX" 'BEGIN { exit !(v < 0.01 && v > -0.01) }'; then
    pass "robot is stationary (/odom linear.x = $VX)"
else
    fail "robot may still be moving (/odom linear.x = ${VX:-no data})"
    emergency_stop
fi

# ---------------------------------------------------------------------------
stage "RESULT"
if [ "$FAILS" -eq 0 ]; then
    say "DEMO PASSED - all stages OK."
else
    say "DEMO FINISHED WITH $FAILS FAILURE(S) - check the log."
fi
say "Full log: $LOG"
exit $((FAILS > 0))
