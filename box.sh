#!/usr/bin/env bash
# box.sh - helper commands for the obstacle demo (Gazebo world "default").
#
# Usage:
#   ./box.sh spawn [X Y]   spawn 30 cm red box (default: -0.55 -0.5, on robot path)
#   ./box.sh remove        remove the box
#   ./box.sh reset         put robot back at start (-2.0, -0.5), facing +x
#   ./box.sh status        list models in the world

source /opt/ros/jazzy/setup.bash

WORLD=default
BOX=obstacle_box
ROBOT=burger
BOX_X_DEFAULT=-0.55
BOX_Y_DEFAULT=-0.5
ROBOT_X=-2.0
ROBOT_Y=-0.5

# call SERVICE REQTYPE REQUEST -> returns 0 only if Gazebo replies "data: true"
call() {
    local out
    out=$(gz service -s "/world/$WORLD/$1" --reqtype "$2" \
          --reptype gz.msgs.Boolean --timeout 2000 --req "$3" 2>&1)
    if echo "$out" | grep -q "data: true"; then
        return 0
    fi
    echo "  Gazebo replied: ${out:-<nothing - is Gazebo running?>}"
    return 1
}

box_exists() {
    gz model --list 2>/dev/null | grep -qw "$BOX"
}

is_number() {
    [[ $1 =~ ^-?[0-9]+(\.[0-9]+)?$ ]]
}

do_remove() {
    if ! box_exists; then
        echo "No box in the world - nothing to remove."
        return 0
    fi
    if call remove gz.msgs.Entity "name: \"$BOX\" type: MODEL"; then
        echo "OK: box removed."
    else
        echo "FAILED: could not remove box."
        return 1
    fi
}

do_spawn() {
    local x=${1:-$BOX_X_DEFAULT}
    local y=${2:-$BOX_Y_DEFAULT}
    if ! is_number "$x" || ! is_number "$y"; then
        echo "FAILED: X and Y must be numbers, e.g.  ./box.sh spawn -0.55 -0.5"
        return 1
    fi
    if box_exists; then
        echo "A box already exists - replacing it."
        do_remove || return 1
        sleep 0.5
    fi
    local size="<size>0.3 0.3 0.3</size>"
    local sdf="<sdf version='1.9'><model name='$BOX'><static>true</static>"
    sdf+="<pose>$x $y 0.15 0 0 0</pose><link name='link'>"
    sdf+="<collision name='c'><geometry><box>$size</box></geometry></collision>"
    sdf+="<visual name='v'><geometry><box>$size</box></geometry>"
    sdf+="<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>"
    sdf+="</visual></link></model></sdf>"
    if call create gz.msgs.EntityFactory "sdf: \"$sdf\""; then
        echo "OK: box spawned at x=$x y=$y."
    else
        echo "FAILED: could not spawn box."
        return 1
    fi
}

do_reset() {
    local req="name: \"$ROBOT\", position: {x: $ROBOT_X, y: $ROBOT_Y, z: 0.01}, "
    req+="orientation: {x: 0, y: 0, z: 0, w: 1}"
    if call set_pose gz.msgs.Pose "$req"; then
        echo "OK: robot reset to x=$ROBOT_X y=$ROBOT_Y facing +x."
    else
        echo "FAILED: could not reset robot."
        return 1
    fi
}

do_status() {
    gz model --list 2>/dev/null | grep -- "- "
}

case "$1" in
    spawn)  do_spawn "$2" "$3" ;;
    remove) do_remove ;;
    reset)  do_reset ;;
    status) do_status ;;
    *)
        echo "Usage: $0 {spawn [X Y]|remove|reset|status}"
        exit 1
        ;;
esac
