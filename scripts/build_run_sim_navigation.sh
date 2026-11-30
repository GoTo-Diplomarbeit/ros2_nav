#!/usr/bin/env bash
# Navigates on a saved map with Nav2 (in Docker).
#
#   bash scripts/build_run_sim_navigation.sh [world]
#   SERVICE=release-nvidia bash scripts/build_run_sim_navigation.sh   # render on the NVIDIA GPU
#
# slam_toolbox loads maps/<world>.posegraph in localization mode: it finds the robot on the map and tracks
# it, but adds nothing to the map. Make the map first with build_run_sim_autonomous_mapping.sh.
# Set goals in rviz with "2D Goal Pose" on known (white) areas - Nav2 doesn't plan through
# unmapped (grey) ones. New obstacles are still avoided, they just aren't saved in the map.
#
# The robot is assumed to start where the map started (where the sim spawns it). If it isn't
# found, click "2D Pose Estimate" in rviz on its real position. Stop with Ctrl+C here.

if (( $# > 1 )) || [[ "${1:-}" == -* ]]; then
    echo "Usage: bash scripts/build_run_sim_navigation.sh [world]"
    exit 1
fi
WORLD="${1:-default}"

source "$(dirname "${BASH_SOURCE[0]}")/sim_common.sh"
run_in_docker "$@"   # on the host: start the container and run this script in it
setup_run

if [[ ! -f "$MAP_DIR/$MAP_NAME.posegraph" ]]; then
    echo "No map for world '$WORLD' yet. Make one first: bash scripts/build_run_sim_autonomous_mapping.sh $WORLD"
    exit 1
fi

ROOMS_FILE="$MAP_DIR/${MAP_NAME}_rooms.yaml"
PLANNER_ID=""

# Stop the planner together with everything else (hook of stop_on_exit in sim_common.sh)
before_stop() { stop_session "$PLANNER_ID"; }

# slam_toolbox localizes on the saved map: this run's overrides on top of slam_params.yaml.
# min_pass_through 1 as when mapping, so /map looks like the saved image.
GOTO_CONFIG="$(ros2 pkg prefix goto)/share/goto/config"
SLAM_OVERRIDES="$LOG_DIR/slam_navigation_overrides.yaml"
SLAM_PARAMS="$LOG_DIR/slam_params_navigation.yaml"
cat > "$SLAM_OVERRIDES" <<EOF
slam_toolbox:
  ros__parameters:
    mode: localization
    map_file_name: $MAP_DIR/$MAP_NAME
    map_start_pose: [0.0, 0.0, 0.0]
    min_pass_through: 1
EOF
python3 -m goto.node_utils.merge_params "$GOTO_CONFIG/slam_params.yaml" "$SLAM_OVERRIDES" "$SLAM_PARAMS" \
    || { echo "Could not merge the slam_toolbox settings for navigation"; exit 1; }

echo "Navigating on maps/$MAP_NAME.posegraph"
start_simulator

echo "[2/3] Starting slam_toolbox (localization) + rviz + Nav2 (log: $LOG_DIR/slam_toolbox.log)"
SLAM_ID=$(start_in_background "$LOG_DIR/slam_toolbox.log" ros2 launch goto navigation.launch.py \
    slam_launch:=localization_launch.py slam_params:="$SLAM_PARAMS" rviz:=true rviz_config:=autonomous_mapping.rviz)
echo "      waiting for the map ..."
wait_for_message /map 60 "$SLAM_ID"
case $? in
    0) ;;
    2) echo "      The launch crashed:"; tail -15 "$LOG_DIR/slam_toolbox.log"; exit 1 ;;
    *) echo "      No map after a minute. See $LOG_DIR/slam_toolbox.log"; exit 1 ;;
esac

# The planner drives to a room sent on /goto_room (by the website, or by hand)
PLANNER_ID=$(start_in_background "$LOG_DIR/planner.log" \
    ros2 run goto planner_node --ros-args -p rooms_file:="$ROOMS_FILE" -p use_sim_time:=true)

echo "[3/3] Running. Ctrl+C stops everything."
echo ">>> Set goals in rviz with \"2D Goal Pose\". If the robot isn't where the map says, click \"2D Pose Estimate\"."
if [[ -f "$ROOMS_FILE" ]]; then
    echo "    rooms: $(python3 -c "from goto.rooms.room_file import load_rooms; print(', '.join(load_rooms('$ROOMS_FILE')))")"
    echo "    ros2 topic pub --once -w 1 /goto_room std_msgs/String \"data: '<room>'\"   (status: ros2 topic echo /navigation_status)"
else
    echo "    no rooms defined yet - define them with: bash scripts/build_run_define_rooms.sh $WORLD"
fi

# Stay alive until Ctrl+C - or until the simulator or slam_toolbox dies by itself
while kill -0 "$SIM_ID" 2>/dev/null && kill -0 "$SLAM_ID" 2>/dev/null; do
    sleep 1
done
echo "The simulator or slam_toolbox stopped by itself - see $LOG_DIR"
