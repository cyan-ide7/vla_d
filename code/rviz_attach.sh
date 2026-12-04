#!/usr/bin/env bash
# S12-5 STEP 6 (V6, the user wants RViz): the repo's own RViz (rviz2 is in drone-gazebo-dev; config
# drone_city_nav/rviz/city_nav_debug_top_down.rviz, docs/rviz.md) attached READ-ONLY to a running headless test-world
# flight, in a second container of the same image, as gui_attach.sh attaches the Gazebo GUI client: X display, ROS env,
# use_sim_time, DDS over UDPv4 (the host tools' transport), pinned to the last quarter of the cores. Nothing tracked is
# touched; the flight is unchanged. Read-only: the config copy keeps only the view tools (Interact, MoveCamera, Select);
# the repo config has no goal / pose / point tools, and the copy is checked for them before starting. The headless run
# does not publish the gazebo_map -> map transform (launched only with enable_rviz), so the copy's fixed frame is
# RVIZ_FRAME (default map) instead of gazebo_map; nothing is published to supply it.
#   ./rviz_attach.sh <scratch run dir>   (started by vla_flight.sh when RVIZ=1; stopped with the flight's cleanup)
set -uo pipefail
S="$1"
REPO=${VLA_NAV:?source setup/env.sh first}
SRC=drone_city_nav/rviz/city_nav_debug_top_down.rviz
FRAME=${RVIZ_FRAME:-map}
log() { echo "$(date +%s.%N | cut -c1-14) $*" >> "$S/rviz.log"; }
cd "$REPO" || exit 1
mkdir -p log/tools/gui_configs
CFG=log/tools/gui_configs/$(basename "$S")_rviz.rviz
sed -e "s/Fixed Frame: gazebo_map/Fixed Frame: $FRAME/" -e "s/Target Frame: gazebo_map/Target Frame: $FRAME/" "$SRC" > "$CFG"
if grep -Eq 'rviz_default_plugins/(SetGoal|SetInitialPose|PublishPoint)' "$CFG"; then
  log "RVIZ_ATTACH refused: the config carries a publishing tool"; exit 1
fi
n=$(nproc); CPUS="$((3 * n / 4))-$((n - 1))"
log "RVIZ_ATTACH config=$CFG frame=$FRAME cpus=$CPUS"
# The container's marker for sim_container.sh (not the simulation's): GZ_GUI_LOG_FILE set, SIM_WORLD_SDF_PATH absent.
unset SIM_WORLD_SDF_PATH
GZ_GUI_LOG_FILE="$S/rviz.log" \
  ./scripts/container_run.sh bash -c '
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    exec taskset -c '"$CPUS"' rviz2 -d /workspace/'"$CFG"' --ros-args -p use_sim_time:=true' >> "$S/rviz.log" 2>&1 &
echo $! > "$S/rviz.pid"
log "RVIZ_ATTACH started launcher_pid=$(cat "$S/rviz.pid")"
# CPU of the RViz process (host-visible; matched by its exact process name, never by a pattern of this script):
# cumulative CPU seconds and RSS every 5 s, for the report (cores = delta CPU s / delta wall s).
(for _ in $(seq 1 480); do
   p=$(pgrep -x rviz2 | head -1)
   [[ -n "$p" ]] && echo "$(date +%s) $(ps -o times=,rss= -p "$p" | tr -s ' ')" >> "$S/rviz_cpu.txt"
   sleep 5
   [[ -f "$S/phase" ]] && grep -q done "$S/phase" && break
 done) > /dev/null 2>&1 &
