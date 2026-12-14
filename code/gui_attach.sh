#!/usr/bin/env bash
# S10 viewing (user approval 2026-11-13 (3)): a Gazebo GUI client attached to the running HEADLESS test-world
# server, for the user to watch. No tracked file is touched and the flight itself is unchanged: the server, PX4
# and the stack run exactly as headless (the runner's own GUI path, HEADLESS unset / RECORD_VIDEO, also turns
# RViz and lidar debug on and changes the run's checks, so it is not used).
# The client runs in a second container of the same image (the server's resource paths are container paths),
# on the server's partition (gz default <hostname>:<user>, as vla_flight.sh exports for host tools) and
# GZ_IP=127.0.0.1, pinned to the diagnostics CPUs the runner gives its own GUI (last quarter of the cores).
# TEST WORLD by default: refuses unless the server runs the vla_follow world. No markers are sent.
# S11 (user approval 2026-11-14 (1), B2: ONE Urban GUI demo flight, not counted): GUI_WORLD=urban attaches to the
# urban_circuit_practice_01 server instead; nothing else changes (same client, partition, CPUs, no markers).
#   ./gui_attach.sh <scratch run dir>     (started by vla_flight.sh when GUI=1; stopped by gui_detach)
# S12-4 (user add-on 2026-11-17): the client opens with the sensor views preloaded: the container's default GUI layout
# (/usr/share/gz/gz-sim8/gui/gui.config) plus Image Display on the stereo left image, Image Display on the evaluation
# depth image when it exists (display only; NOTE: nothing else subscribes to it, so the server may render it only for
# this view), and Visualize Lidar (its topic is picked in the panel from the LaserScan topics: the lidar on the lidar
# profile, the ToF scans on the stereo profile). Topics and the world name are read from the running server
# (gz topic -l on its partition). GUI_VIEWS=0 = the plain client as before. The views are logged in gui.log (GUI_VIEWS).
set -uo pipefail
S="$1"
REPO=${VLA_NAV:?source setup/env.sh first}
source "${VLA_ROOT:?source setup/env.sh first}/code/sim_container.sh"
WORLD=vla_follow_lit_01
TARGET=x500_lidar_3d_0
PATTERN=vla_follow
if [[ "${GUI_WORLD:-test}" == urban ]]; then WORLD=urban_circuit_practice_01; PATTERN=urban_circuit_practice_01; fi
log() { echo "$(date +%s.%N | cut -c1-14) $*" >> "$S/gui.log"; }
pid=""
c=""
for _ in $(seq 1 240); do
  # The Gazebo server lives inside the Docker simulation container. A WSL-side
  # pgrep cannot see its PID, so resolve the server in the container instead.
  c=$(sim_container 2>/dev/null || true)
  if [[ -n "$c" ]]; then
    pid=$(docker exec "$c" pgrep -f "gz sim .*-s .*${PATTERN}" 2>/dev/null | head -1 || true)
    [[ -n "$pid" ]] && break
  fi
  sleep 0.5
done
if [[ -z "$pid" || -z "$c" ]]; then log "GUI_ATTACH no ${PATTERN} gz server found in simulation container; not started"; exit 1; fi
ENV_TEXT=$(docker exec "$c" bash -c "tr '\\0' '\\n' < /proc/$pid/environ") || { log "GUI_ATTACH could not read server environment container=$c pid=$pid"; exit 1; }
RES=$(sed -n 's/^GZ_SIM_RESOURCE_PATH=//p' <<<"$ENV_TEXT")
PART=$(sed -n 's/^GZ_PARTITION=//p' <<<"$ENV_TEXT")
n=$(nproc); CPUS="$((3 * n / 4))-$((n - 1))"
log "GUI_ATTACH server_container=$c server_pid=$pid partition='${PART:-default}' cpus=$CPUS"
cd "$REPO" || exit 1
GUICFG_ARG=""
if [[ "${GUI_VIEWS:-1}" == 1 ]]; then
  # the server's topics (its own partition; the container user's default partition when none is set)
  QPART=${PART:-$(hostname):ubuntu}
  TOPICS=""
  for _ in $(seq 1 30); do
    TOPICS=$(docker exec -e GZ_PARTITION="$QPART" -e GZ_IP=127.0.0.1 "$c" timeout 10 gz topic -l 2>/dev/null)
    grep -q '/sensor/' <<<"$TOPICS" && break
    sleep 2
  done
  W2=$(grep -o -m1 '^/world/[^/]*' <<<"$TOPICS" | cut -d/ -f3); [[ -n "$W2" ]] && WORLD=$W2
  CAM=$(grep -m1 '/sensor/stereo_left/image$' <<<"$TOPICS")
  DEP=$(grep -m1 '/sensor/evaluation_depth_left/depth_image$' <<<"$TOPICS")
  LID=$(grep -E '/scan$' <<<"$TOPICS" | grep -v '/tof_' | head -1)
  mkdir -p "$REPO/log/tools/gui_configs"
  CFG=log/tools/gui_configs/$(basename "$S")_views.xml
  {
    if [[ -n "$CAM" ]]; then cat <<XML
<plugin filename="ImageDisplay" name="Camera: stereo left">
  <gz-gui><title>Camera: stereo left</title><property type="string" key="state">docked</property></gz-gui>
  <topic>$CAM</topic><topic_picker>true</topic_picker>
</plugin>
XML
    fi
    if [[ -n "$DEP" ]]; then cat <<XML
<plugin filename="ImageDisplay" name="Depth: evaluation depth (display only)">
  <gz-gui><title>Depth: evaluation depth (display only)</title><property type="string" key="state">docked</property></gz-gui>
  <topic>$DEP</topic><topic_picker>true</topic_picker>
</plugin>
XML
    fi
    cat <<XML
<plugin filename="VisualizeLidar" name="Visualize Lidar">
  <gz-gui><title>Visualize Lidar</title><property type="string" key="state">docked</property></gz-gui>
</plugin>
XML
  } > "$REPO/$CFG"
  GUICFG_ARG="--gui-config /tmp/s12_4_gui.config"
  log "GUI_VIEWS world=$WORLD camera=${CAM:-none} depth=${DEP:-none} lidar_scan=${LID:-none} tof_scans=$(grep -c '/tof_.*/scan$' <<<"$TOPICS") visualize_lidar=on config=$CFG"
fi
# The container's own marker for sim_container.sh: GZ_GUI_LOG_FILE set, SIM_WORLD_SDF_PATH absent.
unset SIM_WORLD_SDF_PATH
GZ_GUI_LOG_FILE="$S/gui.log" \
  ./scripts/container_run.sh bash -c '
    export GZ_IP=127.0.0.1
    [[ -n "'"$PART"'" ]] && export GZ_PARTITION="'"$PART"'"
    export GZ_SIM_RESOURCE_PATH="'"$RES"'"
    python3 scripts/gazebo_gui_control.py follow-camera --world '"$WORLD"' --target '"$TARGET"' \
      --offset "-7 0 3.5" --wait-s 90 > /tmp/gui_follow.log 2>&1 &
    if [[ -n "'"$GUICFG_ARG"'" ]] && cat /usr/share/gz/gz-sim8/gui/gui.config /workspace/'"${CFG:-none}"' > /tmp/s12_4_gui.config; then
      echo "GUI_VIEWS_CONFIG /tmp/s12_4_gui.config $(grep -c "<plugin" /tmp/s12_4_gui.config) plugins"
      exec taskset -c '"$CPUS"' gz sim -g '"$GUICFG_ARG"'
    fi
    echo "GUI_VIEWS_CONFIG none: plain client"
    exec taskset -c '"$CPUS"' gz sim -g' >> "$S/gui.log" 2>&1 &
echo $! > "$S/gui.pid"
log "GUI_ATTACH started launcher_pid=$(cat "$S/gui.pid")"
