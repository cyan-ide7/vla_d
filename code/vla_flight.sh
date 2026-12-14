#!/usr/bin/env bash
# Test-world flight launcher (standing permission, user 2026-11-11). Test world only, headless,
# configured cap 3 m/s, objectives only through the relay. Derived from s3b_flight.sh.
#   ./vla_flight.sh <label>
# Environment:
#   NAV=lidar|stereo_tof     navigation sensor profile (default lidar)
#   GAZE=0|1                 lidar only: fly with a generated copy of urban_mvp.yaml that adds
#                            gaze_follows_motion: true (selected with CITY_NAV_PARAMS_FILE; no
#                            tracked file is edited)
#   SCRIPT=gaze|s3b|live     relay script, or live follow (S3)
# live: the tracker's arming guard is armed 10 s after the mission-complete acknowledgement by
#   s3_director.py, which also times the standoff hold (30 s), the 5 s detection dropout and the end.
# Startup order: sim up -> detector loaded + warmed on 20 real frames -> truth monitor reading truth
# within 10 s -> relay + tracker logging (tracker alive within 10 s) -> recorders -> takeoff (automatic).
# Watchdogs: abort_watchdog_v9.py (stalls, A6 gap, estimator, memory, foreign objective) and
# s3_monitor.py (truth: distance, speed, tracker/relay alive; S3 rules in live mode).
# Any ABORT stops the flight at once. Everything started here is stopped on exit (trap).
set -u
LABEL=$1
NAV=${NAV:-lidar}; GAZE=${GAZE:-0}; SCRIPT=${SCRIPT:-gaze}
# WORLD_SDF / TRUTH: world variant files under test_worlds/vla_follow (S4a: the walking person);
# WRONG_TARGET_M: wrong-target abort distance (8 for S3, 10 for S4a); DIRECTOR_ARGS: e.g. "s4a 190".
WORLD_SDF=${WORLD_SDF:-vla_follow_lit_01.sdf}; TRUTH=${TRUTH:-targets_truth.json}
# S5 (2026-11-12): SCENARIO (mission file under test_worlds/vla_follow), TRACK_CLASSES (first = the
# commanded class), RELAY_MODE (live | shadow), MONITOR_TARGET (truth actor for the wrong-target rule).
SCENARIO=${SCENARIO:-vla_follow_lit_01_s5shadow_scenario.json}; TRACK_CLASSES=${TRACK_CLASSES:-pedestrian,car}
RELAY_MODE=${RELAY_MODE:-live}; export MONITOR_TARGET=${MONITOR_TARGET:-target_person_s3}
export WRONG_TARGET_M=${WRONG_TARGET_M:-8.0}; DIRECTOR_ARGS=${DIRECTOR_ARGS:-}
# the relay names its log after its mode (relay_live.jsonl / relay_shadow.jsonl)
RLOG_NAME=relay_${RELAY_MODE}.jsonl; [ "${SCRIPT:-gaze}" != live ] && RLOG_NAME=relay_live.jsonl
REPO=${VLA_NAV:?source setup/env.sh first}
SCR=${VLA_ROOT:?source setup/env.sh first}
S=$VLA_LOGS/runs/$LABEL
D=$REPO/test_worlds/vla_follow/recordings/$LABEL
RLOG=$D/relay/$RLOG_NAME
T=test_worlds/vla_follow
FLIGHT_S=${FLIGHT_S:-480}
# Python venvs (RUN.md step 3); override with VLA_VENV_DETECTOR / VLA_VENV_BRAIN (setup/env.sh).
VLA_VENV_DETECTOR="${VLA_VENV_DETECTOR:-$HOME/venvs/vla-detector-cu126}"
VLA_VENV_BRAIN="${VLA_VENV_BRAIN:-$HOME/venvs/vla-vlm-cu126}"
VLA_CONTAINER_DETECTOR=/opt/vla-detector-cu126
VLA_CONTAINER_BRAIN=/opt/vla-vlm-cu126
for v in "$VLA_VENV_DETECTOR" "$VLA_VENV_BRAIN"; do
  [ -x "$v/bin/python" ] || { echo "VENV_MISSING: no python at $v/bin/python (set VLA_VENV_DETECTOR / VLA_VENV_BRAIN; RUN.md step 3)"; exit 7; }
done
case "$VLA_WEIGHTS" in
  "$VLA_ROOT"/*) VLA_WEIGHTS_CONTAINER="/vla/${VLA_WEIGHTS#"$VLA_ROOT"/}" ;;
  "$VLA_DATA"/*) VLA_WEIGHTS_CONTAINER="/vla_data/${VLA_WEIGHTS#"$VLA_DATA"/}" ;;
  *) echo "WEIGHTS_PATH_UNMOUNTED: set VLA_WEIGHTS under VLA_ROOT or VLA_DATA (current: $VLA_WEIGHTS)"; exit 7 ;;
esac
[ -f "$VLA_WEIGHTS" ] || { echo "WEIGHTS_MISSING: $VLA_WEIGHTS"; exit 7; }
[ -e "$S" ] || [ -e "$D" ] && { echo "label $LABEL already used"; exit 3; }
# Host gate report (owner's step 0, 2026-11-12): power supplies are logged, not checked (laptop or desktop);
# governor and core frequencies under a short load are reported. No system setting is changed.
HG_TMP=$(mktemp -p "$VLA_LOGS/runs" host_gate_pre.XXXXXX.txt); python3 -I "$SCR/code/host_gate.py" pre "$HG_TMP"; hg=$?
[ $hg = 0 ] || { echo "HOST_GATE_PRE_FAIL: not flying (report: $HG_TMP)"; exit 4; }
mkdir -p "$S" "$D/live" "$D/rgb"
mv "$HG_TMP" "$S/host_gate.txt"
# Memory launch gate (supervisor decision 2026-11-13 (1)): record available memory and the top 5 non-sim
# processes; refuse to start below MEM_LAUNCH_MIN_MIB. 8000 = abort line 2048 + the largest launch-to-minimum
# drop of available memory in the 36 earlier flights (5407 MiB, s6_load_2, Florence per frame) + ~10 % margin.
MEM_LAUNCH_MIN_MIB=${MEM_LAUNCH_MIN_MIB:-8000}
mem_avail=$(free -m | awk '/^Mem:/{print $7}'); swap_used=$(free -m | awk '/^Swap:/{print $3}')
{ echo "launch $(date -Is) mem_avail_mib=$mem_avail swap_used_mib=$swap_used threshold_mib=$MEM_LAUNCH_MIN_MIB"
  ps -eo rss=,pid=,comm= --sort=-rss | grep -v -E " (gz|ruby|px4|docker|containerd|ros2|python3|colcon|cc1plus)$" | head -5 \
    | awk '{printf "top_non_sim rss_mib=%.0f pid=%s comm=%s\n", $1/1024, $2, $3}'; } > "$S/mem_launch.txt"
cat "$S/mem_launch.txt"
if [ "$mem_avail" -lt "$MEM_LAUNCH_MIN_MIB" ]; then
  echo "MEM_LAUNCH_GATE_FAIL: available $mem_avail MiB < $MEM_LAUNCH_MIN_MIB MiB: not flying"; exit 6
fi
# The director arms the tracker only after the in-flight host gate (takeoff -> mission complete) opens it.
touch "$D/live/arm_gate_required"
echo 1 > "$D/live/stride"
export PATH=/usr/bin:$PATH; hash -r
export GZ_PARTITION="$(hostname):ubuntu" GZ_IP=127.0.0.1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 YOLO_AUTOINSTALL=False
step() { echo "$(date +%s.%N | cut -c1-14) $*" | tee -a "$S/steps.log"; }
PIDS=()
# S10: the simulation's container, never the GUI client's (sim_container.sh).
source "$SCR/code/sim_container.sh"
cleanup() {
  trap - EXIT INT TERM
  touch "$D/live/stop"
  local c
  c=$(sim_container)
  if [ -n "$c" ]; then
    docker exec "$c" pkill -INT -f "ros2 bag record" 2>/dev/null
    docker exec "$c" pkill -INT -f "vla_relay.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "vla_detect_live.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "vlm_brain.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "vla_follow_live.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "vla_host_capture.py record" 2>/dev/null
    docker exec "$c" pkill -INT -f "vla_viewer.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "s3_monitor.py" 2>/dev/null
    docker exec "$c" pkill -INT -f "rtf_logger.py" 2>/dev/null
  fi
  sleep 3
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  pkill -f "abort_watchdog_v9.py $S" 2>/dev/null; pkill -f "abort_watchdog_v9.py" 2>/dev/null
  pkill -f "s3_monitor.py" 2>/dev/null; pkill -f "s3_director.py" 2>/dev/null
  pkill -f "rtf_logger.py $S" 2>/dev/null; pkill -f "host_mem_sampler.sh $S" 2>/dev/null
  pkill -f "vla_detect_live.py $D" 2>/dev/null; pkill -f "vla_follow_live.py $D" 2>/dev/null
  pkill -f "vla_host_capture.py record $D" 2>/dev/null
  touch "$D/live/brain/stop" 2>/dev/null; pkill -f "vlm_brain.py $D" 2>/dev/null
  [ -f "$S/dmon.pid" ] && kill "$(cat "$S/dmon.pid")" 2>/dev/null
  # S10 viewing (GUI=1): the viewer and the attached Gazebo GUI client
  pkill -f "vla_viewer.py $D" 2>/dev/null; pkill -f "gz sim -g" 2>/dev/null
  # S12-4 VIEW-1
  touch "$S/view1/view1_stop" 2>/dev/null; [ -f "$S/view1/window.pid" ] && kill "$(cat "$S/view1/window.pid")" 2>/dev/null
  [ -n "$c" ] && docker exec "$c" pkill -INT -f "tools/view1_sender.py" 2>/dev/null
  [ -f "$S/gui.pid" ] && kill "$(cat "$S/gui.pid")" 2>/dev/null
  # S12-5 V6: the RViz client container (its marker GZ_GUI_LOG_FILE=$S/rviz.log)
  [ -f "$S/rviz.pid" ] && kill "$(cat "$S/rviz.pid")" 2>/dev/null
  for n in $(docker ps -q --filter ancestor=drone-gazebo-dev:latest); do
    docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$n" 2>/dev/null | grep -qx "GZ_GUI_LOG_FILE=$S/rviz.log" && docker stop -t 5 "$n" > /dev/null 2>&1
  done
  (cd "$REPO" && ./scripts/stop_sim.sh > "$S/stop_sim.log" 2>&1)
  echo done > "$S/phase"
  step "CLEANUP_DONE"
}
trap cleanup EXIT INT TERM
abort_flight() { step "ABORT_BEFORE_TAKEOFF $*"; exit 2; }
takeoff_seen() { grep -q 'Takeoff detected' "$R/px4_drone_nav.log" 2>/dev/null; }
any_abort() { grep -h -m1 "^ABORT" "$S/monitor.log" "$S/watchdog.log" 2>/dev/null | head -1; }

echo startup > "$S/phase"
nohup "$SCR/code/host_mem_sampler.sh" "$S/host_mem.csv" "$S/phase" > /dev/null 2>&1 & PIDS+=($!)
nohup nvidia-smi dmon -s puc -d 1 -o DT > "$S/gpu_dmon.log" 2>&1 & echo $! > "$S/dmon.pid"
(timeout 2400 vmstat -n 5 > "$S/cpu_vmstat.log" 2>&1 &)  # S12-4 add-on: CPU per run (load_summary.py)
cd "$REPO"
PARAMS_ENV=()
if [ "$GAZE" = 1 ]; then
  [ "$NAV" = lidar ] || { echo "GAZE=1 is for the lidar profile"; exit 3; }
  mkdir -p "$T/params"
  python3 - "$REPO/drone_city_nav/config/urban_mvp.yaml" "$T/params/urban_mvp_gaze.yaml" <<'PY' || exit 3
import sys
src, dst = sys.argv[1:3]
lines = open(src).read().split("\n")
i = lines.index("production_mppi_node:")
assert lines[i + 1] == "  ros__parameters:", lines[i + 1]
assert not any(l.strip().startswith("gaze_follows_motion") for l in lines)
lines.insert(i + 2, "    gaze_follows_motion: true  # test-only override (vla_flight.sh GAZE=1); generated copy")
# Vertical safety, test world only (user approval 2026-11-13 (2)): the floor on, L2 braking 1.2 m/s^2,
# unknown ground 2.5 m; the other L2/L3 parameters at their design (= repo default) values. Each key is
# replaced in place in its node's section; a missing key stops the launch.
overrides = {
    # S10: L2 and the levelling set explicitly (same values as the repo today), so the test-world
    # configuration does not change if the repo defaults turn them off for Urban.
    # S11: L1 (ground-aware centering) set explicitly too, now that it has a switch.
    "production_mppi_node": {"vertical_floor_enabled": "true",
                             "persistent_planner_ground_aware_centering_enabled": "true",
                             "vertical_descent_limit_enabled": "true",
                             "persistent_planner_level_route_height_band_m": "0.5",
                             "vertical_descent_limit_deceleration_mps2": "1.2",
                             "vertical_floor_unknown_ground_z_m": "2.5",
                             # S12-9 E1 (K33): the departure / backtrack rule on in the test world.
                             "persistent_planner_departure_preferred_anchor_behind_limit_m": "1.0",
                             "persistent_planner_route_backtrack_limit_m": "1.0",
                             # S12-12 (K28 a / b): the levelling's observed check relative to the replaced path,
                             # and the descent-first levelling of a follow-up starting above the band.
                             "persistent_planner_level_route_observed_relative": "true",
                             "persistent_planner_level_route_descent_enabled": "true",
                             # S12-13 T1 (K26): the route's end kept as the stop height through the hold.
                             "vertical_descent_stop_height_route_end_enabled": "true",
                             # S12-16 W8 (K31 amendment, p1v): a continuous objective's target state on in the test
                             # world; the other values as frozen in reports/s12_16.md (W7), set explicitly.
                             "continuous_target_state_enabled": "true",
                             "target_state_max_age_s": "0.5",
                             "target_clearance_m": "4.0",
                             "target_clearance_horizon_s": "4.0",
                             "target_follow_gain_per_s": "0.5",
                             "target_follow_margin_m": "1.0"},
    "mppi_offboard_node": {"require_mission_start_signal": "true",
                           "vertical_floor_enabled": "true",
                           # S12-9 E3 (K34): holds at speed braked in the test world.
                           "vertical_safety_hold_brake_enabled": "true",
                           "vertical_descent_arrest_enabled": "true",
                           # S12-14 M2 (E6, K26): a sink below the stop height goes out as none.
                           "vertical_descent_sink_below_stop_enabled": "true",
                           "vertical_descent_limit_deceleration_mps2": "1.2",
                           "vertical_floor_unknown_ground_z_m": "2.5"},
}
sections = [k for k, l in enumerate(lines) if l and not l.startswith(" ") and l.endswith(":")]
for node, keys in overrides.items():
    start = lines.index(node + ":")
    end = min([k for k in sections if k > start] + [len(lines)])
    for key, value in keys.items():
        hits = [k for k in range(start, end) if lines[k].strip().startswith(key + ":")]
        assert len(hits) == 1, (node, key, hits)
        lines[hits[0]] = "    %s: %s  # test-world override (vla_flight.sh, S9)" % (key, value)
# S12-7 (user decision 2026-11-18, X2b): keys the repo's urban_mvp.yaml does not carry (code defaults) are INSERTED in
# their node's section: the horizontal limit's floor band (HLIMIT_BAND, default 0.0 = during an arrest only).
import os
inserts = {"mppi_offboard_node": {"vertical_safety_horizontal_floor_band_m": os.environ.get("HLIMIT_BAND", "0.0")}}
# S12-7 X3 (P1): P1_REPLAN_M sets dynamic_objective_replan_distance_m in this copy only (brief: 1.5 for P1 flights);
# unset = the repo value, unchanged.
if os.environ.get("P1_REPLAN_M"):
    node = "production_mppi_node"; start = lines.index(node + ":")
    end = min([k for k in sections if k > start] + [len(lines)])
    hits = [k for k in range(start, end) if lines[k].strip().startswith("dynamic_objective_replan_distance_m:")]
    assert len(hits) == 1, hits
    lines[hits[0]] = "    dynamic_objective_replan_distance_m: %s  # test-world override (vla_flight.sh P1_REPLAN_M, S12-7)" % os.environ["P1_REPLAN_M"]
for node, keys in inserts.items():
    start = lines.index(node + ":")
    assert lines[start + 1] == "  ros__parameters:", lines[start + 1]
    end = min([k for k in sections if k > start] + [len(lines)])
    for key, value in keys.items():
        assert not any(lines[k].strip().startswith(key + ":") for k in range(start, end)), (node, key)
        lines.insert(start + 2, "    %s: %s  # test-world insert (vla_flight.sh, S12-7)" % (key, value))
open(dst, "w").write("\n".join(lines))
PY
  diff "$REPO/drone_city_nav/config/urban_mvp.yaml" "$T/params/urban_mvp_gaze.yaml" > "$S/params_gaze.diff"
  PARAMS_ENV=(CITY_NAV_PARAMS_FILE=/workspace/$T/params/urban_mvp_gaze.yaml)
else
  mkdir -p "$T/params"
  python3 - "$REPO/drone_city_nav/config/urban_mvp.yaml" "$T/params/urban_mvp_vla.yaml" <<'PY' || exit 3
import sys
src, dst = sys.argv[1:3]
lines = open(src, encoding="utf-8").read().splitlines()
node = "mppi_offboard_node"
start = lines.index(node + ":")
sections = [i for i, line in enumerate(lines) if line and not line.startswith(" ") and line.endswith(":")]
end = min([i for i in sections if i > start] + [len(lines)])
hits = [i for i in range(start, end) if lines[i].strip().startswith("require_mission_start_signal:")]
assert len(hits) == 1, (node, hits)
lines[hits[0]] = "    require_mission_start_signal: true  # VLA launcher takeoff interlock"
open(dst, "w", encoding="utf-8").write("\n".join(lines) + "\n")
PY
  PARAMS_ENV=(CITY_NAV_PARAMS_FILE=/workspace/$T/params/urban_mvp_vla.yaml)
fi
lastrun() { ls -1 log/runs | grep -E '^[0-9]{8}T[0-9]{6}Z' | sort | tail -1; }  # S12: r<n> dirs sort last
before=$(lastrun)
step "SIM_LAUNCH nav=$NAV gaze=$GAZE script=$SCRIPT world=$WORLD_SDF truth=$TRUTH scenario=$SCENARIO classes=$TRACK_CLASSES relay_mode=$RELAY_MODE monitor_target=$MONITOR_TARGET wrong_target_m=$WRONG_TARGET_M director=$DIRECTOR_ARGS"
env HEADLESS=1 SMOKE_DURATION_S=1500 POINT_TO_POINT_SHUTDOWN_ON_MISSION_RESULT=false \
  SIM_WORLD_SDF_PATH=$T/$WORLD_SDF SIM_WORLD_NAME=vla_follow_lit_01 SIM_WORLD_RESOURCE_PATH=$T/models \
  POINT_TO_POINT_SCENARIO_PATH=$T/$SCENARIO CAMERA_PROFILE=stereo_tof \
  NAVIGATION_SENSOR_PROFILE=$NAV LOCALIZATION_PROFILE=gnss ENABLE_STATIC_MAP=false CRUISE_SPEED_MPS=3 \
  ABSOLUTE_SPEED_LIMIT_MPS=3 "${PARAMS_ENV[@]}" ./scripts/run_sim_wrapped.sh ./scripts/run_drone_nav_sim.sh > "$S/sim.log" 2>&1 &
for i in $(seq 1 120); do Rn=$(lastrun); [ "$Rn" != "$before" ] && break; sleep 1; done
[ "$(lastrun)" != "$before" ] || abort_flight "no run directory in 120 s: $(tail -2 "$S/sim.log" | tr '\n' ' ')"
R=$REPO/log/runs/$(lastrun); echo "$R" > "$S/run_dir"; step "RUN_DIR $R"
(for i in $(seq 1 120); do [ -f "$R/resources.csv" ] && break; sleep 1; done
 python3 -u "$SCR/code/abort_watchdog_v9.py" "$R" "$S/gz_stats.csv" "$S/host_mem.csv" "$S/phase" "$RLOG" >> "$S/watchdog.log" 2>&1) & PIDS+=($!)
step "WATCHDOG_V9_STARTED"
# S10 viewing (user approval 2026-11-13 (3), test world only): GUI=1 attaches a Gazebo GUI client to this
# headless server (gui_attach.sh); the flight itself is launched exactly as headless.
if [ "${GUI:-0}" = 1 ]; then
  (bash "$SCR/code/gui_attach.sh" "$S") & step "GUI_ATTACH_REQUESTED"
fi

# Perception, tracker and Gazebo readers run beside Gazebo in the simulation container.
# Docker Desktop host networking does not carry Gazebo Transport payloads or ROS DDS discovery
# back into this WSL process; all their files are shared through the existing /workspace mount.
c=$(sim_container) || abort_flight "no simulation container found"
step "SIM_CONTAINER $c"
D_CONTAINER="/workspace/$T/recordings/$LABEL"
S_CONTAINER="/vla_logs/runs/$LABEL"
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 YOLO_AUTOINSTALL=False VLA_WEIGHTS='$VLA_WEIGHTS_CONTAINER' HF_HOME=/vla_data/huggingface; exec timeout -s INT 3000 nice -n 15 python3 -I /vla/code/rtf_logger.py '$S_CONTAINER/gz_stats.csv' 3000 '$D_CONTAINER/live/stop' > '$S_CONTAINER/rtf_logger.out' 2>&1"
step "RTF_LOGGER_STARTED container=$c"

# S12-4 U5: TRACKER=t0 (default) | t2r; t2r needs the detector's HSV descriptors (HSV=1)
export TRACKER=${TRACKER:-t0}
if [ "$TRACKER" = t2r ]; then export HSV=1; else export HSV=0; fi
step "TRACKER_MODE $TRACKER hsv=$HSV"
# S12-7 X1: SEED_AMBIG=1 (default ON; brain on) = the seed's candidate rule + operator selection (<live>/select);
# ROW5=1 = failure-ladder row 5 in the tracker (default 0 = off). Both read by vla_follow_live.py and vlm_brain.py.
export SEED_AMBIG=${SEED_AMBIG:-1} ROW5=${ROW5:-0}
# S12-17 W13: IDLAD=1 = the identity ladder's tracker fields (la, idv); the relay needs --idlad on (RELAY_EXTRA). Default 0.
export IDLAD=${IDLAD:-0}
# S12-17 W14: STOPGUARD=1 = the tracker's stop guard (stop_guard.py). Default 0.
export STOPGUARD=${STOPGUARD:-0}
# S12-8 Y5a (D3): SEED_RULE=nearest = the standing operator rule applied by the tracker at the declaration; empty = file.
export SEED_RULE=${SEED_RULE:-}
step "IDENTITY_MODE seed_ambig=$SEED_AMBIG row5=$ROW5 seed_rule=${SEED_RULE:-file} idlad=$IDLAD"
# 1. detector: load + warm up on real frames
cd "$SCR/code"
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 YOLO_AUTOINSTALL=False VLA_WEIGHTS='$VLA_WEIGHTS_CONTAINER' HF_HOME=/vla_data/huggingface OMP_NUM_THREADS=2; cd /vla/code; exec timeout -s INT 2400 nice -n 10 '$VLA_CONTAINER_DETECTOR/bin/python' -I vla_detect_live.py '$D_CONTAINER/live' 2400 > '$D_CONTAINER/detect_live.out' 2>&1"
step "DETECTOR_STARTED container=$c"
if [ -n "${BRAIN_CMD:-}" ]; then  # S12: loads in parallel with the detector (takeoff race)
  mkdir -p "$D/live/brain"
  docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 VLM_PERFRAME='${VLM_PERFRAME:-0}' OMP_NUM_THREADS=2 HF_HOME=/vla_data/huggingface; cd /vla/code; exec timeout -s INT 2400 nice -n 10 '$VLA_CONTAINER_BRAIN/bin/python' -I vlm_brain.py '$D_CONTAINER/live/brain' '$BRAIN_CMD' 2400 > '$D_CONTAINER/brain.out' 2>&1"
  step "BRAIN_STARTED container=$c cmd=\"$BRAIN_CMD\" perframe=${VLM_PERFRAME:-0}"
fi
for i in $(seq 1 300); do [ -f "$D/live/detect_ready" ] && break; takeoff_seen && abort_flight "takeoff before detector ready"; docker exec "$c" pgrep -f 'vla_detect_live.py' >/dev/null || abort_flight "detector died: $(tail -1 "$D/detect_live.out")"; sleep 1; done
[ -f "$D/live/detect_ready" ] || abort_flight "detector not ready in 300 s"
step "DETECTOR_READY $(cat "$D/live/detect_ready")"
if [ "${GUI:-0}" = 1 ]; then
  # display only: reads the camera topic (4 Hz) and the flight's logs; logs its own CPU
  docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1; exec timeout -s INT 2400 nice -n 15 '$VLA_CONTAINER_DETECTOR/bin/python' -I /vla/code/vla_viewer.py '$D_CONTAINER/live' '/workspace/$T/recordings/$LABEL/relay/$RLOG_NAME' '$S_CONTAINER' > '$S_CONTAINER/viewer.out' 2>&1"
  step "VIEWER_STARTED container=$c"
fi

# 1a. (S6) VLM brain, only when BRAIN_CMD is set (e.g. BRAIN_CMD="follow the red car"); VLM_PERFRAME=1 = the
# hover load test (Florence grounding on every new frame, nothing sent). Async: no flight waits on it later.
if [ -n "${BRAIN_CMD:-}" ]; then
  for i in $(seq 1 180); do grep -q '"k": "ready"' "$D/live/brain/brain.jsonl" 2>/dev/null && break; takeoff_seen && abort_flight "takeoff before the brain was ready"; docker exec "$c" pgrep -f 'vlm_brain.py' >/dev/null || abort_flight "brain died: $(tail -2 "$D/brain.out" | tr '\n' ' ')"; sleep 1; done
  grep -q '"k": "ready"' "$D/live/brain/brain.jsonl" 2>/dev/null || abort_flight "brain not ready in 180 s"
  step "BRAIN_READY $(grep '"k": "ready"' "$D/live/brain/brain.jsonl" | head -1)"
fi

# 1b. truth monitor (abort / scoring only): must read truth within 10 s
MON_MODE=s3b; [ "$SCRIPT" = live ] && MON_MODE=s3
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1; cd /workspace/$T; exec timeout -s INT 3000 python3 -u /vla/code/s3_monitor.py '$WORLD_SDF' '$TRUTH' '/workspace/$T/recordings/$LABEL/relay/$RLOG_NAME' '$D_CONTAINER/live/follow_live.jsonl' '$D_CONTAINER/live/arm' '$D_CONTAINER/live/stop' self '$MON_MODE' > '$S_CONTAINER/monitor.log' 2>&1"
step "MONITOR_STARTED mode=$MON_MODE"
for i in $(seq 1 10); do grep -q TRUTH_OK "$S/monitor.log" 2>/dev/null && break; sleep 1; done
grep -q TRUTH_OK "$S/monitor.log" || abort_flight "monitor not reading truth within 10 s: $(tail -2 "$S/monitor.log" | tr '\n' ' ')"
step "MONITOR_TRUTH_OK"

# 2. relay (container) + tracker (host; arming guard unarmed at start)
RELAY_ARGS="--mode $RELAY_MODE"; [ "$SCRIPT" != live ] && RELAY_ARGS="--mode live --script $SCRIPT"
RELAY_ARGS="$RELAY_ARGS ${RELAY_EXTRA:-}"  # e.g. RELAY_EXTRA="--policy v2 --lead-s 1.0"
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; cd /workspace/test_worlds/vla_follow && exec timeout -s INT 2400 nice -n 10 python3 tools/vla_relay.py $RELAY_ARGS --log recordings/$LABEL/relay > recordings/$LABEL/relay.out 2>&1"
step "RELAY_STARTED container=$c args=$RELAY_ARGS"
BRAIN_FLAG=0
[ -n "${BRAIN_CMD:-}" ] && [ "${VLM_PERFRAME:-0}" = 0 ] && BRAIN_FLAG=1
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 OMP_NUM_THREADS=2 TRACKER='$TRACKER' HSV='$HSV' SEED_AMBIG='$SEED_AMBIG' ROW5='$ROW5' SEED_RULE='$SEED_RULE' IDLAD='$IDLAD' STOPGUARD='$STOPGUARD'; cd /vla/code; exec timeout -s INT 2400 nice -n 10 env BRAIN=$BRAIN_FLAG LADDER=${LADDER:-0} python3 -u vla_follow_live.py '$D_CONTAINER/live' 2400 '$TRACK_CLASSES' > '$D_CONTAINER/follow_live.out' 2>&1"
step "TRACKER_STARTED container=$c"
ok=0
for i in $(seq 1 10); do
  sleep 1
  docker exec "$c" pgrep -f 'vla_follow_live.py' >/dev/null || abort_flight "tracker died: $(tail -2 "$D/follow_live.out" | tr '\n' ' ')"
  grep -q '"k": "alive"' "$D/live/follow_live.jsonl" 2>/dev/null && { ok=1; break; }
done
[ $ok = 1 ] || abort_flight "tracker not logging within 10 s"
step "TRACKER_ALIVE"
# Keep a short in-container ROS topic probe with each run so missing publishers or message flow is
# visible without trying to infer it from a topic name alone.
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; exec timeout -s INT 12 python3 -u /vla/code/ros_topic_probe.py 10 > '$S_CONTAINER/ros_preflight.log' 2>&1"
step "ROS_TOPIC_PROBE_STARTED"
for i in $(seq 1 20); do grep -q '"k": "start"' "$RLOG" 2>/dev/null && break; sleep 1; done
grep -q '"k": "start"' "$RLOG" 2>/dev/null || abort_flight "relay not logging"
step "RELAY_ALIVE"

# 3. recorders (light; verified in flight B), also before takeoff
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; cd /workspace/test_worlds/vla_follow/recordings/$LABEL && exec timeout -s INT 2400 ros2 bag record -o bag --use-sim-time /stereo_depth/points /fmu/out/vehicle_odometry /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_attitude /drone_city_nav/vehicle_state /drone_city_nav/mppi/navigation_health /drone_city_nav/navigation_objective /drone_city_nav/mission_waypoint_acknowledgement /drone_city_nav/obstacle_memory_status /drone_city_nav/vertical_safety/terrain /drone_city_nav/vertical_safety/stop_height /clock > bag_record.log 2>&1"
docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export GZ_PARTITION='$GZ_PARTITION' GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 OMP_NUM_THREADS=2 STOP_FILE='$D_CONTAINER/live/stop'; exec timeout -s INT 2400 nice -n 10 '$VLA_CONTAINER_DETECTOR/bin/python' -I /vla/code/vla_host_capture.py record '$D_CONTAINER/rgb' 2400 > '$D_CONTAINER/record.out' 2>&1"
step "RECORDERS_STARTED"
# S12-4 VIEW-1 (user approval U4): VIEW=1 (default 1 with GUI=1) = a read-only container subscriber (view1_sender.py,
# publishes nothing) sending a downsampled obstacle map + horizon over local UDP at <= 2 Hz to a host window
# (view1_window.py) beside the camera viewer. Both log their own CPU.
VIEW=${VIEW:-${GUI:-0}}
if [ "$VIEW" = 1 ]; then
  mkdir -p "$S/view1"
  docker exec -d "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; cd /workspace/test_worlds/vla_follow && exec timeout -s INT 2400 nice -n 15 python3 tools/view1_sender.py > recordings/$LABEL/view1_sender.out 2>&1"
  (nice -n 15 python3 -I "$SCR/code/view1_window.py" "$S/view1" "$R/ros_drone_nav.log" "$D/live/follow_live.jsonl" > "$S/view1/window.out" 2>&1) &
  echo $! > "$S/view1/window.pid"
  step "VIEW1_STARTED"
fi
# S12-5 V4: LADDER=1 = failure-ladder rows 7/8/9 on the host (ladder_watchdog.py: one restart each, then a final hold
# through the relay's ladder port; the relay needs RELAY_EXTRA "--ladder") and LADDER_INJECT=det@<sim s> | brain@<sim s>
# (one injected kill). The restart scripts repeat the launch commands; a restarted detector / tracker would truncate its
# log ("w"), so the old log is copied aside first (<name>.part<epoch>.jsonl).
if [ "${LADDER:-0}" = 1 ]; then
  BRAIN_FLAG=$([ -n "${BRAIN_CMD:-}" ] && [ "${VLM_PERFRAME:-0}" = 0 ] && echo 1 || echo 0)
  cat > "$S/restart_det.sh" <<RS
cd "$SCR/code"; cp -f "$D/live/detect_live.jsonl" "$D/live/detect_live.part\$(date +%s).jsonl" 2>/dev/null
export HSV=$HSV TRACKER=$TRACKER FASTDDS_BUILTIN_TRANSPORTS=UDPv4 YOLO_AUTOINSTALL=False GZ_PARTITION="$GZ_PARTITION" GZ_IP=127.0.0.1 SEED_AMBIG=$SEED_AMBIG ROW5=$ROW5 SEED_RULE=$SEED_RULE IDLAD=$IDLAD
OMP_NUM_THREADS=2 exec nice -n 10 "$VLA_VENV_DETECTOR/bin/python" -I vla_detect_live.py "$D/live" 2400 >> "$D/detect_live.out" 2>&1
RS
  cat > "$S/restart_brain.sh" <<RS
cd "$SCR/code"; export GZ_PARTITION="$GZ_PARTITION" GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 SEED_AMBIG=$SEED_AMBIG
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 VLM_PERFRAME=${VLM_PERFRAME:-0} OMP_NUM_THREADS=2 exec nice -n 10 "$VLA_VENV_BRAIN/bin/python" -I "$SCR/code/vlm_brain.py" "$D/live/brain" "${BRAIN_CMD:-}" 2400 >> "$D/brain.out" 2>&1
RS
  cat > "$S/restart_trk.sh" <<RS
cd "$SCR/code"; cp -f "$D/live/follow_live.jsonl" "$D/live/follow_live.part\$(date +%s).jsonl" 2>/dev/null
set +u; source /opt/ros/jazzy/setup.bash; set -u
export TRACKER=$TRACKER HSV=$HSV GAPFILL=${GAPFILL:-0} FASTDDS_BUILTIN_TRANSPORTS=UDPv4 SEED_AMBIG=$SEED_AMBIG ROW5=$ROW5 SEED_RULE=$SEED_RULE IDLAD=$IDLAD
OMP_NUM_THREADS=2 exec nice -n 10 env BRAIN=$BRAIN_FLAG LADDER=1 python3 vla_follow_live.py "$D/live" 2400 "$TRACK_CLASSES" >> "$D/follow_live.out" 2>&1
RS
  (LADDER_INJECT=${LADDER_INJECT:-} python3 -u "$SCR/code/ladder_watchdog.py" "$S" "$D/live" > "$S/ladder_watchdog.out" 2>&1) &
  step "LADDER_WATCHDOG_STARTED inject=${LADDER_INJECT:-none}"
fi
# S12-5 V6: RVIZ=1 attaches the repo's own RViz (rviz_attach.sh; second container, read-only view tools only)
if [ "${RVIZ:-0}" = 1 ]; then
  (bash "$SCR/code/rviz_attach.sh" "$S") & step "RVIZ_ATTACH_REQUESTED"
fi
if [ "$SCRIPT" = live ]; then
  (python3 -u "$SCR/code/s3_director.py" "$RLOG" "$D/live" "$S/steps.log" $DIRECTOR_ARGS > "$S/director.log" 2>&1) & PIDS+=($!)
  step "DIRECTOR_STARTED"
fi
NAV_READINESS_TIMEOUT_S=${NAV_READINESS_TIMEOUT_S:-180}
PRECHECK_HOLD_S=0
if [ "${PRECHECK_ONLY:-0}" = 1 ]; then PRECHECK_HOLD_S=${PRECHECK_DWELL_S:-10}; fi
rm -f "$S/nav_readiness.exit"
step "NAV_STARTUP_READINESS_STARTED timeout_s=$NAV_READINESS_TIMEOUT_S hold_s=$PRECHECK_HOLD_S"
(
  docker exec "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; python3 /vla/code/nav_startup_readiness.py --timeout-s '$NAV_READINESS_TIMEOUT_S' --hold-s '$PRECHECK_HOLD_S' --tracker-log '$D_CONTAINER/live/follow_live.jsonl'"
  echo "$?" > "$S/nav_readiness.exit"
) > "$S/nav_readiness.log" 2>&1 &
NAV_READINESS_PID=$!; PIDS+=("$NAV_READINESS_PID")
NAV_READINESS_WAIT=$((NAV_READINESS_TIMEOUT_S + PRECHECK_HOLD_S + 10))
for i in $(seq 1 "$NAV_READINESS_WAIT"); do
  takeoff_seen && abort_flight "takeoff before startup readiness signal"
  a=$(any_abort); [ -n "$a" ] && abort_flight "$a"
  [ -f "$S/nav_readiness.exit" ] && break
  sleep 1
done
[ -f "$S/nav_readiness.exit" ] || abort_flight "startup readiness timed out after ${NAV_READINESS_WAIT}s"
nav_ready_rc=$(cat "$S/nav_readiness.exit")
[ "$nav_ready_rc" = 0 ] || abort_flight "navigation or sensor readiness failed: $(tail -1 "$S/nav_readiness.log")"
step "NAV_STARTUP_READINESS_OK $(tail -1 "$S/nav_readiness.log")"
takeoff_seen && abort_flight "takeoff before mission start signal"
a=$(any_abort); [ -n "$a" ] && abort_flight "$a"
step "ALL_READY_WAITING_FOR_TAKEOFF"

# Ground-only precheck: the navigation node's mission-start interlock stays closed through cleanup.
if [ "${PRECHECK_ONLY:-0}" = 1 ]; then
  step "PRECHECK_ONLY_COMPLETE"
  exit 0
fi

# Release the explicit navigation interlock only after every startup/readiness gate has passed.
step "MISSION_START_SIGNAL_REQUESTED topic=/drone_city_nav/mission_start"
if ! docker exec "$c" bash -c "set +u; source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash; python3 /vla/code/mission_start_signal.py /drone_city_nav/mission_start --timeout-s 10" > "$S/mission_start_signal.log" 2>&1; then
  abort_flight "mission start signal failed: $(tail -1 "$S/mission_start_signal.log")"
fi
step "MISSION_START_SIGNAL_PUBLISHED topic=/drone_city_nav/mission_start"
for i in $(seq 1 20); do
  grep -q 'MISSION_START_GATE released signal_received=true' "$R/ros_drone_nav.log" 2>/dev/null && break
  a=$(any_abort); [ -n "$a" ] && abort_flight "$a"
  sleep 0.5
done
grep -q 'MISSION_START_GATE released signal_received=true' "$R/ros_drone_nav.log" 2>/dev/null || abort_flight "navigation did not acknowledge mission-start signal"
step "MISSION_START_GATE_ACKNOWLEDGED"

# 4. wait for the explicitly released takeoff and continue the flight.
for i in $(seq 1 400); do
  takeoff_seen && break
  docker exec "$c" pgrep -f 'vla_follow_live.py' >/dev/null || abort_flight "tracker died before takeoff"
  a=$(any_abort); [ -n "$a" ] && abort_flight "$a"
  sleep 1
done
takeoff_seen || abort_flight "no takeoff in 400 s"
t0=$(date +%s); t0f=$(date +%s.%N); step "TAKEOFF"
echo takeoff > "$S/phase"
stride2=0; ended=0; gate_done=0; host_fail=0
while [ $(( $(date +%s) - t0 )) -lt "$FLIGHT_S" ]; do
  el=$(( $(date +%s) - t0 ))
  [ $el -ge 40 ] && [ "$(cat "$S/phase")" = takeoff ] && { echo route > "$S/phase"; step "ROUTE"; }
  if grep -q MISSION_RESULT "$R/ros_drone_nav.log" 2>/dev/null && [ "$(cat "$S/phase")" = route ]; then echo after_mission > "$S/phase"; step "MISSION_RESULT $(grep -h -m1 MISSION_RESULT "$R/ros_drone_nav.log" | sed 's/.*MISSION_RESULT //' | cut -c1-60)"; fi
  # In-flight host gate: every 15 s block of sim-time rate from takeoff to mission complete >= 0.96,
  # else the flight ends BEFORE arming (not counted against the budget).
  if [ $gate_done = 0 ] && grep -q MISSION_RESULT "$R/ros_drone_nav.log" 2>/dev/null; then
    gate_done=1
    gl=$(python3 -I "$SCR/code/host_gate.py" rate "$S/gz_stats.csv" "$t0f" "$(date +%s.%N)" 0.96 15); gr=$?
    echo "$gl" >> "$S/host_gate.txt"; step "$gl"
    if [ $gr = 0 ]; then touch "$D/live/arm_gate"; else host_fail=1; step "HOST_GATE_RATE_FAIL ending before arming"; break; fi
  fi
  if [ "$SCRIPT" != live ]; then
    st=$(grep '"s3b_step"' "$RLOG" 2>/dev/null | tail -1 | sed -E 's/.*"step": "([a-z0-9_.]+)".*/\1/')
    [ -n "$st" ] && [ "$(cat "$S/phase")" != "script_$st" ] && { echo "script_$st" > "$S/phase"; step "SCRIPT_STEP $st"; }
    if [ $ended = 0 ] && grep -q '"s3b_end"' "$RLOG" 2>/dev/null; then ended=1; tend=$(date +%s); step "SCRIPT_END $(grep '"s3b_end"' "$RLOG" | tail -1 | cut -c1-160)"; fi
  else
    ph=$(grep -o 'DIRECTOR [A-Z_]*' "$S/steps.log" 2>/dev/null | tail -1 | cut -d' ' -f2)
    [ -n "$ph" ] && echo "s3_$ph" > "$S/phase"
    if [ $ended = 0 ] && grep -q 'DIRECTOR END' "$S/steps.log" 2>/dev/null; then ended=1; tend=$(date +%s); fi
    if [ $ended = 0 ] && [ "${FINDING_ENDS:-1}" = 1 ] && grep -q '^FINDING' "$S/monitor.log" 2>/dev/null; then ended=1; tend=$(date +%s); step "FINDING -> ending normally: $(grep -m1 '^FINDING' "$S/monitor.log" | cut -c1-140)"; fi
  fi
  if [ $stride2 = 0 ] && grep -q "STALL.*counted=True" "$S/watchdog.log" 2>/dev/null; then echo 2 > "$D/live/stride"; stride2=1; step "STALL -> detector every 2nd frame"; fi
  [ $ended = 1 ] && [ $(( $(date +%s) - tend )) -ge 10 ] && break
  a=$(any_abort); [ -n "$a" ] && { step "ABORT_IN_FLIGHT $a"; break; }
  sleep 1
done
step "FLIGHT_WINDOW_END"
touch "$D/live/stop"
docker exec "$c" pkill -INT -f "ros2 bag record" 2>/dev/null
docker exec "$c" pkill -INT -f "vla_relay.py" 2>/dev/null
cp "$R/ros_drone_nav.log" "$R/px4_drone_nav.log" "$R/resources.csv" "$S/" 2>/dev/null
step "PROCESSES_STOPPED"
grep -h MISSION_RESULT "$R/ros_drone_nav.log" | tail -1 | cut -c1-200
[ $host_fail = 1 ] && exit 5
exit 0
