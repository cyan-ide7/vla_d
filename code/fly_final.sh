#!/usr/bin/env bash
# S12-21 W37: the FROZEN final configuration (reports/s12_21.md §2; N28 / N33: IDLAD=0, --idlad off, STOPGUARD=0, TRACKER=t2r).
# Args: <world sdf> <truth json> <scenario> <director args> <run name>; every other setting fixed below and printed at launch.
# for a quiet host (1-min load < 1.5) and an empty docker ps before launching. No pgrep/pkill.
set -u
WSDF=${1:?world sdf}; TRU=${2:?truth json}; SCN=${3:?scenario}; DIRA=${4:?director args}; L=${5:?run name}
cd "${VLA_ROOT:?source setup/env.sh first}/code" || exit 1
t0=$(date +%s)
until awk '{exit !($1<1.5)}' /proc/loadavg && [ -z "$(docker ps -q)" ]; do
  sleep 10
  el=$(( $(date +%s) - t0 ))
  [ $((el % 60)) -lt 10 ] && echo "$(date -u +%T) waiting for a quiet host: load $(cut -d' ' -f1 /proc/loadavg), containers $(docker ps -q | wc -l)"
  [ $el -gt 600 ] && { echo "ABORT: host not quiet in 600 s"; exit 3; }
done
echo "$(date -u +%T) LAUNCH $L"
echo "SETTINGS: world=$WSDF truth=$TRU scenario=$SCN director=\"$DIRA\" FLIGHT_S=300 TRACKER=t2r IDLAD=0 STOPGUARD=0 GUI=1 RVIZ=1 VIEW=0 NAV=lidar GAZE=1 SCRIPT=live TRACK_CLASSES=car,pedestrian MONITOR_TARGET=target_car_red WRONG_TARGET_M=15 RELAY_EXTRA=\"--policy v2 --pursuit p0r --box e7 --idlad off\" HLIMIT_BAND=0.0 BRAIN_CMD=\"follow the red car\" VLM_PERFRAME=0 GAPFILL=1 SEED_AMBIG=1 SEED_RULE=nearest ROW5=0"
FLIGHT_S=300 RVIZ_FRAME=gazebo_map TRACKER=t2r IDLAD=0 STOPGUARD=0 GUI=1 VIEW=0 RVIZ=1 NAV=lidar GAZE=1 SCRIPT=live TRACK_CLASSES=car,pedestrian \
  MONITOR_TARGET=target_car_red WRONG_TARGET_M=15 FINDING_ENDS=0 SCENARIO=$SCN \
  WORLD_SDF=$WSDF TRUTH=$TRU RELAY_MODE=live \
  RELAY_EXTRA="--policy v2 --pursuit p0r --box e7 --idlad off" HLIMIT_BAND=0.0 DIRECTOR_ARGS="$DIRA" \
  BRAIN_CMD="follow the red car" VLM_PERFRAME=0 GAPFILL=1 SEED_AMBIG=1 SEED_RULE=nearest ROW5=0 ./vla_flight.sh "$L" > "$VLA_LOGS/launcher/$L.launcher.out" 2>&1
rc=$?
echo "$(date -u +%T) END $L launcher exit $rc; docker ps: $(docker ps -q | wc -l)"
tail -3 "$VLA_LOGS/runs/$L/steps.log" 2>/dev/null
