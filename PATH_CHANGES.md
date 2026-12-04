# Path changes: shipped files vs the files that flew

Sources: `code/*` = `vla_perception/code/` of the restructured scratch repo (2026-11-23; `code/fly_final.sh` =
`code/sessions/s12/s12_21/fly_final.sh`), `test_worlds/vla_follow/*` = the untracked test world of the drone-side repo.
The restructure itself changed paths only: `vla_flight.sh` dad4afc3256c4168 -> e6a33c0f89527367 and `fly_final.sh`
002d3bf3829b11ad -> e4b60c6b4fcbf21a against the CP2 snapshot (checked again for this release). Relay and policy
are byte-identical to CP2 (3597e936a0fd14e2, 6ae192b9e5174e69). Model thumbnails (not loaded by Gazebo) are left out.

Every shipped file was compared with its source: 179 files, of which the 5 below differ, by paths only.
In the diffs the original home folder is written `/home/<user>`.
New variables (set by `setup/env.sh`): `VLA_ROOT` (this clone), `VLA_NAV` (the built drone-side repo), `VLA_LOGS` (logs).

## `code/fly_final.sh`

```diff
--- flown/code/fly_final.sh
+++ shipped/code/fly_final.sh
@@ -4,7 +4,7 @@
 # for a quiet host (1-min load < 1.5) and an empty docker ps before launching. No pgrep/pkill.
 set -u
 WSDF=${1:?world sdf}; TRU=${2:?truth json}; SCN=${3:?scenario}; DIRA=${4:?director args}; L=${5:?run name}
-cd ~/VLA/scratch/vla_perception/code || exit 1
+cd "${VLA_ROOT:?source setup/env.sh first}/code" || exit 1
 t0=$(date +%s)
 until awk '{exit !($1<1.5)}' /proc/loadavg && [ -z "$(docker ps -q)" ]; do
   sleep 10
@@ -18,7 +18,7 @@
   MONITOR_TARGET=target_car_red WRONG_TARGET_M=15 FINDING_ENDS=0 SCENARIO=$SCN \
   WORLD_SDF=$WSDF TRUTH=$TRU RELAY_MODE=live \
   RELAY_EXTRA="--policy v2 --pursuit p0r --box e7 --idlad off" HLIMIT_BAND=0.0 DIRECTOR_ARGS="$DIRA" \
-  BRAIN_CMD="follow the red car" VLM_PERFRAME=0 GAPFILL=1 SEED_AMBIG=1 SEED_RULE=nearest ROW5=0 ./vla_flight.sh "$L" > "../logs/launcher/$L.launcher.out" 2>&1
+  BRAIN_CMD="follow the red car" VLM_PERFRAME=0 GAPFILL=1 SEED_AMBIG=1 SEED_RULE=nearest ROW5=0 ./vla_flight.sh "$L" > "$VLA_LOGS/launcher/$L.launcher.out" 2>&1
 rc=$?
 echo "$(date -u +%T) END $L launcher exit $rc; docker ps: $(docker ps -q | wc -l)"
-tail -3 "../logs/runs/$L/steps.log" 2>/dev/null
+tail -3 "$VLA_LOGS/runs/$L/steps.log" 2>/dev/null
```

## `code/gui_attach.sh`

```diff
--- flown/code/gui_attach.sh
+++ shipped/code/gui_attach.sh
@@ -18,7 +18,7 @@
 # (gz topic -l on its partition). GUI_VIEWS=0 = the plain client as before. The views are logged in gui.log (GUI_VIEWS).
 set -uo pipefail
 S="$1"
-REPO=/home/<user>/VLA/reference/px4-ros2-drone-nav
+REPO=${VLA_NAV:?source setup/env.sh first}
 WORLD=vla_follow_lit_01
 TARGET=x500_lidar_3d_0
 PATTERN=vla_follow
```

## `code/rviz_attach.sh`

```diff
--- flown/code/rviz_attach.sh
+++ shipped/code/rviz_attach.sh
@@ -10,7 +10,7 @@
 #   ./rviz_attach.sh <scratch run dir>   (started by vla_flight.sh when RVIZ=1; stopped with the flight's cleanup)
 set -uo pipefail
 S="$1"
-REPO=/home/<user>/VLA/reference/px4-ros2-drone-nav
+REPO=${VLA_NAV:?source setup/env.sh first}
 SRC=drone_city_nav/rviz/city_nav_debug_top_down.rviz
 FRAME=${RVIZ_FRAME:-map}
 log() { echo "$(date +%s.%N | cut -c1-14) $*" >> "$S/rviz.log"; }
```

## `code/vla_flight.sh`

```diff
--- flown/code/vla_flight.sh
+++ shipped/code/vla_flight.sh
@@ -28,9 +28,9 @@
 export WRONG_TARGET_M=${WRONG_TARGET_M:-8.0}; DIRECTOR_ARGS=${DIRECTOR_ARGS:-}
 # the relay names its log after its mode (relay_live.jsonl / relay_shadow.jsonl)
 RLOG_NAME=relay_${RELAY_MODE}.jsonl; [ "${SCRIPT:-gaze}" != live ] && RLOG_NAME=relay_live.jsonl
-REPO=/home/<user>/VLA/reference/px4-ros2-drone-nav
-SCR=/home/<user>/VLA/scratch/vla_perception
-S=$SCR/logs/runs/$LABEL
+REPO=${VLA_NAV:?source setup/env.sh first}
+SCR=${VLA_ROOT:?source setup/env.sh first}
+S=$VLA_LOGS/runs/$LABEL
 D=$REPO/test_worlds/vla_follow/recordings/$LABEL
 RLOG=$D/relay/$RLOG_NAME
 T=test_worlds/vla_follow
@@ -38,7 +38,7 @@
 [ -e "$S" ] || [ -e "$D" ] && { echo "label $LABEL already used"; exit 3; }
 # Host gate (owner's step 0, 2026-11-12): AC adapter online=1 or no flight (nothing is started);
 # governor and core frequencies under a short load are reported. No system setting is changed.
-HG_TMP=$(mktemp -p "$SCR/logs/runs" host_gate_pre.XXXXXX.txt); python3 -I "$SCR/code/host_gate.py" pre "$HG_TMP"; hg=$?
+HG_TMP=$(mktemp -p "$VLA_LOGS/runs" host_gate_pre.XXXXXX.txt); python3 -I "$SCR/code/host_gate.py" pre "$HG_TMP"; hg=$?
 [ $hg = 0 ] || { echo "HOST_GATE_PRE_FAIL: not flying (report: $HG_TMP)"; exit 4; }
 mkdir -p "$S" "$D/live" "$D/rgb"
 mv "$HG_TMP" "$S/host_gate.txt"
```

## `code/vlm_brain.py`

```diff
--- flown/code/vlm_brain.py
+++ shipped/code/vlm_brain.py
@@ -18,7 +18,7 @@
 import json, os, socket, sys, threading, time
 from collections import OrderedDict
 from pathlib import Path
-sys.path.insert(0, "/home/<user>/VLA/scratch/vla_perception/code")
+sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
 import numpy as np, torch
 from PIL import Image as PImage
 import vlm_lib as V
```

## Identical files (sha256/16)

- `code/abort_watchdog_v9.py` 926b11c4ad9f3b20
- `code/colour_word.py` 39a3f6cce9dac6b4
- `code/host_gate.py` 0cebd9caa2320c89
- `code/host_mem_sampler.sh` 9a40d5707ae1cad3
- `code/rtf_logger.py` ea15ff98b22a0649
- `code/s3_director.py` 7cd551792ab712b0
- `code/s3_monitor.py` 906272345996a854
- `code/seed_ambig.py` f7890ff43d0a72d0
- `code/seed_select.py` 32300ab484693ca7
- `code/sim_container.sh` f36b2724b96c5613
- `code/vla_detect_live.py` 619b5d25f1c25671
- `code/vla_follow_live.py` 1c7818ae87cc28c6
- `code/vla_host_capture.py` 5efcb2acbef0a2ff
- `code/vla_track.py` f9ca9350251fea3a
- `code/vla_viewer.py` a5453d28335118ea
- `code/vlm_lib.py` a8634a5fafa487d4
- `test_worlds/vla_follow/make_crowd_world.py` 82c80fdd700c3b76
- `test_worlds/vla_follow/make_e7_world.py` 36af17fe87efb27b
- `test_worlds/vla_follow/targets_truth_crowd_b.json` 742c1f1c311b450f
- `test_worlds/vla_follow/targets_truth_e7r3.json` 8bf10f0a184200d2
- `test_worlds/vla_follow/targets_truth.json` 4839853ea2722764
- `test_worlds/vla_follow/tools/vla_follow_policy.py` 6ae192b9e5174e69
- `test_worlds/vla_follow/tools/vla_relay.py` 3597e936a0fd14e2
- `test_worlds/vla_follow/vla_follow_lit_01_crowd_b.sdf` 76c4c326e922622a
- `test_worlds/vla_follow/vla_follow_lit_01_e7r3.sdf` f44f5ee9363c5424
- `test_worlds/vla_follow/vla_follow_lit_01_s5shadow_scenario.json` c4706dad84945d33
- `test_worlds/vla_follow/vla_follow_lit_01.sdf` 8fd2aab03a900e75
- `test_worlds/vla_follow/vla_follow_lit_01.world3d.json` b8ab63db91ecc5ba
- `test_worlds/vla_follow/models/`: 146 files, all identical to the source
