# How to run the final configuration (simulation only)

The drone (PX4 SITL in Gazebo Harmonic, ROS 2 Jazzy) takes off, flies a short scripted mission, and is then told
"follow the red car". The red car drives a fixed course; the drone follows it at about 5 m using its camera only
(detector + Florence-2 + tracker); a relay is the only program that sends it goals. Test programs (a truth monitor and
a watchdog) stop the flight on a safety rule or a simulator stall. Nothing here flies a real drone.

## 1. What you need

- Ubuntu 24.04, an NVIDIA GPU with at least 8 GB and its driver, 16 GB RAM, about 60 GB free disk.
- Docker usable by your user, with the NVIDIA container toolkit (`docker info` lists the `nvidia` runtime).
- On the host (apt): ROS 2 Jazzy (`ros-jazzy-ros-base`, `ros-jazzy-sensor-msgs-py`), Gazebo Harmonic (`gz-harmonic`,
  `python3-gz-transport13`, `python3-gz-msgs10`), `python3-opencv`, `python3-numpy`, `python3-venv`, `git`, `curl`.
  The host runs the tracker, the monitor and the viewers; the Gazebo server, PX4, the planner, the relay, the Gazebo GUI
  and RViz run in the drone-side repo's container (`drone-gazebo-dev:latest`, built by step 6).
- Desktop or laptop: nothing to do. The launcher logs the power state (`host_gate.txt`) but never refuses on it; on
  a laptop, mains power is still advised (two earlier simulator stalls coincided with the adapter reading offline).

## 2. Steps (copy-paste, from the clone)

```bash
git clone https://github.com/VLA-org/Middleware.git && cd Middleware
source setup/env.sh                      # sets VLA_ROOT, VLA_NAV, VLA_DATA, VLA_LOGS; do this in every new shell
```
3. Two Python venvs. Skip if you already have them. The launcher runs them from these default paths; to use others,
   set `VLA_VENV_DETECTOR` and `VLA_VENV_BRAIN` (folders holding `bin/python`; see `setup/env.sh`). Both requirements
   files start with `--extra-index-url https://download.pytorch.org/whl/cu126`, where the `+cu126` torch wheels come from.
```bash
python3 -m venv ~/venvs/vla-detector-cu126 && ~/venvs/vla-detector-cu126/bin/pip install -r setup/requirements-detector.txt
python3 -m venv ~/venvs/vla-vlm-cu126      && ~/venvs/vla-vlm-cu126/bin/pip install -r setup/requirements-vlm.txt
```
4. Public models (Florence-2-base into `$HF_HOME`, YOLO-World base weights):
```bash
setup/get_models.sh                      # setup/get_models.sh --check only checks the URLs and lists what is in place
```
5. The fine-tuned detector weights (not public, not downloadable): put the file at `$VLA_WEIGHTS`
   (default `data/weights/full_finetune.pt`), see "Models" below. `setup/get_models.sh --check` must then print
   `ok  fine-tuned detector`.
6. Build the drone side (fetches upstream at `00e837d7`, applies the patch, checks the tree equals the flown commit
   `a561f3e9`, copies the test world in, then the repo's own `bootstrap.sh --no-run`: docker image, PX4 v1.17.0,
   the build; all in the container; the first time takes about an hour and downloads several GB):
```bash
setup/build_drone_nav.sh
```
   Already have a built drone side at `a561f3e9` (from an earlier clone)? Set `VLA_NAV` to it before step 6: the
   script checks its tree and finds everything built, so a run starts in minutes instead of a fresh ~30-minute build.
7. Fly. Arguments: world, truth file, scenario, director arguments, a new flight name (each name only once).
```bash
# E7 course (the car drives seven legs at 2.5 m/s)
bash code/fly_final.sh vla_follow_lit_01_e7r3.sdf targets_truth_e7r3.json vla_follow_lit_01_s5shadow_scenario.json "s4a 235" user_e7_1
# crowd b (the same course with red look-alike cars and walkers)
bash code/fly_final.sh vla_follow_lit_01_crowd_b.sdf targets_truth_crowd_b.json vla_follow_lit_01_s5shadow_scenario.json "s4a 235" user_crowdb_1
```
   A 2-minute check flight (same settings, flight window 120 s instead of 300 s):
```bash
sed 's/FLIGHT_S=300/FLIGHT_S=120/g' code/fly_final.sh > /tmp/fly_check.sh
bash /tmp/fly_check.sh vla_follow_lit_01_e7r3.sdf targets_truth_e7r3.json vla_follow_lit_01_s5shadow_scenario.json "s4a 235" user_check_1
```

## 3. What you should see

The terminal prints `waiting for a quiet host` until the 1-minute load is below 1.5 and no container runs (up to
600 s), then `LAUNCH <name>` and the settings. A Gazebo window, an RViz window and a camera viewer open by themselves
(about 1 min after launch). The drone arms about 85 s after launch, takes off, flies the repo's short mission, then
holds; the tracker is armed, the car starts at sim time 120 s, and the drone follows it. The flight ends by itself at
sim time 235 s (or 300 s after takeoff; 120 s for the check flight) and every window closes. Last lines:
`END <name> launcher exit 0; docker ps: 0` and the tail of `steps.log` (`CLEANUP_DONE`). Expect 5-8 minutes.

## 4. Where the outputs go

| where | what |
|---|---|
| `$VLA_LOGS/launcher/<name>.launcher.out` | the launcher's console |
| `$VLA_LOGS/runs/<name>/` | `steps.log` (milestones), `monitor.log` (truth monitor), `watchdog.log`, `director.log`, `gz_stats.csv` (sim clock), GUI / RViz / viewer logs |
| `$VLA_NAV/test_worlds/vla_follow/recordings/<name>/` | relay log `relay/relay_live.jsonl`, tracker `live/follow_live.jsonl`, detector `live/detect_live.jsonl`, brain `live/brain/`, camera frames `rgb/`, ROS bag `bag/` (about 330 MB per E7 flight) |
| `$VLA_NAV/log/runs/<run id>/` and the PX4 ulog under `$VLA_NAV/external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/` | planner / offboard logs; the drone-side repo deletes these after a week |

## 5. Main settings (fixed in `code/fly_final.sh`; a change is a different configuration)

- `TRACKER=t2r`: the tracker variant (Kalman track with probation and colour checks after a loss); `t0` is the older one.
- `IDLAD=0`: the experimental identity-ladder fields are off (the relay runs with `--idlad off`).
- `STOPGUARD=0`: the tracker's stop guard is off.
- `FLIGHT_S=300`: the flight window in seconds from takeoff; the director usually ends the flight first (sim 235 s).
- Relay `--policy v2 --pursuit p0r --box e7`; `BRAIN_CMD="follow the red car"`; GUI and RViz on.

## 6. Models

| model | where the code expects it | pin | how to get it |
|---|---|---|---|
| Florence-2-base (brain) | `$HF_HOME/hub/models--florence-community--Florence-2-base` (read offline) | revision `00921df66db728a9ceb750f5eca43e5c203a2051` | `setup/get_models.sh` |
| YOLO-World `yolov8s-worldv2.pt` (base of the fine-tune) | `$VLA_DATA/weights/stock/yolov8s-worldv2.pt` | sha256 `9b2c17ab…2cf27792` | `setup/get_models.sh` |
| fine-tuned detector `full_finetune.pt` | `$VLA_WEIGHTS` (default `$VLA_DATA/weights/full_finetune.pt`) | sha256 `4c00e1c05fe2fcec514ca85b5470400eadd9e3d3546efd94e2dce7d486f6414e`, 25.8 MB | ask the project owner for the file, or retrain (below) |

The fine-tuned file is YOLO-World `yolov8s-worldv2.pt` trained by Ultralytics 8.4.146 on VisDrone (10 classes:
pedestrian, people, bicycle, car, van, truck, tricycle, awning-tricycle, bus, motor), 35 epochs, 640 px, batch 32,
on 2026-09-10; the full training arguments, read from the checkpoint, are in `setup/finetune_train_args.yaml`. No
training script is in this repository. To retrain, in the detector venv (training also needs CLIP:
`pip install "clip @ git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40"`):
`yolo detect train model=$VLA_DATA/weights/stock/yolov8s-worldv2.pt data=VisDrone.yaml epochs=35 imgsz=640 batch=32`
(Ultralytics downloads VisDrone itself; batch 32 needs more than 8 GB of GPU memory). A retrained file has another
sha256 and was never flown. The branches `yolo_collector`, `data_collector` and `Clip_Data_Collector` of this
repository hold earlier CoppeliaSim data-collection scripts, not the training of this file.

**Does it run with the base weights instead?** No, not as this configuration. The base weights know the 80 COCO
classes: they have `car` but no `pedestrian` (the tracker's second class), they were never flown, and the code has no
fallback: it loads whatever file `$VLA_WEIGHTS` names.

## 7. Troubleshooting

- `ABORT_BEFORE_TAKEOFF no takeoff in 400 s` on the first launch after a week: the drone-side repo deleted its old
  logs at launch (`sim.log`: "Simulation log pruning: deleted …") and the launcher lost its run folder. Fly again.
- `VENV_MISSING` (exit 7): no `bin/python` in a venv folder; create it (step 3) or set `VLA_VENV_DETECTOR` / `VLA_VENV_BRAIN`.
- `ABORT: host not quiet in 600 s` (exit 3): a container is left (run the stop command below) or the machine is busy.
- `MEM_LAUNCH_GATE_FAIL` (exit 6): less than 8000 MiB available memory. Close programs.
- `HOST_GATE_RATE_FAIL ending before arming` (exit 5) or `ABORT 3 stalls within 60 s` in `watchdog.log`: the simulator
  ran slower than real time. Close other programs and fly again under a new name.
- `ABORT_BEFORE_TAKEOFF detector died` / `brain died`: weights missing or a venv incomplete; see `detect_live.out` /
  `brain.out` in the recording folder and `setup/get_models.sh --check`. `label … already used`: pick a new name.
- Step 6 builds the planner with 6 parallel jobs (about 1.2 GB each). If it is still killed for lack of memory,
  run it again with fewer: `BUILD_JOBS=4 setup/build_drone_nav.sh` (it resumes where it stopped).

## 8. Known limits

- Simulation only; one test town; the car drives at 2.5 m/s; the drone's speed is capped at 3 m/s.
- Honest status: 0 of 4 scored E7 flights met every pre-registered line (two ended by the monitor's 15 m wrong-target
  rule on a held goal, one by a host stall); the crowd-b flight met every tested line.
- Open item: planner routes can pass within 2.0 m of a building (6 of 4009 routes, all at one corner); not fixed.
- A fresh docker image and build are not byte-identical to the ones that flew (packages install at build time).
- The launcher needs a quiet machine: load < 1.5, >= 8000 MiB free memory, simulator at >= 0.96 real time.

## 9. Stop and clean up

Ctrl-C in the launcher's terminal stops the flight (its cleanup runs). Then, to be sure nothing is left:
```bash
cd "$VLA_NAV" && ./scripts/stop_sim.sh && docker ps          # docker ps must list no container
```
