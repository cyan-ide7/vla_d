# Deployment and Open-Source Readiness Audit

Status: initial repository audit, 2026-11-30. This document records what is known and what must be confirmed before installing dependencies or attempting a flight. It is not a claim that deployment has been validated.

## What this repository contains

The active project is a prototype VLA drone-follow pipeline, not a self-contained ROS package. The current flight launcher is `code/vla_flight.sh`. The active runtime is split between detector, VLM, tracking, monitoring, and relay processes. Offline analysis and per-session experiments are mixed into the same `code/` tree; historical implementations are in `code/archive/`. The local README describes the intended workspace, but paths and assets are external to this repository.

### Runtime at a glance

```mermaid
flowchart LR
    GZ[Gazebo camera and depth] --> DET[Detector: vla_detect_live.py]
    DET -->|UDP detections| TRACK[Tracker: vla_follow_live.py]
    DEPTH[ROS PointCloud2] --> TRACK
    BRAIN[VLM brain: vlm_brain.py] <-->|UDP requests and answers| TRACK
    TRACK -->|UDP target estimate| RELAY[PX4/Gazebo ROS 2 relay]
    RELAY --> PX4[PX4 SITL]
    PX4 <--> GZ
```

This diagram is an interpretation of the launcher's comments and imports. The end-to-end graph must be confirmed from the external simulator workspace before deployment.

## Confirmed setup facts

- The requested development host is Windows with WSL Ubuntu 26.04 and Docker Desktop. The user prefers keeping Ubuntu 26.04 and not installing a second Ubuntu distribution.
- Docker GPU passthrough was previously demonstrated with the user's RTX 3060.
- The WSL project copy is under `/home/cyanide/VLA/scratch/vla_perception`.
- The current `weights/` folder contains `clip/ViT-B-32.pt` and `stock/yolov8s-worldv2.pt`. The detector defaults to `~/Downloads/model_weights/full_finetune.pt`, which has not been found in the checked locations.
- Earlier WSL checks found no `ros2`, `gz`, or `colcon` on the Ubuntu host. The Docker image list was empty.
- The separate PX4 integration checkout was not found under `/home/cyanide/VLA` or `/home/cyanide` in the previous searches.

## Active runtime and dependency map

| Process / code | Runs in the historical design | Direct requirements seen in source | Current status |
|---|---|---|---|
| Detector, `code/vla_detect_live.py` | Host detector virtual environment | PyTorch CUDA, Ultralytics, NumPy, Gazebo message `msgs10` and transport `transport13` Python modules | Venv not present in WSL; Gazebo bindings absent there; fine-tuned checkpoint not found in checked locations |
| Tracker, `code/vla_follow_live.py` | Host system Python with ROS 2 | `rclpy`, `sensor_msgs`, `sensor_msgs_py`, NumPy; subscribes to `/stereo_depth/points` | ROS 2 packages absent from current WSL host |
| VLM brain, `code/vlm_brain.py` | Host VLM virtual environment | PyTorch CUDA, Transformers, Gazebo `msgs10`/`transport13`; pinned Florence-2-base revision `00921df66db728a9ceb750f5eca43e5c203a2051` | Venv/cache not confirmed |
| Capture and world-stat logging | Host Python | Gazebo `msgs10`/`transport13`; capture path also loads detector libraries | Gazebo bindings absent from current WSL host |
| Relay and ROS bag recording | `drone-gazebo-dev:latest` container | ROS 2 Jazzy, `/workspace/install/setup.bash`, external PX4 workspace and world assets | Image absent from Docker image list; external repo/world absent |
| PX4 SITL and Gazebo | External simulator workspace/container | PX4 integration branch and its Gazebo Harmonic world/plugins | Current checkout not found in WSL |

The two Python requirement files pin PyTorch `2.7.1+cu126`; the detector file also pins torchvision `0.22.1+cu126` and Ultralytics `8.4.146`, while the VLM file pins Transformers `4.57.6`. The install log records two large virtual environments and an offline Florence cache. These are historical pins, not yet a compatible install recipe for Python 3.14 or a verified 26.04 runtime.

The S12 handoff names the external integration as branch `vla/vertical-safety` at commit `a561f3e9` and says that branch was local and **not pushed**. Treat this as a recovery target, not a guarantee that the branch still exists. The same handoff describes the original Docker stack as ROS 2 Jazzy with Gazebo Harmonic. See [HANDOFF_S12.md](handoffs/HANDOFF_S12.md) and [INSTALL_LOG.md](INSTALL_LOG.md).
## Baseline simulator result

On 2026-12-01, `scripts/run_px4_sitl_smoke.sh` pulled `px4io/px4-sitl-gazebo:latest` and started a headless default Gazebo world with the `gz_x500` PX4 model. The logs reported `Gazebo world is ready`, `Spawning Gazebo model`, and the PX4 `pxh>` prompt. Docker confirmed the `middleware-px4-sitl-smoke` container was running. This is a successful stock PX4/Gazebo baseline only; the Middleware perception, tracker, VLM, relay, and custom test world were not started.

Stop this temporary baseline from another WSL terminal with `docker stop middleware-px4-sitl-smoke`. The launcher uses `--rm`, so Docker removes the container after it stops; the downloaded image remains cached.
## Deployment blockers and missing items

| Item | Evidence / impact | Needed before |
|---|---|---|
| Exact PX4 integration repository, branch, and commit | `vla_flight.sh` expects the external `px4-ros2-drone-nav` workspace. A previous handoff records a custom branch/commit; do not substitute current upstream main without comparing it. | Simulator build |
| Custom simulator image `drone-gazebo-dev:latest` | `code/sim_container.sh` and `code/vla_flight.sh` select this image; the user's Docker image list was empty. Middleware has no Dockerfile for it. | Any launcher run |
| Test-world directory and scenario assets | Launcher defaults to files below `test_worlds/vla_follow`; these are absent from the Middleware root in the inspected checkout. | World startup |
| Host ROS 2 / Gazebo runtime bindings | `vla_follow_live.py` imports `rclpy` and ROS sensor messages; detector/capture scripts import `gz.msgs10` and `gz.transport13`. They cannot run in the current bare WSL environment. | Host processes |
| Python environments and Python compatibility | Launcher expects `~/venvs/vla-detector-cu126` and `~/venvs/vla-vlm-cu126`. Requirements pin PyTorch 2.7.1 + CUDA 12.6. Installed WSL Python is 3.14.4; do not assume adding Python 3.12 solves ROS/Gazebo ABI compatibility. | Model loading |
| Fine-tuned detector checkpoint | Default path is `~/Downloads/model_weights/full_finetune.pt`; not found in checked project locations. | Detector startup |
| Florence-2 model cache | `vlm_brain.py` loads a pinned Florence-2-base revision with offline mode in launch. Cache presence has not been confirmed. | VLM startup |
| Portable path configuration | Launcher hard-codes `/home/theclasspro1/VLA/...`, not the user's `/home/cyanide/...`. | Any local launch |
| Project usage and contribution instructions | Root guidance is a historical lab/workspace README; no standard contribution, support, or release process was identified in this first pass. | External contributors |
| License and automated project checks | No root license or repository CI/test setup was identified in the first pass. Confirm GitHub licensing intent before adding a license. | Public contribution/reuse |

## Ubuntu 26.04 compatibility decision to investigate

The source currently names ROS 2 Jazzy, Gazebo Harmonic-era Gazebo transport/message Python modules, and `/opt/ros/jazzy`. Gazebo's current compatibility guide describes Ubuntu 26.04 with the newer ROS 2 Lyrical / Gazebo Jetty pairing, and the prior Ubuntu 24.04 combination as ROS 2 Jazzy / Gazebo Harmonic. Therefore Python 3.12 alone is not a sufficient compatibility fix. Current official version guidance: [Gazebo ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/) and [Gazebo Harmonic Ubuntu packages](https://gazebosim.org/docs/harmonic/install_ubuntu/).

Recommendation for the first deployment attempt: keep Ubuntu 26.04 as the WSL host and preserve the legacy ROS/Gazebo API in a versioned container. This avoids an immediate broad source migration, but is only viable if GPU access plus Gazebo Transport and ROS 2 communication work across the containers. Do not install Python 3.12 on the WSL host as a stand-alone fix. Compare these routes with a small dependency and message-transport proof of concept before committing to the container design:

1. Keep Ubuntu 26.04 as the user's WSL environment and run the legacy ROS 2 Jazzy / Gazebo Harmonic runtime in a compatible container, while checking GPU access and inter-container ROS/Gazebo transport.
2. Port the project and PX4 integration to Ubuntu 26.04's supported ROS/Gazebo combination, then validate all PX4 message, Gazebo topic, and relay interfaces.

Do not start flight-control processes until one route passes headless startup and message smoke checks. The user's preference is to keep Ubuntu 26.04; no second WSL distro installation is part of this plan. A container may still need a matching Linux userspace for the preserved legacy stack; document that distinction and confirm it before building images.

## Implementation sequence

### Phase 0 — Read-only inventory (current)

- Map the active launcher and process graph; distinguish runtime code, offline analyses, sessions, archived versions, documents, and generated data.
- Inventory imports, requirements, model assets, worlds, expected ROS topics, container names, and hard-coded paths.
- Locate the exact PX4 branch/assets and determine whether old handoff material can be recovered.
- Record unknowns instead of guessing. No install or flight command in this phase.

### Phase 1 — Reproducible deployment design

- Select and document the 26.04-compatible runtime route after a small container/ABI/DDS proof of concept.
- Define a single configuration source for project paths, PX4 checkout, worlds, checkpoints, container image, and offline model cache.
- Freeze dependency versions and document required GPU memory/disk space.
- Add preflight checks that fail with a clear message when required external files or runtime services are missing.

### Phase 2 — Bring-up without flight

- Build/pull the reviewed simulator and runtime images only after their sources and versions are identified.
- Start the PX4/Gazebo test world without arming or publishing objectives.
- Verify camera, depth, ROS 2, Gazebo Transport, and relay topics; capture logs.
- Load detector and VLM weights in isolated smoke checks.

### Phase 3 — Safe end-to-end smoke check

- Run perception and tracking in shadow mode, where target estimates are logged but not sent as flight objectives.
- Confirm clean shutdown and expected output artifacts.
- Only after the interface and safety review, plan a separate supervised flight procedure. This audit does not authorize or execute a flight.

### Phase 4 — Make the repository contributor-ready

- Split supported runtime from experiment/session scripts and archived revisions without deleting research history.
- Add package metadata, locked dependency manifests, configuration examples, and a clean setup guide.
- Add unit tests for pure logic and interface tests for recorded sensor/message fixtures; add CI for supported Python checks.
- Add contribution, issue/reporting, security, and support guidance.
- Ask the maintainers to choose a license before adding one; do not infer licensing permission from a public GitHub repository.
- Replace obsolete README claims and provide a compact architecture map plus a verified non-flight quickstart.

## Current scope and next audit output

No deployment dependencies have been installed and no flight code has been changed. The next deliverable should be a file-by-file runtime/import map, a confirmed list of missing assets, and a dependency compatibility matrix for the selected Ubuntu 26.04 route. Until then, deployment remains unverified.
