# Claude handoff: Middleware VLA drone simulation

Prepared 2026-12-07. This is the current handoff point for continuing the simulation setup and blocker investigation.

## Source of truth and workspace

- The Windows project source of truth is `C:\Users\cyani\Desktop\Middleware` (WSL: `/mnt/c/Users/cyani/Desktop/Middleware`). Do not treat another project clone as authoritative.
- The separate PX4/navigation checkout used for the sim is currently `/home/cyanide/drone_nav/px4-ros2-drone-nav` in Ubuntu 24.04. It is a dependency checkout, not a duplicate Middleware project.
- In a fresh WSL shell, inspect `VLA_ROOT`, `VLA_NAV`, `VLA_DATA`, `VLA_LOGS`, `VLA_WEIGHTS`, and venv paths after sourcing `setup/env.sh`. Existing exported values are preserved by that script; do not assume an old shell's values carried over.
- Docker Desktop WSL integration is enabled. The VLA processes run beside Gazebo in the simulation container. The project is mounted at `/vla` read-only; data at `/vla_data` read-only; logs at `/vla_logs` writable; Python venvs are mounted under `/opt` read-only; the navigation checkout is `/workspace` writable.

## What has been completed

- Reworked `code/vla_flight.sh` so detector, optional Florence brain, tracker, relay, monitor, recorder/capture and Gazebo readers run in the simulation container. This bypasses the broken Gazebo Transport image payload across WSL/Docker.
- Added `code/ros_topic_probe.py` to observe actual ROS message delivery with suitable QoS, not just topic discovery.
- Updated `setup/env.sh` to expose current paths and default detector weights to `model_weights/full_finetune.pt` in this project.
- Added `drone_nav/vla_container_mounts.patch`; `setup/build_drone_nav.sh` applies/checks the expected navigation tree and container mounts.
- Updated `code/s3_monitor.py` for its in-container `self` mode. Shell syntax, Python imports/AST, container mounts, CUDA detector and Florence imports, and ROS tracker imports were previously checked.
- Recorded the communication flow in [COMMUNICATION_ADAPTER_PLAN.md](COMMUNICATION_ADAPTER_PLAN.md), the current blocker and diagnostic plan in [BLOCKER_RESOLUTION.md](BLOCKER_RESOLUTION.md), and likely follow-on risks there.

These edits are in the shared working tree and are **not committed**. `git status --short` also shows newly added directories such as `documents/`, `model_weights/`, `scripts/`, and `simulation/`; inspect before any cleanup. Do not reset or delete untracked files as routine housekeeping.

## Latest live run and current blocker

The XRCE fix is in `drone_nav/xrce_container_ip.patch`. It discovers the simulation container's `eth0` IPv4 address using Python's standard library (the image does not contain the `ip` command), converts it to the signed PX4 parameter value, and sets it before PX4 starts. The build script applies this and the additional mission-start gate, and pins the navigation tree to `3a1f987676e48c47ddb5160a9cd57005399f04e3`.

The first permanent-patch attempt exited because the initial implementation called missing `ip`; that version was removed and replaced. A disposable container verified the final helper prints `192.168.65.3` and `PX4_PARAM_UXRCE_DDS_AG_IP=-1062715133`.

Final bounded preflight: `px4_dynamic_20261206_02`. It reached `PRECHECK_ONLY_COMPLETE` and `CLEANUP_DONE`, before takeoff, with no simulator container left running. The sim log reported the dynamically discovered endpoint; PX4 created writers for vehicle attitude, local position, and status. ROS observed `/fmu/out/vehicle_attitude` at ~40.6 Hz, `/drone_city_nav/vehicle_state` at ~5.7 Hz, and `/stereo_depth/points` at ~0.8 Hz.

**XRCE communication blocker: resolved and rechecked with the permanent patch.** Packet capture established that replies to the old `127.0.0.1:8888` client were routed through the Docker gateway instead of to PX4's loopback socket. Directing PX4 to the container's reachable interface fixed the handshake and ROS telemetry. Do not change PX4 or Agent versions; the existing v1.17 / Agent 2.4.3 / Jazzy combination connected successfully.

**Latest follow-up:** the earlier `px4_ready_20261207_01` precheck did take off, exposing the missing ground-only interlock. This has since been fixed and verified: `codex_gate_precheck_20261207_c` held the aircraft on the ground for 10 seconds, reached `PRECHECK_ONLY_COMPLETE`, and cleaned up without publishing the mission-start signal.

PX4's startup state was transiently invalid and then became valid. The latest preflight ULog has 5,496 `sensor_combined`, 2,691 `vehicle_local_position`, and 712 GPS messages; final samples have valid position, velocity, heading, and 3D GPS fix flags. Navigation later logged `PLANNER_WORLD_READY ready=true`, `BOOTSTRAP_TAKEOFF_READINESS ready=true`, and `mission_ready=true`. The estimator does not appear persistently sensor-starved after the XRCE fix, but startup readiness needs an explicit safe gate.

The first live interlock retest exposed a log-path mistake in the launcher: it searched `px4_drone_nav.log` for the gate acknowledgment, while the ROS node writes that line to `ros_drone_nav.log`. `code/vla_flight.sh` now checks the correct log. The next retest, `codex_e2e_gated_20261207b`, passed startup readiness, published the signal, recorded `MISSION_START_GATE_ACKNOWLEDGED`, and reached `TAKEOFF`. About five seconds later the watchdog stopped it at RTF 0.29, below the configured 0.30 threshold. Cleanup completed and Docker was empty. Detector, brain, tracker, relay, recorder, and navigation logs exist; the tracker was emitting estimates, but stable following and mission completion remain unverified.

The headless comparison `codex_rtf_headless_20261207` disabled both the GUI and map viewer but kept Florence. It stayed above the threshold for about 20 seconds after takeoff, then watchdog-aborted at RTF 0.30. A second headless diagnostic, `codex_rtf_no_brain_20261207`, kept the detector/tracker/relay/navigation but left `BRAIN_CMD` empty, so Florence was not loaded. It completed the full 30-second post-takeoff window with `CLEANUP_DONE`; its lowest one-second RTF sample was 0.33. Available host memory stayed around 5.6 GiB with no memory PSI, compared with about 3.9 GiB with Florence in the other headless run. This points to Florence's roughly 1.7 GiB resident-memory cost as a likely contributor, but does not prove causation and does not validate a natural-language mission.

The user's current `.wslconfig` has `memory=10GB`; Windows reports 16 GiB installed and about 5.2 GiB available after the tests. The Florence headless run still had about 3.9 GiB guest memory available, so it did not hit the WSL ceiling. Do not blindly increase that ceiling. Keep runs headless, close memory-heavy Windows applications, and profile/reduce the brain's resident memory while retaining grounding and verification. If RTF still drops below 0.30, profile Gazebo and stereo-depth timing and CPU affinity. Do not disable Florence in the intended workflow or lower the watchdog floor. In the GUI run, Gazebo's process named `ruby` used about 2.5 CPU cores and stereo depth about 0.8; GPU SM utilization varied around 6–46%.

The older 150 ms depth-pairing issue remains unverified in a sufficiently long flight; the short live runs do not establish whether same-stamp depth arrives before the tracker deadline.

PX4 references: [v1.17 uXRCE-DDS guide](https://docs.px4.io/v1.17/en/middleware/uxrce_dds), [PX4 issue discussion on startup `ekf2 missing data`](https://github.com/PX4/PX4-Autopilot/issues/24033), and the [Agent version guidance](https://docs.px4.io/main/en/middleware/uxrce_dds).

## Next steps

1. Keep runs headless and free Windows memory before profiling. The full Florence run did not hit WSL's 10 GB ceiling, so do not raise it without new evidence. Profile/reduce Florence memory while preserving its grounding/verification role, then retest the full stack without weakening the 0.30 abort threshold.
2. Validate detector/depth pairing and tracker stability under sustained flight. Preserve exact frame-stamp association and investigate the measured 150 ms timeout.
3. Verify relay objective acceptance, navigation acknowledgments, director progress, and mission completion in a bounded validation.

## Other issues to address before relying on a fresh setup

- `RUN.md` has now been reconciled with the in-container tracker/monitor/viewer setup, the `model_weights/full_finetune.pt` default, and the readiness/start interlock. Its historical full-flight timing still needs to be interpreted in light of the current RTF blocker.
- `BRAIN_CMD` is interpolated into a single-quoted `bash -c` command in `code/vla_flight.sh`. A natural-language command containing an apostrophe or shell syntax may break argument quoting. Fix safely before accepting arbitrary prompts.
- The startup gate has explicit sensor/tracker checks, but stable mission readiness is not established until a run can stay above the RTF watchdog threshold.

## Current working-tree caution

The local code and documentation already contain prior user-requested edits. Check `git status --short` and read the relevant diff before editing or committing. Do not discard existing changes, rebuild or rerun the long flight just to collect basic connectivity evidence.
