# Camera and ROS communication blocker: implementation status

## Current finding

Docker Desktop host networking is enabled. WSL can discover the Gazebo camera topic, but its image payload does not reach WSL subscribers. The implemented workaround co-locates perception and monitoring with Gazebo in the simulation container.

Evidence from the December 6 check runs:

- WSL `gz topic -l` lists `/world/vla_follow_lit_01/model/x500_lidar_3d_0/link/stereo_tof_link/sensor/stereo_left/image` while the simulator is running.
- WSL `gz topic -e -t <camera-topic>` receives zero bytes. `detect_live.jsonl` stays empty and `detect_ready` is never created; the launcher then aborts before takeoff.
- Running the same image subscription inside a Docker host-network container receives the image stream (228 MB in five seconds).
- `GZ_PARTITION=echine:ubuntu` and `GZ_IP=127.0.0.1` are now forwarded to the simulation container. Forwarding those settings and enabling Docker host networking did not make the image payload reach WSL.
- Every attempted run cleaned up; there are no simulation containers left running.

## Applied fix

The perception pipeline now runs in Gazebo's network namespace. This avoids relying on Gazebo image payloads or ROS DDS discovery crossing the Docker Desktop/WSL boundary. The container startup mount test confirmed these paths are visible:

- `/vla`: Windows Middleware source, read-only
- `/vla_data`: model data, read-only
- `/vla_logs`: logs, writable
- `/opt/vla-detector-cu126` and `/opt/vla-vlm-cu126`: Python venvs, read-only
- `/workspace`: Ubuntu navigation checkout and run recordings, writable

`setup/build_drone_nav.sh` applies `drone_nav/vla_container_mounts.patch` and verifies the expected navigation tree. `code/vla_flight.sh` now starts the detector, optional Florence brain, ROS tracker, RTF logger, capture, and optional viewer with `docker exec`. The detector uses `VLA_WEIGHTS`, whose default is now the Windows project's `model_weights/full_finetune.pt`; its SHA-256 matches the existing WSL data copy. Existing detector/brain/tracker/relay message formats and UDP ports are unchanged.

Both shell scripts pass `bash -n`. A temporary container confirmed the mounts, CUDA detector and Florence imports, and ROS tracker imports. The bounded live run `comm_smoke_20261206_01` then confirmed detector/Florence readiness, live camera and depth data, tracker/relay/recorder/director startup, and clean container cleanup. This resolves the camera transport blocker for the co-located setup.

## PX4-to-ROS XRCE blocker: resolved

The missing PX4 topics were caused by the XRCE client using `127.0.0.1:8888` under Docker Desktop host networking. Packet capture showed PX4's loopback ping leaving for the agent, but the agent's reply returning through the Docker gateway address instead of PX4's loopback socket. This prevented the PX4 client from establishing a session.

The bounded confirmation run `px4_iptest_20261206_01` stopped before takeoff and changed only the client target to the simulator container's reachable address, `192.168.65.3:8888`. PX4 then created DDS writers for `rt/fmu/out/vehicle_attitude`, `vehicle_local_position_v1`, and `vehicle_status_v1`; the agent log showed bidirectional XRCE traffic. The ROS probe measured:

- `/fmu/out/vehicle_attitude`: 263 messages, about 26 Hz
- `/drone_city_nav/vehicle_state`: 85 messages, about 8.4 Hz
- `/stereo_depth/points`: 14 messages, about 1.4 Hz

The durable fix is in `drone_nav/xrce_container_ip.patch`. It discovers the current container `eth0` IPv4 address on startup and exports the signed PX4 `UXRCE_DDS_AG_IP` value before PX4 starts. `PX4_UXRCE_DDS_AGENT_IP` and the direct `PX4_PARAM_UXRCE_DDS_AG_IP` remain explicit overrides. `setup/build_drone_nav.sh` applies this patch and pins the resulting navigation tree hash.

That test did not take off; it was intentionally a startup-only preflight and ended with `PRECHECK_ONLY_COMPLETE` and `CLEANUP_DONE`. The prior ULog also showed PX4 generating sensor and estimator topics internally, so missing ROS telemetry is no longer evidence of missing sensor inputs. The readiness and mission path still needed verification at that point; see the December 7 results below.

## Earlier next steps (status updated below)

The ground-only mode and PX4/navigation readiness gate described here have since been implemented and verified. Remaining work is simulation throughput diagnosis, then depth pairing and end-to-end mission validation, as recorded below.

At the time of the XRCE check, transport success did not establish safe preflight behavior or a successful mission. The later ground-only and live-gate tests update that status below.

## Historical follow-up: startup readiness and depth deadline (updated below)

Run `px4_ready_20261207_01` used a 30-second `PRECHECK_ONLY` dwell and did arm and begin takeoff before cleanup. This exposed the diagnostic-mode safety problem. The ground-only interlock added afterward was verified in `codex_gate_precheck_20261207_c`; current results are recorded below.

PX4 estimator startup was transiently invalid, then became valid: the latest ULog contains 5,496 `sensor_combined`, 2,691 `vehicle_local_position`, and 712 GPS samples. The final local-position samples have valid XY/Z/velocity/heading flags, estimator tilt/yaw/GNSS flags are set, and GPS fix type is 3 with 10 satellites. Navigation logs later report `PLANNER_WORLD_READY ready=true`, `BOOTSTRAP_TAKEOFF_READINESS ready=true`, and `mission_ready=true`. This makes startup delay a real readiness-gating concern, rather than evidence of a persistent PX4 sensor outage.

The next concrete perception blocker is depth-cloud availability at tracker processing time:

- The ROS bag has 60 depth clouds, and all 60 cloud header stamps match detector image stamps to 1 ms. That rules out a camera/cloud timestamp-format mismatch in the recorded data.
- The tracker buffered clouds (up to its 40-cloud limit), received pose messages, and processed 65 frames, but every processed frame had `cloud=false`. Its per-frame latency clustered around 157–168 ms, just beyond the configured `WAIT_S=150` ms. The cloud's bag-record time was 136–216 ms after its header stamp, and the stereo-depth node's measured work often took 155–360 ms.
- The evidence points to the tracker timing out before the matching cloud callback arrives, not to missing cloud messages or different frame stamps. Instrument the cloud callback's monotonic receive delay alongside detector receive time, then set a bounded buffering/timeout policy that covers measured latency without letting pending frames grow unbounded.

The tracker also reported `est_sent=0`; that is expected for this preflight because the tracker's `arm` file was never opened by the mission-completion gate. Target estimates and the relay path remain unverified. The simulator was cleaned up after the preflight; verify no container is running before further work.

## December 7 verification: ground gate fixed; short live run is performance-limited

The startup interlock is implemented in `drone_nav/mission_start_gate.patch` and applied/pinned by
`setup/build_drone_nav.sh`. `code/vla_flight.sh` enables the interlock in both generated test-world
parameter files, waits until attitude, depth, navigation and live tracker data are present, and only
then publishes `/drone_city_nav/mission_start`. In precheck mode it leaves the interlock closed. The new
`code/nav_startup_readiness.py` helper checks these inputs and can hold a ground-only dwell; the publisher
is `code/mission_start_signal.py`.

Ground-only run `codex_gate_precheck_20261207_c` reached `STARTUP_GATE_PASS ground=true hold_s=10.0`,
`PRECHECK_ONLY_COMPLETE`, and `CLEANUP_DONE`. Its `steps.log` contains no start signal or takeoff event,
and Docker was empty afterward. This confirms that the diagnostic mode now remains on the ground.

The first live retest (`codex_e2e_gated_20261207`) exposed a launcher log-path typo: acknowledgment
was searched for in `px4_drone_nav.log`, although the ROS node writes it to `ros_drone_nav.log`. The
launcher falsely aborted after signal release. This is fixed in `code/vla_flight.sh`; both acknowledgment
checks now read `ros_drone_nav.log`.

The second live retest (`codex_e2e_gated_20261207b`) passed readiness, published the signal, recorded
`MISSION_START_GATE_ACKNOWLEDGED`, and reached `TAKEOFF`. It safely stopped about five seconds into
flight: `abort_watchdog_v9.py` observed a one-second RTF window of `0.29`, below its configured `0.30`
minimum. `CLEANUP_DONE` is present and `docker ps` is empty. Detector, brain, tracker, relay, monitor,
recording and navigation logs were created; the tracker emitted estimates and a transition to
`REACQUIRING`. This proves the startup/takeoff gate works, but not mission completion or stable target
following. The run's host memory availability fell from about 9.0 GiB at launch to about 2.9 GiB after
takeoff, with a brief memory PSI sample of 0.21. The GPU dmon log showed SM utilization varying around
6–46%, rather than remaining saturated. The simulator process named `ruby` averaged about 2.5 CPU
cores and the stereo depth node about 0.8 cores in the startup/takeoff window.

The headless comparison (`codex_rtf_headless_20261207`) used the same detector, Florence brain, tracker,
relay and navigation, with `GUI=0` and no map viewer. It stayed above the watchdog floor for about 20
seconds after takeoff, then hit an RTF window of `0.30` and was safely stopped. Minimum available host
memory was about 3.9 GiB and sampled memory PSI was zero. Removing the GUI/viewer improved memory headroom
and delayed the abort, but did not clear the throughput blocker.

A second headless diagnostic (`codex_rtf_no_brain_20261207`) kept the detector, tracker, relay, monitor,
recorders and navigation but left `BRAIN_CMD` empty, so Florence was not loaded. It completed its full
30-second post-takeoff window with `CLEANUP_DONE`; watchdog RTF stayed above the threshold, with the
lowest reported one-second sample at 0.33. Host memory available stayed around 5.6 GiB and memory PSI
was zero. This comparison points to the Florence process's roughly 1.7 GiB resident-memory cost as a
likely contributor when combined with the already heavy simulator, but it does not prove causation or
validate the natural-language mission: the live VLM is needed for grounding and verification requests.

The current WSL configuration sets `memory=10GB`; Windows reports 16 GiB installed and about 5.2 GiB
available after the tests. The guest still had about 3.9 GiB available during the Florence headless run,
so there is no evidence that WSL hit its configured 10 GiB ceiling. Raising the cap blindly is not a
good first fix: it could let WSL consume memory Windows needs. Keep the sim headless, close memory-heavy
Windows applications before a run, and profile/reduce the brain's resident memory while preserving its
grounding and verification requests. If the full stack still falls below 0.30 with more host headroom,
profile the Gazebo process, stereo-depth rate and CPU affinity. Do not disable Florence in the intended
workflow or weaken the watchdog threshold.

### Remaining work

1. Keep live runs headless (`GUI=0`) and close memory-heavy Windows applications before launch. Profile the
   brain's resident memory and reduce it without removing active grounding/verification. Repeat the bounded
   full-stack run and compare memory headroom with the no-brain baseline.
2. If added headroom does not clear the RTF floor, correlate `resources.csv`, `gpu_dmon.log`, `cpu_vmstat.log`,
   `gz_stats.csv`, and `watchdog.log`; measure Gazebo and stereo-depth rates before changing camera rates,
   CPU affinity, or watchdog limits. Keep the existing 0.30 RTF abort.
3. After a measured performance improvement, rerun the bounded live
   workflow and require sustained RTF above the threshold before assessing the mission.
4. Once the simulator sustains the required speed, inspect detector/depth pairing (`cloud=true`),
   tracker stability, relay objectives, navigation acknowledgments and director completion. The earlier
   150 ms depth-pairing issue remains a follow-on risk and was not settled by this short live run.

The communication and startup-gating blockers are resolved. The current blocker is simulation
throughput, followed by unverified end-to-end mission behavior.

## Likely follow-on blockers after PX4 telemetry is restored

These are risks to check in order, not confirmed failures:

| Priority | Risk | Evidence and why it may fail | Check before a scored flight |
|---|---|---|---|
| High | Tracker depth pairing and stable following | The latest live retest emitted tracker estimates and reached takeoff, but ended after about five seconds when the RTF watchdog fired. It did not run long enough to establish reliable `cloud=true` pairing or stable target identity. | After RTF is stable, inspect the tracker's paired-cloud and estimate counts, target identity, relay goals and director phases. Recheck the measured 150 ms pairing deadline. |
| High | Full VLA simulation throughput is below the watchdog floor | The Florence headless run aborted at RTF 0.30 after about 20 seconds; the otherwise similar no-brain run completed 30 seconds with a low sample of 0.33. Florence's resident memory is a likely contributor, not yet proven as the sole cause. | Keep the run headless, free Windows memory, and profile/reduce Florence memory while retaining grounding and verification. Keep the abort floor unchanged and rerun the full stack before mission validation. |
| Medium | PX4/nav readiness still needs in-flight confirmation | The ground readiness gate now observes PX4 attitude, depth, nav state/health and live tracker data before releasing takeoff. One short flight confirmed the release path, but not a stable estimator or completed mission. | In a sustained bounded flight, inspect navigation health, estimator state, tracker estimates and mission result after takeoff. |
| Medium | Prompt quoting can break natural-language input | `BRAIN_CMD` is interpolated into a `bash -c` string wrapped in single quotes. Prompts containing apostrophes or shell syntax may break quoting. | Pass the prompt as a safely quoted argument or environment value, then try a harmless prompt containing an apostrophe. |
| Medium | Natural-language prompts with shell characters fail to launch | `BRAIN_CMD` is interpolated into a `bash -c` string wrapped in single quotes. A prompt containing an apostrophe or shell syntax can break quoting; this affects normal natural-language inputs. | After PX4 works, test benign prompts containing apostrophes/quotes. Then pass the prompt as a safely quoted argument or environment value rather than interpolating it into shell source. |
| Medium | Actual mission target or detector output does not match scenario assumptions | Readiness only proves the detector and Florence initialized; the last run never took off, so it did not prove target detection, stable tracking, relay goal acceptance, or the director's completion conditions. | Use a short run to confirm the intended target class appears, tracker identity remains stable, relay accepts objectives, and the director reaches its expected phases before scoring a flight. |
| Low | Concurrent launch cleanup affects another simulation | The launcher expects exactly one simulation container, while its cleanup invokes the navigation repo's general `stop_sim.sh` and broad process-name cleanup. A second overlapping launch could make ownership ambiguous. | Keep one run at a time until cleanup has been shown to target only the current run/container. |

The present blocker is RTF below the watchdog floor. Once that is fixed, the biggest unknown is end-to-end mission behavior, particularly depth pairing, stable tracking, relay objectives, and director completion.

## Why not just add `GZ_RELAY`

Gazebo Transport's relay helps discovery across networks, but its documentation requires the peers' advertised data endpoints to be reachable in both directions. In this setup, topic discovery succeeds while WSL still receives no image payload; setting `GZ_RELAY=192.168.65.6` did not change that. The container-local perception plan avoids relying on those cross-network Gazebo data endpoints.
