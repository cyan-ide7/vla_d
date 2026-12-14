# Communication map and implementation status

**Status: co-location implementation applied and live smoke run completed.** The WSL-to-Docker
Gazebo Transport payload did not reach WSL subscribers, so consumers now run inside the simulation
container. Camera and depth delivery and software readiness were confirmed. The mission remains
blocked because PX4 supplied no usable estimator/attitude state, so the vehicle never took off.

## Changes completed

1. `setup/env.sh` now uses `model_weights/full_finetune.pt` in the Windows project as the default
   detector weights. The project and WSL data copies have matching SHA-256 hashes.
2. `drone_nav/vla_container_mounts.patch` adds a reproducible change to the Ubuntu navigation
   checkout's container runner: `/vla` (read-only source), `/vla_data` (read-only model data),
   `/vla_logs` (writable run logs), and both Python venvs (read-only).
3. `setup/build_drone_nav.sh` applies that patch for a fresh checkout and verifies tree
   `c3f6bced05e0d0aa3af2fabe5eada7535e301e30`.
4. `code/vla_flight.sh` runs the detector, optional Florence brain, ROS tracker, RTF logger,
   camera capture, and optional viewer inside the Gazebo container. Existing JSON/UDP and ROS
   contracts are preserved.
5. Static shell parsing passed. An ephemeral container confirmed the mounts, detector and Florence
   imports with CUDA, and ROS tracker imports.

**Verified in `comm_smoke_20261206_01`:** detector and Florence readiness, camera/depth stream, tracker,
relay, recorder, director startup, truth monitoring, and clean shutdown. **Still blocked:** PX4
estimator/attitude and navigation vehicle-state samples; no takeoff occurred in the 400-second wait.

The communications-only preflight passed. A bounded full run was attempted and failed at PX4
preflight rather than at camera transport. Focus the next step on PX4 estimator inputs and the
selected localization profile; rerun the full simulation after that path is understood.
The detailed evidence, cause assessment, and no-code diagnostic/fix sequence are recorded in
[BLOCKER_RESOLUTION.md](BLOCKER_RESOLUTION.md).

## Current data flow

```mermaid
flowchart LR
  G[Gazebo in Docker]
  D[YOLO detector in simulation container]
  B[Florence brain in simulation container]
  T[Tracker in simulation container]
  R[Relay in Docker]
  N[ROS 2 navigation / PX4 in Docker]
  M[Safety monitor in simulation container]

  G -->|Gazebo Transport: gz.msgs.Image| D
  G -->|Gazebo Transport: gz.msgs.Image| B
  G -->|Gazebo Transport: Pose_V| M
  G -->|ROS 2: PointCloud2 /stereo_depth/points| T
  R -->|UDP JSON pose :47811| T
  D -->|UDP JSON detections :47810| T
  T <-->|UDP JSON brain requests/replies :47813-47814| B
  T -->|UDP JSON target estimate :47812| R
  R <-->|ROS 2 state, attitude, health, objectives| N
```

## Interfaces found in the code

| Link | Current interface and expected data | Where it runs |
|---|---|---|
| Gazebo → detector | Gazebo Transport `gz.msgs.Image` on `/world/vla_follow_lit_01/model/x500_lidar_3d_0/link/stereo_tof_link/sensor/stereo_left/image`. Detector reads `header.stamp`, `width`, `height`, and raw `data`; its reshape assumes 3 bytes per pixel and RGB input. It runs YOLO at `imgsz=960`, `conf=0.25`, half precision, and warms up on 20 real frames. | Gazebo and detector in simulation container |
| Detector → tracker | UDP port `47810`, JSON record with `k=det`, simulation `stamp`, and `det` rows `[class, confidence, x1, y1, x2, y2]`; optional `hsv` descriptors. One output per processed frame. | Simulation container loopback |
| Gazebo → Florence brain | Same Gazebo Image topic. Brain caches timestamped frames (up to 60) and uses tracker requests to ground/verify candidates against the matching image. | Gazebo and brain in simulation container |
| Tracker ↔ brain | UDP JSON: tracker sends request kinds such as `ground_req`, `verify_req`, `gap_req`, and `cap_req` to brain port `47814`; brain replies to tracker port `47813`. Requests refer to simulation image stamps. | Simulation container loopback |
| Gazebo/ROS → tracker | ROS 2 `sensor_msgs/msg/PointCloud2` on `/stereo_depth/points`, using sensor-data QoS. Tracker filters points with intensity `1.0` and matches image/cloud stamps rounded to milliseconds. Its cloud/pose wait window is 150 ms. | ROS publisher and tracker in simulation container; cloud delivery was observed, but tracker had no pose for pairing |
| Relay → tracker | UDP JSON pose on port `47811`, made from ROS `VehicleNavigationState` (`/drone_city_nav/vehicle_state`) and PX4 `VehicleAttitude` (`/fmu/out/vehicle_attitude`). Includes simulation time, position, heading/quaternion, and validity. | Relay and tracker in simulation container; no state/attitude samples were available in the run |
| Tracker → relay | UDP JSON target estimate on port `47812` (target position/velocity, simulation stamp, track state, uncertainty and class). Tracker computes at 50 Hz and emits estimates about every third tick (~16.7 Hz before relay policy/throttling). | Simulation container loopback; no estimates were emitted because tracker had no pose |
| Relay ↔ navigation | ROS 2 `NavigationObjective`, navigation health, waypoint acknowledgement, vehicle state, and attitude topics. Relay publishes `/drone_city_nav/navigation_objective`; it is the only component that sends follow goals. | Docker |
| Safety monitor | Gazebo Transport `gz.msgs.Pose_V` on `/world/vla_follow_lit_01/dynamic_pose/info`, plus shared flight logs/files. | Monitor and Gazebo in simulation container |
| RTF logger | Gazebo Transport world statistics on `/world/vla_follow_lit_01/stats`. | Logger and Gazebo in simulation container |
| Capture/viewer | Both also subscribe directly to the Gazebo camera topic; the viewer is display-only, while capture stores JPEGs and timestamps. | Simulation container (viewer optional/headless by default) |

## Bottleneck and compatibility findings

- The original failure was the cross-boundary Gazebo camera payload: WSL could discover the topic but received no image payload. The co-located implementation bypasses that route; the live run confirmed camera frames reach perception inside the simulation container.
- ROS does not automatically bridge the current Gazebo Transport subscription. The project uses Gazebo Transport for images and truth poses, ROS 2 for depth/navigation topics, and UDP JSON for detector, tracker, brain, and relay links.
- `ros_gz_bridge` supports conversion between Gazebo `gz.msgs.Image` and ROS `sensor_msgs/msg/Image`, so it is a valid adapter candidate. The conversion handles message type compatibility; ROS 2 discovery and user-data packets still need a working Docker/WSL network path. Docker Desktop host networking provides TCP/UDP host access, but that alone did not deliver the current Gazebo image stream. [ROS-Gazebo bridge examples](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/README.md), [Docker host networking limitations](https://docs.docker.com/engine/network/drivers/host/)
- The code does **not** establish a fixed camera resolution or publish rate. Record actual `width`, `height`, encoding/pixel format, `step`, message stamp, and receive rate from the live image messages before choosing compression or queue settings. Raw RGB bandwidth is `width × height × 3 × frames/second`; the earlier 228 MB CLI output was verbose protobuf text and is not a valid raw-bandwidth measurement.
- Time alignment matters: detector and brain refer to Gazebo simulation stamps; tracker pairs detections with pose and depth by those stamps and waits up to 150 ms for associated data. An adapter must preserve stamps and encoding, avoid stale unbounded queues, and report dropped frames/latency.
- The current co-located setup uses loopback UDP inside the simulation container. The live run found the next blocker upstream of tracking: PX4 emitted no attitude samples, and navigation published no vehicle state, leaving the relay without pose input.
- Each inference has a bounded latest-frame queue (old frames are dropped rather than allowed to accumulate). Preserve that behavior. Detector latency, frame drops, detector output age, and simulator real-time factor are the key speed measurements.

## Original plan and updated next step

1. The initial communications smoke run has been completed and documented above. It confirmed camera/depth delivery and component startup, but found no PX4 attitude or navigation vehicle-state samples.

2. The camera bridge experiment is no longer the next step: the perception processes now run alongside Gazebo, and the camera stream is confirmed there. Investigate PX4 SITL estimator prerequisites and the configured localization profile / odometry source first.

3. After PX4 state is available, verify timestamped pose-to-cloud association in the tracker and require nonzero accepted detections and estimates before another scored flight.

4. **Check every downstream channel.** Verify the existing WSL tracker can receive the relay pose and detector JSON, and that the Docker relay receives tracker estimates and brain responses. Verify the tracker still receives timestamp-matched depth clouds. Keep the current JSON schemas and ports unchanged for the first adapter trial so a failure is easy to localize.

5. **Only after the smoke checks pass, implement the smallest adapter change.** Preferred first candidate: bridge the Gazebo image to ROS in Docker and switch only image-consuming WSL clients (detector, brain, capture, viewer) to ROS Image subscriptions. Keep the tracker, relay, and existing UDP JSON contracts unchanged. If DDS image delivery cannot be made reliable, stop and compare a single explicit TCP image gateway against moving the perception/tracker processes into Docker; do not add both paths at once.

6. The next full run should follow only after PX4 estimator/state topics and tracker pose/cloud pairing pass a bounded no-flight check. Then run the documented check flight with a new label and require clean shutdown and no remaining containers.

## Decision

An adapter is feasible, but ROS is not a magic transport switch. First prove that a ROS Image subscriber in WSL can receive the bridged image payload and that the existing UDP/ROS links work in both directions. If that fails, use co-location in Docker as the fallback because it avoids this cross-boundary data path.
