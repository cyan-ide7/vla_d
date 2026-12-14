# Urban scene setup sanity check — 2026-12-04

Read-only inventory of the Windows project, WSL Ubuntu and Docker Desktop. No files, images, containers, volumes or WSL distributions were deleted.

## Windows locations

| Item | Path | Check |
| --- | --- | --- |
| Middleware project | `C:\Users\cyani\Desktop\Middleware` | Git checkout `main`; existing modifications/untracked files were left untouched |
| CARLA 0.9.15 runtime | `C:\Simulators\CARLA_0.9.15\WindowsNoEditor` | `CarlaUE4.exe`, `PythonAPI\examples\generate_traffic.py`, `PythonAPI\util\config.py` present |
| CARLA Python client | `C:\Users\cyani\venvs\carla015` | Not created yet |
| Windows model weights | `C:\Users\cyani\Desktop\Middleware\weights` | Both model files present |
| MuJoCo environment | `C:\Users\cyani\venvs\mujoco` | Present |
| Separate MuJoCo scene checkout | `C:\Users\cyani\Desktop\nerv-assets` | Present; unrelated to CARLA traffic scene |
| Previous CARLA source path | `C:\Users\cyani\Desktop\Middleware\carla-0.9.15` | Absent at check time |

CARLA was not running during the inventory and ports 2000/2001 had no listener. To start it, use the runtime root above and `CarlaUE4.exe`.

## WSL Ubuntu

- Registered WSL distributions: `Ubuntu` and `docker-desktop`. `docker-desktop` is Docker Desktop's managed support distribution; leave it managed by Docker Desktop and do not unregister it manually.
- Ubuntu home: `/home/cyanide`.
- WSL VLA Git checkout: `/home/cyanide/VLA/scratch/vla_perception`, 383 MB, clean `main...origin/main`.
- Model weights are in `data/weights`: `stock/yolov8s-worldv2.pt` (25,923,032 bytes) and `clip/ViT-B-32.pt` (353,976,522 bytes). Their SHA-256 hashes match the same-named files in the Windows `Middleware\weights` folder exactly, so these are duplicate copies (~380 MB total).
- `/home/cyanide/src/linux` and `/home/cyanide/VLA/reference/px4-ros2-drone-nav` are absent.
- WSL root filesystem: 1007 GB total, about 944 GB available at check time.

## Docker Desktop

Docker Desktop was started in the background for this read-only inventory. The daemon responded.

- Containers: none (running or stopped).
- Images: `px4io/px4-sitl-gazebo:latest`, 3.02 GB, unused.
- Volumes: none.
- Build cache: 112 records, 21.38 GB, reported fully reclaimable.

## Cleanup decision

No WSL project folder needs cleanup: the old Linux source and old PX4 reference checkout are already absent. Keep the WSL VLA checkout and weights because they are inputs needed by the project. Keep the duplicate Windows weights for now as a fallback until the WSL pipeline is confirmed; removing the Windows copies later would save about 380 MB. Keep `docker-desktop`; Docker Desktop manages it. Keep the PX4/Gazebo image for the later flight-simulation phase. The build cache is technically reclaimable, but leave it for now because it may speed up later image builds; pruning it would force those layers to be downloaded or rebuilt. The MuJoCo `nerv-assets` checkout is separate and only about a prior scene experiment; keep it until the CARLA scene is working and the MuJoCo scene is no longer wanted.

No Docker prune, WSL unregister, or project deletion was performed.


