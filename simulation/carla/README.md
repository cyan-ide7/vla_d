# CARLA urban intersection starter

## Verified setup locations (2026-12-04)

- Middleware checkout: `C:\Users\cyani\Desktop\Middleware`
- Runnable CARLA 0.9.15 package root: `C:\Simulators\CARLA_0.9.15\WindowsNoEditor`
- CARLA server executable: `C:\Simulators\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe`
- CARLA traffic example: `C:\Simulators\CARLA_0.9.15\WindowsNoEditor\PythonAPI\examples\generate_traffic.py`
- MuJoCo Python environment: `C:\Users\cyani\venvs\mujoco`
- Separate MuJoCo scene checkout: `C:\Users\cyani\Desktop\nerv-assets`
- WSL VLA checkout: `/home/cyanide/VLA/scratch/vla_perception`

The previously reported `C:\Users\cyani\Desktop\Middleware\carla-0.9.15` source folder is currently absent. The runnable CARLA package is in `C:\Simulators`; it is separate from this Middleware Git checkout.

The current map was not queried during the inventory. CARLA 0.9.15 normally starts on Town10HD; the Python client can print the exact active map and available map list. Town03 has large junctions and a roundabout; Town05 has grid streets and cross junctions. Town03 is the first scenario configured here.

## Folders in this repository

- `scripts\load_map.py`: connects to a running CARLA server, loads the requested map, and prints the loaded map name.
- `scenarios\urban_intersection\scenario.json`: source of truth for the initial scenario name, map and actor counts.
- `assets\`: record each added asset's source, author and license here.
- `recordings\`: generated sensor outputs; ignored by Git.

CARLA's maps and actor blueprints come from the separate packaged installation. Do not copy the large CARLA package into this repository.

## Python client setup (Command Prompt)

CARLA 0.9.15 includes a Python 3.7 wheel in its `PythonAPI\carla\dist` folder. This PC's Python 3.10 is available at the path below; install the matching CARLA 0.9.15 Python 3.10 wheel from PyPI into an isolated environment:

```cmd
"C:\Users\cyani\AppData\Local\Programs\Python\Python310\python.exe" -m venv "C:\Users\cyani\venvs\carla015"
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" -m pip install --upgrade pip
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" -m pip install carla==0.9.15
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" -c "import carla; print('CARLA Python API:', carla.__file__)"
```

The Python client version must match the server version. CARLA 0.9.15 has a CPython 3.10 Windows wheel on PyPI. The local `dist` wheel found in the package is CPython 3.7 and is not the wheel to install into Python 3.10.

## Run the known scene

**Terminal 1 — start CARLA's graphical server:**

```cmd
cd /d C:\Simulators\CARLA_0.9.15\WindowsNoEditor
CarlaUE4.exe -windowed -ResX=1600 -ResY=900
```

**Terminal 2 — explicitly load and identify Town03:**

```cmd
cd /d C:\Users\cyani\Desktop\Middleware
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" simulation\carla\scripts\load_map.py --map Town03
```

**Terminal 3 — add moving vehicles and pedestrians to the loaded map:**

```cmd
cd /d C:\Simulators\CARLA_0.9.15\WindowsNoEditor\PythonAPI\examples
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" generate_traffic.py --number-of-vehicles 20 --number-of-walkers 12
```

Keep the traffic process running while observing the CARLA window. Press Ctrl+C in Terminal 3 to stop the traffic client; close the CARLA window to stop the simulator.
**Terminal 4 — move a camera rig above one pedestrian:**

```cmd
cd /d C:\Users\cyani\Desktop\Middleware
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" simulation\carla\scripts\follow_pedestrian_camera.py --behind 6 --height 12
```

The script selects the first live pedestrian unless `--target-id` is provided. It moves a CARLA RGB camera behind and above that actor, saves 640×360 frames under `simulation\carla\recordings\drone_rgb`, and draws a marker and line in the spectator view. Keep Terminal 3 (`generate_traffic.py`) running while this script runs. Press Ctrl+C in Terminal 4 to stop the camera rig.

This is the first camera/perception prototype: the camera sensor moves through the city, but there is no visible quadcopter mesh or rotor/flight physics yet. The pedestrian position comes directly from CARLA as ground truth; a later tracking step can replace it with the VLA detection/estimated position. A visible drone model requires adding a drone asset to a custom CARLA build, while physical PX4 flight requires a flight model or simulator bridge.

## Current scope and next steps

This first pass establishes a named built-in urban map and moving background actors. It does not yet define a repeatable target pedestrian route or a drone. Next, add a controlled pedestrian route, pin timing and random seeds, add an aerial camera with RGB/depth/segmentation sensors, record timestamps and ground-truth target positions, then connect those messages to the Middleware pipeline. The existing Middleware code consumes Gazebo/ROS 2 data, so its CARLA connection will need an adapter.

## Related environment inventory

See [URBAN_SCENE_SANITY_CHECK_2026-12-04.md](../../../documents/reference/URBAN_SCENE_SANITY_CHECK_2026-12-04.md) for the Windows, WSL and Docker inventory and cleanup recommendations.

