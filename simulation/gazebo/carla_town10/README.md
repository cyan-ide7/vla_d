CARLA Town10 road network for Gazebo

This package converts the OpenDRIVE driving-lane geometry from the local CARLA 0.9.15 Town10HD_Opt.xodr into a static OBJ mesh and Gazebo SDF model/world. It is generated from the installed CARLA files; it is not an export of the Unreal buildings or props.

Regenerate on Windows:
"C:\Users\cyani\venvs\carla015\Scripts\python.exe" simulation\gazebo\carla_town10\xodr_to_gazebo.py --xodr "C:\Simulators\CARLA_0.9.15\WindowsNoEditor\CarlaUE4\Content\Carla\Maps\OpenDrive\Town10HD_Opt.xodr" --out "simulation\gazebo\carla_town10" --step 1.0

Open in Gazebo Sim inside WSL after Gazebo is installed. For a repository mounted at /mnt/c/Users/cyani/Desktop/Middleware:
export GZ_SIM_RESOURCE_PATH="/mnt/c/Users/cyani/Desktop/Middleware/simulation/gazebo/carla_town10/models:$GZ_SIM_RESOURCE_PATH"
gz sim /mnt/c/Users/cyani/Desktop/Middleware/simulation/gazebo/carla_town10/worlds/carla_town10_road_network.sdf

Scope and limitations:
- Includes static drivable-lane surfaces, sampled every 1 metre, with elevation profile.
- Does not include CARLA Unreal buildings, sidewalks/curbs, props, detailed textures/road markings, traffic signals, vehicles, or pedestrians.
- Superelevation/crossfall and plan-view geometry other than lines and arcs are not handled.
- CARLA .pcd files are point clouds and are not consumed by this mesh converter.
- CARLA identifies its own assets as CC-BY; retain attribution and verify third-party asset terms before redistribution.
