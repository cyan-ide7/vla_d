# VLA Middleware: follow a car with a drone by a spoken-style command (simulation)

A drone in Gazebo is told "follow the red car". A detector (YOLO-World fine-tuned on VisDrone) and a vision-language
model (Florence-2-base) find the car in the drone's camera, a tracker keeps its position, and a relay sends follow
goals to the drone's own planner (PX4 + ROS 2, the `px4-ros2-drone-nav` repo with a vertical-safety patch).

This repository holds only what is needed to build and fly the final configuration (checkpoint 2) in simulation.
Model weights, logs, recordings and the development history are not included.

**How to run it: [RUN.md](RUN.md).**

| folder | what |
|---|---|
| `code/` | the launcher (`fly_final.sh` -> `vla_flight.sh`) and the host programs it starts |
| `test_worlds/vla_follow/` | the test worlds (E7 course, crowd b), their models, the relay and its follow policy |
| `drone_nav/vertical_safety.patch` | the drone-side change, applied to upstream `formiat/px4-ros2-drone-nav` at `00e837d7` |
| `setup/` | `env.sh`, `get_models.sh`, `build_drone_nav.sh`, the pinned Python requirements |
| `PATH_CHANGES.md` | every difference between the shipped files and the files that flew (paths only) |

Third-party content: Gazebo Fuel models "Hatchback red" and "Walking person" by Open Robotics (CC0-1.0) and recoloured
copies of them; Florence-2-base (MIT) and YOLO-World / Ultralytics (AGPL-3.0) are downloaded, not shipped.
