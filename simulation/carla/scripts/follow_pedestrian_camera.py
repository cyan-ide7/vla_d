"""Move a CARLA RGB camera as a simple aerial follow rig.

This is a kinematic camera rig for scene/perception prototyping. It is not a
visible drone mesh and does not simulate rotor forces, inertia, or PX4 flight.
"""
import argparse
import math
import os

import carla


def choose_target(world, requested_id):
    actors = world.get_actors()
    if requested_id is not None:
        actor = actors.find(requested_id)
        if actor is None or not actor.type_id.startswith("walker.pedestrian."):
            raise RuntimeError("Target ID %s is not a live pedestrian." % requested_id)
        return actor

    walkers = sorted(actors.filter("walker.pedestrian.*"), key=lambda actor: actor.id)
    if not walkers:
        raise RuntimeError(
            "No pedestrians found. Start generate_traffic.py with walkers first."
        )
    return walkers[0]


def camera_pose_for_target(target, behind, height):
    target_transform = target.get_transform()
    target_location = target_transform.location
    forward = target_transform.get_forward_vector()
    camera_location = carla.Location(
        x=target_location.x - forward.x * behind,
        y=target_location.y - forward.y * behind,
        z=target_location.z + height,
    )

    dx = target_location.x - camera_location.x
    dy = target_location.y - camera_location.y
    dz = target_location.z - camera_location.z
    yaw = math.degrees(math.atan2(dy, dx))
    pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    return carla.Transform(camera_location, carla.Rotation(pitch=pitch, yaw=yaw))


def main():
    parser = argparse.ArgumentParser(
        description="Follow a CARLA pedestrian with a moving aerial RGB camera rig."
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--target-id", type=int, help="Use a specific pedestrian actor ID")
    parser.add_argument("--behind", type=float, default=6.0, help="Meters behind pedestrian")
    parser.add_argument("--height", type=float, default=12.0, help="Meters above pedestrian")
    parser.add_argument("--output", default="simulation/carla/recordings/drone_rgb")
    args = parser.parse_args()

    output_dir = os.path.abspath(args.output)
    os.makedirs(output_dir, exist_ok=True)

    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.get_world()
    target = choose_target(world, args.target_id)
    target_id = target.id

    blueprint_library = world.get_blueprint_library()
    camera_bp = blueprint_library.find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", "640")
    camera_bp.set_attribute("image_size_y", "360")
    camera_bp.set_attribute("fov", "90")
    camera_bp.set_attribute("sensor_tick", "0.1")

    camera = world.spawn_actor(camera_bp, camera_pose_for_target(target, args.behind, args.height))
    camera.listen(
        lambda image: image.save_to_disk(
            os.path.join(output_dir, "%06d.png" % image.frame)
        )
    )

    print("Map:", world.get_map().name)
    print("Following pedestrian actor ID:", target_id)
    print("RGB frames:", output_dir)
    print("Camera rig: %.1f m behind, %.1f m above target" % (args.behind, args.height))
    print("This rig is kinematic; press Ctrl+C to stop.")

    try:
        while True:
            world.wait_for_tick()
            target = world.get_actor(target_id)
            if target is None or not target.is_alive:
                print("Target pedestrian is no longer in the world; stopping.")
                break

            camera_pose = camera_pose_for_target(target, args.behind, args.height)
            camera.set_transform(camera_pose)
            world.debug.draw_point(
                camera_pose.location,
                size=0.25,
                color=carla.Color(0, 255, 255),
                life_time=0.2,
            )
            world.debug.draw_line(
                camera_pose.location,
                target.get_location(),
                thickness=0.04,
                color=carla.Color(255, 220, 0),
                life_time=0.2,
            )
    except KeyboardInterrupt:
        print("Stopping camera rig.")
    finally:
        camera.stop()
        camera.destroy()


if __name__ == "__main__":
    main()
