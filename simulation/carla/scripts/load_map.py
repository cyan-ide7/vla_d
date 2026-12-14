import argparse
import carla


def main():
    parser = argparse.ArgumentParser(description="Load and identify a CARLA map.")
    parser.add_argument("--map", default="Town03", help="CARLA map name, for example Town03")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    available = client.get_available_maps()
    requested = args.map.strip("/")
    matches = [name for name in available if name.rstrip("/").endswith("/" + requested) or name.rstrip("/") == requested]
    if not matches:
        print("Map not found. Available maps:")
        for name in available:
            print("  " + name)
        raise SystemExit(2)

    world = client.load_world(matches[0])
    print("Loaded map:", world.get_map().name)
    print("CARLA server:", args.host + ":" + str(args.port))
    print("Map source: CARLA server package's built-in map assets")


if __name__ == "__main__":
    main()
