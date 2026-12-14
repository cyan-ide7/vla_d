#!/usr/bin/env bash
# Start a persistent, isolated stock PX4 SITL + Gazebo x500 baseline in Docker.
# This does not start Middleware, ROS relays, missions, or the VLA flight launcher.
set -euo pipefail

image="${PX4_SITL_IMAGE:-px4io/px4-sitl-gazebo:latest}"
container="middleware-px4-sitl-smoke"

if ! command -v docker >/dev/null 2>&1; then
  echo "Docker CLI is not available in this WSL distribution. Check Docker Desktop WSL integration." >&2
  exit 2
fi
if ! docker info >/dev/null 2>&1; then
  echo "Docker Desktop is not reachable from WSL. Start Docker Desktop and check WSL integration." >&2
  exit 2
fi

status="$(docker inspect --format '{{.State.Status}}' "$container" 2>/dev/null || true)"
if [ "$status" = running ]; then
  echo "PX4 baseline is already running as '$container'."
  docker ps --filter "name=^/${container}$" --format 'table {{.Names}}\t{{.Status}}\t{{.Image}}'
  exit 0
elif [ -n "$status" ]; then
  docker rm "$container" >/dev/null
fi

cat <<EOF
Starting stock PX4 SITL + Gazebo x500 in a persistent background container.
Image: $image
View output: docker logs -f $container
Stop: docker stop $container
This is a PX4 baseline only, not the Middleware VLA pipeline.
EOF

docker run --detach --interactive --tty --rm \
  --name "$container" \
  --env HEADLESS=1 \
  --env PX4_SIM_MODEL=gz_x500 \
  "$image"