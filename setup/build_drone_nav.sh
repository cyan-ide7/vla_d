#!/usr/bin/env bash
# Builds the drone side the final configuration flew on:
#   1. fetches the upstream repo at its base commit 00e837d7 into $VLA_NAV,
#   2. applies the vertical-safety, VLA runtime mount, XRCE endpoint, and mission-start gate patches,
#   3. checks the result is exactly the pinned, reproducible VLA tree, else stops,
#   4. copies this release's test world into $VLA_NAV/test_worlds/vla_follow (the container sees only $VLA_NAV),
#   5. runs the repo's own ./scripts/bootstrap.sh --no-run: dev image (if absent), PX4 v1.17.0 + px4_sitl,
#      the colcon build and the Urban environment assets, all inside the container. Nothing is flown.
# Safe to run again: an existing $VLA_NAV is re-checked, not re-cloned.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${VLA_NAV:?source setup/env.sh first}"
UPSTREAM=https://github.com/formiat/px4-ros2-drone-nav.git
BASE=00e837d72efafe15003919c42c15119911edfcf7
TREE=3a1f987676e48c47ddb5160a9cd57005399f04e3  # vertical safety + VLA mounts + dynamic XRCE endpoint + takeoff gate

if [ ! -d "$VLA_NAV/.git" ]; then
  git init -q "$VLA_NAV"
  git -C "$VLA_NAV" remote add origin "$UPSTREAM"
  git -C "$VLA_NAV" fetch -q --depth 1 origin "$BASE"
  git -C "$VLA_NAV" checkout -q -b vla/vertical-safety FETCH_HEAD
  git -C "$VLA_NAV" apply --index "$here/drone_nav/vertical_safety.patch"
  git -C "$VLA_NAV" apply --index "$here/drone_nav/vla_container_mounts.patch"
  git -C "$VLA_NAV" apply --index "$here/drone_nav/xrce_container_ip.patch"
  git -C "$VLA_NAV" apply --index "$here/drone_nav/mission_start_gate.patch"
fi
tree=$(git -C "$VLA_NAV" write-tree)
if [ "$tree" != "$TREE" ]; then
  echo "STOP: $VLA_NAV tree is $tree, expected $TREE (safety/network patch + VLA runtime mounts). Not building." >&2
  exit 1
fi
echo "tree OK: $tree (base $BASE + safety, VLA mounts, dynamic XRCE endpoint, and takeoff gate patches)"

mkdir -p "$VLA_NAV/test_worlds/vla_follow"
cp -a "$here/test_worlds/vla_follow/." "$VLA_NAV/test_worlds/vla_follow/"
grep -qx '/test_worlds/' "$VLA_NAV/.git/info/exclude" || echo '/test_worlds/' >> "$VLA_NAV/.git/info/exclude"
echo "test world copied to $VLA_NAV/test_worlds/vla_follow"

cd "$VLA_NAV"
# The planner build compiles ~1.2 GB per job; colcon's default (CPUs + 2 jobs) runs a 16 GB machine out of memory.
# Build it first with BUILD_JOBS jobs (default 6); bootstrap.sh's own build step then finds it up to date.
JOBS=${BUILD_JOBS:-6}
docker image inspect "${DRONE_GAZEBO_DEV_IMAGE:-drone-gazebo-dev:latest}" > /dev/null 2>&1 || ./scripts/build_dev_image.sh
./scripts/container_run.sh bash -c "MAKEFLAGS=-j$JOBS make build"
./scripts/bootstrap.sh --no-run
