#!/usr/bin/env bash
# Builds the drone side the final configuration flew on:
#   1. fetches the upstream repo at its base commit 00e837d7 into $VLA_NAV,
#   2. applies drone_nav/vertical_safety.patch (= git diff 00e837d7 a561f3e9, the vertical-safety branch),
#   3. checks the result is exactly the flown tree (tree hash of a561f3e9), else stops,
#   4. copies this release's test world into $VLA_NAV/test_worlds/vla_follow (the container sees only $VLA_NAV),
#   5. runs the repo's own ./scripts/bootstrap.sh --no-run: dev image (if absent), PX4 v1.17.0 + px4_sitl,
#      the colcon build and the Urban environment assets, all inside the container. Nothing is flown.
# Safe to run again: an existing $VLA_NAV is re-checked, not re-cloned.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${VLA_NAV:?source setup/env.sh first}"
UPSTREAM=https://github.com/formiat/px4-ros2-drone-nav.git
BASE=00e837d72efafe15003919c42c15119911edfcf7
TREE=52f69c2609a6ab6fbd6f0e0ad730bb59311d3f87  # git rev-parse a561f3e9^{tree}

if [ ! -d "$VLA_NAV/.git" ]; then
  git init -q "$VLA_NAV"
  git -C "$VLA_NAV" remote add origin "$UPSTREAM"
  git -C "$VLA_NAV" fetch -q --depth 1 origin "$BASE"
  git -C "$VLA_NAV" checkout -q -b vla/vertical-safety FETCH_HEAD
  git -C "$VLA_NAV" apply --index "$here/drone_nav/vertical_safety.patch"
fi
tree=$(git -C "$VLA_NAV" write-tree)
if [ "$tree" != "$TREE" ]; then
  echo "STOP: $VLA_NAV tree is $tree, expected $TREE (a561f3e9). Not building." >&2
  exit 1
fi
echo "tree OK: $tree = a561f3e9 (base $BASE + vertical_safety.patch)"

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
