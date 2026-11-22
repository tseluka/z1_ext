#!/usr/bin/env bash
# Rebuild z1_studio/assets (model.json + meshes/*.z1m) from the robot description.
# Run on the Linux host with the z1sim container running (see todo_sim.md):
#
#     z1_studio/tools/flatten_urdf.sh
#
# xacro and unitree_ros' z1_description meshes only exist in the container, so the URDF is
# flattened there; the bake itself runs on the host (python3 + numpy).
# Re-run after changing z1_ext_gazebo/urdf/*.xacro or the rail meshes, and commit the result.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
repo="$(cd "$here/.." && pwd)"
container="${Z1_CONTAINER:-z1sim}"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

docker exec "$container" bash -c \
  'source /root/catkin_ws/devel/setup.bash &&
   xacro $(rospack find z1_ext_gazebo)/urdf/z1_on_rail.xacro UnitreeGripper:=true' > "$work/z1_on_rail.urdf"
desc="$(docker exec "$container" bash -c 'source /root/catkin_ws/devel/setup.bash && rospack find z1_description')"
docker cp "$container:$desc/meshes/visual/." "$work/dae/"

python3 "$here/tools/bake_model.py" "$work/z1_on_rail.urdf" "$work/dae" \
  "$repo/z1_ext_gazebo/meshes" "$here/assets"
