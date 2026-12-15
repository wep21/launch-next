#!/bin/sh
# Run a single example on loopback. Reserve a separate ROS domain per run.
set -eu
here=$(cd "$(dirname "$0")" && pwd -P)
root=$(cd "$here/../.." && pwd -P)
_launch_next_dir=$here
. "$here/setup.sh"
bin="$root/target/release/launch-next"
mode=${1:-}
if test "$#" -gt 0; then shift; fi
action=run
case "${1:-}" in
  plan|check|run) action=$1; shift ;;
esac
case "$mode" in
  probe) exec "$AMENT_PREFIX_PATH/bin/python" "$here/probe.py" "$@" ;;
  panda|nav2) set -- --demo "$mode" "$@" ;;
  autoware)
    core=${AUTOWARE_CORE:-"$root/../autoware_core"}
    set -- --share "autoware_mission_planner=$core/planning/autoware_mission_planner" \
      --share "autoware_downsample_filters=$core/sensing/autoware_downsample_filters" \
      "$root/examples/autoware.launch.xml" \
      "vehicle_info:=$core/description/autoware_sample_vehicle_description/config/vehicle_info.param.yaml" "$@" ;;
  components) set -- "$root/examples/components.launch.xml" "$@" ;;
  *) echo "usage: $0 panda|nav2|autoware|components [run|plan|check] [launch options]" >&2; exit 2 ;;
esac
exec "$bin" "$action" --grace 5 "$@"
