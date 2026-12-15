#!/bin/sh
# Run a single example on loopback. Reserve a separate ROS domain per run.
set -eu
here=$(cd "$(dirname "$0")" && pwd -P)
root=$(cd "$here/../.." && pwd -P)
prefix=${LAUNCH_NEXT_PREFIX:-"$here/.pixi/envs/default"}
bin="$root/target/release/launch-next"
export AMENT_PREFIX_PATH="$prefix" ROS_DISTRO=lyrical ROS_VERSION=2
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-189}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers AddLocalhost="true"/></Discovery></Domain></CycloneDDS>'
export DYLD_FALLBACK_LIBRARY_PATH="$prefix/lib:/usr/lib"
overlay="$root/target/lyrical-rcutils/install/lib"
if test -f "$overlay/librcutils.dylib"; then
    export DYLD_LIBRARY_PATH="$overlay"
fi
mode=${1:-}
if test "$#" -gt 0; then shift; fi
action=run
case "${1:-}" in
  plan|check|run) action=$1; shift ;;
esac
case "$mode" in
  probe) exec "$prefix/bin/python" "$here/probe.py" "$@" ;;
  panda) set -- --demo panda "$@" ;;
  nav2)
    bringup=${NAV2_BRINGUP:-"$root/../navigation2/nav2_bringup"}
    set -- --demo nav2 --share "nav2_bringup=$bringup" "$@" ;;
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
