# Source in Bash or Zsh to use the isolated Lyrical examples in this shell.
# demo.sh also sources this file under /bin/sh with the directory provided.
if [ -n "${_launch_next_dir:-}" ]; then
    _launch_next_setup="$_launch_next_dir/setup.sh"
elif [ -n "${ZSH_VERSION:-}" ]; then
    _launch_next_setup=${(%):-%x}
elif [ -n "${BASH_VERSION:-}" ]; then
    _launch_next_setup=${BASH_SOURCE[0]}
else
    echo 'Source setup.sh with Bash or Zsh.' >&2
    return 1
fi
_launch_next_dir=$(cd "$(dirname "$_launch_next_setup")" && pwd -P)
_launch_next_root=$(cd "$_launch_next_dir/../.." && pwd -P)
_launch_next_prefix=${LAUNCH_NEXT_PREFIX:-"$_launch_next_dir/.pixi/envs/default"}
if ! test -d "$_launch_next_prefix/share/ament_index"; then
    echo "Run pixi install --manifest-path $_launch_next_dir/pixi.toml first." >&2
    unset _launch_next_setup _launch_next_dir _launch_next_root _launch_next_prefix
    return 1
fi
export AMENT_PREFIX_PATH="$_launch_next_prefix" ROS_DISTRO=lyrical ROS_VERSION=2
export PATH="$_launch_next_root/target/release:$_launch_next_prefix/bin:$PATH"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-189}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers AddLocalhost="true"/></Discovery></Domain></CycloneDDS>'
export DYLD_FALLBACK_LIBRARY_PATH="$_launch_next_prefix/lib:/usr/lib"
_launch_next_overlay="$_launch_next_root/target/lyrical-rcutils/install/lib"
if test -f "$_launch_next_overlay/librcutils.dylib"; then
    export DYLD_LIBRARY_PATH="$_launch_next_overlay"
fi
if test -d "$_launch_next_root/../navigation2/nav2_bringup"; then
    export NAV2_BRINGUP=${NAV2_BRINGUP:-"$_launch_next_root/../navigation2/nav2_bringup"}
fi
if test -d "$_launch_next_root/../autoware_core"; then
    export AUTOWARE_CORE=${AUTOWARE_CORE:-"$_launch_next_root/../autoware_core"}
fi
unset _launch_next_setup _launch_next_dir _launch_next_root _launch_next_prefix _launch_next_overlay
