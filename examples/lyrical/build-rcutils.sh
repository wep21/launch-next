#!/bin/sh
# Optional, process-local workaround for macOS plugin teardown in ROS 2 Lyrical.
# Build a private overlay. Never overwrite libraries in the ROS installation.
set -eu
test "$(uname -s)" = Darwin || { echo "This workaround is for macOS only" >&2; exit 1; }
here=$(cd "$(dirname "$0")" && pwd -P)
prefix=${LAUNCH_NEXT_PREFIX:-"$here/.pixi/envs/default"}
grep -q '<version>7.1.3</version>' "$prefix/share/rcutils/package.xml" || {
    echo "This build requires the Lyrical rcutils 7.1.3 environment" >&2
    exit 1
}
out=$(cd "$here/../.." && pwd -P)/target/lyrical-rcutils
mkdir -p "$out"
cd "$out"
export PATH="$prefix/bin:$PATH"
export AMENT_PREFIX_PATH="$prefix" CMAKE_PREFIX_PATH="$prefix"
export ROS_DISTRO=lyrical ROS_VERSION=2 PYTHONDONTWRITEBYTECODE=1
if ! test -f rcutils.tar.gz; then
    curl -fsSL --retry 2 https://github.com/ros2-gbp/rcutils-release/archive/refs/tags/release/lyrical/rcutils/7.1.3-1.tar.gz -o rcutils.tar.gz
fi
echo '7bb2946fa54b1c5bd496aa7f034155639a2cacb64bdfafbcc808213e09daa5e2  rcutils.tar.gz' | shasum -a 256 -c -
mkdir -p src
tar -xzf rcutils.tar.gz --strip-components=1 -C src
# Keep C++ plugin code mapped until the last ROS owner is destroyed at exit.
sed -i '' 's/dlopen(library_path, RTLD_LAZY);/dlopen(library_path, RTLD_LAZY | RTLD_NODELETE);/' src/src/shared_library.c
grep -q 'dlopen(library_path, RTLD_LAZY | RTLD_NODELETE)' src/src/shared_library.c
cmake -S src -B build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$out/install" -DPython3_EXECUTABLE="$prefix/bin/python"
cmake --build build --parallel 4
cmake --install build
