# ROS 2 Lyrical examples

These headless examples use Rust for launch planning, supervision and component
requests. The ROS servers and plugins are external executables and shared
libraries. An optional Python client checks the running systems independently.

Use a private, unused ROS domain on a machine disconnected from real robots.
The examples provide fixed transforms and test data. The Autoware probe
publishes synthetic sensor messages. No probe requests trajectory execution,
navigation or vehicle control.

## Run with an existing ROS installation

Source the matching ROS environment. Install libclang and the development
packages for `rcl`, `composition_interfaces`, `rcl_interfaces`, `rosidl_runtime_c`
and `rcutils`. Rebuild the helper after switching ROS distributions. From the
repository root, build and select an unused domain.

```sh
cargo build --release --locked -p launch-next -p launch-next-ros
bin=target/release/launch-next
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=189
```

### MoveIt Panda

Generate the parameter files under `target/panda` after sourcing MoveIt.
Repeat this step when the model or ROS installation changes. The example
script `demo.sh panda` generates missing files automatically.

```sh
cargo run --locked --example panda_params
"$bin" check examples/lyrical/panda.launch.xml
"$bin" run --grace 5 examples/lyrical/panda.launch.xml
```

The plan starts `robot_state_publisher`, a static transform from `world` to
`panda_link0` and `move_group`. It uses the plain Panda URDF and SRDF from
`moveit_resources_panda_description` and `moveit_resources_panda_moveit_config`,
kinematics, joint limits, the simple controller manager configuration and OMPL.
With `moveit_ros_perception` installed it also configures the supplied point
cloud updater. The demo has no live sensor or controller. Trajectory execution
is disabled. Provide an explicit start state in planning requests. An optional
`rviz:=true` adds RViz when installed. The graphical session was not tested.

### Nav2

Use the Lyrical `navigation2` servers, including route, docking and following.
The default reads `nav2_bringup` from the ament index. A
[source checkout](https://github.com/ros-navigation/navigation2/tree/97507ab7615d4e1c129393823eee127f2e5f6bc8/nav2_bringup)
works when the package data is absent from the installation.

```sh
bringup=/path/to/navigation2/nav2_bringup
"$bin" run --grace 5 --share nav2_bringup="$bringup" examples/lyrical/nav2.launch.xml
# In a separate run, start each server as a process.
"$bin" run --grace 5 --share nav2_bringup="$bringup" examples/lyrical/nav2.launch.xml use_composition:=false
```

[nav2.launch.xml](nav2.launch.xml) includes [stationary_tf.launch.xml](stationary_tf.launch.xml)
and the upstream `nav2_bringup/launch/bringup_launch.py`. This starts the
localization and navigation lifecycle managers, AMCL, the map server and
the navigation servers. The example uses `params/nav2_params.yaml`,
`maps/tb3_sandbox.yaml`, wall time and a fixed pose at (−0.5, 0.5) in the
map frame. It provides no simulator, scan publisher or base driver.
Keepout and speed zone filters are disabled.
`params_file:=...`, `map:=...`, `graph:=...` and `autostart:=false` override
the inputs. The fixed pose and probe coordinates assume the supplied map.

### Autoware Core subset

Set `AUTOWARE_CORE` to the [tested source revision](https://github.com/autowarefoundation/autoware_core/tree/15a891d6b6f0939456b1b1b8c1b1159d708d5804).
Install the map projection loader, lanelet map loader, test utilities,
vehicle info utilities, Mission Planner and downsample filters.

```sh
export AUTOWARE_CORE=/path/to/autoware_core
"$bin" run --grace 5 \
  --share "autoware_mission_planner=$AUTOWARE_CORE/planning/autoware_mission_planner" \
  --share "autoware_downsample_filters=$AUTOWARE_CORE/sensing/autoware_downsample_filters" \
  examples/autoware.launch.xml \
  "vehicle_info:=$AUTOWARE_CORE/description/autoware_sample_vehicle_description/config/vehicle_info.param.yaml"
```

The [parent XML](../autoware.launch.xml) supplies a test Lanelet2 map and
projector, scopes the vehicle parameters and includes two unmodified upstream
XML files. The RoboStack 1.7.0 Mission Planner XML references an additional
`autoware_glog_component` absent from the tested installation. The selected
source revision avoids that dependency. Its `component_container_mt` logs
a deprecation warning on Lyrical. The planner waits for odometry until the
test client runs. Full `autoware.launch.xml` bringup, localization, vehicle
interfaces and driving are outside this example.

## Reproduce on Apple Silicon

The [Pixi environment](pixi.toml) targets macOS 15 or newer and includes the
ROS packages, Python 3.14 and build dependencies. Use Xcode, Rust 1.98 or
newer and Pixi. These commands assume the repository root and the two
source checkouts above. Neither checkout needs a build.

```sh
dir="$PWD/examples/lyrical"
pixi install --manifest-path "$dir/pixi.toml"
export AMENT_PREFIX_PATH="$dir/.pixi/envs/default"
export LIBCLANG_PATH="$(dirname "$(xcrun --find clang)")/../lib"
export BINDGEN_EXTRA_CLANG_ARGS="-isysroot $(xcrun --sdk macosx --show-sdk-path)"
cargo build --locked --release -p launch-next -p launch-next-ros
"$dir/build-rcutils.sh"
export NAV2_BRINGUP=/path/to/navigation2/nav2_bringup
export AUTOWARE_CORE=/path/to/autoware_core
export ROS_DOMAIN_ID=189
"$dir/demo.sh" nav2 check
"$dir/demo.sh" nav2 --timeout 120
```

On this Mac, stock ROS processes could segfault while tearing down dynamically
loaded C++ plugins after a successful planning request. Matching the package
build numbers alone did not resolve it. The optional
[overlay script](build-rcutils.sh) downloads the checksum-verified
[rcutils 7.1.3 source](https://github.com/ros2-gbp/rcutils-release/tree/release/lyrical/rcutils/7.1.3-1)
and adds `RTLD_NODELETE` to the plugin load call. The script builds under
`target/lyrical-rcutils` and leaves the original ROS installation intact.
[demo.sh](demo.sh) selects the overlay only for its child if present.
Loaded code stays mapped until process exit, which can increase memory use.
This workaround is specific to these macOS experiments.

The wrapper restricts Cyclone DDS to loopback with multicast disabled.
Set `LAUNCH_NEXT_PREFIX` to reuse another equivalent Pixi prefix. Sibling
checkouts named `navigation2` and `autoware_core` are detected by default.
The wrapper accepts `panda`, `nav2`, `autoware` or `components`, followed
by an optional `check`, `plan` or `run` and launch options. Stop each run
with Ctrl-C before starting another.

## ROS 2 CLI

The Pixi manifest includes the local `ros2launch-next` plugin. If your
environment predates the plugin, repeat `pixi install --manifest-path examples/lyrical/pixi.toml`.
After the build above, use a dedicated Bash or Zsh terminal at the repository
root. Sourcing [setup.sh](setup.sh) selects the example ROS environment,
loopback settings, release binaries and optional macOS overlay for this
shell. Close the terminal to leave it.

```sh
source examples/lyrical/setup.sh
ros2 launch-next examples/hello.launch.xml robot:=robot1
ros2 launch-next nav2_bringup navigation_launch.py -s
ros2 launch-next nav2_bringup navigation_launch.py autostart:=false
# Stop Nav2 with Ctrl-C before running another example.
cargo run --locked --example panda_params
ros2 launch-next examples/lyrical/panda.launch.xml --grace 5
```

The Nav2 CLI uses the sibling `navigation2/nav2_bringup` if present.
For another checkout set `NAV2_BRINGUP` to its package directory.
Explicit `--share` and `--prefix` options take precedence. The same
options work with the direct executable. The regular `ros2 launch`
command continues to use the upstream ROS launch implementation.

## Upstream Nav2 launch files

With the setup above, the CLI finds `navigation_launch.py` and
`bringup_launch.py` by package and basename and reads their actual contents
using Ruff. The tested revision declares 12 and 17 direct arguments,
respectively. The navigation-only file starts 11 servers plus a manager.
Selecting `use_composition:=true` on that file expects a running container.
The bringup file can start its own container and include localization.

To reproduce the stationary test, use three terminals at the repository
root with `source examples/lyrical/setup.sh` and the same unused ROS domain
in each. This example supplies a fixed pose explicitly. Normal package
launches do not add TF, select a map or insert a simulator.

```sh
# Terminal 1 supplies transforms for the example only.
ros2 launch-next examples/lyrical/stationary_tf.launch.xml
```

```sh
# Terminal 2 runs the upstream bringup using its own launch arguments.
ros2 launch-next nav2_bringup bringup_launch.py \
  map:="$NAV2_BRINGUP/maps/tb3_sandbox.yaml" \
  use_keepout_zones:=false use_speed_zones:=false --grace 6
```

```sh
# Terminal 3 checks lifecycle states and requests a path, without driving.
examples/lyrical/demo.sh probe nav2
```

Both lifecycle managers reported active nodes. The composed run loaded
15 components, including AMCL and the map server. The probe checked 12
managed nodes and received 79 poses. A separate run with
`use_composition:=false` returned the same path length. AMCL localization
accuracy was not tested. Lifecycle destructor warnings can appear on Ctrl-C.
To start both launch files in one command, run
`ros2 launch-next examples/lyrical/nav2.launch.xml --grace 6` in a fresh domain.

## Results and independent verification

In a second terminal with the same domain and prefix, run the matching
[probe](probe.py) while the example runs. Only the probe uses `rclpy`.
The measurements below come from one release build on macOS arm64.
Exact trajectory and path lengths may vary.

| First terminal | Second terminal | Observed result |
| --- | --- | --- |
| `examples/lyrical/demo.sh panda` | `examples/lyrical/demo.sh probe panda` | MoveIt 2.15.2 returned success and 14 trajectory points from `/plan_kinematic_path`. |
| `examples/lyrical/demo.sh nav2` | `examples/lyrical/demo.sh probe nav2` | Nav2 1.5.2 loaded 15 components. All 12 servers checked by the probe were active. `ComputePathToPose` returned 79 poses in `map`. |
| `examples/lyrical/demo.sh nav2 use_composition:=false` | `examples/lyrical/demo.sh probe nav2` | All 12 servers were active and the planner returned 79 poses. |
| `examples/lyrical/demo.sh autoware` | `examples/lyrical/demo.sh probe autoware` | The map was published, Mission Planner reached `UNSET` with stationary odometry and the voxel filter reduced three points to two. |

The probes send planning requests or synthetic test inputs only. They do
not evaluate physical robot behavior. The supervisor returned 130 after
SIGINT in all four runs. The overlay runs showed no child crashes. Nav2
still logged lifecycle and class loader warnings during SIGINT cleanup.
Without a scan stream or dock database the collision monitor and docking
server can warn about missing inputs.
