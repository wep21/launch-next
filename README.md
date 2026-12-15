# launch-next

A ROS 2 launch planner and process supervisor written in Rust. It can start
ordinary processes and ROS nodes without a Python interpreter, a Python launch
service or a ROS client library in the launcher. ROS nodes still need their
usual runtime environment.

This is an independent Unix prototype. It supports XML, YAML, a restricted
subset of Python launch syntax and native Rust plans. Existing ROS 2 launch
files can use features outside this subset. The compatibility limits below
matter for larger systems such as Autoware, MoveIt and Nav2.

## Run the example

Use Rust 1.98 or newer on macOS or Linux. The demo uses `printf` and `sleep`
from PATH. It needs no ROS installation.

```sh
cargo build --locked --release
bin=target/release/launch-next

"$bin" args examples/hello.launch.xml
"$bin" plan examples/hello.launch.xml 'robot:=unit 1'
"$bin" run examples/hello.launch.xml 'robot:=unit 1'
```

The [XML parent](examples/hello.launch.xml) includes a [YAML child](examples/greeting.launch.yaml).
The greeting and worker run concurrently. A timer stops the worker after
100 ms. The greeting prints `Hello, unit 1!`. To build only the XML, YAML
and native Rust paths, use `cargo build --release --locked --no-default-features`.

## Launch a ROS node

Source a ROS environment containing `tf2_ros` or activate the corresponding
workspace first. Inspect the plan before starting a trusted launch.

```sh
"$bin" plan examples/frames.launch.xml robot:=cart
"$bin" run examples/frames.launch.xml robot:=cart
```

This starts `static_transform_publisher` as `/cart/sensor_frame` with a
remap and a parameter override. Press Ctrl-C to shut down. The launcher
searches the ament index in `AMENT_PREFIX_PATH` and resolves node executables
under `PREFIX/lib/PACKAGE`. It does not set library search paths for you.

Both a file path and a package plus a unique filename are accepted.

```sh
"$bin" check --share demo="$PWD/examples" demo hello.launch.xml
"$bin" plan --prefix tf2_ros=/path/to/install examples/frames.launch.xml
```

## Start through the ROS 2 CLI

The optional [ros2cli command](ros2cli_plugin) registers `ros2 launch-next`.
The standard `ros2 launch` command stays available. The Python entry point
replaces its own process with the Rust executable. It forwards arguments
without a shell, so the supervisor receives signals and sets the exit code.
Direct invocations of `launch-next` avoid the Python CLI startup cost.

With an existing ROS 2 environment sourced, build the native executable
above and install the adapter into a directory local to this checkout.
Use the same shell for the following commands.

```sh
uv pip install --no-deps --target "$PWD/target/ros2cli" ./ros2cli_plugin
export PYTHONPATH="$PWD/target/ros2cli${PYTHONPATH:+:$PYTHONPATH}"
export PATH="$PWD/target/release:$PATH"
ros2 launch-next --help
ros2 launch-next examples/hello.launch.xml 'robot:=unit 1'
ros2 launch-next --share demo="$PWD/examples" demo hello.launch.xml
ros2 launch-next plan examples/frames.launch.xml robot:=cart
ros2 launch-next --show-args examples/hello.launch.xml
```

An installed launch file can be started with
`ros2 launch-next PACKAGE FILENAME NAME:=VALUE`. Set `LAUNCH_NEXT_BIN` to
select a specific executable instead of searching PATH. The
[Lyrical Pixi example](examples/lyrical/README.md#ros-2-cli) installs the
plugin automatically and includes the ROS dependencies for the demos.

For example, with Nav2 installed, these commands read the real files in
`nav2_bringup`. Use an isolated ROS domain for testing.

```sh
ros2 launch-next nav2_bringup navigation_launch.py -s
ros2 launch-next nav2_bringup navigation_launch.py autostart:=false
# After stopping the first launch, inspect the full bringup graph.
ros2 launch-next nav2_bringup bringup_launch.py -p
```

The first launch starts the navigation servers and their lifecycle manager.
`autostart:=false` leaves the servers unconfigured. The usual Nav2 transform,
map and sensor requirements apply when activating them. See the
[upstream bringup check](examples/lyrical/README.md#upstream-nav2-launch-files)
for a complete stationary example. `--demo` is only a shortcut for built-in
Rust examples. Package and file invocations do not use it.

## ROS components, MoveIt, Nav2 and Autoware

The optional Rust executable `launch-next-ros` sends
`composition_interfaces/srv/LoadNode` requests using the installed ROS 2
C libraries. The planner and supervisor build independently of ROS.
With a sourced ROS 2 Lyrical installation, development headers and libclang,
build both executables in the same directory.

```sh
cargo build --release --locked -p launch-next -p launch-next-ros
bin=target/release/launch-next
"$bin" check examples/components.launch.xml
"$bin" run examples/components.launch.xml
```

The [component example](examples/components.launch.xml) starts a container
and loads a static transform broadcaster. `LAUNCH_NEXT_ROS` can point to an
alternate helper executable. `plan` and `check` do not contact a running
container or verify plugin availability. During `run`, the helper waits for
discovery and loads each batch in order. A timeout or a rejected request
stops the launch. Components already loaded in an external container remain
there. The client cannot roll them back.

See the [headless demos and verification guide](examples/lyrical/README.md)
for the required packages, loopback setup and macOS plugin workaround.
Use a dedicated ROS domain with no robot drivers. Run one example at a time.

```sh
"$bin" run --grace 5 --demo panda
"$bin" run --grace 5 --demo nav2 --share nav2_bringup=/path/to/navigation2/nav2_bringup
"$bin" run --grace 5 --demo nav2 --share nav2_bringup=/path/to/navigation2/nav2_bringup use_composition:=false
"$bin" run --grace 5 --share autoware_mission_planner=/path/to/autoware_core/planning/autoware_mission_planner examples/autoware.launch.xml
```

Panda and Nav2 use [native Rust plans](src/demos.rs) built from installed
models, maps and configuration. The [Autoware subset](examples/autoware.launch.xml)
includes the Mission Planner and voxel filter XML files. These examples
do not evaluate arbitrary upstream Python launch programs.

## CLI

| Mode or flag | Behavior |
| --- | --- |
| `args`, `-s`, `--show-args`, `--show-arguments` | Print direct argument declarations as JSON. Defaults remain symbolic. Includes are unopened. |
| `plan`, `-p`, `--print`, `--print-description`, `--dry-run` | Resolve the active graph and print JSON including argv, environment overrides, working directories and delays. |
| `check` | Perform the same planning checks and print counts. |
| `run` | Run the plan. This is the default mode when omitted. |
| `--share PKG=DIR` | Supply a package share directly, including a source tree. |
| `--prefix PKG=DIR` | Supply an installation prefix with `share/PKG` and `lib/PKG`. |
| `--demo panda`, `--demo nav2` | Build a native example instead of reading a launch file. Supports run, plan and check. |
| `--timeout N` | Request shutdown after N seconds of execution. |
| `--grace N` | Allow N seconds for each shutdown stage. The default is 2. |

Pass launch settings as `name:=value`. Repeat share and prefix flags as needed.
Only run trusted files. Planning can read files and environment variables.
The JSON output can contain sensitive resolved values. Running a plan gives
each executable the permissions of the launcher.

## Native Rust

Use [the library](src/lib.rs) to build a plan directly or to inspect and
execute a file with `Launcher::plan` and `run`. The
[native example](examples/native.rs) starts a process, schedules a shutdown
and handles signals.

```sh
cargo run --locked --example native
```

The CLI enables process-wide SIGINT and SIGTERM handlers. Embedders can
leave `Options::catch_signals` disabled and request cancellation through
`Options::interrupt`. The supervisor uses a SIGCHLD notification pipe.

## Supported behavior

- The planner reads a file once per plan and expands it separately at every
  include. It rejects active include cycles. Relative includes resolve against
  the containing file. A scoped group isolates changes. A plain include shares
  its caller's scope.
- XML and YAML support `arg`, `bool_arg`, `choice`, `let`, `group`, `keep`,
  `include`, `if` and `unless` conditions, environment changes, logs, timers,
  shutdown, executables and nodes. Timers capture a scope snapshot at planning
  time. Unsupported active actions and attributes stop planning before launch.
- Substitutions include `var`, `env`, `dirname`, `filename`, `path-join`,
  `string-join`, `find-pkg-share`, `find-pkg-prefix`, `find-exec`,
  `exec-in-pkg`, `if`, equality and boolean operators. Commands are tokenized
  before substitution, so an argument containing spaces stays one argument.
- ROS nodes accept names, namespaces, `args`, `ros_args`, remaps, nested
  parameters and parameter files. The planner emits explicit `--ros-args`
  tokens. Scoped defaults include `push_ros_namespace`, `set_parameter`,
  `set_parameters_from_file` and `set_remap`.
- `node_container` and `load_composable_node` support nested `composable_node`
  descriptions with names, namespaces, remaps, parameters, `extra_arg`
  and conditions. `load_timeout` defaults to 30 seconds for discovery and
  each response. Parameters support booleans, signed integers, doubles,
  strings and nonempty arrays of one type. File selectors are `/**`, the
  node name and its absolute name. Automatic reloading on respawn is unsupported.
- Each process has a separate process group, closed stdin and inherited stdout
  and stderr. Process options include `cwd`, `env`, `launch-prefix`,
  `output="screen"`, `on_exit="shutdown"`, `respawn`, `respawn_delay` and
  `respawn_max_retries`. A configured respawn applies to any exit, with a
  minimum delay of 10 ms. Shutdown takes precedence over retries.
  The component helper receives its typed request via stdin. Generated
  parameter files exist only for the lifetime of their process.
- Shutdown cancels queued actions and signals remaining process groups with
  SIGINT, then SIGTERM, then SIGKILL. The launcher waits for its direct children.
  Descendants that leave their process group are outside its control. A spawn
  error also triggers cleanup. A failed child records its status after retries
  are exhausted. Other children continue unless shutdown was requested.

Exit codes include 0 on successful completion, 2 on a launcher error, 124
on timeout, 130 on SIGINT and 143 on SIGTERM. A failed child can return the
same numeric codes.

## Python syntax and compatibility limits

```sh
"$bin" run examples/greeting.launch.py 'label:=Rust'
```

The default `python-syntax` feature uses Ruff's Rust parser. It recognizes
explicit imports, single assignments, lists, dictionaries, selected
substitutions, `LaunchDescription`, `add_action` and a limited set of action
constructors, including `ComposableNodeContainer`, `ComposableNode` and
`LoadComposableNodes` with a string target. It translates those calls into the same action tree as XML
and YAML. No modules are imported. See [the compiler](src/python.rs) and
[syntax tests](tests/python_syntax.rs).

The Nav2 subset handles `LaunchConfigAsBool`, boolean negation and one
`and` or `or` of those configurations in `PythonExpression`, list
concatenation, `SetParameter` and `ParameterFile` with `RewrittenYaml`.
Supported rewrites include namespace wrapping, scalar leaf keys and string
placeholders. The planner supports one generated parameter file per process.
For a locally launched isolated container, adjacent requests with the same
target, environment and timeout are batched when they include Nav2 lifecycle
managers. Managers load first so their shutdown callbacks release bonds
before the servers stop. External containers retain the original batches.

Arbitrary Python semantics, helper functions, `OpaqueFunction`, Python control
flow, custom frontend plugins, general lifecycle orchestration,
ROS-time timers and general event handlers are outside this prototype.
`$(eval ...)`, `$(command ...)` and `shell=true` are rejected. Parameter
file substitutions use the same restricted resolver when `allow_substs` is
enabled. Planning resolves all active paths before any child starts.
Files generated by earlier processes and runtime configuration changes need
a different execution model. Use the standard ROS launch service for those
graphs. [launch-ast](https://github.com/wep21/launch-ast) remains useful for
partial static inventories of dynamic files.

## Verification

```sh
cargo fmt --all --check
cargo test --locked
cargo test --locked --no-default-features
cargo clippy --locked --all-targets -- -D warnings

# With ROS 2 headers, libraries and libclang
cargo test --locked -p launch-next-ros
cargo clippy --workspace --locked --all-targets -- -D warnings

# With ros2 on PATH and the ros2cli plugin installed
cargo test --locked --test ros2cli -- --ignored
```

See [measurements and coverage](benchmarks/README.md) for the startup
comparison and the limits observed on real source trees.
