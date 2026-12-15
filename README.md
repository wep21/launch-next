# launch-next

A ROS 2 launch planner and process supervisor written in Rust. It can start
ordinary processes and ROS nodes without a Python interpreter, a Python launch
service or a ROS client library in the launcher. ROS nodes still need their
usual runtime environment.

This is an independent Unix prototype. It supports XML, YAML, a restricted
subset of Python launch syntax and native Rust plans. Existing ROS 2 launch
files can use features outside this subset. The compatibility limits below
matter for larger systems such as Autoware and MoveIt.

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

| Mode or flag | Behavior |
| --- | --- |
| `args`, `--show-args` | Print direct argument declarations as JSON. Defaults remain symbolic. Includes are unopened. |
| `plan`, `--dry-run` | Resolve the active graph and print JSON including argv, environment overrides, working directories and delays. |
| `check` | Perform the same planning checks and print counts. |
| `run` | Run the plan. This is the default mode when omitted. |
| `--share PKG=DIR` | Supply a package share directly, including a source tree. |
| `--prefix PKG=DIR` | Supply an installation prefix with `share/PKG` and `lib/PKG`. |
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
- Each process has a separate process group, closed stdin and inherited stdout
  and stderr. Process options include `cwd`, `env`, `launch-prefix`,
  `output="screen"`, `on_exit="shutdown"`, `respawn`, `respawn_delay` and
  `respawn_max_retries`. A configured respawn applies to any exit, with a
  minimum delay of 10 ms. Shutdown takes precedence over retries.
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
constructors. It translates those calls into the same action tree as XML
and YAML. No modules are imported. See [the compiler](src/python.rs) and
[syntax tests](tests/python_syntax.rs).

Arbitrary Python semantics, helper functions, `OpaqueFunction`, Python control
flow, custom frontend plugins, component loading, lifecycle orchestration,
ROS-time timers and general event handlers are outside this prototype.
`$(eval ...)`, `$(command ...)`, `shell=true` and parameter file substitution
are rejected. Planning resolves all active paths before any child starts.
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
```

See [measurements and coverage](benchmarks/README.md) for the startup
comparison and the limits observed on real source trees.
