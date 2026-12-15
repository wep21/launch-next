# Startup and input coverage

## One short-lived process

The same [Python-format fixture](../examples/greeting.launch.py) declares one
argument and starts `printf`. Both commands printed `Hello, world!` and
exited successfully. The table records elapsed time from process creation
through child exit and launcher shutdown on macOS arm64, Rust 1.100.1,
uv-managed CPython 3.14.8 and ROS 2 `launch` 3.9.8.

| Launcher | Median | Range |
| --- | ---: | ---: |
| Release `launch-next run` | 3.752 ms | 3.203–4.093 ms |
| CPython + ROS `LaunchService` | 74.839 ms | 74.185–78.854 ms |

Each measurement starts a fresh launcher. The ROS measurement includes
interpreter startup, importing ROS, executing the launch module and ROS
logging. It excludes `ros2` CLI plugin discovery. The Rust launcher compiles
the supported syntax and inherits child output directly. The two paths have
different logging and introspection behavior. This measures the whole example,
including startup costs. It does not isolate parser speed or measure time to
ROS graph readiness. A robot with long-running nodes will behave differently.

Build the release CLI and run the following in the repository root using
a Python with the ROS 2 `launch` package. The reference harness uses Python
to time both executables. The Rust launcher has no dependency on that interpreter.
The first three pairs warm the filesystem cache, followed by 31 timed pairs
with alternating order.

```python
from pathlib import Path
from statistics import median
import subprocess, sys, time

reference = """import sys
from launch import LaunchService
from launch.launch_description_sources import get_launch_description_from_python_launch_file
ld = get_launch_description_from_python_launch_file(sys.argv[1])
service = LaunchService(noninteractive=True)
service.include_launch_description(ld)
raise SystemExit(service.run())"""
fixture = str(Path("examples/greeting.launch.py").resolve())
commands = [
    ["target/release/launch-next", "run", fixture],
    [sys.executable, "-c", reference, fixture],
]
samples = [[], []]
for iteration in range(34):
    for i in (iteration % 2, 1 - iteration % 2):
        start = time.perf_counter_ns()
        result = subprocess.run(commands[i], capture_output=True, check=True, timeout=10)
        elapsed = (time.perf_counter_ns() - start) / 1e6
        assert b"Hello, world!" in result.stdout
        if iteration >= 3:
            samples[i].append(elapsed)
for name, times in zip(["launch-next", "LaunchService"], samples):
    print(name, "median", round(median(times), 3), "ms",
          "range", round(min(times), 3), round(max(times), 3))
```

## Direct argument inspection

These are counts of distinct `*.launch.xml` and `*.launch.py` files accepted
by `launch-next args FILE` in the indicated checkouts. Canonical paths
deduplicate symlinks. The command does not resolve includes or start nodes.
A successful result can be an empty list and does not establish that the full
graph can run.

| Repository | Revision | XML accepted | Python accepted |
| --- | --- | ---: | ---: |
| autoware_launch | 3cdf4d27 | 124/124 | 0/1 |
| autoware_core | 15a891d6 | 39/39 | 0/10 |
| autoware_universe | 984ffc68 | 218/218 | 0/19 |
| moveit2 | 10448d43 | 2/2 | 0/7 |
| moveit_resources | e1657c12 | — | 0/4 |
| moveit2_tutorials | 2cdf9511 | — | 0/29 |

The root `autoware.launch.xml` exposes 35 direct arguments. With the global
parameter loader mapped, planning reaches the Python helper in
`global_params.launch.py` and stops. Many MoveIt examples require
`MoveItConfigsBuilder`, which the syntax compiler cannot evaluate.
This source inventory did not launch any nodes. Separate
[runtime checks](../examples/lyrical/README.md) cover a subset of Autoware Core,
MoveIt Panda and Nav2 with a ROS 2 Lyrical installation.

A separate smoke test used the [frames example](../examples/frames.launch.xml)
with a local ROS 2 Lyrical installation on macOS. The C++ static transform
publisher reported the requested node name and transform and handled SIGINT.
External discovery was disabled and Cyclone DDS was limited to loopback.
