# CROM examples

[![CI](https://github.com/crom-robotics/crom_examples/actions/workflows/ci.yml/badge.svg)](https://github.com/crom-robotics/crom_examples/actions/workflows/ci.yml)

Small programs that show [CROM](https://github.com/crom-robotics/CROM): components that talk
to each other and to ROS 2 nodes. Each one is written in Rust, C++ and Python, and some also in
Ada; any version talks to any other. The [getting started guide](https://github.com/crom-robotics/CROM/blob/main/docs/getting-started.md)
walks through them.

| Program | What it shows |
| --- | --- |
| `talker`, `listener` | Publishing and reading a topic, also with ROS 2 nodes |
| `local_talker` | A topic that never leaves this machine (`Options::local`) |
| `camera` | Images (900 KiB) on a topic whose size is declared, C++ and Python |
| `memory` | How much memory a topic takes: it grows when a message does not fit, or is fixed for real time |
| `relay` | A component that runs at a rate: cycles, deadlines, `crom ps` |
| `metronome` | Real time: `metronome rt` |
| `pipeline` | Components that run in a declared order in one process |
| `ordered` | Three processes in three languages in an order declared in `ordered.system.yaml`, not in their code (`crom schedule set ordered.system.yaml`) |
| `two_rates` | A fast loop and a slow activity, in threads CROM makes |
| `activities` | A component with two activities, each in a thread CROM makes |
| `heater` | Life cycle, driven with `crom lifecycle` or `ros2 lifecycle` |
| `add_two_ints_server`, `add_two_ints_client` | Services |
| `cruise` | Parameters, also from a parameter file (`params/`) |
| `fibonacci_action_server`, `fibonacci_action_client` | Actions |
| `tf_broadcaster`, `tf_listener` | Transforms |
| `switchboard` | Rewiring a running component from outside, as a GUI would (`crom remap`) |
| `watchdog` | What a cycle does when it misses its deadline too often (warn, deactivate, fault or stop), and when a step never ends (`stuck`: the process ends with code 70) |
| `ros2_with_crom` | C++ only: an `rclcpp` node with a 500 Hz real-time activity of CROM in the same program |

The Rust programs are in `src/bin`, and the others in `cpp/`, `py/` and `ada/`. Run them with
`ros2 run crom_examples <program>`, adding `_cpp`, `_py` or `_ada` for the other languages.

Any of them says what it declares, as YAML, without running:
`CROM_DESCRIBE=1 ros2 run crom_examples relay`. The same program says the same in every
language.

[`crom.system.yaml`](crom.system.yaml) puts some of them together as one system, in three
languages, with a chain that must be quick enough. `crom check --file crom.system.yaml`
asks each process what it declares and says whether they fit together.
`crom check --seal crom.sealed.yaml ...` seals what fits together, and `crom seal
crom.sealed.yaml` makes a domain run only that (`crom ps` says if all of it runs).

## Build

In a ROS 2 Rolling workspace, next to CROM:

```bash
mkdir -p crom_ws/src && cd crom_ws
git clone https://github.com/crom-robotics/crom_examples.git src/crom_examples
vcs import src < src/crom_examples/crom.repos
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

The Ada examples are built only where there is an Ada compiler (`gnat` and `gprbuild`).

`colcon test --packages-select crom_examples` runs every pair of languages against each other
and against the ROS 2 demo nodes.

## License

Apache 2.0
