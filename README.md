# CROM examples

[![CI](https://github.com/crom-robotics/crom_examples/actions/workflows/ci.yml/badge.svg)](https://github.com/crom-robotics/crom_examples/actions/workflows/ci.yml)

Small programs that show [CROM](https://github.com/crom-robotics/CROM): components that talk
to each other and to ROS 2 nodes. Each one is written in Rust, C++ and Python, most also in
Ada and TypeScript; any version talks to any other. The [getting started guide](https://github.com/crom-robotics/CROM/blob/main/docs/getting-started.md)
walks through them.

| Program | What it shows |
| --- | --- |
| `talker`, `listener` | Publishing and reading a topic, also with ROS 2 nodes |
| `on_messages` | Code that runs only when a message comes, on two topics, as callbacks of ROS 2 but as a step of CROM |
| `local_talker` | A topic that never leaves this machine (`Options::local`) |
| `checked_talker`, `guarded_listener` | Checked messages (`Options::integrity`): the listener takes what carries its check and refuses the rest, such as what `talker` says, as if it had not come |
| `deadman teleop`, `deadman driver` | Messages that expire (`Options::valid_for`): the teleop's orders are good for 300 ms; when its operator lets go, the driver stops, without declaring anything |
| `camera` | Images (900 KiB) on a topic whose size is declared, Rust, C++, Python and TypeScript. Declaring it is optional (a topic grows by itself); it is what real time needs: memory taken once |
| `memory` | How much memory a topic takes: it grows when a message does not fit, or is fixed for real time |
| `relay` | A component that runs at a rate: cycles, deadlines, `crom ps` |
| `metronome` | Real time: `metronome rt`. In Rust, C++ and Ada its allocations are watched (`crom::rt::Watching`, `crom_watch_allocations`, `WATCH_ALLOCATIONS`): in real time it says how many its steps made, none; `metronome rt allocate` makes every step allocate, and each one is counted and said |
| `chain_pipeline` | Components that run in a declared order in one process |
| `ordered` | Three processes in three languages in an order declared in `ordered.system.yaml`, not in their code (`crom schedule set ordered.system.yaml`) |
| `two_rates` | A fast loop and a slow activity, in threads CROM makes |
| `chain_triggers` | A stage that also runs in the very cycle another one has new data (a trigger), at most as often as it says (not in TypeScript) |
| `chain_on_data` | A chain that wakes as soon as data comes on some topics, between its cycles, and runs only the steps that listen (not in TypeScript) |
| `run_reconfigure` | A robot that configures itself again without ending its run: work with no step in progress, and a rate that is part of the configuration (not in TypeScript) |
| `activities` | A component with two activities, each in a thread CROM makes |
| `run_activities` | A component written as a class whose two activities are its own methods, run with `crom::run` (the preferred way) |
| `run_components` | Several components in one process, each with its activity, given to one `crom::run`; each keeps its own life cycle |
| `run_trigger_between` | Two activities of one component, the second woken by a trigger the first raises |
| `run_calling_thread` | One activity in the main thread (`in_calling_thread`), another in a thread of CROM (not in TypeScript) |
| `run_timer` | A component written as a class whose step runs at a rate (`run`), the shortest form for one periodic step |
| `run_own_loop` | A program with a loop of its own that waits for a topic: no schedule of CROM, the alternative to an activity on data |
| `supervisor` | Looks at another component and its topic without touching them, and asks it a transition without waiting |
| `look_around` | Sees the domain as `crom topic list` and `crom ps` do, through the core (`--json`), in every language: what a tool outside CROM needs |
| `lookout` | Keeps an eye on the domain from its step: asks for the view of the system in one cycle and takes it in a later one, never waiting |
| `type_info` | The message types installed and the text of one, as ROS 2 bags keep it, through the core, in every language: what a recorder or a bridge needs |
| `clock_pin` | Pins the clock of the domain as `crom clock pin` does, says what it is pinned to and takes the pin away, in every language (start `talker` first) |
| `raw_relay` | Python, Ada and TypeScript: relays a topic by the name of its type, as CDR bytes, without a class for it |
| `costmap_guard` | A large state (a costmap) shared in place by two activities, without priority inversion (not in Python or TypeScript) |
| `heater` | Life cycle, driven with `crom lifecycle` or `ros2 lifecycle` |
| `group` | Components that live as one: a robot leads, its base and its arm follow it, each with its own code for the transitions |
| `add_two_ints_server`, `add_two_ints_client` | Services |
| `cruise` | Parameters, also from a parameter file (`params/`) |
| `fibonacci_action_server`, `fibonacci_action_client` | Actions |
| `tf_broadcaster`, `tf_listener` | Transforms |
| `switchboard` | Rewiring a running component from outside, as a GUI would (`crom remap`) |
| `watchdog` | What a cycle does when it misses its deadline too often (warn, deactivate, fault or stop), and when a step never ends (`stuck`: the process ends with code 70) |
| `rover` | The parts of a robot with modes declared in `modes.system.yaml`: the daemon changes them by request or by rule ([below](#a-robot-with-modes)) |
| `mode_manager` | A program that manages the modes: it brings the rover back from `safe_stop` once it can, which rules never do |
| `crom-hello` | An extension of `crom`: installed by this package, it makes `crom hello`, which reads `crom ps --json` and greets each component |
| `crom-topics` | `crom topic list` written again as an extension, with the public API only (`crom.system_view`, no component): `crom topics`, and a test that the two say the same |
| `lockstep` | A simulator that waits for the cycles: Gazebo driven by CROM in lockstep ([below](#a-simulator-in-lockstep)) |
| `run_process` | A program that is not a component: a 500 Hz loop with a deadline, orders through a mailbox and its state in a shared value, as activities of the process |
| `ros2_with_crom` | C++ and Python: an `rclcpp` (or `rclpy`) node with a 500 Hz activity of CROM in the same program, in real time in C++ |
| `ros_types` | C++: topics with the message types of ROS 2 (`geometry_msgs::msg::TwistStamped` of `rosidl`), converted at the port: a speed limiter |

The Rust programs are in `src/bin`, and the others in `cpp/`, `py/` and `ada/`. Run them with
`ros2 run crom_examples <program>`, adding `_cpp`, `_py`, `_ada` or `_ts` for the other languages.

Any of them says what it declares, as YAML, without running:
`CROM_DESCRIBE=1 ros2 run crom_examples relay`. The same program says the same in every
language.

[`crom.system.yaml`](crom.system.yaml) puts some of them together as one system, in three
languages, with a chain that must be quick enough. `crom check --file crom.system.yaml`
asks each process what it declares and says whether they fit together.
`crom check --seal crom.sealed.yaml ...` seals what fits together, and `crom seal
crom.sealed.yaml` makes a domain run only that (`crom ps` says if all of it runs).

## A robot with modes

`rover lidar|camera|pilot|stopper` are the parts of a robot; none knows about modes.
[`modes.system.yaml`](modes.system.yaml) declares three: `nominal` (all but the stopper,
the pilot at 1 m/s), `degraded` (no camera, 0.3 m/s) and `safe_stop` (only the stopper).

```bash
ros2 run crom_examples rover lidar & ros2 run crom_examples rover_cpp camera &
ros2 run crom_examples rover_py pilot & ros2 run crom_examples rover stopper &
crom mode load $(ros2 pkg prefix crom_examples)/share/crom_examples/modes.system.yaml
crom mode set degraded       # degraded: reached; the pilot says it slows down
crom mode set nominal
kill %2                      # the camera: degraded, by its rule
kill %1                      # the lidar: safe_stop, by its rule; the stopper holds the robot
crom mode log                # every change: when, why, how it ended
```

`crom mode set nominal` now fails and says why (the lidar is not running): back in
`safe_stop`.

Faults made on purpose show the rules at work (D-106). Start the parts with `CROM_FAULTS=1`
(only those that accept faults apply them):

```bash
crom fault /scan stop 2s       # the lidar stops publishing: safe_stop, by its rule
crom mode set nominal          # once it is over
crom fault /camera kill        # the camera's process dies: degraded, by its rule
crom fault /pilot slow 150ms   # its steps take longer than their period: crom ps says late
crom fault list
crom fault clear
```

With the black box on (`blackbox: on` in `modes.system.yaml` when deployed; here `crom
blackbox on` before starting the parts), it keeps all of it (D-109): `crom blackbox --since
1m` says the faults, the transitions, every change of mode with its cause and the process
that died, and `crom blackbox incidents` the grave ones, each with what came before.

The camera is also restarted when it falls (D-112): `restart:` in `modes.system.yaml`
lets it be put back to work once a minute, and gives its process 3 s to come back (on a
robot, `crom deploy` has systemd start it again). Past that it is lost, and its rule takes
the robot to `degraded`:

```bash
crom restart load $(ros2 pkg prefix crom_examples)/share/crom_examples/modes.system.yaml
crom fault /camera kill; ros2 run crom_examples rover_cpp camera &   # put back: 1 restart
crom restart                   # /camera: up to 1 restart(s) in 60 s ... 1 restart(s) in the window
crom fault /camera kill        # not started again: lost in 3 s, and degraded
```

`ros2 run crom_examples mode_manager` (or `_cpp`, `_py`, `_ada`) brings it back by itself
once the lidar runs again: it reads `/crom/mode` and asks for `nominal` from its step. The
pilot is not in Ada yet (it takes a parameter); the other parts are.

## A simulator in lockstep

`lockstep` runs ten cycles per second, each step working for 150 ms: more than its period,
so it cannot keep up in real time. Each second of the domain's time, it says how many
cycles ran in it. With Gazebo (`ros_gz`), Zenoh and CROM's daemon driving the world:

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd &                 # the Zenoh router
gz sim -r -s empty.sdf &                            # a world, without a window
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /world/empty/control@ros_gz_interfaces/srv/ControlWorld &
ros2 run crom_examples lockstep 150 30              # 30 s of the simulation
```

Its clock follows `/clock` by itself, and Gazebo runs freely: cycles are skipped.

```
Second 9: 5 cycles, 1.00 s of wall time
Second 10: 5 cycles, 1.00 s of wall time
```

Now, while it runs, `crom clock pin gazebo empty` in another terminal: the daemon drives the
world, which runs only to the instant the next cycle is due and waits there until the step
is done. Every cycle runs, at its instant of the simulation, and a second of it takes longer
on the wall: 1.5 s of steps and 1 s of the world moving at its own pace.

```
Second 8: 10 cycles, 2.52 s of wall time
Second 9: 10 cycles, 2.52 s of wall time
```

`crom clock` says what drives the clock, and `crom clock unpin` lets the world run freely
again. The same with any world: its name goes after `gazebo`, and the playgrounds of EasyNav
bridge the control of theirs.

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
