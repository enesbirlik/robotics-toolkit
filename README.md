# robotics-toolkit

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Plugin Version](https://img.shields.io/badge/plugin-1.3.1-blue.svg)](CHANGELOG.md)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org/)
[![Claude Code Plugin](https://img.shields.io/badge/Claude%20Code-Plugin-8A2BE2.svg)](https://docs.claude.com/en/docs/claude-code)
[![test](https://github.com/enesbirlik/robotics-toolkit/actions/workflows/test.yml/badge.svg)](https://github.com/enesbirlik/robotics-toolkit/actions/workflows/test.yml)

A [Claude Code](https://claude.com/claude-code) plugin that turns Claude into a robotics and
embedded systems collaborator: production-grade ROS 2, URDF/Xacro, micro-ROS/STM32,
Nav2/MoveIt 2, and servo-arm knowledge, backed by real verification hooks, a motion guard that
makes Claude ask before it can move a real robot, and a read-only MCP server for live
introspection of a running robot or simulation.

> Formerly `claude-code-robotics`. Claude Code now reserves plugin names starting with
> `claude-`, so the plugin and the repository were renamed to `robotics-toolkit` in 1.3.0.
> Old GitHub links redirect; reinstall with the commands under [Quick start](#quick-start).

**Tested on a real robot.** The 1.3.0 tools were built and checked against a live SO-101 arm
(6× Feetech STS3215, ros2_control at 100 Hz, wrist camera, MoveIt 2) — see
[Real-robot check](#real-robot-check).

## Why this plugin

Generic LLM assistance on robotics code tends to hallucinate plausible-looking but broken
URDF inertia tensors, invent nonexistent `rclpy` QoS defaults, or "fix" a Nav2 costmap by
guessing at parameter names. `robotics-toolkit` closes that gap with:

- **Deep, opinionated skills** — not generic ROS 2 tutorials, but concrete conventions, copy-
  paste templates, and the specific consistency rules that silently break robots (costmap
  frame mismatches, joint limit drift between URDF and MoveIt, micro-ROS executor handle
  counts) written into the skill content itself.
- **Real verification, not vibes** — hooks that actually run `xacro`/`check_urdf` and a scoped
  `colcon build` against the tools on your `PATH`, so Claude finds out immediately when a
  generated URDF is malformed or a new node doesn't compile.
- **A motion guard on the shell** — a `PreToolUse` hook that stops Claude and asks you before
  any command that can move hardware runs: publishing to command topics, sending action
  goals, switching controllers, changing gains at runtime, or launching with real hardware.
- **Safe live introspection** — an MCP server that lets Claude read the state of a running
  ROS 2 graph or Gazebo simulation (nodes, topics, live messages) without ever being able to
  publish, set a parameter, or change a node's lifecycle state.

## Architecture

```mermaid
flowchart TB
    subgraph CC["Claude Code"]
        Claude["Claude"]
    end

    subgraph Plugin["robotics-toolkit"]
        Skills["skills/\nros2-workspace · urdf-xacro-builder · ros2-control\nembedded-ros-bridge · nav2-moveit2-config\nros2-ecosystem-packages · servo-arm-bringup"]
        Agent["agents/\nrobotics-safety-reviewer"]
        Cmd["commands/\n/robot-status"]
        Guard["PreToolUse: motion_guard.py\n(ask before moving hardware)"]
        Hooks["PostToolUse:\nverify_urdf.sh · colcon_build_check.sh"]
        MCP["mcp-servers/ros2-mcp-server\n(FastMCP, stdio)"]
        Evals["evals/\nplugin eval suite"]
    end

    subgraph System["Local ROS 2 / Robot environment"]
        CLI["ros2 / xacro / check_urdf / colcon / gz CLIs"]
        Graph["Running ROS 2 graph"]
        Sim["Gazebo simulation"]
    end

    Claude -- "loads skill on relevant task" --> Skills
    Claude -- "delegates review" --> Agent
    Claude -- "runs a shell command" --> Guard
    Claude -- "writes/edits files" --> Hooks
    Cmd -. "uses" .-> MCP
    Hooks -- "PostToolUse: shells out" --> CLI
    Claude -- "calls introspection tools" --> MCP
    MCP -- "ros2 node/topic/control/tf (read-only)" --> Graph
    MCP -- "gz topic (read-only)" --> Sim
    Evals -. "claude plugin eval ." .-> Skills
```

## Features

| Component | What it does |
|---|---|
| `skills/ros2-workspace` | Package/workspace conventions, `package.xml`/`CMakeLists.txt`/`setup.py` templates, rclpy & rclcpp node patterns, executors, launch files, colcon workflow. |
| `skills/urdf-xacro-builder` | Modular Xacro structure, joint/link kinematics rules, closed-form inertia tensor formulas + macros, Gazebo physics/material tags, pre-flight safety checks. |
| `skills/embedded-ros-bridge` | micro-ROS client architecture for STM32, `rclc` executor patterns, custom UART transport, CAN bus telemetry bridging, LVGL display integration. |
| `skills/nav2-moveit2-config` | Nav2 costmap/behavior-tree/lifecycle-manager configuration with cross-file consistency rules, MoveIt 2 SRDF/kinematics/controller-mapping conventions. |
| `skills/ros2-control` | Hardware abstraction deep dive: writing a `hardware_interface::SystemInterface`, `controller_manager` YAML, standard controllers (`diff_drive_controller`, `joint_trajectory_controller`), real-time and safety rules for `read()`/`write()`. |
| `skills/ros2-ecosystem-packages` | Curated reference to the 20 most important ROS 2 packages (`ros2_control`, `tf2`, `slam_toolbox`, `robot_localization`, `rosbag2`, `moveit2`, `nav2`, and more) — what each does and when to reach for it instead of writing custom code. |
| `skills/servo-arm-bringup` | **New in 1.3.** Bring-up, calibration and tuning of serial-bus servo arms (SO-100/SO-101, Koch, Feetech STS, Dynamixel): bring-up order, kinematic calibration against the world, bus-aware `SystemInterface` rules, what gains/registers can and can't fix, stick-slip and friction feed-forward, gripper force floors, forced-contact regression tests. Every number in it was measured on a real arm. |
| `commands/robot-status` | **New in 1.3.** `/robotics-toolkit:robot-status [base tool]`: a read-only health report of a running robot (controllers, hardware components, joints, topic rates, TF) with problems listed first. |
| `agents/robotics-safety-reviewer` | A specialized subagent that reviews robotics diffs for physically dangerous or silently-breaking defects: invalid inertia tensors, missing joint limits, QoS mismatches, `ros2_control` real-time violations, missing `cmd_vel` watchdogs, unchecked micro-ROS return codes. |
| `hooks/hooks.json` | `PostToolUse` hooks verify URDF/Xacro edits and new ROS 2 node files as Claude writes them. **New in 1.3:** a `PreToolUse` motion guard on shell commands (see [Motion guard](#motion-guard)). |
| `mcp-servers/ros2-mcp-server` | Read-only MCP server with 19 tools: graph, topics, rates, QoS, `ros2_control` controllers and hardware, TF lookups, joint snapshots, parameters, rosbag info, Gazebo topics (full list [below](#mcp-tools-reference)). |
| `evals/` | A `claude plugin eval` suite proving the skills actually trigger on natural phrasing (and stay quiet on unrelated requests) — run it with `claude plugin eval .` (costs real model-call usage on your account). |

## Quick start

### Local development / testing

Clone the repo and point Claude Code at it directly — no publishing step required:

```bash
git clone https://github.com/enesbirlik/robotics-toolkit.git
cd robotics-toolkit
claude --plugin-dir .
```

### Install globally

Via the plugin marketplace (recommended — two separate prompts, run in order):

```
/plugin marketplace add enesbirlik/robotics-toolkit
```
```
/plugin install robotics-toolkit@robotics-toolkit
```

Or directly from GitHub without adding a marketplace:

```bash
claude plugin add github:enesbirlik/robotics-toolkit
```

Once installed, the seven skills load automatically whenever a relevant task comes up (creating
a package, writing a URDF, configuring `ros2_control`, configuring Nav2, writing STM32 firmware,
choosing a ROS 2 package, tuning a servo arm) — no manual invocation needed. The hooks and MCP server activate
automatically as part of the plugin. To run the `robotics-safety-reviewer` subagent explicitly,
@-mention it or ask Claude to review robotics changes with it.

### Prerequisites

- Claude Code (latest release).
- Python 3.9+ available as `python3` (used by the hook scripts and the MCP server).
- For live verification/introspection: a sourced ROS 2 environment (`source
  /opt/ros/<humble|jazzy>/setup.bash`) providing `ros2`, `xacro`, `check_urdf`, and `colcon`.
  Optional: Gazebo (`gz`) for simulation introspection.
- Install the MCP server's one dependency: `pip install -r
  mcp-servers/ros2-mcp-server/requirements.txt`.

The plugin degrades gracefully without ROS 2 installed: skills still work as reference
material, and hooks/MCP tools report a clear "not found on PATH" message instead of failing.

## Motion guard

Claude can run shell commands, and on a robotics machine some shell commands move hardware.
`hooks/scripts/motion_guard.py` runs before every Bash call and, when the command can move a
robot, makes Claude Code ask you first, showing the reason:

| Caught | Example |
|---|---|
| Publishing to a command-like topic | `ros2 topic pub /cmd_vel ...`, `.../joint_trajectory`, `.../commands`, `gripper`, `servo`, `motor` |
| Sending an action goal | `ros2 action send_goal /arm_controller/follow_joint_trajectory ...`, `/navigate_to_pose` |
| Services that change hardware or controllers | `switch_controller`, `set_hardware_component_state`, `*torque*`, `*enable*`, `*estop*` |
| `ros2 control` state changes | `switch_controllers`, `set_controller_state`, `load_controller --set-state active` |
| Runtime gain/limit changes | `ros2 param set /arm_controller gains.joint1.p 40`, `ros2 param load` |
| Real-hardware launches | `ros2 launch ... use_mock_hardware:=false` |
| Raw device writes | `... > /dev/ttyACM0`, `cansend can0 ...` |

Read-only commands (`echo`, `hz`, `list`, `param get`, mock launches) pass silently.

It also **blocks** one trap that costs robotics sessions a lot of time: `pkill -f <pattern>`
where the pattern also appears in the command line of the shell running it. The shell kills
itself and the rest of the command (often the relaunch) never runs. The hook suggests the
bracket form, `pkill -f '[d]emo.launch.py'`.

Set `ROBOTICS_MOTION_GUARD` before starting Claude Code to change the behaviour:
`ask` (default), `deny` (block instead of asking), or `off` (simulation-only sessions).
The guard is a heuristic safety net, not a safety system: keep an e-stop or power switch
within reach whenever a real robot is powered.

## MCP tools reference

All tools are **read-only** — none can publish a message, set a parameter, or change
node/lifecycle state.

| Tool | Description |
|---|---|
| `ros2_node_list` | List running ROS 2 nodes. |
| `ros2_node_info` | Publishers/subscribers/services/actions for one node. |
| `ros2_topic_list` | List active topics with message types. |
| `ros2_topic_echo` | Capture messages from a topic for a bounded 0.5-5 s window; returns only the newest N (default 3), long arrays truncated. |
| `ros2_topic_hz` | Measure a topic's rate and period jitter (min/max/std dev). *New in 1.3.* |
| `ros2_topic_info` | Type plus every publisher/subscriber with its QoS profile (explains silent QoS mismatches). *New in 1.3.* |
| `ros2_service_list` / `ros2_action_list` | List services / action servers with types. *New in 1.3.* |
| `ros2_param_list` | List the declared parameters of one node. |
| `ros2_param_get` | Read one parameter's current value. *New in 1.3.* |
| `ros2_interface_show` | Show the field definition of a message/service/action type. |
| `ros2_control_list_controllers` | Controllers with type, state, claimed interfaces. *New in 1.3.* |
| `ros2_control_list_hardware_interfaces` | Every command/state interface and whether it is available and claimed. *New in 1.3.* |
| `ros2_control_list_hardware_components` | Hardware components, plugin, lifecycle state, read/write rate. *New in 1.3.* |
| `ros2_tf_lookup` | Transform between two frames (translation, quaternion, RPY in degrees). *New in 1.3.* |
| `ros2_joint_snapshot` | One `JointState` message as a table, positions in rad and degrees. *New in 1.3.* |
| `ros2_bag_info` | Duration, storage and per-topic message counts of a rosbag2 recording. *New in 1.3.* |
| `gz_topic_list` | List active Gazebo simulation topics. |
| `gz_topic_echo` | Capture messages from a Gazebo topic for a bounded window. |

## Real-robot check

The 1.3.0 tools were run against a live SO-101 arm (Ubuntu 24.04, ROS 2 Jazzy, 6× STS3215 on
one 1 Mbps bus, `ros2_control` at 100 Hz, MoveIt 2, wrist camera). What that turned up and
what changed because of it:

- `ros2 topic hz` run under the `timeout` coreutil printed **nothing**: Python CLI verbs
  block-buffer a piped stdout and SIGTERM discards the buffer. Streaming tools now stop their
  child with SIGINT on its process group, which lets it flush (`ros2_topic_hz`,
  `ros2_topic_echo`, `ros2_tf_lookup`, `gz_topic_echo`).
- A minimal Jazzy install ships **without** the `ros2 action`, `ros2 interface` and
  `ros2 run` verbs. Tools now say which `ros-<distro>-ros2<verb>` package to install, and
  `ros2_tf_lookup` calls the `tf2_echo` executable directly so it works without `ros2 run`.
- One `ros2 topic echo` of a 100 Hz `/joint_states` for 2 s returned 79 full messages; the
  tool now returns only the newest few.
- `/robotics-toolkit:robot-status` on the live arm listed all 8 controllers, the hardware
  component with 17 command / 47 state interfaces, joint angles in degrees, camera and
  detector rates, and the base-to-gripper transform.
- The motion guard was tested inside a real Claude Code session: a `ros2 topic pub` to a
  command topic and a self-matching `pkill -f` were both stopped with the reasons above.

## Testing the plugin's own behavior

Unit tests for the motion guard and the MCP server (no ROS 2 needed):

```bash
pip install pytest -r mcp-servers/ros2-mcp-server/requirements.txt
python3 -m pytest -q tests
```


This plugin ships a `claude plugin eval` suite under `evals/` that checks the skills actually
trigger on natural phrasing (`inertia-tensor-question` → `urdf-xacro-builder`,
`hardware-interface-question` → `ros2-control`) and stay quiet on an unrelated request
(`unrelated-request`), and that `servo-arm-bringup` fires on a slow-motion shake question and a
gripper-safety question with the right advice (`servo-arm-shake`, `servo-gripper-safety`). Run
it from the plugin root:

```bash
claude plugin eval .
```

Each run makes real model calls billed at list price against your account/plan — see
[Test plugins with evals](https://code.claude.com/docs/en/plugin-evals) before running it.

## Troubleshooting

**Hooks report `'check_urdf' not found on PATH` / `'colcon' not found on PATH`.**
Source your ROS 2 environment before starting Claude Code (`source
/opt/ros/humble/setup.bash`), or in the same shell you launch `claude` from. The hooks are
designed to no-op safely without this — this message is informational, not an error.

**The `ros2` MCP server fails to start.**
Confirm `pip install -r mcp-servers/ros2-mcp-server/requirements.txt` has been run for the
`python3` interpreter Claude Code invokes, and that `python3 mcp-servers/ros2-mcp-server/server.py`
runs without an import error on its own.

**`ros2_topic_echo` / `gz_topic_echo` return `(no output within the capture window)`.**
This means the tool ran successfully but nothing was published on that topic during the
capture window — increase `duration_seconds` (max 5 s; DDS discovery alone takes about a second) or confirm the publisher is actually
running with `ros2_topic_list` / `gz_topic_list` first.

**Colcon build check seems to never trigger.**
It only fires on newly *created* source files (`Write`, not `Edit`) inside a package
(`package.xml` present) that itself sits inside a workspace with a `src/` sibling and an
existing `install/`, `build/`, or `log/` directory — it intentionally never triggers a
full-workspace build.

**Claude asks before a command I know is harmless.**
That is the motion guard. Approve it, or start Claude Code with `ROBOTICS_MOTION_GUARD=off`
for simulation-only work. If a read-only command is flagged, please open an issue with it.

**`[hint] The 'action' verb is not installed`.**
Minimal ROS 2 installs leave out some CLI verbs. Install the named package, e.g.
`sudo apt install ros-jazzy-ros2action ros-jazzy-ros2interface ros-jazzy-ros2run`.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

[MIT](LICENSE)
