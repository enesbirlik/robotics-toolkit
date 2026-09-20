# claude-code-robotics

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Plugin Version](https://img.shields.io/badge/plugin-1.2.0-blue.svg)](CHANGELOG.md)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org/)
[![Claude Code Plugin](https://img.shields.io/badge/Claude%20Code-Plugin-8A2BE2.svg)](https://docs.claude.com/en/docs/claude-code)
[![test](https://github.com/enesbirlik/claude-code-robotics/actions/workflows/test.yml/badge.svg)](https://github.com/enesbirlik/claude-code-robotics/actions/workflows/test.yml)

A [Claude Code](https://claude.com/claude-code) plugin that turns Claude into a robotics and
embedded systems collaborator: production-grade ROS 2, URDF/Xacro, micro-ROS/STM32, and
Nav2/MoveIt 2 knowledge, backed by real verification hooks and a read-only MCP server for live
introspection of a running robot or simulation.

## Why this plugin

Generic LLM assistance on robotics code tends to hallucinate plausible-looking but broken
URDF inertia tensors, invent nonexistent `rclpy` QoS defaults, or "fix" a Nav2 costmap by
guessing at parameter names. `claude-code-robotics` closes that gap with:

- **Deep, opinionated skills** — not generic ROS 2 tutorials, but concrete conventions, copy-
  paste templates, and the specific consistency rules that silently break robots (costmap
  frame mismatches, joint limit drift between URDF and MoveIt, micro-ROS executor handle
  counts) written into the skill content itself.
- **Real verification, not vibes** — hooks that actually run `xacro`/`check_urdf` and a scoped
  `colcon build` against the tools on your `PATH`, so Claude finds out immediately when a
  generated URDF is malformed or a new node doesn't compile.
- **Safe live introspection** — an MCP server that lets Claude read the state of a running
  ROS 2 graph or Gazebo simulation (nodes, topics, live messages) without ever being able to
  publish, set a parameter, or change a node's lifecycle state.

## Architecture

```mermaid
flowchart TB
    subgraph CC["Claude Code"]
        Claude["Claude"]
    end

    subgraph Plugin["claude-code-robotics"]
        Skills["skills/\nros2-workspace · urdf-xacro-builder · ros2-control\nembedded-ros-bridge · nav2-moveit2-config\nros2-ecosystem-packages"]
        Agent["agents/\nrobotics-safety-reviewer"]
        Hooks["hooks/hooks.json\nverify_urdf.sh · colcon_build_check.sh"]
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
    Claude -- "writes/edits files" --> Hooks
    Hooks -- "PostToolUse: shells out" --> CLI
    Claude -- "calls introspection tools" --> MCP
    MCP -- "ros2 node/topic (read-only)" --> Graph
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
| `agents/robotics-safety-reviewer` | A specialized subagent that reviews robotics diffs for physically dangerous or silently-breaking defects: invalid inertia tensors, missing joint limits, QoS mismatches, `ros2_control` real-time violations, missing `cmd_vel` watchdogs, unchecked micro-ROS return codes. |
| `hooks/hooks.json` | Registers `PostToolUse` hooks so URDF/Xacro edits and new ROS 2 node files are verified automatically as Claude writes them. |
| `mcp-servers/ros2-mcp-server` | Read-only MCP server: `ros2_node_list`, `ros2_node_info`, `ros2_topic_list`, `ros2_topic_echo`, `ros2_param_list`, `ros2_interface_show`, `gz_topic_list`, `gz_topic_echo`. |
| `evals/` | A `claude plugin eval` suite proving the skills actually trigger on natural phrasing (and stay quiet on unrelated requests) — run it with `claude plugin eval .` (costs real model-call usage on your account). |

## Quick start

### Local development / testing

Clone the repo and point Claude Code at it directly — no publishing step required:

```bash
git clone https://github.com/enesbirlik/claude-code-robotics.git
cd claude-code-robotics
claude --plugin-dir .
```

### Install globally

Via the plugin marketplace (recommended — two separate prompts, run in order):

```
/plugin marketplace add enesbirlik/claude-code-robotics
```
```
/plugin install claude-code-robotics@claude-code-robotics
```

Or directly from GitHub without adding a marketplace:

```bash
claude plugin add github:enesbirlik/claude-code-robotics
```

Once installed, the six skills load automatically whenever a relevant task comes up (creating
a package, writing a URDF, configuring `ros2_control`, configuring Nav2, writing STM32 firmware,
choosing a ROS 2 package) — no manual invocation needed. The hooks and MCP server activate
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

## MCP tools reference

All tools are **read-only** — none can publish a message, set a parameter, or change
node/lifecycle state.

| Tool | Description |
|---|---|
| `ros2_node_list` | List running ROS 2 nodes. |
| `ros2_node_info` | Publishers/subscribers/services/actions for one node. |
| `ros2_topic_list` | List active topics with message types. |
| `ros2_topic_echo` | Capture messages from a topic for a bounded 0.5-5s window. |
| `ros2_param_list` | List the declared parameters of one node. |
| `ros2_interface_show` | Show the field definition of a message/service/action type. |
| `gz_topic_list` | List active Gazebo simulation topics. |
| `gz_topic_echo` | Capture messages from a Gazebo topic for a bounded window. |

## Testing the plugin's own behavior

This plugin ships a `claude plugin eval` suite under `evals/` that checks the skills actually
trigger on natural phrasing (`inertia-tensor-question` → `urdf-xacro-builder`,
`hardware-interface-question` → `ros2-control`) and stay quiet on an unrelated request
(`unrelated-request`). Run it from the plugin root:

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
capture window — increase `duration_seconds` (max 5s) or confirm the publisher is actually
running with `ros2_topic_list` / `gz_topic_list` first.

**Colcon build check seems to never trigger.**
It only fires on newly *created* source files (`Write`, not `Edit`) inside a package
(`package.xml` present) that itself sits inside a workspace with a `src/` sibling and an
existing `install/`, `build/`, or `log/` directory — it intentionally never triggers a
full-workspace build.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

[MIT](LICENSE)
