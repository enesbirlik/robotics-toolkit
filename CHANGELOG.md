# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.3.1] - 2026-12-12

### Fixed
- `/robot-status` runs rate checks one at a time and re-measures a topic before reporting a
  single large gap: parallel `ros2 topic hz` runs produced a false 323 ms gap on a healthy
  100 Hz `/joint_states` on the test arm.

## [1.3.0] - 2026-12-12

### Changed
- **Renamed to `robotics-toolkit`** (plugin, marketplace and GitHub repository). Claude Code now
  reserves plugin names starting with `claude-`, and `claude plugin validate` rejected the old
  name. Reinstall with `/plugin marketplace add enesbirlik/robotics-toolkit` and
  `/plugin install robotics-toolkit@robotics-toolkit`.
- Streaming MCP tools (`ros2_topic_echo`, `gz_topic_echo`) stop their child with SIGINT on its
  process group instead of the `timeout` coreutil's SIGTERM, which discarded block-buffered
  output from Python CLI verbs.
- `ros2_topic_echo` returns only the newest `max_messages` (default 3) and truncates long
  arrays; the default window is now 2 s because DDS discovery alone takes about a second.
- MCP tools explain how to install a missing `ros2` CLI verb (`ros-<distro>-ros2action`, ...)
  instead of returning a bare argparse error.
- Hook commands quote `${CLAUDE_PLUGIN_ROOT}` so paths with spaces work.

### Added
- **Motion guard** (`hooks/scripts/motion_guard.py`, `PreToolUse` on Bash): Claude asks before
  running a command that can move hardware (command-topic publishes, action goals, controller
  switches, runtime gain changes, real-hardware launches, raw serial/CAN writes). Blocks
  self-matching `pkill -f` patterns. Mode via `ROBOTICS_MOTION_GUARD=ask|deny|off`.
- New skill `servo-arm-bringup`: bring-up, calibration and tuning of serial-bus servo arms
  (SO-100/SO-101, Koch, Feetech STS, Dynamixel), from measurements on a real SO-101.
- New command `/robot-status`: read-only health report of a running robot.
- 11 new read-only MCP tools: `ros2_control_list_controllers`,
  `ros2_control_list_hardware_interfaces`, `ros2_control_list_hardware_components`,
  `ros2_topic_hz`, `ros2_topic_info`, `ros2_service_list`, `ros2_action_list`,
  `ros2_param_get`, `ros2_tf_lookup`, `ros2_joint_snapshot`, `ros2_bag_info`.
- `robotics-safety-reviewer` checks servo-arm code (bus read validation, activate-without-snap,
  register restore, gripper force floors, forced-contact tests).
- Eval cases `servo-arm-shake` and `servo-gripper-safety`.
- `tests/`: pytest suite for the motion guard and the MCP server (tool registry, name
  validation, SIGINT flush), run in CI. CI also checks command frontmatter and Python hooks.
- Plugin icon.

## [1.2.0] - 2026-09-20

### Added
- New skill `ros2-control`: a dedicated deep dive on writing a `hardware_interface::SystemInterface`, `controller_manager` YAML, standard controllers (`diff_drive_controller`, `joint_trajectory_controller`), and the real-time/safety rules for `read()`/`write()`. Cross-referenced from `urdf-xacro-builder`, `nav2-moveit2-config`, and `ros2-ecosystem-packages`, which no longer duplicates this content.
- New subagent `agents/robotics-safety-reviewer`: reviews robotics diffs (URDF/Xacro, `ros2_control`, rclpy/rclcpp, Nav2/MoveIt 2, micro-ROS firmware) for physically dangerous or silently-breaking defects, ranked by severity.
- Two new read-only MCP tools: `ros2_param_list` (list a node's declared parameters) and `ros2_interface_show` (show a message/service/action's field definition).
- `evals/`: a `claude plugin eval` suite with three cases proving `urdf-xacro-builder` and `ros2-control` trigger on natural phrasing, and that no plugin skill fires on an unrelated request.
- CI: agent frontmatter and eval-suite structure checks.

## [1.1.0] - 2026-09-15

### Added
- New skill `ros2-ecosystem-packages`: a curated reference to the 20 most important ROS 2 packages (`ros2_control`, `tf2`, `navigation2`, `moveit2`, `slam_toolbox`, `robot_localization`, `rosbag2`, `rviz2`, `ros_gz`, `image_transport`/`cv_bridge`, `behaviortree.cpp`, micro-ROS, and more), with when-to-use guidance and cross-references into the other skills.

- `.claude-plugin/marketplace.json` so the plugin can be installed via `/plugin marketplace add` + `/plugin install`, in addition to `claude plugin add github:...`.
- `.github/workflows/test.yml`: CI validating plugin/marketplace/hook JSON, `SKILL.md` frontmatter, `shellcheck`-clean hook scripts, and an MCP server compile + smoke-start check on every push/PR.

### Changed
- Pinned `mcp-servers/ros2-mcp-server/requirements.txt` to `mcp>=1.2.0,<2.0.0` — the `mcp` 2.x release renamed `FastMCP` to `MCPServer`, which broke the server's import.

## [1.0.0] - 2026-09-15

### Added
- Initial public release.
- Skills: `ros2-workspace`, `urdf-xacro-builder`, `embedded-ros-bridge`, `nav2-moveit2-config`.
- Hooks: `verify_urdf.sh` (Xacro/URDF validation on write), `colcon_build_check.sh` (scoped build check on new node source files).
- `ros2-mcp-server`: read-only MCP server for live `ros2`/`gz` introspection (nodes, topics, topic echo, Gazebo world state).
- `README.md`, `CONTRIBUTING.md`, MIT `LICENSE`.
