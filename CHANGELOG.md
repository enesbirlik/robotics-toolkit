# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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
