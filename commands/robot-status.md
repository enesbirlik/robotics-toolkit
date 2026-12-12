---
description: Read-only health check of a running ROS 2 robot or simulation — controllers, hardware, joint states, rates, and TF — with problems listed first.
argument-hint: "[base_frame tool_frame]"
allowed-tools: mcp__plugin_robotics-toolkit_ros2__*, mcp__ros2__*
---

Give a health report of the ROS 2 system that is running right now. Use only the read-only
`ros2` MCP tools from this plugin. Do not publish, call services, send goals, set
parameters, or run shell commands that could move the robot.

Steps:

1. `ros2_node_list` and `ros2_topic_list`. If the graph is empty, say so, suggest checking
   `ROS_DOMAIN_ID` / that the environment is sourced, and stop.
2. If a `/controller_manager` node exists: `ros2_control_list_controllers`,
   `ros2_control_list_hardware_components`, `ros2_control_list_hardware_interfaces`.
   Flag controllers that are not `active`, hardware components that are not `active`, and
   command interfaces that are `[unavailable]` or claimed by nothing.
3. If `/joint_states` exists: `ros2_joint_snapshot` and `ros2_topic_hz` on it. Flag NaN
   positions, a rate far from the controller manager's `update_rate`, and large max period /
   std dev (jitter).
4. Rate-check up to three sensor topics (camera, scan, imu, odom — whichever exist) with
   `ros2_topic_hz`.
5. TF: if the user passed two frames in `$ARGUMENTS`, look up that transform with
   `ros2_tf_lookup`. Otherwise try `base_link` to the last link in the joint list's chain if
   it is obvious, else skip.

Rate measurements: run the `ros2_topic_hz` calls **one at a time, never in parallel**. Several
CLI subscribers starting at once load the CPU and DDS discovery and produce false gaps (a
healthy 100 Hz `/joint_states` showed a 323 ms "gap" that way; a clean 20 s capture had none
over 11 ms). Before reporting a single large max period as a problem, measure that topic once
more on its own; report it only if it repeats, and say whether it did.

Report format: start with a short **Problems** list (or "No problems found"), then a compact
table per section. Keep raw tool output out of the reply unless it is needed to explain a
problem.
