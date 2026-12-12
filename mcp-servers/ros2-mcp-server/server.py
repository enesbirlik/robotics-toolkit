#!/usr/bin/env python3
"""Read-only MCP server exposing ROS 2 and Gazebo introspection tools to Claude Code.

Every tool shells out to the `ros2` / `gz` CLIs with argument lists (never a shell string),
enforces a strict allowlist regex on any model-supplied identifier (node/topic names), and
bounds every subprocess with a timeout. No tool here can publish a message, set a parameter,
or change node/lifecycle state — this server is intentionally observation-only so Claude can
safely inspect a running robot or simulation without being able to command it.
"""

from __future__ import annotations

import os
import re
import shutil
import signal
import subprocess

from mcp.server.fastmcp import FastMCP

mcp = FastMCP("ros2-introspection")


# ROS 2 graph names (nodes/topics/services) and Gazebo transport topics all fit this
# conservative shape: no spaces, quotes, or shell metacharacters of any kind.
_NAME_RE = re.compile(r"^[A-Za-z0-9_/.\-]{1,256}$")
_DEFAULT_TIMEOUT = 10.0
_MIN_DURATION = 0.5
_MAX_DURATION = 5.0


class ToolUnavailableError(RuntimeError):
    """Raised when a required CLI binary is not on PATH."""


def _require(binary: str, hint: str = "Source your ROS 2 / Gazebo environment") -> None:
    if shutil.which(binary) is None:
        raise ToolUnavailableError(
            f"'{binary}' was not found on PATH. {hint} "
            "(e.g. 'source /opt/ros/<distro>/setup.bash') before using this tool."
        )


def _validate_name(name: str, kind: str) -> str:
    if not _NAME_RE.match(name):
        raise ValueError(
            f"Rejected {kind} name {name!r}: must match {_NAME_RE.pattern!r} "
            "(no shell metacharacters, spaces, or control characters allowed)."
        )
    return name


def _clamp_duration(seconds: float) -> float:
    return max(_MIN_DURATION, min(seconds, _MAX_DURATION))


_MISSING_VERB_RE = re.compile(r"invalid choice: '([a-z_]+)'")


def _missing_verb_hint(text: str) -> str:
    """If the ros2 CLI rejected a verb because its package isn't installed, say how to fix it."""
    m = _MISSING_VERB_RE.search(text)
    if not m:
        return ""
    verb = m.group(1)
    distro = os.environ.get("ROS_DISTRO", "<distro>")
    return (
        f"\n[hint] The '{verb}' verb is not installed in this ROS 2 environment (minimal "
        f"installs ship without it). Install it with: sudo apt install ros-{distro}-ros2{verb}"
    )


def _format(returncode: int, stdout: str, stderr: str, ok_codes: tuple[int, ...] = (0,)) -> str:
    if returncode not in ok_codes:
        return (
            f"[command exited with code {returncode}]\n"
            f"stdout:\n{stdout.strip()}\n"
            f"stderr:\n{stderr.strip()}"
            f"{_missing_verb_hint(stdout + stderr)}"
        )
    return stdout.strip() or "(no output within the capture window)"


def _run(args: list[str], timeout: float = _DEFAULT_TIMEOUT) -> str:
    """Run a command that exits on its own (no shell involved) and return its output as text."""
    try:
        result = subprocess.run(
            args,
            shell=False,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except FileNotFoundError as exc:
        raise ToolUnavailableError(str(exc)) from exc
    except subprocess.TimeoutExpired as exc:
        raise TimeoutError(f"Command timed out after {timeout}s: {' '.join(args)}") from exc
    return _format(result.returncode, result.stdout, result.stderr)


def _run_bounded(args: list[str], window: float) -> str:
    """Run a streaming command (echo, hz, tf2_echo) for `window` seconds, then stop it.

    The command is stopped with SIGINT, not SIGTERM: Python-based ros2 CLI verbs block-buffer
    stdout when it is a pipe, and only SIGINT lets them flush before exiting. With SIGTERM
    (what the `timeout` coreutil sends) `ros2 topic hz` loses everything it printed. The child
    runs in its own session so the signal can reach the whole process group.
    """
    try:
        proc = subprocess.Popen(
            args,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )
    except FileNotFoundError as exc:
        raise ToolUnavailableError(str(exc)) from exc
    stopped_by_us = False
    try:
        out, err = proc.communicate(timeout=window)
    except subprocess.TimeoutExpired:
        stopped_by_us = True
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            out, err = proc.communicate(timeout=3.0)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            out, err = proc.communicate()
    if stopped_by_us:
        # Stopped on schedule: whatever it printed is the result, regardless of exit code.
        if out.strip():
            return out.strip()
        return _format(1, out, err) if err.strip() else "(no output within the capture window)"
    return _format(proc.returncode, out, err)


@mcp.tool()
def ros2_node_list() -> str:
    """List all currently running ROS 2 nodes visible on the graph."""
    _require("ros2")
    return _run(["ros2", "node", "list"])


@mcp.tool()
def ros2_node_info(node_name: str) -> str:
    """Show publishers, subscribers, services, and actions for one ROS 2 node.

    Args:
        node_name: Fully-qualified node name as returned by ros2_node_list, e.g. '/talker'.
    """
    _require("ros2")
    _validate_name(node_name, "node")
    return _run(["ros2", "node", "info", node_name])


@mcp.tool()
def ros2_topic_list() -> str:
    """List all active ROS 2 topics together with their message types."""
    _require("ros2")
    return _run(["ros2", "topic", "list", "-t"])


@mcp.tool()
def ros2_topic_echo(topic_name: str, duration_seconds: float = 2.0, max_messages: int = 3) -> str:
    """Capture messages published on a ROS 2 topic for a bounded window, then stop.

    This never streams indefinitely: the capture window is clamped to 0.5-5 seconds and the
    underlying process is stopped with SIGINT at the end of that window, so the call always
    returns promptly. Only the newest `max_messages` messages are returned (a 100 Hz topic
    would otherwise flood the context), and long arrays are truncated to 32 elements.
    Discovery takes about a second, so very short windows may see nothing.

    Args:
        topic_name: Topic name as returned by ros2_topic_list, e.g. '/scan'.
        duration_seconds: How long to listen before stopping (0.5-5.0, default 2.0).
        max_messages: How many of the newest messages to return (1-20, default 3).
    """
    _require("ros2")
    _validate_name(topic_name, "topic")
    window = _clamp_duration(duration_seconds)
    keep = max(1, min(int(max_messages), 20))
    if keep == 1:
        return _run(["ros2", "topic", "echo", "--once", "--truncate-length", "32",
                     "--timeout", str(int(window + 0.999)), topic_name], timeout=window + 10.0)
    out = _run_bounded(["ros2", "topic", "echo", "--truncate-length", "32", topic_name], window)
    msgs = [m.strip() for m in out.split("\n---") if m.strip()]
    if len(msgs) <= keep:
        return out
    return f"({len(msgs)} messages in {window:.1f} s; newest {keep} shown)\n" + "\n---\n".join(msgs[-keep:])


@mcp.tool()
def ros2_param_list(node_name: str) -> str:
    """List the declared parameters of one ROS 2 node.

    Args:
        node_name: Fully-qualified node name as returned by ros2_node_list, e.g. '/talker'.
    """
    _require("ros2")
    _validate_name(node_name, "node")
    return _run(["ros2", "param", "list", node_name])


@mcp.tool()
def ros2_interface_show(interface_type: str) -> str:
    """Show the field definition of a ROS 2 message, service, or action type.

    Useful for checking a message's exact fields before writing code that publishes,
    subscribes to, or parses it, instead of guessing field names.

    Args:
        interface_type: Fully-qualified interface name, e.g. 'geometry_msgs/msg/Twist',
            'std_srvs/srv/SetBool', or 'nav2_msgs/action/NavigateToPose'.
    """
    _require("ros2")
    _validate_name(interface_type, "interface type")
    return _run(["ros2", "interface", "show", interface_type])


# --- ros2_control ------------------------------------------------------------------------


def _cm_args(controller_manager: str) -> list[str]:
    _validate_name(controller_manager, "controller manager")
    return ["-c", controller_manager]


@mcp.tool()
def ros2_control_list_controllers(controller_manager: str = "/controller_manager") -> str:
    """List the controllers loaded in a ros2_control controller manager, with type and state.

    The first thing to check when a robot ignores commands: a controller that is 'inactive'
    or missing accepts goals nowhere, and two active controllers claiming the same joint
    cannot both be active.

    Args:
        controller_manager: Controller manager node name (default '/controller_manager').
    """
    _require("ros2")
    return _run(["ros2", "control", "list_controllers", "--verbose",
                 *_cm_args(controller_manager)])


@mcp.tool()
def ros2_control_list_hardware_interfaces(controller_manager: str = "/controller_manager") -> str:
    """List every command and state interface exported by the hardware, and which are claimed.

    Args:
        controller_manager: Controller manager node name (default '/controller_manager').
    """
    _require("ros2")
    return _run(["ros2", "control", "list_hardware_interfaces", *_cm_args(controller_manager)])


@mcp.tool()
def ros2_control_list_hardware_components(controller_manager: str = "/controller_manager") -> str:
    """List hardware components (systems, actuators, sensors) and their lifecycle state.

    Args:
        controller_manager: Controller manager node name (default '/controller_manager').
    """
    _require("ros2")
    return _run(["ros2", "control", "list_hardware_components", "--verbose",
                 *_cm_args(controller_manager)])


# --- graph health --------------------------------------------------------------------------


@mcp.tool()
def ros2_topic_hz(topic_name: str, duration_seconds: float = 3.0) -> str:
    """Measure the publish rate of a topic over a bounded window (min/max/std of the period).

    Use it to confirm a sensor or controller is actually running at its configured rate, or
    to spot jitter (a large max period or std dev) before blaming control code.

    Args:
        topic_name: Topic name, e.g. '/joint_states'.
        duration_seconds: Measurement window (2.0-5.0 s, default 3.0; the first report
            appears after about one second).
    """
    _require("ros2")
    _validate_name(topic_name, "topic")
    window = max(2.0, _clamp_duration(duration_seconds))
    return _run_bounded(["ros2", "topic", "hz", topic_name], window)


@mcp.tool()
def ros2_topic_info(topic_name: str) -> str:
    """Show a topic's type and every publisher/subscriber with its QoS profile.

    The QoS listing is what explains "subscriber connected but receives nothing": a
    RELIABLE subscriber never matches a BEST_EFFORT publisher, and a VOLATILE subscriber gets
    nothing from a latched (TRANSIENT_LOCAL) topic published before it joined.

    Args:
        topic_name: Topic name, e.g. '/scan'.
    """
    _require("ros2")
    _validate_name(topic_name, "topic")
    return _run(["ros2", "topic", "info", "--verbose", topic_name])


@mcp.tool()
def ros2_service_list() -> str:
    """List all ROS 2 services with their types."""
    _require("ros2")
    return _run(["ros2", "service", "list", "-t"])


@mcp.tool()
def ros2_action_list() -> str:
    """List all ROS 2 action servers with their types."""
    _require("ros2")
    return _run(["ros2", "action", "list", "-t"])


@mcp.tool()
def ros2_param_get(node_name: str, parameter_name: str) -> str:
    """Read the current value of one parameter on a running node (read-only).

    Args:
        node_name: Fully-qualified node name, e.g. '/arm_controller'.
        parameter_name: Parameter name as listed by ros2_param_list, e.g. 'gains.joint1.p'.
    """
    _require("ros2")
    _validate_name(node_name, "node")
    _validate_name(parameter_name, "parameter")
    return _run(["ros2", "param", "get", node_name, parameter_name])


# --- TF and joints -------------------------------------------------------------------------


def _tf2_echo_binary() -> list[str]:
    """Prefer the tf2_echo executable directly: minimal installs lack the `ros2 run` verb."""
    prefix = os.environ.get("AMENT_PREFIX_PATH", "")
    for root in prefix.split(os.pathsep):
        candidate = os.path.join(root, "lib", "tf2_ros", "tf2_echo")
        if root and os.access(candidate, os.X_OK):
            return [candidate]
    _require("ros2")
    return ["ros2", "run", "tf2_ros", "tf2_echo"]


@mcp.tool()
def ros2_tf_lookup(target_frame: str, source_frame: str, duration_seconds: float = 2.0) -> str:
    """Look up the transform between two TF frames (translation, rotation as RPY in degrees).

    Answers "where is the gripper relative to the base right now" and catches broken TF
    trees (unconnected frames, stale transforms, wrong parent) before they surface as
    planning or navigation failures.

    Args:
        target_frame: Frame to express the pose in, e.g. 'base_link' or 'map'.
        source_frame: Frame whose pose you want, e.g. 'gripper_link' or 'base_footprint'.
        duration_seconds: Listening window (1.5-5.0 s, default 2.0).
    """
    _validate_name(target_frame, "frame")
    _validate_name(source_frame, "frame")
    window = max(1.5, _clamp_duration(duration_seconds))
    out = _run_bounded([*_tf2_echo_binary(), target_frame, source_frame], window)
    # tf2_echo repeats the same block once per second: keep only the newest one.
    blocks = out.split("At time ")
    if len(blocks) > 1:
        return "At time " + blocks[-1].strip()
    return out


@mcp.tool()
def ros2_joint_snapshot(topic_name: str = "/joint_states") -> str:
    """Read one sensor_msgs/JointState message and show each joint as a table.

    Positions are given in radians and in degrees (revolute joints) so joint-limit and
    calibration questions can be answered at a glance. Read-only: nothing is commanded.

    Args:
        topic_name: JointState topic (default '/joint_states').
    """
    _require("ros2")
    _validate_name(topic_name, "topic")
    raw = _run(["ros2", "topic", "echo", "--once", "--timeout", "5", topic_name],
               timeout=_DEFAULT_TIMEOUT)
    try:
        import yaml  # PyYAML ships with every ROS 2 install.

        body = raw[raw.find("header:"):] if "header:" in raw else raw
        msg = yaml.safe_load(body.split("\n---")[0])
        names = msg["name"]
    except Exception:
        return raw
    pos = msg.get("position") or []
    vel = msg.get("velocity") or []
    eff = msg.get("effort") or []
    stamp = msg.get("header", {}).get("stamp", {})
    lines = [
        f"stamp: {stamp.get('sec', '?')}.{int(stamp.get('nanosec', 0)):09d}",
        f"{'joint':<24}{'pos [rad]':>12}{'pos [deg]':>12}{'vel':>10}{'effort':>10}",
    ]
    for i, name in enumerate(names):
        p = pos[i] if i < len(pos) else float("nan")
        v = vel[i] if i < len(vel) else float("nan")
        e = eff[i] if i < len(eff) else float("nan")
        lines.append(f"{name:<24}{p:>12.4f}{p * 57.29577951308232:>12.2f}{v:>10.3f}{e:>10.2f}")
    return "\n".join(lines)


# --- recordings ----------------------------------------------------------------------------

_PATH_RE = re.compile(r"^[A-Za-z0-9_/.\-~]{1,512}$")


@mcp.tool()
def ros2_bag_info(bag_path: str) -> str:
    """Summarise a rosbag2 recording: duration, message counts per topic, storage format.

    Args:
        bag_path: Path to the bag directory (or its .mcap/.db3 file).
    """
    if not _PATH_RE.match(bag_path) or ".." in bag_path.split("/"):
        raise ValueError(f"Rejected bag path {bag_path!r}: plain path characters only, no '..'.")
    _require("ros2")
    return _run(["ros2", "bag", "info", os.path.expanduser(bag_path)], timeout=30.0)


@mcp.tool()
def gz_topic_list() -> str:
    """List all active Gazebo (gz-transport) topics in the running simulation."""
    _require("gz")
    return _run(["gz", "topic", "-l"])


@mcp.tool()
def gz_topic_echo(topic_name: str, duration_seconds: float = 1.0) -> str:
    """Capture messages published on a Gazebo simulation topic for a bounded window.

    Args:
        topic_name: Topic name as returned by gz_topic_list, e.g. '/world/default/clock'.
        duration_seconds: How long to listen before stopping (0.5-5.0, default 1.0).
    """
    _require("gz")
    _validate_name(topic_name, "topic")
    return _run_bounded(["gz", "topic", "-e", "-t", topic_name], _clamp_duration(duration_seconds))


if __name__ == "__main__":
    mcp.run(transport="stdio")
