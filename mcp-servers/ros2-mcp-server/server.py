#!/usr/bin/env python3
"""Read-only MCP server exposing ROS 2 and Gazebo introspection tools to Claude Code.

Every tool shells out to the `ros2` / `gz` CLIs with argument lists (never a shell string),
enforces a strict allowlist regex on any model-supplied identifier (node/topic names), and
bounds every subprocess with a timeout. No tool here can publish a message, set a parameter,
or change node/lifecycle state — this server is intentionally observation-only so Claude can
safely inspect a running robot or simulation without being able to command it.
"""

from __future__ import annotations

import re
import shutil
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


def _run(args: list[str], timeout: float = _DEFAULT_TIMEOUT) -> str:
    """Run a command with no shell involved and return its captured output as text.

    When the command was itself wrapped in the `timeout` coreutil (used to bound streaming
    commands like `topic echo`), an exit code of 124 means "ran for the full duration and was
    stopped on schedule" — that is success, not failure, so it is not reported as an error.
    """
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

    timed_out_by_design = args[0] == "timeout" and result.returncode == 124
    if result.returncode != 0 and not timed_out_by_design:
        return (
            f"[command exited with code {result.returncode}]\n"
            f"stdout:\n{result.stdout.strip()}\n"
            f"stderr:\n{result.stderr.strip()}"
        )
    return result.stdout.strip() or "(no output within the capture window)"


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
def ros2_topic_echo(topic_name: str, duration_seconds: float = 1.0) -> str:
    """Capture messages published on a ROS 2 topic for a bounded window, then stop.

    This never streams indefinitely: the capture window is clamped to 0.5-5 seconds and the
    underlying process is killed by the `timeout` coreutil at the end of that window, so the
    call always returns promptly with whatever messages arrived instead of hanging.

    Args:
        topic_name: Topic name as returned by ros2_topic_list, e.g. '/scan'.
        duration_seconds: How long to listen before stopping (0.5-5.0, default 1.0).
    """
    _require("ros2")
    _require("timeout", "Install GNU coreutils")
    _validate_name(topic_name, "topic")
    window = _clamp_duration(duration_seconds)
    return _run(
        ["timeout", f"{window}s", "ros2", "topic", "echo", topic_name],
        timeout=window + 5.0,
    )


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
    _require("timeout", "Install GNU coreutils")
    _validate_name(topic_name, "topic")
    window = _clamp_duration(duration_seconds)
    return _run(
        ["timeout", f"{window}s", "gz", "topic", "-e", "-t", topic_name],
        timeout=window + 5.0,
    )


if __name__ == "__main__":
    mcp.run(transport="stdio")
