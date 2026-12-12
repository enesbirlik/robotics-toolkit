"""Checks on the MCP server that need no ROS 2 install (run with `python3 -m pytest tests`)."""

from __future__ import annotations

import asyncio
import sys
from pathlib import Path

import pytest

pytest.importorskip("mcp")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mcp-servers" / "ros2-mcp-server"))
import server  # noqa: E402

EXPECTED = {
    "ros2_node_list", "ros2_node_info", "ros2_topic_list", "ros2_topic_echo", "ros2_param_list",
    "ros2_interface_show", "gz_topic_list", "gz_topic_echo",
    "ros2_control_list_controllers", "ros2_control_list_hardware_interfaces",
    "ros2_control_list_hardware_components", "ros2_topic_hz", "ros2_topic_info",
    "ros2_service_list", "ros2_action_list", "ros2_param_get", "ros2_tf_lookup",
    "ros2_joint_snapshot", "ros2_bag_info",
}

# Words that would indicate a tool can change the robot's state.
FORBIDDEN = ("pub", "send_goal", "call", "set", "load", "switch", "kill", "lifecycle")


def _tools():
    return {t.name for t in asyncio.run(server.mcp.list_tools())}


def test_all_tools_registered():
    assert _tools() == EXPECTED


def test_no_tool_name_suggests_writing():
    for name in _tools():
        parts = name.split("_")
        assert not any(word in parts for word in FORBIDDEN), name


@pytest.mark.parametrize("bad", ["/a b", "/a;rm -rf ~", "$(id)", "`id`", "a|b", "", "x" * 300])
def test_names_are_validated(bad):
    with pytest.raises(ValueError):
        server._validate_name(bad, "topic")


def test_bag_path_rejects_traversal():
    with pytest.raises(ValueError):
        server.ros2_bag_info("../../etc")


def test_missing_verb_hint():
    text = "ros2: error: argument ...: invalid choice: 'action' (choose from 'control')"
    assert "ros2action" in server._missing_verb_hint(text)
    assert server._missing_verb_hint("all good") == ""


def test_run_bounded_flushes_python_output():
    # A Python child that prints then blocks: SIGINT must let the buffered line through.
    code = "import time,sys; print('hello-from-child'); time.sleep(30)"
    out = server._run_bounded([sys.executable, "-c", code], 1.0)
    assert "hello-from-child" in out
