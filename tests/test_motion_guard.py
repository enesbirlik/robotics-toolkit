"""Unit tests for hooks/scripts/motion_guard.py (run with `python3 -m pytest tests`)."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "hooks" / "scripts" / "motion_guard.py"
_spec = importlib.util.spec_from_file_location("motion_guard", SCRIPT)
mg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mg)


@pytest.mark.parametrize(
    "command",
    [
        "ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'",
        "ros2 topic pub -r 10 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory '{}'",
        "source install/setup.bash && ros2 topic pub /gripper_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.3]}'",
        "ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{}'",
        "ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{}'",
        "ros2 service call /controller_manager/switch_controller controller_manager_msgs/srv/SwitchController '{}'",
        "ros2 service call /enable_torque std_srvs/srv/SetBool '{data: true}'",
        "ros2 control switch_controllers --activate arm_controller",
        "ros2 control set_hardware_component_state so101 active",
        "ros2 control load_controller --set-state active arm_controller",
        "ros2 param set /arm_controller gains.shoulder_lift.p 32.0",
        "ros2 param load /pid_node gains.yaml",
        "ros2 launch my_robot bringup.launch.py use_mock_hardware:=false",
        "timeout 5 ros2 topic pub /motor_cmd std_msgs/msg/Int32 '{data: 100}'",
        "ROS_DOMAIN_ID=3 ros2 topic pub /servo_target std_msgs/msg/Float64 '{data: 1.0}'",
        "printf '\\xff\\xff\\x01' > /dev/ttyACM0",
        "cansend can0 123#DEADBEEF",
    ],
)
def test_motion_commands_are_flagged(command):
    result = mg.evaluate(command)
    assert result is not None, command
    assert result[0] == "motion"


@pytest.mark.parametrize(
    "command",
    [
        "ros2 topic list -t",
        "ros2 topic echo /joint_states --once",
        "ros2 topic hz /camera/image_raw",
        "ros2 topic pub --once /chatter std_msgs/msg/String '{data: hi}'",
        "ros2 action list",
        "ros2 service call /get_state lifecycle_msgs/srv/GetState '{}'",
        "ros2 control list_controllers",
        "ros2 control list_hardware_interfaces",
        "ros2 control load_controller arm_controller",
        "ros2 param get /arm_controller gains.shoulder_lift.p",
        "ros2 param set /camera_node exposure 100",
        "ros2 launch my_robot bringup.launch.py use_mock_hardware:=true",
        "colcon build --packages-select my_robot && ros2 launch my_robot sim.launch.py",
        "cat /dev/ttyACM0",
        "grep -r cmd_vel src/",
        "pkill demo",
        "pkill -f '[d]emo.launch.py' ; sleep 1",
    ],
)
def test_safe_commands_pass(command):
    assert mg.evaluate(command) is None, command


@pytest.mark.parametrize(
    "command",
    [
        "pkill -f demo.launch.py; ros2 launch so101 demo.launch.py",
        "pkill -f one_shot.py",
        "pkill -INT -f ros2_control_node && sleep 2",
    ],
)
def test_pkill_self_match_is_denied(command):
    kind, reason = mg.evaluate(command)
    assert kind == "pkill"
    assert "pkill -f '[" in reason


def _run_hook(payload: dict, mode: str | None = None) -> str:
    env = dict(os.environ)
    env.pop("ROBOTICS_MOTION_GUARD", None)
    if mode is not None:
        env["ROBOTICS_MOTION_GUARD"] = mode
    proc = subprocess.run(
        [sys.executable, str(SCRIPT)],
        input=json.dumps(payload),
        capture_output=True,
        text=True,
        env=env,
        check=True,
    )
    return proc.stdout


def _bash(command: str) -> dict:
    return {"tool_name": "Bash", "tool_input": {"command": command}}


def test_hook_asks_by_default():
    out = json.loads(_run_hook(_bash("ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{}'")))
    spec = out["hookSpecificOutput"]
    assert spec["hookEventName"] == "PreToolUse"
    assert spec["permissionDecision"] == "ask"
    assert "cmd_vel" in spec["permissionDecisionReason"]


def test_hook_deny_mode():
    out = json.loads(_run_hook(_bash("ros2 action send_goal /move_action x '{}'"), mode="deny"))
    assert out["hookSpecificOutput"]["permissionDecision"] == "deny"


def test_hook_off_mode_is_silent():
    assert _run_hook(_bash("ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{}'"), mode="off") == ""


def test_hook_ignores_other_tools_and_bad_input():
    assert _run_hook({"tool_name": "Write", "tool_input": {"file_path": "x"}}) == ""
    proc = subprocess.run([sys.executable, str(SCRIPT)], input="not json", capture_output=True,
                          text=True, check=True)
    assert proc.stdout == ""


def test_off_mode_also_disables_pkill_check():
    # off disables everything, including the pkill check: the user opted out entirely.
    assert _run_hook(_bash("pkill -f demo.launch.py; echo hi"), mode="off") == ""
