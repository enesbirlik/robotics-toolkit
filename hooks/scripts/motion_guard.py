#!/usr/bin/env python3
"""PreToolUse hook: makes Claude stop and ask before a shell command can move a real robot.

Claude Code sends the pending Bash call as JSON on stdin. This script looks for commands that
publish actuator setpoints, send motion goals, switch controllers, change controller gains, or
bring up real (non-mock) hardware, and answers with a permission decision:

    ask   (default)  the user sees the command and the reason, and approves or refuses it
    deny             the command is blocked and Claude is told why
    off              the guard is disabled

Set the mode with the ROBOTICS_MOTION_GUARD environment variable.

It also blocks one non-motion trap that bites robotics sessions often: `pkill -f <pattern>`
where the pattern also appears in the shell's own command line, which kills the shell running
the command before the rest of it runs (common when stopping a launch and restarting it in one
line). The fix it suggests is the bracket trick, e.g. `pkill -f '[d]emo.launch.py'`.

Anything it does not recognise passes through silently (exit 0, no output). The script never
fails a tool call because of its own error: on a parse problem it stays out of the way.
"""

from __future__ import annotations

import json
import os
import re
import shlex
import sys

# Topic names that usually carry actuator setpoints. Matched against the topic argument of
# `ros2 topic pub` (case-insensitive, anywhere in the name).
_ACTUATOR_TOPIC = re.compile(
    r"cmd_vel|twist|joint_trajectory|trajectory|command|commands|cmd\b|/cmd|setpoint|"
    r"target|goal|gripper|servo|motor|torque|effort|velocity|position|pwm|thrust|"
    r"actuator|joint_states_cmd|teleop|estop|e_stop|enable",
    re.IGNORECASE,
)

# Services whose call changes what the hardware does.
_ACTUATOR_SERVICE = re.compile(
    r"switch_controller|set_hardware_component_state|load_controller|configure_controller|"
    r"torque|enable|disable|arm\b|/arm|disarm|motor|servo|estop|e_stop|reset|home|calibrat|"
    r"gripper|move|execute|start|stop|power",
    re.IGNORECASE,
)

# `ros2 control` verbs that change controller or hardware state.
_CONTROL_VERBS = {
    "switch_controllers",
    "switch_controller",
    "set_controller_state",
    "set_hardware_component_state",
    "load_controller",
    "reload_controller_libraries",
    "unload_controller",
}

# Parameter names that look like control gains or limits.
_GAIN_PARAM = re.compile(
    r"(^|[._/])(p|i|d|kp|ki|kd|gains?|pid|i_clamp\w*|i_max|antiwindup|ff\w*|feedforward|"
    r"max_velocity|max_acceleration|max_effort|torque\w*|current_limit|speed\w*|"
    r"stop_trajectory_duration|constraints\w*|goal_time)([._/]|$)",
    re.IGNORECASE,
)

# Launch arguments that select real hardware.
_REAL_HW_ARG = re.compile(
    r"\b(use_mock_hardware|use_fake_hardware|mock_hardware|fake_hardware|use_sim|sim)"
    r":=(false|False|0)\b"
)

# Direct writes to serial/CAN devices (servo buses, motor controllers).
_DEVICE_WRITE = re.compile(r">\s*/dev/(tty(ACM|USB|S|AMA)\d+|serial/\S+)")
_CAN_SEND = re.compile(r"(^|\s)cansend\s")

_SEGMENT_SPLIT = re.compile(r"\|\||&&|[;|\n&]")


def _segments(command: str) -> list[list[str]]:
    """Split a shell command into simple commands, each as a token list.

    This is a heuristic, not a shell parser: it splits on control operators and then
    tokenises each piece with shlex, falling back to whitespace when quoting is unbalanced.
    """
    out: list[list[str]] = []
    for piece in _SEGMENT_SPLIT.split(command):
        piece = piece.strip().lstrip("({").strip()
        if not piece:
            continue
        try:
            tokens = shlex.split(piece, comments=True)
        except ValueError:
            tokens = piece.split()
        # Drop leading env assignments, `timeout 5`, `sudo`, `exec`, `nohup`, `setsid`.
        while tokens:
            head = tokens[0]
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*=", head) or head in {
                "sudo", "exec", "nohup", "setsid", "time", "command", "env",
            }:
                tokens = tokens[1:]
            elif head == "timeout" and len(tokens) > 1:
                tokens = tokens[2:] if not tokens[1].startswith("-") else tokens[3:]
            else:
                break
        if tokens:
            out.append(tokens)
    return out


def _positional(tokens: list[str], start: int) -> list[str]:
    """Positional arguments after index `start`, skipping `--flag value` style options."""
    pos: list[str] = []
    skip_next = False
    for tok in tokens[start:]:
        if skip_next:
            skip_next = False
            continue
        if tok.startswith("-"):
            # Options of `ros2 topic pub` / `ros2 service call` that take a value.
            if tok in {"-r", "--rate", "-t", "--times", "-w", "--wait-matching-subscriptions",
                       "--qos-profile", "--qos-depth", "--qos-history", "--qos-reliability",
                       "--qos-durability", "--node-name", "-c", "--controller-manager",
                       "--keep-alive", "--max-wait-time-secs"}:
                skip_next = True
            continue
        pos.append(tok)
    return pos


def _check_ros2(tokens: list[str]) -> str | None:
    if len(tokens) < 3 or os.path.basename(tokens[0]) != "ros2":
        return None
    verb, sub = tokens[1], tokens[2]

    if verb == "topic" and sub == "pub":
        args = _positional(tokens, 3)
        topic = args[0] if args else ""
        if _ACTUATOR_TOPIC.search(topic):
            return f"publishes to '{topic}', which looks like an actuator/command topic"
        return None

    if verb == "action" and sub == "send_goal":
        args = _positional(tokens, 3)
        name = args[0] if args else "?"
        kind = args[1] if len(args) > 1 else ""
        return f"sends an action goal to '{name}' {kind}".rstrip() + " (motion/navigation goals move the robot)"

    if verb == "service" and sub == "call":
        args = _positional(tokens, 3)
        name = args[0] if args else ""
        if _ACTUATOR_SERVICE.search(name):
            return f"calls service '{name}', which looks like it changes hardware/controller state"
        return None

    if verb == "control" and sub in _CONTROL_VERBS:
        if sub == "load_controller" and "--set-state" not in tokens and "active" not in tokens:
            return None
        return f"runs 'ros2 control {sub}', which changes which controllers drive the hardware"

    if verb == "param" and sub in {"set", "load"}:
        args = _positional(tokens, 3)
        if sub == "load":
            node = args[0] if args else "?"
            return f"loads a parameter file into '{node}' at runtime (may change gains or limits)"
        if len(args) >= 2 and _GAIN_PARAM.search(args[1]):
            return f"sets parameter '{args[1]}' on '{args[0]}' at runtime (looks like a gain or limit)"
        return None

    if verb == "launch":
        joined = " ".join(tokens)
        if _REAL_HW_ARG.search(joined):
            return "launches with real (non-mock) hardware selected"
        return None

    return None


def _check_pkill(tokens: list[str], command: str) -> str | None:
    """`pkill -f PAT` / `pgrep -f PAT | xargs kill` self-match trap."""
    name = os.path.basename(tokens[0])
    if name not in {"pkill", "killall"}:
        return None
    if "-f" not in tokens and "--full" not in tokens:
        return None
    args = [t for t in tokens[1:] if not t.startswith("-")]
    # Skip a signal given as `-s SIG` (its value is positional-looking).
    if "-s" in tokens:
        idx = tokens.index("-s")
        if idx + 1 < len(tokens) and tokens[idx + 1] in args:
            args.remove(tokens[idx + 1])
    if not args:
        return None
    pattern = args[-1]
    if "[" in pattern:  # already uses the bracket trick, or a character class
        return None
    try:
        if not re.search(pattern, command):
            return None
    except re.error:
        if pattern not in command:
            return None
    # The pattern is always in the command line of the shell that runs it (agent harnesses
    # wrap the command in `bash -c ...`), so the shell itself matches.
    fixed = f"[{pattern[0]}]{pattern[1:]}" if pattern else pattern
    return (
        f"`pkill -f {pattern}` matches the shell that runs this very command (the pattern is "
        f"in its own command line), so the shell is killed and anything after it never "
        f"runs. Use the bracket trick so the pattern no longer matches itself: "
        f"pkill -f '{fixed}'"
    )


def evaluate(command: str) -> tuple[str, str] | None:
    """Return (kind, reason) where kind is 'motion' or 'pkill', or None if the command is fine."""
    for tokens in _segments(command):
        reason = _check_pkill(tokens, command)
        if reason:
            return "pkill", reason
        reason = _check_ros2(tokens)
        if reason:
            return "motion", reason
        if os.path.basename(tokens[0]) == "cansend":
            return "motion", "sends a raw CAN frame (motor controllers act on these directly)"
    if _DEVICE_WRITE.search(command):
        return "motion", "writes raw bytes to a serial device (servo bus / motor controller)"
    if _CAN_SEND.search(command):
        return "motion", "sends a raw CAN frame (motor controllers act on these directly)"
    return None


def main() -> int:
    mode = os.environ.get("ROBOTICS_MOTION_GUARD", "ask").strip().lower()
    if mode in {"off", "0", "false", "disabled"}:
        return 0
    try:
        payload = json.load(sys.stdin)
    except Exception:
        return 0
    if payload.get("tool_name") != "Bash":
        return 0
    command = str(payload.get("tool_input", {}).get("command", ""))
    if not command:
        return 0
    try:
        found = evaluate(command)
    except Exception:
        return 0
    if not found:
        return 0
    kind, reason = found

    if kind == "pkill":
        decision = "deny"
        message = f"robotics-toolkit: {reason}"
    else:
        decision = "deny" if mode == "deny" else "ask"
        message = (
            f"robotics-toolkit motion guard: this command {reason}. If a real robot is "
            "connected it may move. Check that the workspace is clear and someone can cut "
            "power before approving. (Set ROBOTICS_MOTION_GUARD=off for simulation-only "
            "sessions.)"
        )

    json.dump(
        {
            "hookSpecificOutput": {
                "hookEventName": "PreToolUse",
                "permissionDecision": decision,
                "permissionDecisionReason": message,
            }
        },
        sys.stdout,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
