#!/usr/bin/env bash
# PostToolUse hook: validates URDF/Xacro files immediately after Claude writes or edits them.
#
# Reads the Claude Code hook payload (JSON) from stdin, checks whether the touched file is a
# .urdf, .xacro, or .urdf.xacro file, expands it with `xacro` if needed, and runs `check_urdf`
# against the result. Exits 2 (with details on stderr) on a verification failure so Claude sees
# the error inline; exits 0 quietly for irrelevant files or when the ROS 2 toolchain isn't
# available, so this never breaks a workspace that doesn't have ROS 2 sourced.
set -uo pipefail

payload="$(cat)"
file_path="$(printf '%s' "$payload" | python3 -c '
import json, sys
try:
    data = json.load(sys.stdin)
except Exception:
    sys.exit(0)
print(data.get("tool_input", {}).get("file_path", ""))
' 2>/dev/null)"

[[ -z "$file_path" ]] && exit 0

case "$file_path" in
  *.urdf|*.urdf.xacro|*.xacro) ;;
  *) exit 0 ;;
esac

[[ -f "$file_path" ]] || exit 0

check_tool_missing() {
  echo "claude-code-robotics: '$1' not found on PATH — skipping URDF/Xacro verification. Source your ROS 2 environment (e.g. 'source /opt/ros/<distro>/setup.bash') to enable this check." >&2
  exit 0
}

command -v check_urdf >/dev/null 2>&1 || check_tool_missing check_urdf

tmp_urdf=""
# shellcheck disable=SC2317,SC2329  # invoked indirectly via `trap ... EXIT` below
cleanup() { [[ -n "$tmp_urdf" && -f "$tmp_urdf" ]] && rm -f "$tmp_urdf"; }
trap cleanup EXIT

if [[ "$file_path" == *.xacro ]]; then
  command -v xacro >/dev/null 2>&1 || check_tool_missing xacro
  tmp_urdf="$(mktemp "${TMPDIR:-/tmp}/claude-code-robotics-XXXXXX.urdf")"
  if ! xacro_stderr="$(xacro "$file_path" 2>&1 > "$tmp_urdf")"; then
    echo "URDF/Xacro verification FAILED while expanding '$file_path' with xacro:" >&2
    echo "$xacro_stderr" >&2
    exit 2
  fi
  target="$tmp_urdf"
else
  target="$file_path"
fi

if ! urdf_output="$(check_urdf "$target" 2>&1)"; then
  echo "URDF/Xacro verification FAILED for '$file_path':" >&2
  echo "$urdf_output" >&2
  exit 2
fi

echo "claude-code-robotics: '$file_path' passed check_urdf verification." >&2
exit 0
