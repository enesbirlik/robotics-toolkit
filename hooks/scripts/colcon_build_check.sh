#!/usr/bin/env bash
# PostToolUse hook: scoped colcon build check when a new ROS 2 node source file is created.
#
# Fires only on Write (new file), not Edit, to avoid rebuilding on every incremental change.
# Only reacts to .py/.cpp/.cc/.cxx/.hpp/.h files that live inside a package (a directory
# containing package.xml) which itself lives inside a colcon workspace (a directory with a
# sibling `src/` and an `install/`, `build/`, or `log/` directory). Builds ONLY that one
# package with `--packages-select`, never the whole workspace, and is bounded by `timeout`.
# Exits 2 (with the build log on stderr) on failure so Claude sees it inline; exits 0 quietly
# whenever colcon, the package, or the workspace can't be identified.
set -uo pipefail

payload="$(cat)"
read -r file_path tool_name <<<"$(printf '%s' "$payload" | python3 -c '
import json, sys
try:
    data = json.load(sys.stdin)
except Exception:
    sys.exit(0)
ti = data.get("tool_input", {})
print(ti.get("file_path", "") or "-", data.get("tool_name", "") or "-")
' 2>/dev/null)"

[[ -z "${file_path:-}" || "$file_path" == "-" ]] && exit 0
[[ "${tool_name:-}" == "Write" ]] || exit 0

case "$file_path" in
  *.py|*.cpp|*.cc|*.cxx|*.hpp|*.h) ;;
  *) exit 0 ;;
esac

[[ -f "$file_path" ]] || exit 0

command -v colcon >/dev/null 2>&1 || {
  echo "claude-code-robotics: 'colcon' not found on PATH — skipping build check. Source your ROS 2 environment to enable this check." >&2
  exit 0
}

# Walk up from the new file to find the enclosing package (a directory with package.xml).
dir="$(cd "$(dirname "$file_path")" && pwd)"
pkg_dir=""
while [[ "$dir" != "/" ]]; do
  if [[ -f "$dir/package.xml" ]]; then
    pkg_dir="$dir"
    break
  fi
  dir="$(dirname "$dir")"
done

[[ -z "$pkg_dir" ]] && exit 0

pkg_name="$(python3 -c '
import sys, xml.etree.ElementTree as ET
try:
    root = ET.parse(sys.argv[1]).getroot()
    print(root.findtext("name") or "")
except Exception:
    print("")
' "$pkg_dir/package.xml")"

[[ -z "$pkg_name" ]] && exit 0

# Walk up from the package to find the workspace root: a directory with a `src/` sibling of
# the package tree and evidence of a prior colcon build (install/, build/, or log/).
ws_root=""
search="$pkg_dir"
while [[ "$search" != "/" ]]; do
  parent="$(dirname "$search")"
  if [[ -d "$parent/src" ]] && { [[ -d "$parent/install" ]] || [[ -d "$parent/build" ]] || [[ -d "$parent/log" ]]; }; then
    ws_root="$parent"
    break
  fi
  search="$parent"
done

[[ -z "$ws_root" ]] && exit 0

echo "claude-code-robotics: running scoped 'colcon build --packages-select $pkg_name' in $ws_root ..." >&2

if ! build_output="$(cd "$ws_root" && timeout 180 colcon build --packages-select "$pkg_name" --event-handlers console_direct+ 2>&1)"; then
  echo "colcon build FAILED for package '$pkg_name' after adding '$file_path':" >&2
  echo "$build_output" >&2
  exit 2
fi

echo "claude-code-robotics: colcon build for package '$pkg_name' succeeded." >&2
exit 0
