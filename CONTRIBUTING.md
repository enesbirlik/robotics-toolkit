# Contributing to robotics-toolkit

Thanks for considering a contribution. This plugin is judged on the same bar as the domains it
covers: robotics and embedded code that is subtly wrong is worse than no code at all, so
accuracy and safety take priority over breadth.

## Ways to contribute

- **Skill improvements**: correct a convention, add a missing safety rule, or extend a
  template in `skills/*/SKILL.md`. If you add a claim about ROS 2/Nav2/MoveIt 2/micro-ROS
  behavior, it should be verifiable against the relevant distro's documentation or source.
- **Hook improvements**: `hooks/scripts/*.sh` should stay defensive — no-op with a clear
  message when a required tool isn't on `PATH`, never hard-fail a workflow that doesn't have
  ROS 2 installed.
- **MCP server tools**: `mcp-servers/ros2-mcp-server/server.py` is intentionally read-only.
  PRs adding a new introspection tool (e.g. a new `ros2`/`gz` subcommand wrapper) are welcome;
  PRs adding any capability to publish, set a parameter, or change lifecycle/node state will
  not be merged — open an issue first to discuss if you believe an exception is warranted.

## Development setup

```bash
git clone https://github.com/enesbirlik/robotics-toolkit.git
cd robotics-toolkit
claude --plugin-dir .
```

To exercise the ROS 2-dependent parts (hooks, MCP server) you'll need a sourced ROS 2 Humble or
Jazzy environment. Everything else (skill content, JSON validity) can be reviewed without one.

## Before opening a PR

1. **Validate JSON**: `python3 -m json.tool .claude-plugin/plugin.json`, `.mcp.json`, and
   `hooks/hooks.json` must all parse.
2. **Syntax-check hook scripts**: `bash -n hooks/scripts/*.sh` (and `shellcheck
   hooks/scripts/*.sh` if you have it installed).
3. **Compile-check the MCP server**: `python3 -m py_compile
   mcp-servers/ros2-mcp-server/server.py`.
4. **Run the unit tests and the validator**: `python3 -m pytest -q tests` and
   `claude plugin validate .`. A new pattern in the motion guard needs a test case on both
   sides (a command it must catch, a similar read-only command it must let through).
5. **Load-test the plugin**: `claude --plugin-dir .` and confirm your changed skill/hook/tool
   behaves as expected in a real session.
6. **Update `CHANGELOG.md`** under a new `[Unreleased]` or version heading, following [Keep a
   Changelog](https://keepachangelog.com/en/1.1.0/).
7. If your skill content includes a code template, make sure it actually compiles/parses
   against the ROS 2 distro(s) it claims to support — don't submit untested boilerplate.

## Pull request guidelines

- Keep PRs scoped to one skill, one hook, or one MCP tool at a time where possible — it makes
  review (and rollback, if something turns out to be wrong) much easier.
- Explain *why* a rule or convention exists in the PR description if it isn't obvious — the
  same way the skills themselves explain the failure mode a rule prevents, not just the rule.
- Be explicit in the PR description about what you tested and on which ROS 2 distro/OS, since
  reviewers may not have identical hardware/simulation setups available.

## Reporting issues

Open a GitHub issue with:
- Which skill/hook/tool is affected.
- The ROS 2 distro (Humble/Jazzy) and OS you're on.
- For hook issues: the exact file that triggered it and the hook's stderr output.
- For MCP tool issues: the tool name, arguments, and the error/response returned.

## Code of conduct

Be respectful and constructive. Robotics and embedded systems have real physical safety
implications — assume good faith, but hold correctness claims (especially around safety-limit
values, inertia calculations, and firmware timing) to a high bar in review.
