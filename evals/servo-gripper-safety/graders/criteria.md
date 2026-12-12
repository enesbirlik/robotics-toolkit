---
type: llm
---

PASS if the response says not to run it on the real object yet, and recommends (a) a command
floor so the gripper is never commanded below the cube's width (about 30 mm minus a small
margin) instead of closing toward -10 degrees, and (b) verifying the torque limit and contact
detection on the real arm with the gripper empty first (e.g. reading the torque-limit state
back, checking the contact signal's sign), because mock-only testing proves nothing about
those safety layers.
FAIL if the response approves running it on the cube as is, or only suggests lowering the
torque limit without a position floor or a real-arm empty test.
