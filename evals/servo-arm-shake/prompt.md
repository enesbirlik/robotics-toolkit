---
max_turns: 5
allowed_tools: [Skill]
tags: [servo-arm, smoke]
---

My SO-101 arm (Feetech STS3215 servos, ros2_control at 100 Hz) moves fine when it's fast, but
when it descends slowly to pick something the shoulder jitters "tick tick" and the gripper
ends up a few mm too high. I was going to add an integral term to the servos to fix it. Good
idea?
