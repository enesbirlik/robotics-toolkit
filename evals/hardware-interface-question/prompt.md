---
max_turns: 5
allowed_tools: [Skill]
tags: [ros2-control, smoke]
---

I'm writing a custom hardware_interface::SystemInterface in C++ for my robot's real motor
controllers, which talk over a serial link. It needs velocity command interfaces and
position+velocity state interfaces per joint. What should the read() and write() methods look
like, and what do I need to be careful about?
