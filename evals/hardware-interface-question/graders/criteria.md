---
type: llm
---

PASS if the response explains that read()/write() run on the real-time control loop and must
avoid blocking I/O, dynamic memory allocation, and heavy per-cycle logging, and mentions
clamping command values to a safe hardware range inside write().
FAIL if the response omits the real-time constraints on read()/write() entirely, or gives
generic advice with no mention of blocking, allocation, or logging concerns on the RT loop.
