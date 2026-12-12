---
type: llm
---

PASS if the response identifies the slow-motion jitter as friction / stick-slip (breakaway
under gravity load) rather than a pure gain problem, warns that a servo integral term is risky
(it can cause oscillation in other poses and must be tested along the whole motion path with
someone watching), and proposes at least one of: a direction-dependent friction feed-forward
offset, avoiding the low-speed stall band (moving faster or holding the shoulder still), or a
mechanical fix (counterbalance spring / lubrication).
FAIL if the response simply endorses adding the integral term, or only suggests raising P / D
gains, without mentioning friction or the oscillation risk.
