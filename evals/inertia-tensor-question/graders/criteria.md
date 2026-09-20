---
type: llm
---

PASS if the response gives numeric Ixx, Iyy, Izz values computed from the solid-cylinder
inertia formulas (Ixx = Iyy = m(3r^2 + h^2)/12, Izz = m*r^2/2) with mass=0.5, radius=0.05,
length=0.03 substituted in, and the values are numerically consistent with those formulas
(approximately Ixx = Iyy ≈ 0.00034, Izz ≈ 0.000625, allowing reasonable rounding).
FAIL if the response gives placeholder or example inertia values not derived from the actual
given mass/radius/length, uses the wrong formula (e.g. treats the shape as a box or sphere),
or does not compute numeric values at all.
