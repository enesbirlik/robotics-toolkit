---
name: servo-arm-bringup
description: Use when bringing up, calibrating, tuning, or debugging a low-cost robot arm built from serial-bus smart servos (SO-100/SO-101, Koch, LeRobot arms, Feetech STS/SCS such as STS3215, Dynamixel XL/XC) under ROS 2 — joint zero/direction calibration, ros2_control hardware interfaces for a servo bus, P/I gain and register tuning, slow-motion shake and stick-slip, gravity sag, gripper force limits, contact detection, and safe test procedures on the real arm.
---

# Serial-Bus Servo Arms: Bring-up, Calibration, and Tuning

Hobby-grade arms (SO-100/SO-101, Koch v1.1, most LeRobot arms) use smart servos on a shared
half-duplex serial bus: Feetech STS3215 / SCS, or Dynamixel XL330/XL430. Each servo runs its
own position loop; the host only sends goal positions and reads back position, load, voltage
and temperature. That architecture has consequences generic ROS 2 advice gets wrong:

- **The servo's internal P loop, not your controller, decides tracking.** A
  `joint_trajectory_controller` streams setpoints; the servo chases them with its own gains
  and its own dead zone. Tuning JTC PID does nothing on a position-only interface.
- **Encoders read the servo's output shaft, not the link.** Gear backlash, bracket flex and
  loose screws are invisible to `/joint_states`. A wrist camera or a ruler sees them.
- **Static error is normal.** A loaded STS3215 at P≈16 holds 0.5–2° off its goal under
  gravity and never closes it (friction band). Design for it; don't "fix" it with integral.

Rules below come from bringing up a real SO-101 (6× STS3215, 1 Mbps bus, ros2_control at
100 Hz). Numbers are measured, not guessed — re-measure on your arm.

## 1. Bring-up order (never skip a step)

1. **Mock first.** `use_mock_hardware:=true` with the same URDF, controllers and MoveIt
   config. Every controller must load and every trajectory must execute in mock before the
   real bus is touched.
2. **Read-only on the real bus, torque OFF.** Move each joint by hand and watch
   `/joint_states` (or the `ros2_joint_snapshot` MCP tool). Check: correct joint name, sign
   (positive = the URDF axis direction), no wrap-around inside the range, values match the
   calibration file's min/max.
3. **Torque ON, hold only.** Start the stack, command nothing. The arm must hold its pose
   without creeping or buzzing. Buzzing at rest = gain too high or dead zone too small.
4. **One joint, small, slow.** A 5° move on one joint through the real controller, someone's
   hand near the power switch.
5. **Full trajectories at low speed**, then the real task at low speed, then speed up.
6. **Safety features before the payload.** Contact detection, gripper force limit, workspace
   limits: prove each one works on the real arm with nothing fragile in the gripper
   (§7). Code tested only in mock has never been tested.

## 2. Calibration

**Joint zero and direction.** Store per-joint `zero_ticks`, `direction` (±1), `range_min`,
`range_max` in a YAML loaded by the hardware interface — never hard-code them. Convert as
`rad = direction * (ticks - zero_ticks) * 2π / 4096` (STS3215: 4096 ticks/rev). Keep the
range check in the hardware interface and refuse commands outside it.

**Re-measure range limits** against the servo's EEPROM limits: a folded rest pose that reads
3148 ticks while the YAML says `range_max: 3145` and EEPROM says 3122 will fault at the worst
moment (start-up from rest).

**Kinematic calibration against the world, not against itself.** Joint zeros fitted from
hand-eye data alone can absorb errors: a +10.5° shoulder correction on the SO-101 turned out
5.65° too large, hidden by a compensating table height and wrist offset. Fit zeros with an
*independent* constraint — e.g. ruler gaps between the lowest gripper point and the table at
several poses — and check the residual (2.6 mm rms over 12 poses is a good result for this
class of arm). When the model says the hand is inside the table at real contact, suspect the
shoulder zero first.

**Table height is a calibration parameter.** Measure it (touch the table at three reaches)
instead of assuming the base sits on z = 0.

## 3. ros2_control hardware interface for a servo bus

```yaml
# so101.ros2_control.xacro excerpt — one System for the whole bus
<ros2_control name="arm" type="system">
  <hardware>
    <plugin>my_arm_hardware/ServoBusSystem</plugin>
    <param name="port">/dev/ttyACM0</param>   <!-- prefer /dev/serial/by-id/... -->
    <param name="baud">1000000</param>
    <param name="calibration_file">$(find my_arm_bringup)/config/calibration.yaml</param>
  </hardware>
  <joint name="shoulder_pan">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>   <!-- servo "load", NOT newtons -->
  </joint>
  ...
</ros2_control>
```

- **One `SystemInterface` for the bus**, not one actuator per servo: the bus is a shared
  resource and must be read with one **sync read** and written with one **sync write** per
  cycle. Six servos individually at 1 Mbps eat most of a 10 ms cycle.
- **Budget the bus.** At 1 Mbps a sync write of 6 positions + sync read of 6 × (pos, speed,
  load) fits comfortably in 10 ms (100 Hz). Reading voltage/temperature every cycle does not;
  read those at 1–2 Hz round-robin.
- **Validate every read.** Check the status/error byte and the checksum; on a bad packet keep
  the last good value and count the error. An unchecked bus once reported 120 °C on a 34 °C
  servo for single samples — the same corruption can hit position.
- **Read timeout < cycle time.** A 20 ms read timeout inside a 10 ms cycle stalls the
  controller manager on every lost packet.
- **Expose servo registers as extra command interfaces** (e.g. `p_coefficient`,
  `i_coefficient`, `torque_limit`) driven by `forward_command_controller`s, so gains can be
  changed at runtime and *restored on exit*. Jazzy's forward_command_controller drops the
  whole message if any element is NaN — use a sentinel like −1 for "leave unchanged".
- **Hold position on activate.** In `on_activate()` read the current position and command it
  before enabling torque; otherwise the arm snaps to whatever the last goal register held.
- In the JTC config set `interpolate_from_desired_state: true` (Jazzy) when the servos hold a
  static error: otherwise every new goal starts from the *measured* (sagging) pose and the
  reference jumps backwards at the start of each trajectory.

## 4. Gains and registers

Feetech STS defaults: P 32, D 32, I 0, dead zone 1/1, min startup force 16. LeRobot drops P to
16 to stop shaking; elbow/wrist tolerate 32.

| Lever | What it really does | Verdict |
|---|---|---|
| Raise P | Faster response, more chatter; does **not** reduce static error (friction band) | Per joint, 16–32 |
| Servo I term | Removes lag in slow moves (1.0°→0.2° rms) **but** caused violent oscillation in other poses (folding back to rest) | Unsafe as a blanket gain |
| Dither (0.4–0.7° @ 8–25 Hz) | Servo filters it | No effect |
| Gain scheduling by speed/error | ~20 % less lag on the shoulder, shake unchanged | Small win |
| Friction feed-forward (§5) | Lag −60–90 % | Best lever |
| Dead zone 0, startup force ↑ | Arm shook the table while encoders read 0.00° | **Never** |

Register rules:

- Change RAM registers at runtime, never EEPROM, while experimenting. RAM values persist
  until power-cycle — "leave unchanged" does **not** undo a test; write the original values
  back explicitly.
- Test any register change for < 10 s with a person watching and a revert command ready.
  Encoders cannot see some oscillations (they happen inside the gear train).
- Test gain changes along the **whole task path**, including the fold back to rest. A gain
  that is fine in 1 s moves near one pose can oscillate in another.

## 5. Slow-motion shake (stick-slip) and lag

Symptom: smooth at speed, "tick-tick" or a few-Hz shake in slow moves (descents, fine
approaches), joints stopping 1–4° short. Cause on these servos is **friction breakaway**, not
command quantization: slip onsets happen at a fixed error (pan 8–9 ticks; shoulder 0–3 with
gravity, 15–23 against it), uniformly spread over command cycles. Friction scales with
gravity load (shoulder breakaway 16–20 ticks extended vs 4 folded).

What works:

1. **Stay out of the stall band.** Shoulder stalls at 0.05 rad/s, is clean ≥ 0.085 rad/s.
   Either move faster than that or hold the joint still (e.g. keep the shoulder frozen and
   do vertical motion with elbow+wrist).
2. **Friction pre-compensation in the hardware interface**: add a direction-dependent offset
   to the goal, `offset = fraction × max(1, base − k·moment_arm·dir)` ticks in the direction
   of motion. SO-101 values: fraction 0.7, pan 7, shoulder 4 + 1.5/cm of moment arm, elbow
   4 + 0.75/cm. Shoulder lag 0.72→0.24°, tip error 5–8 → 2.4–4.5 mm.
3. **Not on the wrist.** A wrist offset hid real table contact (contact test 0/2). Every
   feed-forward change must pass the forced-contact test in §7.
4. **Mechanics last but best:** a counterbalance spring or lubrication cuts loaded friction
   (16–20 → ~4 ticks) and helps everything above.

Measure shake with an external sensor (wrist camera frame-to-frame shift, phase correlation):
encoder wobble sits at 1 tick for every configuration and cannot rank fixes. Compare
configurations only at equal speed — camera jitter grows with speed.

## 6. Gravity sag and accuracy

- Static sag is pose-dependent (shoulder ~2° at a hover pose on the SO-101). Either trim the
  pose with a closed-loop correction near the target (hover trim: measure, re-command once)
  or calibrate a gravity term. Don't expect the servo to close it.
- Expect 2–5 mm tip error at 25–35 cm reach from a well-calibrated arm of this class. A
  camera-based last-centimetre correction (look again from close up before grasping) beats
  any amount of joint tuning for picking.

## 7. Grippers, contact, and safe tests

**Gripper force.** A position-controlled servo pushes exactly as far as its command. The
first and most reliable force limit is a **command floor at the object width**: never
command the jaws below the angle for (object width − ~1.5 mm). Torque limits and contact
detection are the second and third layers — and each must be proven on the real arm:

- Read the torque-limit state back after setting it; a limit that "was sent" may never apply.
- Check the sign of your contact signal on the real servo (lag goes *negative* on contact for
  a closing STS gripper).
- Run the gripper empty before any test with a real or borrowed object.

**Contact detection on descent.** Servo load at P≈16 changes only 2–4 % on contact and is
detected 2–9 mm late; use position lag (commanded − measured) over a short window instead,
and lower the speed in a contact zone near the expected surface.

**Forced-contact regression test.** After *any* change to tracking (gains, feed-forward,
trajectory timing, descent logic): lower the believed table height by ~1 cm (e.g.
`table_z −0.025`) and run a place; the arm must report contact and stop. A few millimetres of
intrusion (−0.015) is too marginal to trust. Feed-forward and frozen-joint descents have
both silently broken contact detection.

**Session hygiene.**
- Park in a folded, self-supporting pose before torque off. Turn torque off as part of
  shutdown.
- Stopping a launch from a script: `pkill -f '[d]emo.launch.py'` (bracket trick) — an
  unbracketed pattern also matches the shell running the command and kills it.
- A held object can confuse perception (a marker seen in the gripper reads as a new object at
  the target); drop detections within a few cm of the jaw tip while holding.
- Before an autonomous run, check nothing else is commanding the arm and the arm's own state
  (e.g. "holding a cube") has actually been received, not just defaulted.

## 8. Quick diagnosis table

| Symptom | First check |
|---|---|
| Arm snaps on activate | `on_activate()` not commanding current position |
| One joint moves the wrong way | `direction` in calibration YAML |
| Joint faults at rest/start | `range_min/max` vs EEPROM limits vs real rest reading |
| Shake only in slow moves | Stick-slip: §5 |
| Shake at rest / buzzing | P too high, dead zone 0, startup force raised |
| Stops short when lifting | Friction band under gravity load: §5 feed-forward |
| Hand 1–3 cm off a seen object | Calibration (§2) before control |
| Random spikes in temperature/position | Unchecked status byte / read timeout > cycle (§3) |
| New goal makes the arm jerk back first | `interpolate_from_desired_state: true` |
| Gripper crushes / slips | Command floor at object width; verify torque limit readback |

Related skills: `ros2-control` (SystemInterface lifecycle and real-time rules),
`urdf-xacro-builder` (joint limits, inertias), `nav2-moveit2-config` (MoveIt controller
mapping). Use the `ros2_control_list_hardware_interfaces`, `ros2_joint_snapshot` and
`ros2_topic_hz` MCP tools to check a live arm without commanding it.
