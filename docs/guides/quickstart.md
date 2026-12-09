# Quickstart

!!! note "Version 0.2.0"
    The snippets below describe the current API and are kept in sync with `arm.py`.

## Calibrate a fresh arm

```console
$ pysoarm calibrate --port /dev/ttyACM0 --role follower --id my_follower
$ pysoarm calibration show --port /dev/ttyACM0
$ pysoarm calibration export --port /dev/ttyACM0 --output my_follower.json
```

The flow disables torque, resets the motor-side calibration, prompts you to move every joint
to the middle of its travel, sets half-turn homings (`homing_offset = position - 2047`) at
that pose, records each joint's travel while you move it, then writes the result back.
`wrist_roll` is recorded over `0..4095` unless `--full-turn` is used. Pass `--no-middle` only
for automated fixtures: it homes at the current pose (the 0.1.2 behaviour) and produces a
different `q_deg` zero point, which must not be mixed with LeRobot-calibrated arms. See
[Homing and calibration offsets](../hardware.md#homing-and-calibration-offsets) for what
`homing_offset` actually means.

## Leader (read-only) arm

```python
from pysoarm import SOArm

with SOArm("/dev/ttyACM1", role="leader", calibration="my_leader.json") as leader:
    state = leader.read_once()   # no goal is ever written, torque stays off
```

## Hold the current pose (safest first program)

```python
from pysoarm import SOArm

with SOArm(port="/dev/so101_follower", calibration="my_follower.json") as arm:
    state = arm.read_once()
    arm.write_goal(state.q_deg)   # goal == measured position: nothing moves
    input("holding — press Enter to release")
# exiting the block disables torque
```

## Read telemetry

```python
state = arm.read_once()
print(state.q_deg, state.temperature_c, state.voltage_v, state.t)
```

## Smooth move

```python
arm.move_to([0, -30, 60, 0, 90, 40], duration=2.0)   # degrees, model joint order
```

## Control loop

```python
def policy(state, t):
    return state.q_deg          # returns the goal for the next tick

arm.run_control_loop(policy, hz=200, duration=5.0)
```

## Position-based impedance (compliance)

The STS3215 has no torque interface. `run_impedance_control()` runs a virtual joint-space
spring-damper and turns an external-torque estimate into a bounded position offset:

```python
from pysoarm import ImpedanceParams

params = ImpedanceParams.uniform(6, stiffness=20.0, damping=0.2, max_offset_deg=10.0)
result = arm.run_impedance_control(
    arm.read_once().q_deg,
    params,
    duration=2.0,
    hz=200.0,
    external_torque=(0.2, 0, 0, 0, 0, 0),   # N·m; use a callback or current_to_torque=
)
print(result.max_offset_deg, result.saturation_ticks)
```

This is **admittance, not torque control**: without a force sensor, `tau_ext` is an estimate,
and every command still goes through `write_goal()`'s safety guards. For a custom loop, use
`ImpedanceController` directly; see [the impedance reference](../reference/api.md#impedance-pysoarmimpedance).

Joint order (both SO-100 and SO-101): `shoulder_pan`, `shoulder_lift`, `elbow_flex`,
`wrist_flex`, `wrist_roll`, `gripper`.

## Reusing an existing LeRobot calibration

`pysoarm` reads LeRobot's JSON format directly (e.g.
`~/.cache/huggingface/lerobot/calibration/robots/so_follower/<id>.json`), so a calibrated
arm does not need to be calibrated again.
