"""Position-based joint impedance (admittance) controller and arm interface."""

from __future__ import annotations

import math

import pytest

from pysoarm import (
    SO101,
    ArmState,
    FakeBus,
    ImpedanceController,
    ImpedanceParams,
    SOArm,
    torque_from_current,
)
from pysoarm.exceptions import ConfigurationError

#: Target offset for tau = 0.2 N·m and K = 2 N·m/rad: 0.1 rad in degrees.
TARGET_DEG = math.degrees(0.2 / 2.0)


def defaults(**overrides: object) -> ImpedanceParams:
    values: dict[str, object] = {
        "stiffness": 2.0,
        "damping": 0.2,
        "max_offset_deg": 10.0,
    }
    values.update(overrides)
    return ImpedanceParams.uniform(6, **values)  # type: ignore[arg-type]


def connected_arm(**kwargs: object) -> tuple[SOArm, FakeBus]:
    bus = FakeBus(**kwargs)  # type: ignore[arg-type]
    for mid in bus.motor_ids:
        bus.set_register(mid, "min_position_limit", 0)
        bus.set_register(mid, "max_position_limit", 4095)
    arm = SOArm(bus=bus)
    arm.connect(backoff_s=0)
    return arm, bus


# --------------------------------------------------------------------------- #
# parameters
# --------------------------------------------------------------------------- #
def test_uniform_broadcasts_every_vector() -> None:
    params = defaults(inertia=0.01, deadband_deg=0.5)
    assert params.joint_count == 6
    assert params.stiffness == (2.0,) * 6
    assert params.damping == (0.2,) * 6
    assert params.inertia == (0.01,) * 6
    assert params.max_offset_deg == (10.0,) * 6
    assert params.deadband_deg == 0.5


def test_uniform_accepts_per_joint_sequences() -> None:
    params = ImpedanceParams.uniform(
        2,
        stiffness=(2.0, 4.0),
        damping=0.2,
        max_offset_deg=(5.0, 10.0),
    )
    assert params.stiffness == (2.0, 4.0)
    assert params.damping == (0.2, 0.2)
    assert params.max_offset_deg == (5.0, 10.0)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"stiffness": 0.0},
        {"stiffness": -1.0},
        {"damping": -0.1},
        {"inertia": -0.01},
        {"max_offset_deg": -1.0},
        {"deadband_deg": -0.1},
        {"damping": 0.0, "inertia": 0.0},
    ],
)
def test_invalid_parameters_are_rejected(kwargs: dict[str, object]) -> None:
    with pytest.raises(ConfigurationError):
        defaults(**kwargs)


def test_mismatched_sequences_are_rejected() -> None:
    with pytest.raises(ConfigurationError, match="needs 2 values"):
        ImpedanceParams(
            stiffness=(1.0, 2.0),
            damping=(0.1,),
        )


def test_empty_stiffness_is_rejected() -> None:
    with pytest.raises(ConfigurationError, match="at least one joint"):
        ImpedanceParams(stiffness=(), damping=())


def test_non_finite_parameters_are_rejected() -> None:
    with pytest.raises(ConfigurationError, match="non-finite"):
        ImpedanceParams(stiffness=(1.0, float("nan")), damping=(0.1, 0.1))


# --------------------------------------------------------------------------- #
# controller dynamics
# --------------------------------------------------------------------------- #
def test_zero_torque_holds_the_reference() -> None:
    controller = ImpedanceController(defaults())
    output = controller.update([0.0] * 6, [0.0] * 6, [0.0] * 6, dt_s=0.01)
    assert output.offset_deg == (0.0,) * 6
    assert output.q_cmd_deg == (0.0,) * 6
    assert not output.saturated


def test_first_order_filter_converges_to_tau_over_k() -> None:
    controller = ImpedanceController(defaults())
    tau = (0.2,) + (0.0,) * 5
    for _ in range(300):
        output = controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.01)
    assert output.offset_deg[0] == pytest.approx(TARGET_DEG, abs=1e-6)
    assert output.offset_deg[1:] == (0.0,) * 5
    assert not output.saturated


def test_max_offset_clamps_the_deflection() -> None:
    controller = ImpedanceController(defaults(max_offset_deg=1.0))
    tau = (10.0,) + (0.0,) * 5
    for _ in range(100):
        output = controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.01)
    assert output.offset_deg[0] == pytest.approx(1.0)
    assert output.saturated


def test_deadband_snaps_small_offsets_to_zero() -> None:
    controller = ImpedanceController(defaults(stiffness=10.0, damping=0.1, deadband_deg=0.1))
    tau = (0.01,) + (0.0,) * 5  # static offset would be 0.057 deg
    output = controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.01)
    assert output.offset_deg[0] == 0.0
    assert output.deadband


def test_second_order_filter_reaches_a_finite_static_offset() -> None:
    controller = ImpedanceController(
        defaults(stiffness=10.0, damping=1.0, inertia=0.01, max_offset_deg=90.0)
    )
    tau = (0.1,) + (0.0,) * 5
    for _ in range(2000):
        output = controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.001)
    assert math.isfinite(output.offset_deg[0])
    assert output.offset_deg[0] == pytest.approx(math.degrees(0.01), abs=0.05)


def test_controller_rejects_a_wrong_joint_count() -> None:
    with pytest.raises(ConfigurationError, match="describe 6 joints"):
        ImpedanceController(defaults(), joint_count=5)


def test_controller_rejects_bad_vectors_and_time_step() -> None:
    controller = ImpedanceController(defaults())
    with pytest.raises(ConfigurationError, match="q_ref_deg needs 6"):
        controller.update([0.0], [0.0] * 6, [0.0] * 6, dt_s=0.01)
    with pytest.raises(ConfigurationError, match="dt_s must be finite"):
        controller.update([0.0] * 6, [0.0] * 6, [0.0] * 6, dt_s=float("inf"))
    with pytest.raises(ConfigurationError, match="dt_s"):
        controller.update([0.0] * 6, [0.0] * 6, [0.0] * 6, dt_s=-0.01)


def test_reset_clears_the_virtual_state() -> None:
    controller = ImpedanceController(defaults())
    tau = (0.2,) + (0.0,) * 5
    controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.01)
    before = controller.last
    assert before is not None and before.offset_deg[0] > 0
    controller.reset()
    assert controller.last is None
    output = controller.update([0.0] * 6, [0.0] * 6, tau, dt_s=0.0)
    assert output.offset_deg == (0.0,) * 6


def test_torque_from_current_scales_raw_counts() -> None:
    state = ArmState(
        q_deg=(0.0,) * 6,
        speed_raw=(0,) * 6,
        current=(10, 20, 30, 40, 50, 60),
        temperature_c=(30,) * 6,
        voltage_v=(12.0,) * 6,
        t=0.0,
    )
    assert torque_from_current(state, 0.5) == (5.0, 10.0, 15.0, 20.0, 25.0, 30.0)
    assert torque_from_current(state, (1.0,) * 6)[0] == 10.0


# --------------------------------------------------------------------------- #
# SOArm integration
# --------------------------------------------------------------------------- #
def test_arm_impedance_control_applies_a_bounded_offset() -> None:
    arm, bus = connected_arm()
    try:
        reference = arm.read_once(health=False).q_deg
        params = ImpedanceParams.uniform(6, stiffness=20.0, damping=0.2, max_offset_deg=10.0)
        result = arm.run_impedance_control(
            reference,
            params,
            duration=0.1,
            hz=200.0,
            external_torque=(0.2, 0.0, 0.0, 0.0, 0.0, 0.0),
        )
        assert result.loop.ticks > 0
        assert result.loop.errors == 0
        assert result.last is not None
        assert result.last.offset_deg[0] == pytest.approx(math.degrees(0.01), abs=1e-3)
        assert result.max_offset_deg[0] > 0.0
        # the goal actually reached the servos, through the normal guards
        assert bus.get_register(1, "goal_position") != 2048
        payload = result.as_dict()
        assert payload["saturation_ticks"] == 0
    finally:
        arm.stop()


def test_arm_impedance_without_torque_holds_the_reference() -> None:
    arm, _ = connected_arm()
    try:
        reference = arm.read_once(health=False).q_deg
        result = arm.run_impedance_control(reference, defaults(), duration=0.02, hz=200.0)
        assert result.last is not None
        assert result.last.offset_deg == (0.0,) * 6
        assert result.max_offset_deg == (0.0,) * 6
    finally:
        arm.stop()


def test_arm_impedance_can_estimate_torque_from_current() -> None:
    arm, _ = connected_arm(current=100)
    try:
        reference = arm.read_once(health=False).q_deg
        params = ImpedanceParams.uniform(6, stiffness=20.0, damping=0.2, max_offset_deg=10.0)
        result = arm.run_impedance_control(
            reference,
            params,
            duration=0.1,
            hz=200.0,
            current_to_torque=0.001,  # 100 counts -> 0.1 N·m
        )
        assert result.last is not None
        assert result.last.offset_deg[0] == pytest.approx(math.degrees(0.005), abs=1e-3)
    finally:
        arm.stop()


def test_arm_impedance_rejects_two_torque_sources() -> None:
    arm, _ = connected_arm()
    try:
        with pytest.raises(ConfigurationError, match="not both"):
            arm.run_impedance_control(
                [0.0] * 6,
                defaults(),
                external_torque=[0.0] * 6,
                current_to_torque=0.001,
            )
    finally:
        arm.stop()


def test_arm_impedance_rejects_a_bad_reference() -> None:
    arm, _ = connected_arm()
    try:
        with pytest.raises(ConfigurationError, match="Expected 6 joint values"):
            arm.run_impedance_control([0.0] * 5, defaults(), duration=0.01)
    finally:
        arm.stop()


def test_arm_impedance_rejects_a_bad_torque_vector() -> None:
    arm, _ = connected_arm()
    try:
        with pytest.raises(ConfigurationError, match="external torque needs 6"):
            arm.run_impedance_control(
                [0.0] * 6, defaults(), duration=0.01, external_torque=[0.0] * 5
            )
    finally:
        arm.stop()


def test_leader_cannot_run_impedance_control() -> None:
    bus = FakeBus()
    for mid in bus.motor_ids:
        bus.set_register(mid, "min_position_limit", 0)
        bus.set_register(mid, "max_position_limit", 4095)
    arm = SOArm(bus=bus, role="leader")
    arm.connect(backoff_s=0)
    try:
        with pytest.raises(ConfigurationError, match="leader arms are read-only"):
            arm.run_impedance_control([0.0] * 6, defaults(), duration=0.01)
    finally:
        arm.stop()


def test_model_joint_count_matches_the_params_contract() -> None:
    assert SO101.joint_count == 6
