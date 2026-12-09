"""Position-based joint impedance (admittance) control.

The STS3215 is a **position servo**: the host can only write ``Goal_Position`` and the servo
runs its own position PID. True torque/impedance control needs a torque interface that this
hardware does not have. What this module provides is a device-layer **admittance filter**:
an external joint-torque estimate is converted into a bounded position offset, which is then
sent through the normal :meth:`~pysoarm.arm.SOArm.write_goal` guards.

The model is a virtual joint-space spring-damper (optionally with inertia)::

    M·q̈ + D·q̇ + K·(q - q_ref) = τ_ext

and is integrated in SI units (rad, N·m, N·m·s/rad, kg·m²). For the common quasi-static case
(``inertia = 0``) it reduces to the first-order filter ``D·q̇ + K·(q - q_ref) = τ_ext`` whose
steady-state offset is ``τ_ext / K``. The resulting ``q_cmd`` is still a position command, so:

* the servo's own position loop and the :class:`~pysoarm.safety.SafetyLimits` guards stay in
  charge;
* ``max_offset_deg`` bounds how far the controller can ever move away from the reference;
* **no force sensor is present**, so ``τ_ext`` must come from a user callback or a rough
  current-to-torque estimate (see :func:`torque_from_current`).

This is deliberately *not* a claim of torque control. It is the honest, testable interface a
position-servo arm can expose for compliance experiments.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import TypeAlias

from pysoarm.exceptions import ConfigurationError
from pysoarm.loop import LoopStats
from pysoarm.state import ArmState

__all__ = [
    "ImpedanceController",
    "ImpedanceParams",
    "ImpedanceResult",
    "ImpedanceState",
    "TorqueSource",
    "torque_from_current",
]

#: Callback returning external joint torques in N·m, or ``None`` for zero torque.
#:
#: The first argument is the latest :class:`~pysoarm.state.ArmState`, the second is the
#: elapsed loop time in seconds. The returned sequence must have one value per joint.
TorqueSource: TypeAlias = Callable[[ArmState, float], Sequence[float] | None]


def _broadcast(value: float | Sequence[float], count: int, name: str) -> tuple[float, ...]:
    """Expand a scalar to ``count`` values and validate length/finiteness."""
    if isinstance(value, (int, float)):
        values = (float(value),) * count
    else:
        values = tuple(float(item) for item in value)
    if len(values) != count:
        raise ConfigurationError(f"{name} needs {count} values, got {len(values)}")
    if not all(math.isfinite(item) for item in values):
        raise ConfigurationError(f"{name} contains a non-finite value")
    return values


def _vector(value: Sequence[float], count: int, name: str) -> tuple[float, ...]:
    """Validate one per-joint vector."""
    values = tuple(float(item) for item in value)
    if len(values) != count:
        raise ConfigurationError(f"{name} needs {count} values, got {len(values)}")
    if not all(math.isfinite(item) for item in values):
        raise ConfigurationError(f"{name} contains a non-finite value")
    return values


@dataclass(frozen=True, slots=True)
class ImpedanceParams:
    """Virtual joint-space impedance parameters.

    Args:
        stiffness: Joint stiffness ``K`` in **N·m/rad**, one value per joint and strictly
            positive. Larger values mean a tighter virtual spring (smaller deflection for a
            given external torque).
        damping: Joint damping ``D`` in **N·m·s/rad**, one value per joint and non-negative.
            With ``inertia = 0`` the response time constant is ``D / K`` seconds.
        inertia: Virtual inertia ``M`` in **kg·m²**, one value per joint. The default (all
            zeros) uses the first-order/quasi-static filter; positive values integrate the
            full second-order spring-damper.
        max_offset_deg: Per-joint clamp on ``|q_cmd - q_ref|`` in degrees. This is the
            hard bound on how far compliance can pull the arm away from its reference.
        deadband_deg: Offsets below this many degrees are snapped to zero.

    All sequences must have the same length. Use :meth:`uniform` to build one from scalars.

    Raises:
        ConfigurationError: If a length is wrong, a value is non-finite, stiffness is not
            positive, or a coefficient is negative.
    """

    stiffness: tuple[float, ...]
    damping: tuple[float, ...]
    inertia: tuple[float, ...] = ()
    max_offset_deg: tuple[float, ...] = ()
    deadband_deg: float = 0.0

    def __post_init__(self) -> None:
        n = len(self.stiffness)
        if n == 0:
            raise ConfigurationError("stiffness must contain at least one joint")
        object.__setattr__(self, "stiffness", _broadcast(self.stiffness, n, "stiffness"))
        object.__setattr__(self, "damping", _broadcast(self.damping, n, "damping"))
        inertia = (0.0,) * n if not self.inertia else _broadcast(self.inertia, n, "inertia")
        max_offset = (
            (10.0,) * n
            if not self.max_offset_deg
            else _broadcast(self.max_offset_deg, n, "max_offset_deg")
        )
        object.__setattr__(self, "inertia", inertia)
        object.__setattr__(self, "max_offset_deg", max_offset)
        object.__setattr__(self, "deadband_deg", float(self.deadband_deg))
        if any(value <= 0.0 for value in self.stiffness):
            raise ConfigurationError("stiffness values must be positive")
        if any(value < 0.0 for value in self.damping):
            raise ConfigurationError("damping values must be non-negative")
        if any(value < 0.0 for value in self.inertia):
            raise ConfigurationError("inertia values must be non-negative")
        if any(value < 0.0 for value in self.max_offset_deg):
            raise ConfigurationError("max_offset_deg values must be non-negative")
        if not math.isfinite(self.deadband_deg) or self.deadband_deg < 0.0:
            raise ConfigurationError("deadband_deg must be finite and non-negative")
        if all(value == 0.0 for value in self.inertia) and all(
            value == 0.0 for value in self.damping
        ):
            raise ConfigurationError(
                "damping or inertia must be positive, otherwise the filter has no dynamics"
            )

    @property
    def joint_count(self) -> int:
        """Number of joints described by these parameters."""
        return len(self.stiffness)

    @classmethod
    def uniform(
        cls,
        joint_count: int,
        *,
        stiffness: float | Sequence[float],
        damping: float | Sequence[float],
        inertia: float | Sequence[float] = 0.0,
        max_offset_deg: float | Sequence[float] = 10.0,
        deadband_deg: float = 0.0,
    ) -> ImpedanceParams:
        """Build parameters from scalars (or per-joint sequences).

        Args:
            joint_count: Number of joints; must be positive.
            stiffness: ``K`` in N·m/rad.
            damping: ``D`` in N·m·s/rad.
            inertia: ``M`` in kg·m²; ``0`` selects the first-order filter.
            max_offset_deg: Deflection clamp in degrees.
            deadband_deg: Deflection deadband in degrees.

        Returns:
            An :class:`ImpedanceParams` with every vector expanded to ``joint_count``.

        Raises:
            ConfigurationError: If ``joint_count`` is not positive or a value is invalid.
        """
        if joint_count < 1:
            raise ConfigurationError("joint_count must be at least 1")
        return cls(
            stiffness=_broadcast(stiffness, joint_count, "stiffness"),
            damping=_broadcast(damping, joint_count, "damping"),
            inertia=_broadcast(inertia, joint_count, "inertia"),
            max_offset_deg=_broadcast(max_offset_deg, joint_count, "max_offset_deg"),
            deadband_deg=deadband_deg,
        )


@dataclass(frozen=True, slots=True)
class ImpedanceState:
    """One impedance-controller output.

    Args:
        t: Timestamp supplied by the caller (normally ``ArmState.t``).
        q_ref_deg: Equilibrium/reference joint positions in degrees.
        q_cmd_deg: Position command produced by the admittance filter.
        q_meas_deg: Measured positions used for this update.
        tau_ext_nm: External joint-torque estimate in N·m.
        offset_deg: ``q_cmd_deg - q_ref_deg`` (``0`` inside the deadband).
        saturated: Whether at least one joint hit ``max_offset_deg``.
        deadband: Whether at least one joint was snapped to zero by the deadband.
    """

    t: float
    q_ref_deg: tuple[float, ...]
    q_cmd_deg: tuple[float, ...]
    q_meas_deg: tuple[float, ...]
    tau_ext_nm: tuple[float, ...]
    offset_deg: tuple[float, ...]
    saturated: bool = False
    deadband: bool = False

    def as_dict(self) -> dict[str, object]:
        """JSON-serialisable view."""
        return {
            "t": self.t,
            "q_ref_deg": list(self.q_ref_deg),
            "q_cmd_deg": list(self.q_cmd_deg),
            "q_meas_deg": list(self.q_meas_deg),
            "tau_ext_nm": list(self.tau_ext_nm),
            "offset_deg": list(self.offset_deg),
            "saturated": self.saturated,
            "deadband": self.deadband,
        }


@dataclass(frozen=True, slots=True)
class ImpedanceResult:
    """Summary of a finished :meth:`~pysoarm.arm.SOArm.run_impedance_control` run.

    Args:
        loop: Timing, error and latency statistics of the underlying control loop.
        last: Last controller output, or ``None`` when the loop wrote no tick.
        reference_deg: Reference used for every tick.
        max_offset_deg: Largest absolute deflection observed per joint, in degrees.
        saturation_ticks: Ticks in which at least one joint hit ``max_offset_deg``.
    """

    loop: LoopStats
    last: ImpedanceState | None
    reference_deg: tuple[float, ...]
    max_offset_deg: tuple[float, ...]
    saturation_ticks: int

    def as_dict(self) -> dict[str, object]:
        """JSON-serialisable view, convenient for logs and examples."""
        return {
            "loop": self.loop.as_dict(),
            "reference_deg": list(self.reference_deg),
            "max_offset_deg": list(self.max_offset_deg),
            "saturation_ticks": self.saturation_ticks,
            "last": None if self.last is None else self.last.as_dict(),
        }


def _step_joint(
    *,
    x_deg: float,
    v_deg: float,
    tau: float,
    stiffness: float,
    damping: float,
    inertia: float,
    dt: float,
    limit_deg: float,
    deadband_deg: float,
) -> tuple[float, float, bool, bool]:
    """Advance one virtual joint; returns ``(offset, velocity, saturated, deadband)``."""
    if inertia > 0.0:
        x_rad = math.radians(x_deg)
        v_rad = math.radians(v_deg)
        acceleration = (tau - damping * v_rad - stiffness * x_rad) / inertia
        v_rad += acceleration * dt
        x_rad += v_rad * dt
        x_deg = math.degrees(x_rad)
        v_deg = math.degrees(v_rad)
    else:
        target_deg = math.degrees(tau / stiffness)
        if damping > 0.0:
            # Exact first-order step D·ẋ + K·x = τ for a constant τ.
            alpha = 1.0 - math.exp(-stiffness * dt / damping)
            x_deg += (target_deg - x_deg) * alpha
        else:  # pragma: no cover - rejected by ImpedanceParams
            x_deg = target_deg
        v_deg = 0.0

    saturated = x_deg > limit_deg or x_deg < -limit_deg
    if saturated:
        x_deg = limit_deg if x_deg > 0.0 else -limit_deg
        v_deg = 0.0
    in_deadband = abs(x_deg) < deadband_deg
    if in_deadband:
        x_deg = 0.0
        v_deg = 0.0
    return x_deg, v_deg, saturated, in_deadband


class ImpedanceController:
    """Stateful joint-space admittance filter for a position-servo arm.

    Create one controller per arm, call :meth:`reset` when the reference changes
    discontinuously, and call :meth:`update` once per control tick.

    Args:
        params: Impedance parameters.
        joint_count: Optional check against the arm's joint count.
        clock: Monotonic clock used when ``now`` is omitted from :meth:`update`.

    Raises:
        ConfigurationError: If ``joint_count`` does not match ``params``.
    """

    def __init__(
        self,
        params: ImpedanceParams,
        *,
        joint_count: int | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if joint_count is not None and joint_count != params.joint_count:
            raise ConfigurationError(
                f"impedance params describe {params.joint_count} joints, arm has {joint_count}"
            )
        self._params = params
        self._clock = clock
        self._offset_deg = [0.0] * params.joint_count
        self._velocity_deg_s = [0.0] * params.joint_count
        self._last: ImpedanceState | None = None

    @property
    def params(self) -> ImpedanceParams:
        """The parameters this controller was built with."""
        return self._params

    @property
    def last(self) -> ImpedanceState | None:
        """Most recent output, or ``None`` before the first update."""
        return self._last

    def reset(self) -> None:
        """Clear the virtual deflection and velocity back to the reference."""
        self._offset_deg = [0.0] * self._params.joint_count
        self._velocity_deg_s = [0.0] * self._params.joint_count
        self._last = None

    def update(
        self,
        q_ref_deg: Sequence[float],
        q_meas_deg: Sequence[float],
        tau_ext_nm: Sequence[float],
        dt_s: float,
        *,
        now: float | None = None,
    ) -> ImpedanceState:
        """Advance the virtual impedance by one tick.

        Args:
            q_ref_deg: Equilibrium joint positions in degrees.
            q_meas_deg: Measured joint positions in degrees (placed in the state for logging;
                the virtual filter itself is driven by the reference and external torque).
            tau_ext_nm: External joint torques in N·m.
            dt_s: Tick duration in seconds, non-negative.
            now: Timestamp for the returned state; defaults to ``clock()``.

        Returns:
            The command and the internal deflection for this tick.

        Raises:
            ConfigurationError: On a wrong-length/non-finite vector or a negative ``dt_s``.
        """
        n = self._params.joint_count
        reference = _vector(q_ref_deg, n, "q_ref_deg")
        measured = _vector(q_meas_deg, n, "q_meas_deg")
        tau = _vector(tau_ext_nm, n, "tau_ext_nm")
        dt = float(dt_s)
        if not math.isfinite(dt) or dt < 0.0:
            raise ConfigurationError("dt_s must be finite and non-negative")

        saturated = False
        in_deadband = False
        time_now = self._clock() if now is None else float(now)
        offset = list(self._offset_deg)
        velocity = list(self._velocity_deg_s)
        if dt > 0.0:
            for index in range(n):
                offset[index], velocity[index], joint_saturated, joint_deadband = _step_joint(
                    x_deg=offset[index],
                    v_deg=velocity[index],
                    tau=tau[index],
                    stiffness=self._params.stiffness[index],
                    damping=self._params.damping[index],
                    inertia=self._params.inertia[index],
                    dt=dt,
                    limit_deg=self._params.max_offset_deg[index],
                    deadband_deg=self._params.deadband_deg,
                )
                saturated = saturated or joint_saturated
                in_deadband = in_deadband or joint_deadband

        self._offset_deg = offset
        self._velocity_deg_s = velocity
        command = tuple(reference[i] + offset[i] for i in range(n))
        state = ImpedanceState(
            t=time_now,
            q_ref_deg=reference,
            q_cmd_deg=command,
            q_meas_deg=measured,
            tau_ext_nm=tau,
            offset_deg=tuple(offset),
            saturated=saturated,
            deadband=in_deadband,
        )
        self._last = state
        return state


def torque_from_current(state: ArmState, scale: float | Sequence[float]) -> tuple[float, ...]:
    """Rough external-torque estimate from ``present_current``.

    ``present_current`` is a raw servo count, not amperes, and there is no torque sensor on
    the SO-101. ``scale`` is therefore an application-specific calibration in **N·m per
    count** (positive or negative per joint). Use it only for experiments, and prefer an
    explicit :data:`TorqueSource` when a force/torque estimate is available.

    Args:
        state: Snapshot whose ``current`` values are used.
        scale: Scalar or per-joint N·m/count factor.

    Returns:
        One torque estimate per joint, in N·m.

    Raises:
        ConfigurationError: If ``scale`` length does not match or is non-finite.
    """
    factors = _broadcast(scale, len(state.current), "scale")
    return tuple(current * factor for current, factor in zip(state.current, factors, strict=True))
