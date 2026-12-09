"""Position-based joint impedance (admittance) control on a position-servo arm.

The STS3215 cannot be torque-controlled, so this example applies a virtual
spring-damper: an external torque estimate is converted into a bounded position
offset. With no torque sensor, the torque here is a constant for demonstration.

    python examples/impedance.py --fake --torque 0.2 --stiffness 20 --seconds 0.5
"""

from __future__ import annotations

import argparse
import json

from _common import add_connection_args, open_arm
from pysoarm import ImpedanceParams


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_args(parser)
    parser.add_argument("--seconds", type=float, default=1.0)
    parser.add_argument("--hz", type=float, default=200.0)
    parser.add_argument("--stiffness", type=float, default=20.0, help="N·m/rad")
    parser.add_argument("--damping", type=float, default=0.2, help="N·m·s/rad")
    parser.add_argument("--torque", type=float, default=0.2, help="N·m on --joint")
    parser.add_argument("--joint", default="shoulder_pan")
    args = parser.parse_args()

    arm = open_arm(args)
    try:
        state = arm.read_once()
        if args.joint not in arm.model.joints:
            parser.error(f"unknown joint {args.joint!r}; known: {arm.model.joints}")
        tau = [0.0] * arm.model.joint_count
        tau[arm.model.joints.index(args.joint)] = args.torque
        params = ImpedanceParams.uniform(
            arm.model.joint_count,
            stiffness=args.stiffness,
            damping=args.damping,
            max_offset_deg=15.0,
        )
        result = arm.run_impedance_control(
            state.q_deg,
            params,
            duration=args.seconds,
            hz=args.hz,
            external_torque=tau,
        )
        print(json.dumps(result.as_dict(), indent=2))
    finally:
        arm.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
