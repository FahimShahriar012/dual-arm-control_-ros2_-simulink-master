"""Resolve partial targets in the Costom base frame with the workstation kinematics."""
import math
import sys
from pathlib import Path

import station_kin as arm_kin


def solve(args):
    if len(args) not in (12, 24):
        raise ValueError("expected 12 joint angles and optionally 12 pose fields")
    result = []
    for offset, side in ((0, "left"), (6, "right")):
        q = [float(x) for x in args[offset:offset + 6]]
        fields = args[12 + offset:18 + offset]
        pose = arm_kin.pose_of(arm_kin.fk(side, q))
        if not fields:
            result.extend(pose)
        elif all(x == "_" for x in fields):
            result.extend(q)
        else:
            target = [p if x == "_" else float(x) for x, p in zip(fields, pose)]
            joints, info = arm_kin.ik(side, target, q)
            if not info["feasible"] or info["forced_return_qnow"]:
                raise ValueError(side + ": no verified inverse solution")
            result.extend(joints)
    if not all(map(math.isfinite, result)):
        raise ValueError("non-finite solution")
    return result


if __name__ == "__main__":
    try:
        print(" ".join(format(v, ".17g") for v in solve(sys.argv[1:])))
    except Exception as error:
        sys.exit(str(error).encode("ascii", "backslashreplace").decode("ascii"))
