"""Simple Buck-E demo: STANDBY -> READY -> STANDBY."""

import argparse
from .arm import (
    RealArm, FakeArm,
    STANDBY_ANGLES, READY_ANGLES, POSE_TOLERANCE
)


def verify(arm, target, name):
    if isinstance(arm, RealArm):
        arm._check_stopped_pose(
            target, POSE_TOLERANCE,
            name + " not confirmed"
        )
    else:
        actual = arm.get_angles()
        if any(abs(a - b) > POSE_TOLERANCE
               for a, b in zip(actual, target)):
            raise RuntimeError(name + " not confirmed")


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--fake", action="store_true")
    args = parser.parse_args()

    arm = None

    try:
        arm = RealArm() if args.execute else FakeArm()

        print("Checking STANDBY...", flush=True)
        verify(arm, STANDBY_ANGLES, "Initial STANDBY")

        print("Moving STANDBY -> READY...", flush=True)
        arm.move_to_ready()
        verify(arm, READY_ANGLES, "READY")

        print("Moving READY -> STANDBY...", flush=True)
        arm.move_to_standby()
        verify(arm, STANDBY_ANGLES, "Final STANDBY")

        print("Cycle completed. Arm returned to STANDBY.", flush=True)
        return 0

    except (RuntimeError, ValueError, OSError, KeyboardInterrupt) as error:
        print("Demo FAILED:", error, flush=True)
        print("No automatic recovery attempted.", flush=True)
        return 1

    finally:
        if arm is not None:
            arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
