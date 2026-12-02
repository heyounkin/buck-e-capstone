"""One mounted arm cycle: STANDBY -> READY -> pickup -> STANDBY."""

import argparse
from .arm import (
    RealArm, FakeArm,
    STANDBY_ANGLES, READY_ANGLES, POSE_TOLERANCE
)
from .full_cycle import preplaced_pickup


def verify_pose(arm, target, label):
    if isinstance(arm, RealArm):
        arm._check_stopped_pose(target, POSE_TOLERANCE, label)
    else:
        actual = arm.get_angles()
        if any(abs(a - b) > POSE_TOLERANCE
               for a, b in zip(actual, target)):
            raise RuntimeError(f"{label}: {actual}")


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--fake", action="store_true")
    args = parser.parse_args()

    arm = None

    try:
        arm = RealArm() if args.execute else FakeArm()

        print("PHASE 1: Checking STANDBY", flush=True)
        verify_pose(arm, STANDBY_ANGLES, "Initial STANDBY not confirmed")

        print("PHASE 2: STANDBY -> READY", flush=True)
        arm.move_to_ready()
        verify_pose(arm, READY_ANGLES, "READY not confirmed")

        print("PHASE 3: Pickup/drop-off", flush=True)
        if args.execute:
            arm.run_ready_cycle(preplaced_pickup)
        else:
            arm.run_ready_cycle()

        verify_pose(arm, READY_ANGLES, "Post-pickup READY not confirmed")

        print("PHASE 4: READY -> STANDBY", flush=True)
        arm.move_to_standby()
        verify_pose(arm, STANDBY_ANGLES, "Final STANDBY not confirmed")

        print("PHASE 5: Closing empty gripper at STANDBY", flush=True)
        arm.close_gripper()
        if isinstance(arm, RealArm):
            arm._wait_for_gripper()

        print("Cycle completed. Arm returned to STANDBY.", flush=True)
        return 0

    except (RuntimeError, ValueError, OSError, KeyboardInterrupt) as exc:
        print("Mounted cycle FAILED:", str(exc), flush=True)
        print("No automatic recovery or retry.", flush=True)
        return 1

    finally:
        if arm is not None:
            arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
