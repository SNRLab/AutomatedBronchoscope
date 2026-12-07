"""One-time interactive setup for the catheter motors.

Assigns unique Feetech ids to the "Rotation", "Bending" and "Linear" motors, then calibrates
each joint's zero reference. Run this once after wiring the motors to the Waveshare adapter.

To set up only some motors (e.g. a newly added one) and keep the others' saved calibration:
    python setupCatheterMotors.py Linear
"""

import sys

from catheterMotors import MOTOR_IDS, PORT, CatheterMotors


def main():
    names = sys.argv[1:] or list(MOTOR_IDS)
    unknown = [name for name in names if name not in MOTOR_IDS]
    if unknown:
        sys.exit(f"Unknown motor(s): {', '.join(unknown)}. Choose from: {', '.join(MOTOR_IDS)}")

    catheter = CatheterMotors(PORT)

    print(f"Step 1: Assigning unique motor ids for {', '.join(names)}...")
    catheter.setupMotorIds(names)

    print(f"\nStep 2: Calibrating zero reference for {', '.join(names)}...")
    catheter.calibrateHome(names)

    print("\nSetup complete. Current joint angles:")
    angles = catheter.getJointAngles()
    for name, angle in angles.items():
        print(f"  {name}: {angle:.3f} deg")

    catheter.disconnect()


if __name__ == "__main__":
    main()
