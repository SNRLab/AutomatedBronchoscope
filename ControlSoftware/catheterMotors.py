"""Hardware wrapper for the three Feetech STS3215 servos ("Rotation", "Bending" and "Linear")
that drive the Pentax catheter, connected through a Waveshare Bus Servo Adapter.

There are two independent gear stages between the raw servo command and the true joint
angle: the motor's own internal gearing (its 1/345 and 1/191 spec), and an external stage
where a small gear on the motor's output shaft drives a much larger gear that is the actual
joint. This module reports/accepts angles in true final-joint degrees and converts to/from
raw motor-shaft degrees using both ratios combined.

"Linear" is the exception: it drives the scope's in/out travel, so its "joint angle" is really a
linear position. Its ratios below start at 1.0/1.0, meaning its unit is plain motor output-shaft
degrees until EXTERNAL_GEAR_RATIOS["Linear"] is measured (see the comment there).
"""

import json
import os
from dataclasses import asdict

from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

PORT = "COM7"

# The motor's own internal reduction (its 1/345 and 1/191 spec) - motor-shaft degrees per one
# revolution of the motor's own output shaft.
MOTOR_GEAR_RATIOS = {
    "Rotation": 345.0,
    "Bending": 191.0,
    "Linear": 1.0,  # Linear's conversion lives entirely in EXTERNAL_GEAR_RATIOS["Linear"]
}

# External mechanism: a small gear on the motor's output shaft drives a much larger gear that
# is the actual joint. This is a second, separate reduction layered on top of
# MOTOR_GEAR_RATIOS. Rotation's value was calibrated empirically: before this stage existed,
# calling setJointAngles(rotation=0.5) sent (0.5 * 345) = 172.5 deg to the motor's own output
# shaft, which measured out to an actual joint rotation of ~90 deg. Solving
# (172.5 / EXTERNAL_GEAR_RATIOS["Rotation"]) == 90 gives ~1.9167, so with the joint-degrees
# formula below (rotation / EXTERNAL_GEAR_RATIOS) * MOTOR_GEAR_RATIOS, that requires
# EXTERNAL_GEAR_RATIOS["Rotation"] == MOTOR_GEAR_RATIOS["Rotation"] / 1.9167 == 180.
EXTERNAL_GEAR_RATIOS = {
    "Rotation": 180.0,
    "Bending": 1.0,  # Bending is direct drive from the motor - no external gear stage
    # Linear: mm of travel per motor output-shaft degree. Placeholder 1.0 = report/accept raw
    # output-shaft degrees. To switch to mm: command Linear to e.g. 90, measure the travel d in mm,
    # then set this to d / 90.
    "Linear": 1.0,
}

MOTOR_IDS = {
    "Rotation": 1,
    "Bending": 2,
    "Linear": 3,
}

MOTOR_MODEL = "sts3215"
MOTOR_RESOLUTION = 4096

CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "catheterCalibration.json")

# Safety clamp applied to every setJointAngles() call, in true final-joint degrees. These are
# conservative placeholders - narrow or widen them (via setJointLimits or the GUI) once the
# real safe range of motion for each joint is known.
DEFAULT_JOINT_LIMITS = {
    "Rotation": (-90.0, 90.0),
    "Bending": (-90.0, 90.0),
    "Linear": (-90.0, 90.0),
}

# Keyword argument name used by setJointAngles/setJointLimits/setSpeed for each joint.
JOINT_KWARGS = {
    "rotation": "Rotation",
    "bending": "Bending",
    "linear": "Linear",
}


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def jointToMotor(name, joint):
    return (joint / EXTERNAL_GEAR_RATIOS[name]) * MOTOR_GEAR_RATIOS[name]


def motorToJoint(name, motor):
    return (motor / MOTOR_GEAR_RATIOS[name]) * EXTERNAL_GEAR_RATIOS[name]


def byMotorName(**kwargs):
    """Maps rotation=/bending=/linear= keyword arguments to {motorName: value}, dropping Nones."""
    return {JOINT_KWARGS[key]: value for key, value in kwargs.items() if value is not None}


class CatheterMotors:
    """Wraps a FeetechMotorsBus to expose the Rotation/Bending/Linear catheter joints in true
    final-joint degrees, automatically accounting for both the motor's internal gearing and
    the external small-gear-drives-large-gear mechanism."""

    def __init__(self, port=PORT):
        self.port = port
        motors = {
            name: Motor(motorId, MOTOR_MODEL, MotorNormMode.DEGREES) for name, motorId in MOTOR_IDS.items()
        }
        self.bus = FeetechMotorsBus(port=port, motors=motors)
        self.jointLimits = dict(DEFAULT_JOINT_LIMITS)
        self.loadCalibration()

    def loadCalibration(self):
        if not os.path.isfile(CALIBRATION_FILE):
            return
        with open(CALIBRATION_FILE, "r") as f:
            raw = json.load(f)
        self.bus.calibration = {name: MotorCalibration(**values) for name, values in raw.items()}

    def saveCalibration(self):
        raw = {name: asdict(calibration) for name, calibration in self.bus.calibration.items()}
        with open(CALIBRATION_FILE, "w") as f:
            json.dump(raw, f, indent=4)

    def connect(self, handshake=True):
        if not self.bus.is_connected:
            self.bus.connect(handshake=handshake)

    def disconnect(self):
        if self.bus.is_connected:
            self.bus.disconnect()

    def isConnected(self):
        return self.bus.is_connected

    def missingCalibration(self):
        """Returns the names of motors that have no saved calibration yet."""
        return [name for name in MOTOR_IDS if name not in self.bus.calibration]

    def setupMotorIds(self, names=None):
        """Interactively assigns unique Feetech IDs to the given motors (default: all).

        Motors must be connected one at a time (they all ship with the same default id), so
        this walks you through connecting each motor by itself before it gets its permanent id.
        """
        names = list(names) if names else list(MOTOR_IDS)
        self.connect(handshake=False)

        for name in names:
            input(f"Disconnect all motors, connect only the '{name}' motor to the adapter, then press Enter...")
            self.bus.setup_motor(name)
            print(f"'{name}' motor id set to {self.bus.motors[name].id}")

        input("Reconnect all motors together, then press Enter...")
        found = self.bus.broadcast_ping()
        print(f"Motors found on bus: {found}")

    def calibrateHome(self, names=None):
        """Interactively zero-references the given joints (default: all) at their current
        physical position. Joints not listed keep their existing saved calibration."""
        names = list(names) if names else list(MOTOR_IDS)
        self.connect(handshake=False)

        calibration = dict(self.bus.calibration)
        with self.bus.torque_disabled(names):
            for name in names:
                input(f"Move '{name}' to its zero reference position, then press Enter...")
                homingOffsets = self.bus.set_half_turn_homings([name])
                calibration[name] = MotorCalibration(
                    id=self.bus.motors[name].id,
                    drive_mode=0,
                    homing_offset=homingOffsets[name],
                    range_min=0,
                    range_max=MOTOR_RESOLUTION - 1,
                )

            self.bus.write_calibration(calibration)

        self.saveCalibration()
        print(f"Calibration saved to {CALIBRATION_FILE}")

    def getJointAngles(self):
        """Returns each joint's true final-joint angle in degrees, after undoing both the
        motor's internal gearing and the external gear stage."""
        missing = self.missingCalibration()
        if missing:
            raise RuntimeError(
                f"No calibration for {', '.join(missing)} - run setupCatheterMotors.py first."
            )
        motorAngles = self.bus.sync_read("Present_Position")
        return {name: motorToJoint(name, angle) for name, angle in motorAngles.items()}

    def setJointLimits(self, rotation=None, bending=None, linear=None):
        """Sets the (min, max) final-joint-unit safety clamp for the given joint(s).

        Pass a (min, max) tuple for whichever joint(s) you want to change; leave the others as
        `None` to leave them unchanged. Every setJointAngles() call is clamped to these limits.
        """
        for name, limits in byMotorName(rotation=rotation, bending=bending, linear=linear).items():
            self.jointLimits[name] = (float(limits[0]), float(limits[1]))

    def getJointLimits(self):
        return dict(self.jointLimits)

    def setJointAngles(self, rotation=None, bending=None, linear=None):
        """Commands the given joints to the specified true final-joint angle in degrees,
        clamped to each joint's configured safety limits (see setJointLimits).

        A joint left as `None` is not commanded. Returns the actual (post-clamp) angle sent
        for each joint that was commanded, so callers can detect when a request got clamped.
        """
        targets = {
            name: jointToMotor(name, clamp(value, *self.jointLimits[name]))
            for name, value in byMotorName(rotation=rotation, bending=bending, linear=linear).items()
        }

        if targets:
            self.bus.sync_write("Goal_Position", targets)

        return {name: motorToJoint(name, value) for name, value in targets.items()}

    def stop(self):
        """Immediately halts all joints wherever they currently are, canceling whatever move
        is in progress.

        This re-commands each motor's current raw position as its new goal, which overrides
        any in-progress move without needing calibration to be loaded or torque to be toggled.
        Safe to call at any time, connected or not, mid-move or idle.
        """
        if not self.bus.is_connected:
            return
        currentPositions = self.bus.sync_read("Present_Position", normalize=False)
        self.bus.sync_write("Goal_Position", currentPositions, normalize=False)

    def setSpeed(self, rotation=None, bending=None, linear=None, acceleration=None):
        """Sets the max motor-shaft speed (and optionally acceleration) used when moving to a
        goal position.

        `rotation`/`bending`/`linear` are raw `Goal_Velocity` register values (0 means no speed
        limit, i.e. full speed); leaving one as `None` leaves that joint's speed limit unchanged.
        `acceleration`, if given, is applied to all joints as a raw `Acceleration` register
        value (higher = snappier start/stop, lower = smoother ramp).

        Note these limits apply at the motor shaft, not the final joint, so the effective
        joint speed is roughly this value divided by the joint's combined gear ratio
        (MOTOR_GEAR_RATIOS[name] / EXTERNAL_GEAR_RATIOS[name]).
        """
        speeds = byMotorName(rotation=rotation, bending=bending, linear=linear)

        if speeds:
            self.bus.sync_write("Goal_Velocity", speeds)

        if acceleration is not None:
            self.bus.sync_write("Acceleration", {name: acceleration for name in MOTOR_IDS})
