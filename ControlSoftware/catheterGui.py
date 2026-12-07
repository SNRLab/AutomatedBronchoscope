"""PyQt5 GUI for testing/controlling the Pentax catheter motors ("Rotation", "Bending", "Linear").

Lets you pick a COM port, connect to the Waveshare adapter, monitor live joint angles,
adjust per-joint speed/acceleration, set safety min/max limits, jog each joint to a target
angle, and drive all joints from a DirectInput gamepad (right stick left/right = Rotation,
left stick up/down = Bending, right stick up/down = Linear).
"""

import sys

# `catheterMotors` (via lerobot) imports torch. On Windows, importing PyQt5 before torch can
# make torch's DLL loader resolve a conflicting dependency and fail with "WinError 1114", so
# this import must stay above the PyQt5 imports below.
from catheterMotors import CatheterMotors
from catheterGamepad import Gamepad

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QShortcut,
    QSpinBox,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

POLL_INTERVAL_MS = 200
DEFAULT_SPEED = 200  # raw Goal_Velocity steps/sec; a safe, gentle default rather than 0 (max speed)

GAMEPAD_POLL_INTERVAL_MS = 50
DEFAULT_GAMEPAD_ROTATION_SPEED = 20.0  # deg/sec of joint travel at full stick deflection
DEFAULT_GAMEPAD_BENDING_SPEED = 0.18
DEFAULT_GAMEPAD_LINEAR_SPEED = 20.0  # Linear units/sec (motor-shaft deg until its ratio is set to mm)


class CatheterControlWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Catheter Motor Control")

        self.catheter = None
        self.lastPollFailed = False

        self.gamepad = None
        self.gamepadRotationTarget = 0.0
        self.gamepadBendingTarget = 0.0
        self.gamepadLinearTarget = 0.0
        self.gamepadWasMoving = False

        self.buildUi()

        self.pollTimer = QTimer(self)
        self.pollTimer.setInterval(POLL_INTERVAL_MS)
        self.pollTimer.timeout.connect(self.pollStatus)

        # Runs independently of the robot connection so the raw-axis readout can be used to
        # verify/calibrate stick mapping even before a robot is connected.
        self.gamepadTimer = QTimer(self)
        self.gamepadTimer.setInterval(GAMEPAD_POLL_INTERVAL_MS)
        self.gamepadTimer.timeout.connect(self.pollGamepad)
        self.gamepadTimer.start()

        # "P" works as an emergency stop no matter which widget currently has focus.
        self.stopShortcut = QShortcut(QKeySequence(Qt.Key_P), self)
        self.stopShortcut.activated.connect(self.emergencyStop)

        self.refreshPorts()
        self.refreshGamepads()
        self.updateConnectionState(connected=False)

    def buildUi(self):
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        layout.addWidget(self.buildConnectionGroup())
        layout.addWidget(self.buildStopButton())
        layout.addWidget(self.buildStatusGroup())
        layout.addWidget(self.buildSpeedGroup())
        layout.addWidget(self.buildLimitsGroup())
        layout.addWidget(self.buildMoveGroup())
        layout.addWidget(self.buildGamepadGroup())

        self.logBox = QTextEdit()
        self.logBox.setReadOnly(True)
        self.logBox.setMaximumHeight(120)
        layout.addWidget(self.logBox)

    def buildStopButton(self):
        self.stopButton = QPushButton("EMERGENCY STOP  (P)")
        self.stopButton.setMinimumHeight(48)
        self.stopButton.setStyleSheet(
            "QPushButton { background-color: #c62828; color: white; font-weight: bold; font-size: 14pt; }"
            "QPushButton:disabled { background-color: #999999; color: #dddddd; }"
        )
        self.stopButton.clicked.connect(self.emergencyStop)
        return self.stopButton

    def buildConnectionGroup(self):
        group = QGroupBox("Connection")
        layout = QHBoxLayout(group)

        layout.addWidget(QLabel("Port:"))

        self.portCombo = QComboBox()
        layout.addWidget(self.portCombo)

        refreshButton = QPushButton("Refresh")
        refreshButton.clicked.connect(self.refreshPorts)
        layout.addWidget(refreshButton)

        self.connectButton = QPushButton("Connect")
        self.connectButton.clicked.connect(self.toggleConnection)
        layout.addWidget(self.connectButton)

        self.connectionStatusLabel = QLabel("Disconnected")
        layout.addWidget(self.connectionStatusLabel)

        layout.addStretch()
        return group

    def buildStatusGroup(self):
        group = QGroupBox("Motor Status")
        layout = QFormLayout(group)

        self.rotationAngleLabel = QLabel("--")
        self.bendingAngleLabel = QLabel("--")
        layout.addRow("Rotation angle (deg):", self.rotationAngleLabel)
        layout.addRow("Bending angle (deg):", self.bendingAngleLabel)
        self.linearPositionLabel = QLabel("--")
        layout.addRow("Linear position:", self.linearPositionLabel)

        return group

    def buildSpeedGroup(self):
        group = QGroupBox("Speed / Acceleration (raw motor-shaft units)")
        layout = QFormLayout(group)

        self.rotationSpeedSpin = QSpinBox()
        self.rotationSpeedSpin.setRange(0, 32767)
        self.rotationSpeedSpin.setValue(DEFAULT_SPEED)
        layout.addRow("Rotation speed (0 = max):", self.rotationSpeedSpin)

        self.bendingSpeedSpin = QSpinBox()
        self.bendingSpeedSpin.setRange(0, 32767)
        self.bendingSpeedSpin.setValue(DEFAULT_SPEED)
        layout.addRow("Bending speed (0 = max):", self.bendingSpeedSpin)

        self.linearSpeedSpin = QSpinBox()
        self.linearSpeedSpin.setRange(0, 32767)
        self.linearSpeedSpin.setValue(DEFAULT_SPEED)
        layout.addRow("Linear speed (0 = max):", self.linearSpeedSpin)

        self.accelerationSpin = QSpinBox()
        self.accelerationSpin.setRange(0, 254)
        self.accelerationSpin.setValue(50)
        layout.addRow("Acceleration (all joints):", self.accelerationSpin)

        self.applySpeedButton = QPushButton("Apply Speed")
        self.applySpeedButton.clicked.connect(self.applySpeed)
        layout.addRow(self.applySpeedButton)

        return group

    def buildLimitsGroup(self):
        group = QGroupBox("Safety Limits (final-joint units)")
        layout = QFormLayout(group)

        self.rotationMinSpin = QDoubleSpinBox()
        self.rotationMinSpin.setRange(-3600, 3600)
        self.rotationMinSpin.setValue(-90.0)
        self.rotationMaxSpin = QDoubleSpinBox()
        self.rotationMaxSpin.setRange(-3600, 3600)
        self.rotationMaxSpin.setValue(90.0)

        rotationLimitsRow = QHBoxLayout()
        rotationLimitsRow.addWidget(QLabel("Min:"))
        rotationLimitsRow.addWidget(self.rotationMinSpin)
        rotationLimitsRow.addWidget(QLabel("Max:"))
        rotationLimitsRow.addWidget(self.rotationMaxSpin)
        layout.addRow("Rotation limits:", rotationLimitsRow)

        self.bendingMinSpin = QDoubleSpinBox()
        self.bendingMinSpin.setRange(-3600, 3600)
        self.bendingMinSpin.setValue(-0.1)
        self.bendingMaxSpin = QDoubleSpinBox()
        self.bendingMaxSpin.setRange(-3600, 3600)
        self.bendingMaxSpin.setValue(0.24)

        bendingLimitsRow = QHBoxLayout()
        bendingLimitsRow.addWidget(QLabel("Min:"))
        bendingLimitsRow.addWidget(self.bendingMinSpin)
        bendingLimitsRow.addWidget(QLabel("Max:"))
        bendingLimitsRow.addWidget(self.bendingMaxSpin)
        layout.addRow("Bending limits:", bendingLimitsRow)

        self.linearMinSpin = QDoubleSpinBox()
        self.linearMinSpin.setRange(-3600, 3600)
        self.linearMinSpin.setValue(-90.0)
        self.linearMaxSpin = QDoubleSpinBox()
        self.linearMaxSpin.setRange(-3600, 3600)
        self.linearMaxSpin.setValue(90.0)

        linearLimitsRow = QHBoxLayout()
        linearLimitsRow.addWidget(QLabel("Min:"))
        linearLimitsRow.addWidget(self.linearMinSpin)
        linearLimitsRow.addWidget(QLabel("Max:"))
        linearLimitsRow.addWidget(self.linearMaxSpin)
        layout.addRow("Linear limits:", linearLimitsRow)

        self.applyLimitsButton = QPushButton("Apply Limits")
        self.applyLimitsButton.clicked.connect(self.applyLimits)
        layout.addRow(self.applyLimitsButton)

        return group

    def buildMoveGroup(self):
        group = QGroupBox("Move")
        layout = QFormLayout(group)

        self.rotationTargetSpin = QDoubleSpinBox()
        self.rotationTargetSpin.setRange(-3600, 3600)
        self.rotationTargetSpin.setDecimals(2)
        self.rotationTargetSpin.setSuffix(" deg")

        self.rotationGoButton = QPushButton("Go")
        self.rotationGoButton.clicked.connect(self.moveRotation)

        rotationRow = QHBoxLayout()
        rotationRow.addWidget(self.rotationTargetSpin)
        rotationRow.addWidget(self.rotationGoButton)
        layout.addRow("Rotation target:", rotationRow)

        self.bendingTargetSpin = QDoubleSpinBox()
        self.bendingTargetSpin.setRange(-3600, 3600)
        self.bendingTargetSpin.setDecimals(2)
        self.bendingTargetSpin.setSuffix(" deg")

        self.bendingGoButton = QPushButton("Go")
        self.bendingGoButton.clicked.connect(self.moveBending)

        bendingRow = QHBoxLayout()
        bendingRow.addWidget(self.bendingTargetSpin)
        bendingRow.addWidget(self.bendingGoButton)
        layout.addRow("Bending target:", bendingRow)

        self.linearTargetSpin = QDoubleSpinBox()
        self.linearTargetSpin.setRange(-3600, 3600)
        self.linearTargetSpin.setDecimals(2)

        self.linearGoButton = QPushButton("Go")
        self.linearGoButton.clicked.connect(self.moveLinear)

        linearRow = QHBoxLayout()
        linearRow.addWidget(self.linearTargetSpin)
        linearRow.addWidget(self.linearGoButton)
        layout.addRow("Linear target:", linearRow)

        return group

    def buildGamepadGroup(self):
        group = QGroupBox(
            "Gamepad Control (Right stick left/right = Rotation, Left stick up/down = Bending,"
            " Right stick up/down = Linear)"
        )
        layout = QFormLayout(group)

        deviceRow = QHBoxLayout()
        self.gamepadDeviceCombo = QComboBox()
        self.gamepadDeviceCombo.currentIndexChanged.connect(self.selectGamepad)
        deviceRow.addWidget(self.gamepadDeviceCombo)
        refreshGamepadsButton = QPushButton("Refresh")
        refreshGamepadsButton.clicked.connect(self.refreshGamepads)
        deviceRow.addWidget(refreshGamepadsButton)
        layout.addRow("Device:", deviceRow)

        self.gamepadRotationSpeedSpin = QDoubleSpinBox()
        self.gamepadRotationSpeedSpin.setRange(0.0, 500.0)
        self.gamepadRotationSpeedSpin.setDecimals(1)
        self.gamepadRotationSpeedSpin.setValue(DEFAULT_GAMEPAD_ROTATION_SPEED)
        self.gamepadRotationSpeedSpin.setSuffix(" deg/sec at full deflection")
        layout.addRow("Rotation gamepad speed:", self.gamepadRotationSpeedSpin)

        self.gamepadBendingSpeedSpin = QDoubleSpinBox()
        self.gamepadBendingSpeedSpin.setRange(0.0, 5.0)
        self.gamepadBendingSpeedSpin.setDecimals(3)
        self.gamepadBendingSpeedSpin.setSingleStep(0.01)
        self.gamepadBendingSpeedSpin.setValue(DEFAULT_GAMEPAD_BENDING_SPEED)
        self.gamepadBendingSpeedSpin.setSuffix(" deg/sec at full deflection")
        layout.addRow("Bending gamepad speed:", self.gamepadBendingSpeedSpin)

        self.gamepadLinearSpeedSpin = QDoubleSpinBox()
        self.gamepadLinearSpeedSpin.setRange(0.0, 500.0)
        self.gamepadLinearSpeedSpin.setDecimals(2)
        self.gamepadLinearSpeedSpin.setValue(DEFAULT_GAMEPAD_LINEAR_SPEED)
        self.gamepadLinearSpeedSpin.setSuffix(" units/sec at full deflection")
        layout.addRow("Linear gamepad speed:", self.gamepadLinearSpeedSpin)

        self.gamepadEnabledCheckbox = QCheckBox("Enable gamepad control of the robot")
        self.gamepadEnabledCheckbox.toggled.connect(self.onGamepadEnableToggled)
        layout.addRow(self.gamepadEnabledCheckbox)

        self.gamepadAxesLabel = QLabel("No gamepad selected.")
        layout.addRow("Live axes:", self.gamepadAxesLabel)

        return group

    def log(self, message):
        self.logBox.append(message)

    def refreshPorts(self):
        currentPort = self.portCombo.currentText()
        self.portCombo.clear()
        ports = [p.device for p in list_ports.comports()]
        self.portCombo.addItems(ports)
        if currentPort in ports:
            self.portCombo.setCurrentText(currentPort)

    def toggleConnection(self):
        if self.catheter is not None and self.catheter.isConnected():
            self.disconnectFromRobot()
        else:
            self.connectToRobot()

    def connectToRobot(self):
        port = self.portCombo.currentText()
        if not port:
            QMessageBox.warning(self, "No port selected", "Please select a COM port first.")
            return

        try:
            catheter = CatheterMotors(port)
            catheter.connect()
        except Exception as error:
            QMessageBox.critical(self, "Connection failed", str(error))
            self.log(f"Connection failed: {error}")
            return

        self.catheter = catheter
        self.log(f"Connected on {port}.")
        missing = catheter.missingCalibration()
        if missing:
            QMessageBox.warning(
                self,
                "Calibration missing",
                f"No saved calibration for: {', '.join(missing)}.\n\n"
                f"Angles can't be read until you run:\n"
                f"python setupCatheterMotors.py {' '.join(missing)}",
            )
        self.updateConnectionState(connected=True)

        # CatheterMotors starts up with its own (wider) default limits until told otherwise,
        # so push the GUI's configured limits over immediately rather than leaving the joints
        # unclamped until someone remembers to click "Apply Limits".
        self.applyLimits()

        self.lastPollFailed = False
        self.pollTimer.start()

    def disconnectFromRobot(self):
        self.pollTimer.stop()
        self.gamepadEnabledCheckbox.setChecked(False)
        if self.catheter is not None:
            try:
                self.catheter.disconnect()
            except Exception as error:
                self.log(f"Error while disconnecting: {error}")
            self.catheter = None
        self.log("Disconnected.")
        self.updateConnectionState(connected=False)

    def updateConnectionState(self, connected):
        self.connectButton.setText("Disconnect" if connected else "Connect")
        self.connectionStatusLabel.setText("Connected" if connected else "Disconnected")
        self.portCombo.setEnabled(not connected)

        for widget in (
            self.rotationSpeedSpin,
            self.bendingSpeedSpin,
            self.linearSpeedSpin,
            self.accelerationSpin,
            self.applySpeedButton,
            self.rotationMinSpin,
            self.rotationMaxSpin,
            self.bendingMinSpin,
            self.bendingMaxSpin,
            self.linearMinSpin,
            self.linearMaxSpin,
            self.applyLimitsButton,
            self.rotationTargetSpin,
            self.rotationGoButton,
            self.bendingTargetSpin,
            self.bendingGoButton,
            self.linearTargetSpin,
            self.linearGoButton,
            self.stopButton,
            self.gamepadEnabledCheckbox,
        ):
            widget.setEnabled(connected)

        if not connected:
            self.rotationAngleLabel.setText("--")
            self.bendingAngleLabel.setText("--")
            self.linearPositionLabel.setText("--")

    def pollStatus(self):
        if self.catheter is None:
            return
        try:
            angles = self.catheter.getJointAngles()
        except Exception as error:
            if not self.lastPollFailed:
                self.log(f"Failed to read joint angles: {error}")
                self.lastPollFailed = True
            return

        self.lastPollFailed = False
        self.rotationAngleLabel.setText(f"{angles.get('Rotation', 0):.3f}")
        self.bendingAngleLabel.setText(f"{angles.get('Bending', 0):.3f}")
        self.linearPositionLabel.setText(f"{angles.get('Linear', 0):.3f}")

    def applySpeed(self):
        if self.catheter is None:
            return
        try:
            self.catheter.setSpeed(
                rotation=self.rotationSpeedSpin.value(),
                bending=self.bendingSpeedSpin.value(),
                linear=self.linearSpeedSpin.value(),
                acceleration=self.accelerationSpin.value(),
            )
        except Exception as error:
            QMessageBox.critical(self, "Failed to set speed", str(error))
            return
        self.log("Speed settings applied.")

    def applyLimits(self):
        if self.catheter is None:
            return
        try:
            self.catheter.setJointLimits(
                rotation=(self.rotationMinSpin.value(), self.rotationMaxSpin.value()),
                bending=(self.bendingMinSpin.value(), self.bendingMaxSpin.value()),
                linear=(self.linearMinSpin.value(), self.linearMaxSpin.value()),
            )
        except Exception as error:
            QMessageBox.critical(self, "Failed to set limits", str(error))
            return
        self.log("Safety limits applied.")

    def refreshGamepads(self):
        try:
            names = Gamepad.listDevices()
        except Exception as error:
            self.log(f"Failed to list gamepads: {error}")
            names = []

        self.gamepadDeviceCombo.blockSignals(True)
        self.gamepadDeviceCombo.clear()
        self.gamepadDeviceCombo.addItems(names if names else ["No gamepad found"])
        self.gamepadDeviceCombo.blockSignals(False)

        if names:
            self.selectGamepad(0)
        else:
            self.gamepad = None
            self.gamepadAxesLabel.setText("No gamepad selected.")

    def selectGamepad(self, index):
        if self.gamepad is not None:
            self.gamepad.close()
            self.gamepad = None

        if index < 0:
            return

        try:
            self.gamepad = Gamepad(index)
            self.log(f"Gamepad selected: {self.gamepadDeviceCombo.currentText()}")
        except Exception as error:
            self.log(f"Failed to open gamepad: {error}")
            self.gamepad = None

    def onGamepadEnableToggled(self, checked):
        if not checked:
            return

        if self.gamepad is None:
            QMessageBox.warning(self, "No gamepad selected", "Select a gamepad device first.")
            self.gamepadEnabledCheckbox.setChecked(False)
            return

        if self.catheter is None:
            QMessageBox.warning(self, "Not connected", "Connect to the robot before enabling gamepad control.")
            self.gamepadEnabledCheckbox.setChecked(False)
            return

        try:
            currentAngles = self.catheter.getJointAngles()
        except Exception as error:
            QMessageBox.critical(self, "Failed to read current position", str(error))
            self.gamepadEnabledCheckbox.setChecked(False)
            return

        # Seed the jog targets from the actual current position so enabling gamepad control
        # never causes a jump to some stale target.
        self.gamepadRotationTarget = currentAngles.get("Rotation", 0.0)
        self.gamepadBendingTarget = currentAngles.get("Bending", 0.0)
        self.gamepadLinearTarget = currentAngles.get("Linear", 0.0)
        self.gamepadWasMoving = False
        self.log("Gamepad control enabled.")

    def pollGamepad(self):
        if self.gamepad is None:
            return

        try:
            axes = self.gamepad.poll()
        except Exception as error:
            self.log(f"Gamepad read failed: {error}")
            self.gamepad = None
            self.gamepadEnabledCheckbox.setChecked(False)
            self.gamepadAxesLabel.setText("No gamepad selected.")
            return

        self.gamepadAxesLabel.setText(
            f"Left X: {axes['leftX']:+.2f}  Left Y: {axes['leftY']:+.2f}   "
            f"Right X: {axes['rightX']:+.2f}  Right Y: {axes['rightY']:+.2f}   "
            f"Raw: [{', '.join(f'{value:+.2f}' for value in axes['raw'])}]"
        )

        if not self.gamepadEnabledCheckbox.isChecked() or self.catheter is None:
            return

        dt = GAMEPAD_POLL_INTERVAL_MS / 1000.0
        rotationSpeed = self.gamepadRotationSpeedSpin.value()
        bendingSpeed = self.gamepadBendingSpeedSpin.value()
        linearSpeed = self.gamepadLinearSpeedSpin.value()

        rotationDelta = -axes["rightX"] * rotationSpeed * dt
        # SDL/DirectInput report stick-up as a negative Y axis; negate so pushing the left
        # stick up increases the Bending target, matching physical intuition.
        bendingDelta = -axes["leftY"] * bendingSpeed * dt
        # Same sign convention: right stick up advances (increases) Linear.
        linearDelta = -axes["rightY"] * linearSpeed * dt

        if rotationDelta == 0.0 and bendingDelta == 0.0 and linearDelta == 0.0:
            # The stick just returned to center (or was already there). Re-seed the targets
            # from the true measured position and re-command it as the goal, so a goal that
            # drifted ahead of the real position while the stick was held over doesn't leave
            # the joint coasting for a while after release - see stop().
            if self.gamepadWasMoving:
                try:
                    self.catheter.stop()
                    currentAngles = self.catheter.getJointAngles()
                except Exception as error:
                    self.log(f"Gamepad stop failed: {error}")
                    return
                self.gamepadRotationTarget = currentAngles.get("Rotation", self.gamepadRotationTarget)
                self.gamepadBendingTarget = currentAngles.get("Bending", self.gamepadBendingTarget)
                self.gamepadLinearTarget = currentAngles.get("Linear", self.gamepadLinearTarget)
                self.rotationTargetSpin.setValue(self.gamepadRotationTarget)
                self.bendingTargetSpin.setValue(self.gamepadBendingTarget)
                self.linearTargetSpin.setValue(self.gamepadLinearTarget)
                self.gamepadWasMoving = False
            return

        self.gamepadWasMoving = True
        self.gamepadRotationTarget += rotationDelta
        self.gamepadBendingTarget += bendingDelta
        self.gamepadLinearTarget += linearDelta

        try:
            sent = self.catheter.setJointAngles(
                rotation=self.gamepadRotationTarget,
                bending=self.gamepadBendingTarget,
                linear=self.gamepadLinearTarget,
            )
        except Exception as error:
            self.log(f"Gamepad move failed: {error}")
            return

        # Resync to whatever was actually sent (setJointAngles clamps to the safety limits),
        # so the accumulator can't silently drift past a limit while a stick is held over.
        self.gamepadRotationTarget = sent.get("Rotation", self.gamepadRotationTarget)
        self.gamepadBendingTarget = sent.get("Bending", self.gamepadBendingTarget)
        self.gamepadLinearTarget = sent.get("Linear", self.gamepadLinearTarget)
        self.rotationTargetSpin.setValue(self.gamepadRotationTarget)
        self.bendingTargetSpin.setValue(self.gamepadBendingTarget)
        self.linearTargetSpin.setValue(self.gamepadLinearTarget)

    def emergencyStop(self):
        if self.catheter is None:
            return
        try:
            self.catheter.stop()
        except Exception as error:
            self.log(f"Emergency stop failed: {error}")
            return
        self.log("EMERGENCY STOP - all joints halted at current position.")

    def moveRotation(self):
        self.moveJoint(rotation=self.rotationTargetSpin.value())

    def moveBending(self):
        self.moveJoint(bending=self.bendingTargetSpin.value())

    def moveLinear(self):
        self.moveJoint(linear=self.linearTargetSpin.value())

    def moveJoint(self, rotation=None, bending=None, linear=None):
        if self.catheter is None:
            return
        try:
            sent = self.catheter.setJointAngles(rotation=rotation, bending=bending, linear=linear)
        except Exception as error:
            QMessageBox.critical(self, "Failed to move", str(error))
            return

        if "Rotation" in sent:
            clampedNote = " (clamped)" if sent["Rotation"] != rotation else ""
            self.log(f"Moving Rotation to {sent['Rotation']:.2f} deg{clampedNote}.")
        if "Bending" in sent:
            clampedNote = " (clamped)" if sent["Bending"] != bending else ""
            self.log(f"Moving Bending to {sent['Bending']:.2f} deg{clampedNote}.")
        if "Linear" in sent:
            clampedNote = " (clamped)" if sent["Linear"] != linear else ""
            self.log(f"Moving Linear to {sent['Linear']:.2f}{clampedNote}.")

    def closeEvent(self, event):
        self.disconnectFromRobot()
        if self.gamepad is not None:
            self.gamepad.close()
            self.gamepad = None
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    window = CatheterControlWindow()
    window.resize(480, 720)
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
