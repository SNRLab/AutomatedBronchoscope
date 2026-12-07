"""Thin wrapper around SDL's GameController API (via pygame._sdl2.controller) for reading a
standard gamepad, e.g. a PS5 DualSense controller.

The left stick drives Bending, the right stick drives Rotation (X) and Linear (Y) (see
catheterGui.py). Unlike
pygame's older raw Joystick API - where axis indices vary by controller/driver and have to be
guessed per-device - SDL's GameController API maps every supported controller to a
standardized LEFTX/LEFTY/RIGHTX/RIGHTY layout using SDL's built-in controller database, so no
per-device axis-index configuration is needed here.
"""

import pygame
from pygame._sdl2 import controller as sdlController

# Stick deflection below this fraction of full travel is treated as zero, to avoid drift from
# a stick that doesn't center exactly at rest.
DEADZONE = 0.12

AXIS_SCALE = 32768.0  # SDL reports controller axes as signed 16-bit ints (-32768..32767)


def applyDeadzone(value, deadzone=DEADZONE):
    if abs(value) < deadzone:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return sign * scaled


def ensureInitialized():
    if not pygame.get_init():
        pygame.init()
    if not sdlController.get_init():
        sdlController.init()


class Gamepad:
    """Wraps a single SDL game controller device, selected by its device index."""

    def __init__(self, deviceIndex=0):
        ensureInitialized()
        self.controller = sdlController.Controller(deviceIndex)

    @staticmethod
    def listDevices():
        """Returns a display name for each connected device SDL recognizes as a game
        controller (i.e. has a standardized axis/button mapping for)."""
        ensureInitialized()
        pygame.event.pump()
        names = []
        for i in range(sdlController.get_count()):
            if not sdlController.is_controller(i):
                continue
            try:
                controller = sdlController.Controller(i)
                names.append(f"{i}: {controller.name}")
            except pygame.error:
                names.append(f"{i}: (unavailable)")
        return names

    def rawAxes(self):
        """Pumps pending events and returns [leftX, leftY, rightX, rightY], each normalized
        to [-1, 1]."""
        pygame.event.pump()
        return [
            self.controller.get_axis(axis) / AXIS_SCALE
            for axis in (
                pygame.CONTROLLER_AXIS_LEFTX,
                pygame.CONTROLLER_AXIS_LEFTY,
                pygame.CONTROLLER_AXIS_RIGHTX,
                pygame.CONTROLLER_AXIS_RIGHTY,
            )
        ]

    def poll(self):
        """Returns the current stick axes (deadzone-applied) as a dict: leftX, leftY,
        rightX, rightY - plus the unfiltered `raw` axis list."""
        raw = self.rawAxes()
        leftX, leftY, rightX, rightY = raw
        return {
            "leftX": applyDeadzone(leftX),
            "leftY": applyDeadzone(leftY),
            "rightX": applyDeadzone(rightX),
            "rightY": applyDeadzone(rightY),
            "raw": raw,
        }

    def close(self):
        try:
            self.controller.quit()
        except pygame.error:
            pass
