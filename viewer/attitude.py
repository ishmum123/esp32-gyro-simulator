"""Complementary filter for IMU attitude estimation.

Extracted from the flight controller of the author's companion-rover
project. The filtering logic is unchanged;
the arm/disarm state machine and PID controllers from FlightController were
not carried over -- this module provides attitude estimation only.

Pipeline per update():
    gyro (rad/s) + accel (m/s^2)
      -> accel-derived tilt (roll, pitch)
      -> complementary blend: COMP_ALPHA * gyro_integrated + (1-COMP_ALPHA) * accel_tilt
    yaw = pure gyro integration (drifts; press R in the viewer to re-zero)

Conventions: body x = forward, y = left, z = up. Level accel = (0, 0, +9.81).
"""

from __future__ import annotations

import math
from typing import Tuple

# Gyro weight in the complementary blend. 0.98 trusts gyro heavily (fast
# response) and lets accel correct drift slowly.
COMP_ALPHA = 0.98


class AttitudeFilter:
    """Single-axis-decoupled complementary filter. No numpy, plain floats."""

    def __init__(self) -> None:
        self.roll: float = 0.0    # rad
        self.pitch: float = 0.0   # rad
        self.yaw: float = 0.0     # rad (gyro-integrated only, drifts)

    def reset(self) -> None:
        """Zero the attitude estimate (e.g. at startup or re-zero)."""
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def update(self, gyro: Tuple[float, float, float],
               accel: Tuple[float, float, float], dt: float) -> None:
        """Integrate one IMU sample.

        Args:
            gyro:  (p, q, r) body angular rates in rad/s (roll, pitch, yaw axes).
            accel: (ax, ay, az) body specific force in m/s^2; level = (0, 0, +9.81).
            dt:    time since last call in seconds.
        """
        p, q, r = gyro
        ax, ay, az = accel

        # Accel-only tilt reference (only reliable near 1 g).
        roll_acc  = math.atan2(ay, az)
        pitch_acc = math.atan2(-ax, math.sqrt(ay * ay + az * az) + 1e-9)

        # Complementary blend.
        self.roll  = COMP_ALPHA * (self.roll  + p * dt) + (1.0 - COMP_ALPHA) * roll_acc
        self.pitch = COMP_ALPHA * (self.pitch + q * dt) + (1.0 - COMP_ALPHA) * pitch_acc
        self.yaw  += r * dt   # pure gyro integration; drift accepted
