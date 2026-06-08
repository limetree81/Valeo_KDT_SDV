# WIP / stub - SIL only, not hardware-verified, pending review
"""Kinematic bicycle-model integrator - pure function, no ROS.

This is the motion model used by the SIL vehicle stand-in (sil_vehicle_sim).
It is a PERFECT kinematic model with NO sensor noise and NO dynamics; it exists
only to close the plan+control chain in software for verification. It is NOT a
localization estimate and NOT a vehicle dynamics model.

Units: metres, radians, seconds.
"""

import math


def integrate(x, y, theta, v, delta, wheelbase, dt):
    """One forward-Euler step of the kinematic bicycle model.

    x += v*cos(theta)*dt ; y += v*sin(theta)*dt ; theta += v/L*tan(delta)*dt
    Returns the new (x, y, theta). wheelbase must be > 0.
    """
    nx = x + v * math.cos(theta) * dt
    ny = y + v * math.sin(theta) * dt
    ntheta = theta + (v / wheelbase) * math.tan(delta) * dt
    return nx, ny, ntheta
