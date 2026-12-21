"""Planar quadrotor model.

State  x = [y, z, theta, y_dot, z_dot, theta_dot]
Input  u = [u1, u2]  (left and right rotor thrusts, in newtons)
"""

import numpy as np

# Physical parameters
m = 0.5      # mass (kg)
L = 0.15     # distance from center to each rotor (m)
I = 0.005    # moment of inertia about the center (kg m^2)
g = 9.81     # gravity (m/s^2)

HOVER_THRUST = m * g / 2  # thrust per rotor that balances gravity


def dynamics(t, x, u):
    """Return dx/dt for state x under rotor thrusts u.

    TODO: write the equations of motion from Newton's laws.
    Unpack the state, compute y_ddot, z_ddot and theta_ddot,
    and return [y_dot, z_dot, theta_dot, y_ddot, z_ddot, theta_ddot].
    """
    raise NotImplementedError("Write the equations of motion in dynamics()")
