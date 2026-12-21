"""Sanity checks for the open-loop model (no controller yet).

1. Equal hover thrust: the drone should stay where it starts.
2. Slightly more thrust on the left rotor (u1): it should tilt clockwise and drift right.

Run:  .venv\\Scripts\\python sim_check.py
"""

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp

from quadrotor import HOVER_THRUST, dynamics

T_END = 2.0
t_eval = np.linspace(0, T_END, 400)
x0 = np.zeros(6)

cases = {
    "Equal hover thrust": np.array([HOVER_THRUST, HOVER_THRUST]),
    "Left rotor +1%": np.array([1.01 * HOVER_THRUST, HOVER_THRUST]),
}

fig, axes = plt.subplots(1, 3, figsize=(12, 3.5))
labels = ["y (m)", "z (m)", "theta (rad)"]

for name, u in cases.items():
    sol = solve_ivp(lambda t, x: dynamics(t, x, u), (0, T_END), x0, t_eval=t_eval)
    for i, ax in enumerate(axes):
        ax.plot(sol.t, sol.y[i], label=name)
    print(f"{name}: final y={sol.y[0, -1]:.3f} m, z={sol.y[1, -1]:.3f} m, "
          f"theta={sol.y[2, -1]:.3f} rad")

for ax, lab in zip(axes, labels):
    ax.set_xlabel("time (s)")
    ax.set_ylabel(lab)
    ax.grid(alpha=0.3)
axes[0].legend()
fig.tight_layout()
fig.savefig("sim_check.png", dpi=150)
print("Saved sim_check.png")
